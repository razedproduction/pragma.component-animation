use crate::{AnimationError::*, Result, math::*};

/// How values between keys are reconstructed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Interpolation {
    /// Hold the preceding key.
    Step,
    /// Linear interpolation, spherical for rotations.
    Linear,
    /// Incoming derivative, value and outgoing derivative at each key.
    CubicSpline,
}

/// Decoded local channels. Rotations use xyzw order.
#[derive(Clone, Debug)]
pub enum Values {
    /// Metres.
    Translation(Vec<[f32; 3]>),
    /// Unit values with unconstrained finite cubic derivatives.
    Rotation(Vec<[f32; 4]>),
    /// Signed factors.
    Scale(Vec<[f32; 3]>),
}

/// A property of a document node, before binding to a skeleton.
#[derive(Clone, Debug)]
pub struct Track {
    /// Scene node, including ancestors outside the skin.
    pub node: usize,
    /// Seconds in increasing order.
    pub times: Vec<f32>,
    /// Interpolation between consecutive keys.
    pub interpolation: Interpolation,
    /// One property per track.
    pub values: Values,
}

/// A named scalar channel. Its index in the clip selects its pose slot.
#[derive(Clone, Debug)]
pub struct Curve {
    /// Game-defined identifier.
    pub id: u32,
    /// Key times in seconds.
    pub times: Vec<f32>,
    /// Cubic tangents are derivatives per second.
    pub interpolation: Interpolation,
    /// One entry per key, or three for cubic splines.
    pub values: Vec<f32>,
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub(crate) enum Property {
    Translation,
    Rotation,
    Scale,
    Scalar,
}

#[derive(Clone, Debug)]
pub(crate) struct Channel {
    pub(crate) times: Vec<f32>,
    pub(crate) mode: Interpolation,
    pub(crate) values: Keys,
    pub(crate) property: Property,
}

fn vector([x, y, z]: [f32; 3]) -> Vec4 {
    Vec4::new(x, y, z, 0.)
}

impl Track {
    pub(crate) fn build(self) -> Result<Channel> {
        let mode = self.interpolation;
        let times = self.times;
        match self.values {
            Values::Translation(v) => Channel::new(
                times,
                mode,
                v.into_iter().map(vector),
                Property::Translation,
            ),
            Values::Scale(v) => {
                Channel::new(times, mode, v.into_iter().map(vector), Property::Scale)
            }
            Values::Rotation(v) => Channel::new(
                times,
                mode,
                v.into_iter().map(Vec4::from_array),
                Property::Rotation,
            ),
        }
    }
}

impl Curve {
    pub(crate) fn build(self) -> Result<Channel> {
        Channel::new(
            self.times,
            self.interpolation,
            self.values.into_iter().map(Vec4::splat),
            Property::Scalar,
        )
    }
}

impl Channel {
    fn new(
        times: Vec<f32>,
        mode: Interpolation,
        values: impl ExactSizeIterator<Item = Vec4>,
        property: Property,
    ) -> Result<Self> {
        let cubic = mode == Interpolation::CubicSpline;
        let stride = if cubic { 3 } else { 1 };
        if times.is_empty() || times.len().checked_mul(stride) != Some(values.len()) {
            return Err(Invalid("key count"));
        }
        let mut last = -1.;
        for &t in &times {
            if !t.is_finite() || t < 0. || t <= last {
                return Err(Invalid("key times"));
            }
            last = t;
        }
        let mut data = Vec::with_capacity(values.len());
        for (i, v) in values.enumerate() {
            if !v.is_finite() {
                return Err(Invalid("non-finite key"));
            }
            if property == Property::Rotation && (!cubic || i % 3 == 1) {
                let q = Quat::from_vec4(v);
                if (q.length_squared() - 1.).abs() > 0.002 {
                    return Err(Invalid("rotation key"));
                }
                data.push(normalize(v)?);
            } else {
                data.push(v);
            }
        }
        Ok(Self {
            times,
            mode,
            values: Keys::Raw(data),
            property,
        })
    }

    // A constant rotation acts linearly on all four quaternion components,
    // including the two derivatives. A constant translation changes only values.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point channel differences"
    )]
    pub(crate) fn make_relative(&mut self, local: Transform, curve: f32) -> Result<()> {
        if !matches!(self.values, Keys::Raw(_)) {
            self.values = Keys::Raw(
                (0..self.times.len())
                    .map(|i| self.key(i))
                    .collect::<Result<_>>()?,
            );
        }
        let Keys::Raw(values) = &mut self.values else {
            return Err(Layout);
        };
        for (i, key) in values.iter_mut().enumerate() {
            let tangent = self.mode == Interpolation::CubicSpline && i % 3 != 1;
            *key = match self.property {
                Property::Rotation => (local.rotation.inverse() * Quat::from_vec4(*key)).to_vec4(),
                _ if tangent => continue,
                Property::Translation => *key - vector(local.translation.to_array()),
                Property::Scale => *key - vector(local.scale.to_array()),
                Property::Scalar => *key - Vec4::splat(curve),
            };
            if !key.is_finite() {
                return Err(Invalid("additive key"));
            }
        }
        Ok(())
    }

    pub(crate) fn end(&self) -> f32 {
        self.times.last().copied().unwrap_or_default()
    }
    pub(crate) fn property(&self) -> Property {
        self.property
    }

    pub(crate) fn apply(&self, t: f32, local: &mut Transform) -> Result<()> {
        let value = self.sample(t)?;
        let xyz = Vec3::new(value.x, value.y, value.z);
        match self.property {
            Property::Translation => local.translation = xyz,
            Property::Scale => local.scale = xyz,
            Property::Rotation => local.rotation = Quat::from_vec4(value),
            Property::Scalar => return Err(Invalid("joint channel")),
        }
        Ok(())
    }

    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point channel reconstruction"
    )]
    pub(crate) fn key(&self, i: usize) -> Result<Vec4> {
        match &self.values {
            Keys::Raw(v) => v.get(i).copied().ok_or(Layout),
            Keys::Packed { min, step, data } => {
                let code = data.get(i).ok_or(Layout)?.map(f32::from);
                let v = *min + *step * Vec4::from_array(code);
                if self.property == Property::Rotation {
                    normalize(v)
                } else {
                    Ok(v)
                }
            }
        }
    }

    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point Hermite polynomial"
    )]
    pub(crate) fn sample(&self, t: f32) -> Result<Vec4> {
        let right = self.times.partition_point(|&s| s <= t);
        let left = right.saturating_sub(1);
        let cubic = self.mode == Interpolation::CubicSpline;
        let i = if cubic {
            left.saturating_mul(3).saturating_add(1)
        } else {
            left
        };
        let a = self.key(i)?;
        if right == 0 || right == self.times.len() || self.mode == Interpolation::Step {
            return Ok(a);
        }
        let start = *self.times.get(left).ok_or(Layout)?;
        let dt = *self.times.get(right).ok_or(Layout)? - start;
        let u = (t - start) / dt;
        if !cubic {
            let b = self.key(right)?;
            return Ok(if self.property == Property::Rotation {
                Quat::from_vec4(a).slerp(Quat::from_vec4(b), u).to_vec4()
            } else {
                a.lerp(b, u)
            });
        }
        let out = self.key(i.saturating_add(1))?;
        let incoming = self.key(i.saturating_add(2))?;
        let b = self.key(i.saturating_add(3))?;
        let v = 1. - u;
        let value =
            a * ((1. + 2. * u) * v * v) + out * (u * v * v * dt) + b * ((1. + 2. * v) * u * u)
                - incoming * (u * u * v * dt);
        if self.property == Property::Rotation {
            normalize(value)
        } else {
            Ok(value)
        }
    }
}

fn normalize(v: Vec4) -> Result<Vec4> {
    Quat::from_vec4(v)
        .try_normalize()
        .map(Quat::to_vec4)
        .ok_or(Invalid("rotation sample"))
}

#[derive(Clone, Debug)]
pub(crate) enum Keys {
    Raw(Vec<Vec4>),
    Packed {
        min: Vec4,
        step: Vec4,
        data: Vec<[u16; 4]>,
    },
}

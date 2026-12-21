use crate::{AnimationError::*, Local, Pose, Result, Skeleton, math::*};

/// Per-joint influence in pose order. Curves and motion always use the global weight.
#[derive(Clone, Debug)]
pub struct Mask(Skeleton, Vec<f32>);

impl Mask {
    /// Each weight lies in the closed interval from zero to one.
    pub fn new(skeleton: &Skeleton, weights: &[f32]) -> Result<Self> {
        if weights.len() != skeleton.rest().len() {
            return Err(Layout);
        }
        for &w in weights {
            unit(w)?;
        }
        Ok(Self(skeleton.clone(), weights.to_vec()))
    }
}

fn unit(w: f32) -> Result<()> {
    if (0.0..=1.0).contains(&w) {
        Ok(())
    } else {
        Err(Invalid("weight"))
    }
}

impl Pose {
    fn compatible(&self, other: &Self) -> Result<()> {
        if !self.skeleton.same(&other.skeleton) || self.curves.len() != other.curves.len() {
            return Err(Layout);
        }
        Ok(())
    }

    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point pragma_math operators"
    )]
    fn layer(&mut self, a: &Self, b: &Self, w: f32, mask: Option<&Mask>, add: bool) -> Result<()> {
        self.compatible(a)?;
        self.compatible(b)?;
        unit(w)?;
        if mask.is_some_and(|m| !m.0.same(&self.skeleton)) {
            return Err(Layout);
        }
        for (i, local) in a.skeleton.rest().iter().enumerate() {
            if matches!(local, Local::Fixed(_)) {
                continue;
            }
            let t = match mask {
                None => w,
                Some(m) => w * m.1.get(i).ok_or(Layout)?,
            };
            let x = a.get(i)?;
            let y = b.get(i)?;
            let target = if add {
                Transform {
                    translation: x.translation + y.translation,
                    rotation: x.rotation * y.rotation,
                    scale: x.scale + y.scale,
                }
            } else {
                y
            };
            self.set(
                i,
                Transform {
                    translation: x.translation.lerp(target.translation, t),
                    rotation: x.rotation.slerp(target.rotation, t),
                    scale: x.scale.lerp(target.scale, t),
                },
            )?;
        }
        for (i, (&x, &y)) in a.curves.iter().zip(&b.curves).enumerate() {
            self.set_curve(i, if add { x + w * y } else { (1. - w) * x + w * y })?;
        }
        let target = if add { a.motion * b.motion } else { b.motion };
        self.set_motion(a.motion.interpolate(target, w))
    }

    /// Interpolate local translations and scales linearly and rotations on the shortest arc.
    pub fn blend(&mut self, a: &Self, b: &Self, weight: f32, mask: Option<&Mask>) -> Result<()> {
        self.layer(a, b, weight, mask, false)
    }

    /// Apply a fraction of a reference-relative pose, optionally per joint.
    pub fn additive(
        &mut self,
        base: &Self,
        delta: &Delta,
        weight: f32,
        mask: Option<&Mask>,
    ) -> Result<()> {
        self.layer(base, &delta.0, weight, mask, true)
    }

    /// Normalize a nonnegative weight list. Rotations use a normalized sum,
    /// aligned to the hemisphere of the first contributing pose.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point pragma_math operators"
    )]
    pub fn weighted(&mut self, inputs: &[(&Self, f32)]) -> Result<()> {
        let mut total = 0.;
        for &(pose, w) in inputs {
            self.compatible(pose)?;
            if w < 0. {
                return Err(Invalid("weight"));
            }
            total += w;
        }
        if !total.is_finite() || total <= 0. {
            return Err(Invalid("total weight"));
        }
        let first = inputs
            .iter()
            .find(|(_, w)| *w > 0.)
            .ok_or(Invalid("empty list"))?
            .0;
        for (i, local) in first.skeleton.rest().iter().enumerate() {
            if matches!(local, Local::Fixed(_)) {
                continue;
            }
            let anchor = first.get(i)?.rotation;
            let mut rotation = Vec4::ZERO;
            let mut translation = Vec3::ZERO;
            let mut scale = Vec3::ZERO;
            for &(p, w) in inputs {
                let t = p.get(i)?;
                translation += t.translation * (w / total);
                scale += t.scale * (w / total);
                rotation += aligned(anchor, t.rotation, w / total);
            }
            self.set(
                i,
                Transform {
                    translation,
                    rotation: normalize(rotation)?,
                    scale,
                },
            )?;
        }
        self.curves.fill(0.);
        let mut rotation = Vec4::ZERO;
        let mut translation = Vec3::ZERO;
        for &(p, w) in inputs {
            translation += p.motion.translation * (w / total);
            rotation += aligned(first.motion.rotation, p.motion.rotation, w / total);
            for (dst, &v) in self.curves.iter_mut().zip(&p.curves) {
                *dst += v * (w / total);
            }
        }
        if self.curves.iter().any(|v| !v.is_finite()) {
            return Err(Invalid("curve sum"));
        }
        self.set_motion(Isometry3 {
            translation,
            rotation: normalize(rotation)?,
        })
    }
}

#[expect(
    clippy::arithmetic_side_effects,
    reason = "floating-point pragma_math operators"
)]
fn aligned(anchor: Quat, q: Quat, w: f32) -> Vec4 {
    q.to_vec4() * if anchor.dot(q) < 0. { -w } else { w }
}
fn normalize(q: Vec4) -> Result<Quat> {
    Quat::from_vec4(q)
        .try_normalize()
        .ok_or(Invalid("rotation sum"))
}

/// Stored differences of translations, scales and curves, and relative rotations and motion.
#[derive(Clone, Debug)]
pub struct Delta(Pose);

impl Delta {
    /// Allocate storage once at load time.
    pub fn new(reference: &Pose, sample: &Pose) -> Result<Self> {
        let mut delta = Self(reference.clone());
        delta.update(reference, sample)?;
        Ok(delta)
    }
    /// Initialize a sparse additive sample and borrow its writable offset channels.
    pub fn reset_from(&mut self, rest: &Self) -> Result<&mut Pose> {
        self.0.compatible(&rest.0)?;
        self.0.copy_channels(&rest.0);
        Ok(&mut self.0)
    }

    /// Reuse storage for a new sample. Scale differences also work at zero reference scale.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point pragma_math operators"
    )]
    pub fn update(&mut self, reference: &Pose, sample: &Pose) -> Result<()> {
        self.0.compatible(reference)?;
        self.0.compatible(sample)?;
        for (i, local) in reference.skeleton.rest().iter().enumerate() {
            if matches!(local, Local::Fixed(_)) {
                continue;
            }
            let a = reference.get(i)?;
            let b = sample.get(i)?;
            self.0.set(
                i,
                Transform {
                    translation: b.translation - a.translation,
                    rotation: a.rotation.inverse() * b.rotation,
                    scale: b.scale - a.scale,
                },
            )?;
        }
        for (i, (&a, &b)) in reference.curves.iter().zip(&sample.curves).enumerate() {
            self.0.set_curve(i, b - a)?;
        }
        self.0
            .set_motion(reference.motion.inverse() * sample.motion)
    }
}

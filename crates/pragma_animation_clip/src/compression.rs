//! Offline packing and endpoint checks. Sampling uses the ordinary clip path.
#![allow(
    clippy::arithmetic_side_effects,
    reason = "floating-point error propagation"
)]
use super::*;
use math::*;
use pragma_animation_core::Pose;
use track::{Keys, Property};

/// Joint origin or socket to protect. Offset is in the joint's local frame.
#[derive(Clone, Copy, Debug)]
pub struct Endpoint {
    /// Pose slot.
    pub joint: usize,
    /// Local offset, for example the tip of a tool.
    pub offset: Vec3,
}

/// Key payload sizes exclude the common channel headers, markers and curves.
#[derive(Clone, Copy, Debug)]
pub struct Compression {
    /// Time and value bytes before packing.
    pub before: usize,
    /// Time, range and value bytes after packing.
    pub after: usize,
    /// Conservative endpoint envelope in metres under rigid placement.
    pub bound: f32,
    /// Largest world distance measured at knots and quarter intervals.
    pub measured: f32,
    /// Number of verification times.
    pub samples: usize,
}

#[derive(Clone, Copy, Default)]
struct Envelope {
    translation: f32,
    stretch: f32,
    shift: f32,
    turn: f32,
    scale: f32,
}

impl Channel {
    fn bytes(&self) -> usize {
        let keys = match &self.values {
            Keys::Raw(v) => v.len().saturating_mul(16),
            Keys::Packed { data, .. } => data.len().saturating_mul(8).saturating_add(32),
        };
        keys.saturating_add(self.times.len().saturating_mul(4))
    }

    fn pack(&self, reduce: bool) -> Result<Self> {
        let Keys::Raw(v) = &self.values else {
            return Err(Invalid("already packed"));
        };
        let first = self.key(0)?;
        if self.mode == Interpolation::CubicSpline {
            return Ok(self.clone());
        }
        let mut out = self.clone();
        if v.iter().all(|&x| x == first) {
            out.times = vec![0.];
            out.values = Keys::Raw(vec![first]);
            return Ok(out);
        }
        let mut lo = first;
        let mut hi = first;
        for &x in v {
            lo = lo.min(x);
            hi = hi.max(x);
        }
        let step = (hi - lo) / 65535.;
        if !step.is_finite() {
            return Ok(out);
        }
        let mut data = Vec::new();
        let mut times = Vec::new();
        for (i, (&t, &x)) in self.times.iter().zip(v).enumerate() {
            if reduce
                && self.mode == Interpolation::Linear
                && self.property != Property::Rotation
                && i % 2 == 1
                && i.saturating_add(1) < v.len()
            {
                continue;
            }
            if self.mode == Interpolation::Step && i > 0 && self.key(i.saturating_sub(1))? == x {
                continue;
            }
            times.push(t);
            let mut code = [0; 4];
            for ((dst, a), s) in code
                .iter_mut()
                .zip((x - lo).to_array())
                .zip(step.to_array())
            {
                if s > 0. {
                    *dst = scalar::round(a / s) as u16;
                }
            }
            data.push(code);
        }
        out.times = times;
        out.values = Keys::Packed {
            min: lo,
            step,
            data,
        };
        if out.bytes() >= self.bytes() {
            return Ok(self.clone());
        }
        Ok(out)
    }

    // Linear differences attain their maximum at a knot. For rotations keep
    // every knot and the same short arc. Reject a change of interpolation branch.
    fn accumulate(&self, other: &Self, e: &mut Envelope) -> Result<()> {
        if self.mode == Interpolation::CubicSpline {
            if self.property != Property::Rotation {
                e.stretch = f32::INFINITY;
            }
            return Ok(());
        }
        let mut prev: Option<(Vec4, Vec4)> = None;
        let mut err = 0f32;
        let mut radius = 0f32;
        for (i, &time) in self.times.iter().enumerate() {
            let a = self.key(i)?;
            let b = if other.times.len() == self.times.len() {
                other.key(i)?
            } else {
                other.sample(time)?
            };
            if !b.is_finite() {
                return Err(Invalid("packed key"));
            }
            if self.property == Property::Rotation
                && self.mode == Interpolation::Linear
                && let Some((x, y)) = prev
            {
                let dot = |u, v| Quat::from_vec4(u).dot(Quat::from_vec4(v));
                let (d, f) = (dot(x, a), dot(y, b));
                if (d < 0.) != (f < 0.) || (d.abs() > 0.9995) != (f.abs() > 0.9995) {
                    err = f32::INFINITY;
                }
            }
            prev = Some((a, b));
            err = err.max((a - b).length());
            radius = radius.max(a.length());
            if self.property == Property::Scale {
                e.stretch = e
                    .stretch
                    .max(a.abs().max_element())
                    .max(b.abs().max_element());
            }
        }
        if err > 0. || other.times.len() != self.times.len() {
            err += 32. * f32::EPSILON * radius.max(1.);
        }
        match self.property {
            Property::Translation => {
                e.shift = err;
                e.translation = radius;
            }
            // Short spherical arcs have length at most pi/2 on S³.
            // Endpoint perturbations grow by at most pi/2 per end there.
            // Double for the action on a vector and round the factor up.
            Property::Rotation => e.turn = 8. * err,
            Property::Scale => e.scale = err,
            Property::Scalar => return Err(Layout),
        }
        Ok(())
    }
}

impl Clip {
    /// Pack step and linear tracks as four unsigned 16-bit components per key.
    /// Keep extraction, cubic splines, curves and events exact. Retry without
    /// decimation, then fall back to the original if either check exceeds the
    /// requested tolerance. Zero tolerance always keeps the original.
    ///
    /// ```
    /// use pragma_animation_clip::*;
    /// use pragma_animation_core::{*,math::*};
    /// let node=Node{local:Local::Trs(Transform::IDENTITY),children:&[]};
    /// let s=Skeleton::import(&[node],&[0],&[Affine3::IDENTITY])?;
    /// let clip=Clip::import(&s,Source::default())?;
    /// let tip=Endpoint{joint:0,offset:Vec3::Y};
    /// let (_,report)=clip.compress(&[tip],0.001)?;
    /// assert_eq!(report.measured,0.);
    /// # Ok::<(),AnimationError>(())
    /// ```
    pub fn compress(&self, tips: &[Endpoint], tolerance: f32) -> Result<(Self, Compression)> {
        if tips.is_empty() || tips.len() > 4096 || tolerance < 0. || !tolerance.is_finite() {
            return Err(Invalid("compression settings"));
        }
        for tip in tips {
            if tip.joint >= self.skeleton.rest().len() || !tip.offset.is_finite() {
                return Err(Invalid("endpoint"));
            }
        }
        let bytes = |c: &Self| c.channels.iter().map(|(_, x)| x.bytes()).sum();
        let before = bytes(self);
        if tolerance > 0. {
            for reduce in [true, false] {
                let mut out = self.clone();
                let mut envelopes: Vec<_> = self
                    .skeleton
                    .rest()
                    .iter()
                    .map(|r| {
                        let (translation, stretch) = match r {
                            Local::Trs(t) => (t.translation.length(), t.scale.abs().max_element()),
                            Local::Fixed(m) => (
                                m.translation.length(),
                                m.matrix3.to_cols_array().iter().map(|x| x.abs()).sum(),
                            ),
                        };
                        Envelope {
                            translation,
                            stretch,
                            ..Envelope::default()
                        }
                    })
                    .collect();
                for ((joint, src), (_, dst)) in self.channels.iter().zip(&mut out.channels) {
                    if Some(*joint) != self.root {
                        *dst = src.pack(reduce)?;
                    }
                    src.accumulate(dst, envelopes.get_mut(*joint).ok_or(Layout)?)?;
                }
                // Missing properties read the rest pose. Rebuild extraction indices
                // after dropping the constant tracks that would only repeat it.
                out.channels.retain(|(i, c)| {
                    if Some(*i) == out.root
                        || c.times.len() != 1
                        || c.mode == Interpolation::CubicSpline
                    {
                        return true;
                    }
                    let Some(Local::Trs(t)) = out.skeleton.rest().get(*i) else {
                        return true;
                    };
                    let mut sample = *t;
                    c.apply(0., &mut sample).is_err() || sample != *t
                });
                out.root_channels = out
                    .channels
                    .iter()
                    .enumerate()
                    .filter_map(|(k, (i, _))| (Some(*i) == out.root).then_some(k))
                    .collect();
                let mut bound = 0f32;
                for tip in tips {
                    let mut current = Some(tip.joint);
                    let mut radius = tip.offset.length();
                    let mut error = 0.;
                    while let Some(i) = current {
                        let e = envelopes.get(i).ok_or(Layout)?;
                        error =
                            e.shift + e.stretch * error + (e.scale + e.stretch * e.turn) * radius;
                        radius = e.translation + e.stretch * radius;
                        if !error.is_finite() || !radius.is_finite() {
                            error = f32::INFINITY;
                            break;
                        }
                        current = *self.skeleton.parents().get(i).ok_or(Layout)?;
                    }
                    bound = bound.max(error);
                }
                if bound <= tolerance {
                    let (measured, samples) = self.measure(&out, tips)?;
                    if measured <= tolerance {
                        let after = bytes(&out);
                        return Ok((
                            out,
                            Compression {
                                before,
                                after,
                                bound: bound.max(measured),
                                measured,
                                samples,
                            },
                        ));
                    }
                }
            }
        }
        Ok((
            self.clone(),
            Compression {
                before,
                after: before,
                bound: 0.,
                measured: 0.,
                samples: 0,
            },
        ))
    }

    fn measure(&self, other: &Self, tips: &[Endpoint]) -> Result<(f32, usize)> {
        let mut times = vec![0., self.length];
        for (_, track) in &self.channels {
            times.extend_from_slice(&track.times);
        }
        times.sort_unstable_by(f32::total_cmp);
        times.dedup();
        let n = self.skeleton.rest().len();
        let work = n
            .saturating_add(self.channels.len())
            .saturating_add(self.curves.len())
            .saturating_add(tips.len());
        if times.len().saturating_mul(work) > 8_000_000 {
            return Err(Limit("compression verification"));
        }
        let mut a = Pose::new(&self.skeleton, self.curves.len())?;
        let mut b = a.clone();
        let mut ma = vec![Affine3::IDENTITY; n];
        let mut mb = ma.clone();
        let mut peak = 0f32;
        let mut count = 0usize;
        let intervals = times
            .iter()
            .zip(times.iter().skip(1))
            .flat_map(|(&a, &b)| [a, a + (b - a) * 0.25, a + (b - a) * 0.5, a + (b - a) * 0.75]);
        for t in intervals.chain([self.length]) {
            self.sample_pose(t, t, &mut a)?;
            other.sample_pose(t, t, &mut b)?;
            a.local_to_model(&mut ma)?;
            b.local_to_model(&mut mb)?;
            for tip in tips {
                let p = |m: &[Affine3]| {
                    m.get(tip.joint)
                        .map(|a| a.transform_point3(tip.offset))
                        .ok_or(Layout)
                };
                let d = (p(&ma)? - p(&mb)?).length();
                if !d.is_finite() {
                    return Err(Invalid("endpoint distance"));
                }
                peak = peak.max(d);
            }
            count = count.saturating_add(1);
        }
        Ok((peak, count))
    }
}

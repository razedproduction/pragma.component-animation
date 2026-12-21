//! Pose corrections in model space. Joint numbers index the parent-first pose.
//! A solver turns joints in place, leaving curves and extracted motion alone.
//!
//! ```
//! use pragma_animation_ik::two_bone;
//! use pragma_animation_core::{*, math::*};
//! let joint = |children| Node {
//!     local: Local::Trs(Transform::from_translation(Vec3::Y)), children
//! };
//! let rig = Skeleton::import(&[joint(&[1]), joint(&[2]), joint(&[])],
//!     &[2], &[Affine3::IDENTITY])?;
//! let mut pose = Pose::new(&rig, 0)?;
//! two_bone(&mut pose, [0,1,2], Vec3::new(1.,2.,0.), Vec3::X)?;
//! let mut model = [Affine3::IDENTITY; 3];
//! pose.local_to_model(&mut model)?;
//! assert!(model[2].translation.abs_diff_eq(Vec3::new(1.,2.,0.), 1e-5));
//! # Ok::<(), AnimationError>(())
//! ```
#![forbid(unsafe_code)]
#![allow(
    clippy::arithmetic_side_effects,
    reason = "floating-point pragma_math operators"
)]

use pragma_animation_core::{
    AnimationError::{self, *},
    Local, Pose, Skeleton,
    math::*,
};
use std::f32::consts::PI;
mod chain;
mod contact;
pub use chain::*;
pub use contact::*;

type Result<T> = std::result::Result<T, AnimationError>;

fn unit(v: Vec3) -> Result<Vec3> {
    v.try_normalize()
        .filter(|n| n.is_normalized())
        .ok_or(Invalid("IK direction"))
}

fn rotation(q: Quat) -> Result<Quat> {
    q.try_normalize()
        .filter(|q| q.is_normalized())
        .ok_or(Invalid("IK rotation"))
}

fn parent(s: &Skeleton, i: usize) -> Result<Option<usize>> {
    s.parents().get(i).copied().ok_or(Invalid("IK joint"))
}

/// Check a contiguous path of movable joints, including the end effector.
pub fn path(s: &Skeleton, joints: &[usize]) -> Result<()> {
    if joints.is_empty() || joints.len() > 33 {
        return Err(Invalid("IK path length"));
    }
    let mut previous = None;
    for &i in joints {
        if !matches!(s.rest().get(i), Some(Local::Trs(_)))
            || previous.is_some() && parent(s, i)? != previous
        {
            return Err(Invalid("IK path"));
        }
        previous = Some(i);
    }
    Ok(())
}

// Accumulate only the requested branch. A shear or reflection would change the
// metric of the solve. Reject it instead of approximating it with a rotation.
/// Model transform of a joint on a positive, uniformly scaled branch.
pub fn model(p: &Pose, i: usize) -> Result<Transform> {
    let mut current = Some(i);
    let mut m = Transform::IDENTITY;
    while let Some(j) = current {
        let t = match p.skeleton().rest().get(j) {
            Some(Local::Fixed(a)) => Transform::try_from_affine(*a)
                .filter(|t| t.to_affine().abs_diff_eq(*a, 1e-5))
                .ok_or(Invalid("IK ancestor"))?,
            _ => p.get(j)?,
        };
        if t.scale.x <= 0.
            || !t
                .scale
                .abs_diff_eq(Vec3::splat(t.scale.x), t.scale.x * 1e-5)
        {
            return Err(Invalid("IK scale"));
        }
        m.translation = t.transform_point3(m.translation);
        m.rotation = t.rotation * m.rotation;
        m.scale *= t.scale;
        current = parent(p.skeleton(), j)?;
    }
    if !m.translation.is_finite() || !m.scale.is_finite() || m.scale.x <= 0. {
        return Err(Invalid("IK model"));
    }
    m.rotation = rotation(m.rotation)?;
    Ok(m)
}

fn turn(p: &mut Pose, i: usize, delta: Quat) -> Result<()> {
    let m = model(p, i)?;
    let mut t = p.get(i)?;
    t.rotation = rotation(t.rotation * m.rotation.conjugate() * delta * m.rotation)?;
    p.set(i, t)
}

fn perpendicular(v: Vec3) -> Vec3 {
    v.cross(if v.x.abs() < 0.8 { Vec3::X } else { Vec3::Y })
        .normalize_or(Vec3::Z)
}

fn arc(a: Vec3, b: Vec3) -> Result<Quat> {
    Ok(Quat::from_rotation_arc(unit(a)?, unit(b)?))
}

/// Solve a shoulder, elbow and wrist (or a leg). The pole is a direction.
/// Clamp targets to the reachable shell. A parallel pole uses the current bend.
pub fn two_bone(p: &mut Pose, joints: [usize; 3], target: Vec3, pole: Vec3) -> Result<()> {
    path(p.skeleton(), &joints)?;
    let [a, b, c] = joints;
    let root = model(p, a)?.translation;
    let upper = model(p, b)?.translation - root;
    let tip = model(p, c)?.translation - root;
    let lower = tip - upper;
    let (u, v) = (upper.length(), lower.length());
    let offset = target - root;
    let d = offset.length();
    if !pole.is_finite() || !d.is_finite() || !(u + v).is_finite() || u <= 1e-7 || v <= 1e-7 {
        return Err(Invalid("limb geometry"));
    }
    let dir = if d > 0. {
        unit(offset)?
    } else {
        tip.normalize_or(unit(upper)?)
    };
    let side = |x: Vec3| dir.cross(x).cross(dir);
    let bend = side(pole).normalize_or(side(upper).normalize_or(perpendicular(dir)));
    let reach = d.clamp((u - v).abs(), u + v);
    // The equal-length folded case has no unique plane. Put the elbow on the pole.
    let x = if reach == u + v {
        u
    } else if reach == 0. {
        0.
    } else if reach == (u - v).abs() {
        if u < v { -u } else { u }
    } else {
        0.5 * (reach + (u - v) * (u + v) / reach)
    };
    let y = scalar::sqrt(((u - x) * (u + x)).max(0.));
    let elbow = dir * x + bend * y;
    let first = arc(upper, elbow)?;
    let second = arc(first * lower, dir * reach - elbow)?;
    turn(p, a, first)?;
    turn(p, b, second)
}

/// Clamp a local rotation delta to a cone about identity, in radians.
pub fn limited(delta: Quat, cap: f32) -> Result<Quat> {
    if !(0. ..=PI).contains(&cap) {
        return Err(Invalid("angular limit"));
    }
    let q = rotation(delta)?;
    let angle = 2. * scalar::atan2(q.xyz().length(), q.w.abs());
    Ok(if angle > cap {
        Quat::IDENTITY.slerp(q, cap / angle)
    } else {
        q
    })
}

/// Point a local axis at a model-space point. Limit the turn in radians.
pub fn look_at(p: &mut Pose, joint: usize, axis: Vec3, target: Vec3, cap: f32) -> Result<()> {
    let m = model(p, joint)?;
    turn(
        p,
        joint,
        limited(arc(m.rotation * axis, target - m.translation)?, cap)?,
    )
}

/// Spread a model-space turn along the spine. Weights are relative.
pub fn distribute(p: &mut Pose, joints: &[usize], weights: &[f32], delta: Quat) -> Result<()> {
    path(p.skeleton(), joints)?;
    let total: f32 = weights.iter().sum();
    if weights.len() != joints.len()
        || !total.is_finite()
        || total <= 0.
        || weights.iter().any(|w| *w < 0.)
    {
        return Err(Invalid("spine weights"));
    }
    let delta = rotation(delta)?;
    for (&i, &w) in joints.iter().zip(weights) {
        turn(p, i, Quat::IDENTITY.slerp(delta, w / total))?;
    }
    Ok(())
}

/// Aim the final joint's local axis along a model-space direction.
pub fn aim(
    p: &mut Pose,
    joints: &[usize],
    weights: &[f32],
    axis: Vec3,
    direction: Vec3,
    cap: f32,
) -> Result<()> {
    let end = model(p, *joints.last().ok_or(Invalid("empty spine"))?)?;
    distribute(
        p,
        joints,
        weights,
        limited(arc(end.rotation * axis, direction)?, cap)?,
    )
}

/// A critically damped tip in model space. One per animated bone and character.
#[derive(Clone, Copy, Default, Debug)]
pub struct Spring {
    tip: Option<Vec3>,
    velocity: Vec3,
}

impl Spring {
    /// Follow the animated child with angular frequency `omega` in radians/s.
    /// Keep the simulated tip free and project its direction onto the rigid bone.
    pub fn step(&mut self, p: &mut Pose, joints: [usize; 2], omega: f32, dt: f32) -> Result<()> {
        path(p.skeleton(), &joints)?;
        let [a, b] = joints;
        let root = model(p, a)?.translation;
        let goal = model(p, b)?.translation;
        let error = self.tip.unwrap_or(goal) - goal;
        if dt < 0. || omega <= 0. || !(omega * dt).is_finite() {
            return Err(Invalid("spring step"));
        }
        let decay = scalar::exp(-omega * dt);
        let change = (self.velocity + error * omega) * dt;
        let tip = goal + (error + change) * decay;
        let velocity = (self.velocity - change * omega) * decay;
        if !velocity.is_finite() || !tip.is_finite() {
            return Err(Invalid("spring overflow"));
        }
        let bone = unit(goal - root)?;
        turn(
            p,
            a,
            Quat::from_rotation_arc(bone, (tip - root).normalize_or(bone)),
        )?;
        self.tip = Some(tip);
        self.velocity = velocity;
        Ok(())
    }
}

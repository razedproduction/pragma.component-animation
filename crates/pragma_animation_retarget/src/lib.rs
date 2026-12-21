//! Transfer local motion between two rest poses. Compile [Retarget] once per
//! rig pair. Sample the source clip as usual, then call [Retarget::apply].
//!
//! ```
//! use pragma_animation_core::{*, math::*};
//! use pragma_animation_retarget::Retarget;
//! let node = |height| Node {
//!     local: Local::Trs(Transform::from_translation(Vec3::Y * height)), children: &[]
//! };
//! let s = Skeleton::import(&[Node {children:&[1], ..node(0.)},node(1.)],
//!     &[1], &[Affine3::IDENTITY])?;
//! let row = |role,joint| Mapping { role, joint, limit: 3., mirror: None };
//! let rig = Rig::new(&s, &[row(Role::Root,0),row(Role::Head,1)], Lateral::X)?;
//! let map = Retarget::new(&rig,&rig,&[Role::Root,Role::Head])?;
//! let mut out = Pose::new(&s,0)?;
//! map.apply(&Pose::new(&s,0)?, &mut out, Isometry3::IDENTITY, &[])?;
//! assert_eq!(out.get(1)?.translation, Vec3::Y);
//! # Ok::<(), AnimationError>(())
//! ```
#![forbid(unsafe_code)]
#![allow(
    clippy::arithmetic_side_effects,
    reason = "floating-point skeleton geometry"
)]

use pragma_animation_clip::Clip;
use pragma_animation_core::{
    AnimationError::{self, *},
    Pose, Rig, RigJoint, Role, Skeleton,
    math::*,
};
use pragma_animation_ik as ik;
type Result<T> = std::result::Result<T, AnimationError>;

/// One marked interval. A down marker belongs to it, an up marker does not.
#[derive(Clone, Copy, Debug)]
pub struct Stance {
    down: f64,
    up: f64,
    period: Option<f64>,
}

impl Stance {
    /// Resolve unique marker ids once. A looping interval may cross the seam.
    pub fn new(clip: &Clip, track: u32, down: u32, up: u32) -> Result<Self> {
        let find = |id| {
            let mut keys = clip
                .markers()
                .iter()
                .filter(|m| m.track == track && m.id == id);
            let t = keys.next().ok_or(Invalid("missing contact marker"))?.time;
            if keys.next().is_some() {
                return Err(Invalid("duplicate contact marker"));
            }
            Ok(f64::from(t))
        };
        let (down, up) = (find(down)?, find(up)?);
        let period = clip.looping().then_some(f64::from(clip.length()));
        if down == up || period.map_or(down > up, |p| (up - down).abs() >= p) {
            return Err(Invalid("stance interval"));
        }
        Ok(Self { down, up, period })
    }
    /// Test an unwrapped sample time. The caller supplies targets only during stance.
    pub fn active(self, t: f32) -> Result<bool> {
        if !t.is_finite() {
            return Err(Invalid("stance time"));
        }
        let phase = |v: f64| {
            self.period
                .map_or(v - self.down, |p| scalar::rem_euclid(v - self.down, p))
        };
        let t = phase(f64::from(t));
        Ok(t >= 0. && t < phase(self.up))
    }
}

/// A world-space anchor for a foot, hand or other three-joint limb.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    /// Consecutive roles from shoulder to wrist or hip to ankle.
    pub chain: [Role; 3],
    /// Stationary ground point or current grip on the prop.
    pub point: Vec3,
    /// Bend direction in world space.
    pub pole: Vec3,
    /// Optional world orientation of the tip.
    pub rotation: Option<Quat>,
}

#[derive(Clone, Debug)]
struct Link {
    from: RigJoint,
    to: RigJoint,
    ratio: f32,
}

/// A reusable mapping. The scale chain sets the stride and root displacement.
#[derive(Clone, Debug)]
pub struct Retarget {
    source: Skeleton,
    target: Rig,
    links: Vec<Link>,
    stride: f32,
}

fn length(r: &Rig, chain: &[Role]) -> Result<f32> {
    let mut previous: Option<Vec3> = None;
    let mut total = 0.;
    let mut slots = Vec::with_capacity(chain.len());
    for &role in chain {
        let j = r.joint(role)?;
        slots.push(j.mapping.joint);
        let point = j.model.translation;
        if let Some(p) = previous {
            total += (point - p).length();
        }
        previous = Some(point);
    }
    ik::path(r.skeleton(), &slots)?;
    if total <= 1e-7 || !total.is_finite() {
        return Err(Invalid("scale chain"));
    }
    Ok(total)
}

fn cap(p: &mut Pose, j: &RigJoint) -> Result<()> {
    let i = j.mapping.joint;
    let mut t = p.get(i)?;
    let delta = j.rest.rotation.inverse() * t.rotation;
    t.rotation = j.rest.rotation * ik::limited(delta, j.mapping.limit)?;
    p.set(i, t)
}

impl Retarget {
    /// Each target role needs a source. Give a contiguous chain of 2 to 33
    /// roles in both rigs, usually a leg. Its length ratio scales locomotion.
    pub fn new(source: &Rig, target: &Rig, chain: &[Role]) -> Result<Self> {
        if !(2..=33).contains(&chain.len()) {
            return Err(Limit("scale chain"));
        }
        let stride = length(target, chain)? / length(source, chain)?;
        if !stride.is_finite() || stride <= 0. {
            return Err(Invalid("stride"));
        }
        let mut links = Vec::new();
        for &to in target.check() {
            let from = *source.joint(to.mapping.role)?;
            let n = from.rest.translation.length();
            let ratio = if n > 1e-7 && to.mapping.role != Role::Root {
                to.rest.translation.length() / n
            } else {
                stride
            };
            if !ratio.is_finite() {
                return Err(Invalid("link ratio"));
            }
            links.push(Link { from, to, ratio });
        }
        Ok(Self {
            source: source.skeleton().clone(),
            target: target.clone(),
            links,
            stride,
        })
    }

    /// Multiplier for extracted root translation.
    pub fn stride(&self) -> f32 {
        self.stride
    }

    /// Apply rest-relative rotations and scaled translation offsets, then
    /// solve up to 32 contacts in slice order. Supply the destination world
    /// frame after root motion. Return the largest remaining error in metres.
    pub fn apply(
        &self,
        input: &Pose,
        out: &mut Pose,
        world: Isometry3,
        contacts: &[Contact],
    ) -> Result<f32> {
        if !input.skeleton().same(&self.source)
            || !out.skeleton().same(self.target.skeleton())
            || input.curves().len() != out.curves().len()
        {
            return Err(Layout);
        }
        if contacts.len() > 32 {
            return Err(Limit("contacts"));
        }
        if !world.is_finite() || !world.rotation.is_normalized() {
            return Err(Invalid("contact frame"));
        }
        out.reset()?;
        for (i, &v) in input.curves().iter().enumerate() {
            out.set_curve(i, v)?;
        }
        let mut m = input.motion();
        m.translation *= self.stride;
        out.set_motion(m)?;
        for Link { from, to, ratio } in &self.links {
            let t = input.get(from.mapping.joint)?;
            let mut dst = to.rest;
            dst.translation += (t.translation - from.rest.translation) * *ratio;
            dst.rotation *=
                ik::limited(from.rest.rotation.inverse() * t.rotation, to.mapping.limit)?;
            dst.scale += t.scale - from.rest.scale;
            out.set(to.mapping.joint, dst)?;
        }
        let local = world.inverse();
        for contact in contacts {
            let [a, b, c] = contact.chain.map(|role| self.target.joint(role));
            let (a, b, c) = (a?, b?, c?);
            let tip = c.mapping.joint;
            ik::two_bone(
                out,
                [a.mapping.joint, b.mapping.joint, tip],
                local.transform_point3(contact.point),
                local.rotation * contact.pole,
            )?;
            cap(out, a)?;
            cap(out, b)?;
            if let Some(q) = contact.rotation {
                if !q.is_normalized() {
                    return Err(Invalid("contact rotation"));
                }
                let mut t = out.get(tip)?;
                t.rotation =
                    ik::model(out, b.mapping.joint)?.rotation.inverse() * local.rotation * q;
                out.set(tip, t)?;
                cap(out, c)?;
            }
        }
        let mut peak = 0f32;
        for &Contact {
            chain: [_, _, role],
            point,
            ..
        } in contacts
        {
            let p = ik::model(out, self.target.joint(role)?.mapping.joint)?.translation;
            let d = (world.transform_point3(p) - point).length();
            if !d.is_finite() {
                return Err(Invalid("contact residual"));
            }
            peak = peak.max(d);
        }
        Ok(peak)
    }
}

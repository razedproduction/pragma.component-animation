use crate::{AnimationError::*, Pose, Result, Skeleton, math::*};
use std::collections::BTreeMap;

/// Side in the character's own frame.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum Side {
    /// Character left.
    Left,
    /// Character right.
    Right,
}

/// Semantic keys shared by the source and destination. Number chains from the base.
#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub enum Role {
    /// Locomotion origin.
    Root,
    /// Pelvic girdle.
    Pelvis,
    /// Trunk link.
    Spine(u16),
    /// Head pivot.
    Head,
    /// Shoulder.
    UpperArm(Side),
    /// Elbow.
    Forearm(Side),
    /// Wrist.
    Hand(Side),
    /// Hip.
    Thigh(Side),
    /// Knee.
    Shin(Side),
    /// Ankle.
    Foot(Side),
    /// Toe pivot.
    Toe(Side),
    /// Application key, for example a wing or a claw.
    Custom(u32),
}

/// One row of the rig check. Mirror pairs must name each other.
#[derive(Clone, Copy, Debug)]
pub struct Mapping {
    /// Unique semantic key.
    pub role: Role,
    /// TRS pose slot.
    pub joint: usize,
    /// Maximum local angle from rest in radians.
    pub limit: f32,
    /// Opposite role, or None for a central joint.
    pub mirror: Option<Role>,
}

/// Validated data for one row of the editor preview.
#[derive(Clone, Copy, Debug)]
pub struct RigJoint {
    /// Authored role, pose slot, cap and mirror partner.
    pub mapping: Mapping,
    /// Reference local transform.
    pub rest: Transform,
    /// Reference matrix in model space.
    pub model: Affine3,
}

/// Axis perpendicular to the character's plane of symmetry.
#[derive(Clone, Copy, Debug)]
pub enum Lateral {
    /// Reflect x.
    X,
    /// Reflect z.
    Z,
}

/// Explicit role bindings. Unmapped joints keep their reference pose on transfer.
#[derive(Clone, Debug)]
pub struct Rig {
    skeleton: Skeleton,
    rows: BTreeMap<Role, RigJoint>,
    lateral: Lateral,
}

impl Rig {
    /// Check bounds, unique roles and joints, limits and reciprocal pairs at import.
    pub fn new(skeleton: &Skeleton, mappings: &[Mapping], lateral: Lateral) -> Result<Self> {
        let n = skeleton.rest().len();
        if mappings.is_empty() || mappings.len() > n {
            return Err(Invalid("rig size"));
        }
        let pose = Pose::new(skeleton, 0)?;
        let mut model = vec![Affine3::IDENTITY; n];
        pose.local_to_model(&mut model)?;
        let mut rows = BTreeMap::new();
        let mut seen = vec![false; n];
        for &mapping in mappings {
            let Mapping {
                role, joint, limit, ..
            } = mapping;
            if !(0. ..=std::f32::consts::PI).contains(&limit) {
                return Err(Invalid("rig limit"));
            }
            if std::mem::replace(seen.get_mut(joint).ok_or(Invalid("rig joint"))?, true) {
                return Err(Invalid("duplicate rig joint"));
            }
            let row = RigJoint {
                mapping,
                rest: pose.get(joint)?,
                model: *model.get(joint).ok_or(Layout)?,
            };
            if rows.insert(role, row).is_some() {
                return Err(Invalid("duplicate role"));
            }
        }
        for &Mapping { role, mirror, .. } in mappings {
            if let Some(other) = mirror
                && (other == role || rows.get(&other).and_then(|r| r.mapping.mirror) != Some(role))
            {
                return Err(Invalid("mirror pair"));
            }
        }
        Ok(Self {
            skeleton: skeleton.clone(),
            rows,
            lateral,
        })
    }
    /// Preview rows in role order. The skeleton also exposes fixed and unmapped slots.
    pub fn check(&self) -> impl ExactSizeIterator<Item = &RigJoint> {
        self.rows.values()
    }
    /// Resolve a role without looking at joint names.
    pub fn joint(&self, role: Role) -> Result<&RigJoint> {
        self.rows.get(&role).ok_or(Invalid("missing role"))
    }
    /// Bound skeleton.
    pub fn skeleton(&self) -> &Skeleton {
        &self.skeleton
    }
    /// Reflect a sampled pose in place. Swap rest-relative channels once per pair.
    /// Motion follows the reflection. Curves keep their application-defined slots.
    #[allow(
        clippy::arithmetic_side_effects,
        reason = "floating-point transform differences"
    )]
    pub fn mirror(&self, pose: &mut Pose) -> Result<()> {
        if !self.skeleton.same(pose.skeleton()) {
            return Err(Layout);
        }
        let reflect = |mut v: Vec3| {
            match self.lateral {
                Lateral::X => v.x = -v.x,
                Lateral::Z => v.z = -v.z,
            };
            v
        };
        let turn = |q: Quat| {
            let v = -reflect(q.xyz());
            Quat::from_xyzw(v.x, v.y, v.z, q.w)
        };
        let swap = |v: Transform, src: Transform, dst: Transform| Transform {
            translation: dst.translation + reflect(v.translation - src.translation),
            rotation: dst.rotation * turn(src.rotation.inverse() * v.rotation),
            scale: dst.scale + (v.scale - src.scale),
        };
        for a in self.check() {
            let partner = a.mapping.mirror.unwrap_or(a.mapping.role);
            if partner < a.mapping.role {
                continue;
            }
            let b = self.joint(partner)?;
            let (i, j) = (a.mapping.joint, b.mapping.joint);
            let (x, y) = (pose.get(i)?, pose.get(j)?);
            pose.set(i, swap(y, b.rest, a.rest))?;
            if i != j {
                pose.set(j, swap(x, a.rest, b.rest))?;
            }
        }
        let m = pose.motion();
        pose.set_motion(Isometry3::from_rotation_translation(
            turn(m.rotation),
            reflect(m.translation),
        ))
    }
}

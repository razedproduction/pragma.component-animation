use super::*;

/// A surface point and its outward normal, both in world space.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    /// Position of the sole.
    pub point: Vec3,
    /// Upward facing terrain normal.
    pub normal: Vec3,
}

/// The engine supplies a read-only view of the current terrain.
pub trait GroundProbe {
    /// Cast down along world -Y from the origin for at most `distance` metres.
    fn cast(&self, origin: Vec3, distance: f32) -> Option<Hit>;
}

/// One leg's pose slots, bend direction and current stance phase.
#[derive(Clone, Copy, Debug)]
pub struct Leg {
    /// Hip, knee and ankle.
    pub joints: [usize; 3],
    /// Bend direction in model space.
    pub pole: Vec3,
    /// Hold the first hit in world space while true.
    pub stance: bool,
}

/// Bounds in metres for the vertical ray and pelvis movement.
#[derive(Clone, Copy, Debug)]
pub struct Placement {
    /// Probe this far above and below each animated ankle.
    pub range: f32,
    /// Maximum displacement of the pelvis in either direction.
    pub travel: f32,
}

#[derive(Clone, Copy, Debug)]
struct Plant {
    hit: Hit,
    orientation: Quat,
}

/// World contacts retained by a foot placement node across ticks.
#[derive(Clone, Copy, Debug, Default)]
pub struct Feet([Option<Plant>; 2]);

impl Feet {
    /// Release a previous stance when a tick crosses more than one contact.
    pub fn release(&mut self, index: usize) -> Result<()> {
        *self.0.get_mut(index).ok_or(Invalid("foot index"))? = None;
        Ok(())
    }

    /// Plant one or two feet. Probe `range` metres above and below each ankle.
    /// Move the pelvis by the lowest correction, clamped to ±`travel`. Ankle +Y
    /// follows the normal. Leave a swinging foot above the surface alone.
    pub fn place(
        &mut self,
        p: &mut Pose,
        ground: &dyn GroundProbe,
        world: Isometry3,
        pelvis: usize,
        legs: &[Leg],
        bounds: Placement,
    ) -> Result<()> {
        let Placement { range, travel } = bounds;
        if legs.is_empty()
            || legs.len() > 2
            || !world.is_finite()
            || !world.rotation.is_normalized()
            || range <= 0.
            || !(range * 2.).is_finite()
            || !travel.is_finite()
            || travel < 0.
        {
            return Err(Invalid("foot placement"));
        }
        let mut next = Self::default();
        let mut targets = [None; 2];
        let mut shift = f32::INFINITY;
        for (i, (leg, lock)) in legs.iter().zip(&self.0).enumerate() {
            let [hip, knee, foot] = leg.joints;
            path(p.skeleton(), &leg.joints)?;
            if parent(p.skeleton(), hip)? != Some(pelvis) {
                return Err(Invalid("hip parent"));
            }
            let animated = model(p, foot)?;
            let ankle = world.transform_point3(animated.translation);
            let origin = ankle + Vec3::Y * range;
            if !origin.is_finite() {
                return Err(Invalid("probe origin"));
            }
            let held = lock.filter(|_| leg.stance);
            let Some(hit) = held
                .map(|lock| lock.hit)
                .or_else(|| ground.cast(origin, range * 2.))
            else {
                continue;
            };
            if !hit.point.is_finite()
                || unit(hit.normal)?.y <= 0.
                || held.is_none() && (hit.point.y - ankle.y).abs() > range + 1e-5
            {
                return Err(Invalid("ground hit"));
            }
            // Align the animated sole before the leg solve. A planted foot
            // keeps its heading even when the character turns in place.
            let plant = if let Some(lock) = held {
                lock
            } else {
                let orientation = world.rotation * animated.rotation;
                Plant {
                    hit,
                    orientation: rotation(arc(orientation * Vec3::Y, hit.normal)? * orientation)?,
                }
            };
            if leg.stance {
                *next.0.get_mut(i).ok_or(Layout)? = Some(plant);
                let start = world.transform_point3(model(p, hip)?.translation);
                let bend = world.transform_point3(model(p, knee)?.translation);
                let reach = (start - bend).length() + (bend - ankle).length();
                let offset = hit.point - start;
                // Horizontal travel consumes some of the leg's vertical reach.
                let height = scalar::sqrt(
                    (reach * reach - offset.x * offset.x - offset.z * offset.z).max(0.),
                );
                shift = shift.min(offset.y + height);
            }
            if leg.stance || hit.point.y > ankle.y {
                shift = shift.min(hit.point.y - ankle.y);
            }
            *targets.get_mut(i).ok_or(Layout)? = Some(plant);
        }
        if shift.is_finite() {
            let mut t = p.get(pelvis)?;
            let m = model(p, pelvis)?;
            let up = world.rotation.conjugate() * Vec3::Y;
            t.translation += t.rotation
                * m.rotation.conjugate()
                * up
                * (shift.clamp(-travel, travel) * t.scale.x / m.scale.x);
            p.set(pelvis, t)?;
            for (leg, target) in legs.iter().zip(targets) {
                if let Some(Plant { hit, orientation }) = target {
                    let [_, _, foot] = leg.joints;
                    if !leg.stance
                        && hit.point.y <= world.transform_point3(model(p, foot)?.translation).y
                    {
                        continue;
                    }
                    two_bone(
                        p,
                        leg.joints,
                        world.inverse().transform_point3(hit.point),
                        leg.pole,
                    )?;
                    let current = model(p, foot)?.rotation;
                    turn(
                        p,
                        foot,
                        world.rotation.conjugate() * orientation * current.conjugate(),
                    )?;
                }
            }
        }
        *self = next;
        Ok(())
    }
}

/// Place a hand and align its local +Y with a surface normal. Return the
/// achieved wrist frame so a second grip can follow a prop even at full reach.
pub fn hand(
    p: &mut Pose,
    joints: [usize; 3],
    point: Vec3,
    pole: Vec3,
    normal: Vec3,
) -> Result<Isometry3> {
    unit(normal)?;
    two_bone(p, joints, point, pole)?;
    let [_, _, wrist] = joints;
    let m = model(p, wrist)?;
    let delta = arc(m.rotation * Vec3::Y, normal)?;
    turn(p, wrist, delta)?;
    Ok(Isometry3::from_rotation_translation(
        rotation(delta * m.rotation)?,
        m.translation,
    ))
}

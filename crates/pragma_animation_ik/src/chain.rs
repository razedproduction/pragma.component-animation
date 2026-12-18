use super::*;

/// Iteration used before projecting local rotations back into their limits.
#[derive(Clone, Copy, Debug)]
pub enum Method {
    /// Backward reach from the goal followed by a constrained forward pass.
    Fabrik,
    /// Jacobian transpose with a step bounded by the squared lever lengths.
    Jacobian,
}

#[derive(Clone, Copy)]
struct Link {
    origin: Vec3,
    vector: Vec3,
    world: Quat,
    local: Quat,
    rest: Quat,
    cap: f32,
    joint: usize,
}

/// Solve up to 32 links in 1 to 64 iterations. The last joint is the tip.
/// Each other joint has a maximum rotation from its local rest frame, in radians.
/// An unreachable goal still gives a length-preserving pose inside the limits.
pub fn chain(
    p: &mut Pose,
    joints: &[usize],
    limits: &[f32],
    target: Vec3,
    method: Method,
    iterations: u8,
) -> Result<()> {
    path(p.skeleton(), joints)?;
    if !(1..=64).contains(&iterations)
        || limits.is_empty()
        || limits.len().saturating_add(1) != joints.len()
        || !target.is_finite()
    {
        return Err(Invalid("chain settings"));
    }
    let mut storage = [Link {
        origin: Vec3::ZERO,
        vector: Vec3::ZERO,
        world: Quat::IDENTITY,
        local: Quat::IDENTITY,
        rest: Quat::IDENTITY,
        cap: 0.,
        joint: 0,
    }; 32];
    let links = storage
        .get_mut(..limits.len())
        .ok_or(Invalid("chain length"))?;
    let root = model(p, *joints.first().ok_or(Layout)?)?.translation;
    let mut tip = root;
    for ((link, pair), &cap) in links.iter_mut().zip(joints.windows(2)).zip(limits) {
        let &[a, b] = pair else { return Err(Layout) };
        let Some(Local::Trs(rest)) = p.skeleton().rest().get(a) else {
            return Err(Invalid("chain rest"));
        };
        let end = model(p, b)?.translation;
        unit(end - tip)?;
        *link = Link {
            origin: tip,
            vector: end - tip,
            world: model(p, a)?.rotation,
            local: p.get(a)?.rotation,
            rest: rest.rotation,
            cap,
            joint: a,
        };
        tip = end;
    }
    let reach: f32 = links.iter().map(|link| link.vector.length()).sum();
    for k in 0..iterations {
        let error = target - tip;
        let mut goal = target;
        let mut norm = 0.;
        let mut gradient = 0.;
        for link in links.iter().rev() {
            let arm = tip - link.origin;
            norm += arm.length_squared();
            gradient += arm.cross(error).length_squared();
        }
        if !norm.is_finite() || norm <= 0. || !gradient.is_finite() {
            return Err(Invalid("chain geometry"));
        }
        // Both extended and folded links can be collinear with the target.
        // A small bend gives the next iteration a plane to work in.
        let singular = k == 0 && gradient < 1e-10 && error.length_squared() > 1e-10;
        let distance = (target - root).length();
        let extend = singular && (distance >= reach || links.len() == 1 && distance > 0.);
        let seed = singular && !extend && links.len() > 1;
        if matches!(method, Method::Fabrik) && !seed && !extend {
            for link in links.iter_mut().rev() {
                let length = link.vector.length();
                let next = goal - (goal - link.origin).normalize_or(unit(link.vector)?) * length;
                link.origin = goal;
                goal = next;
            }
        }
        let mut origin = root;
        let mut carry = Quat::IDENTITY;
        for (index, link) in links.iter_mut().enumerate() {
            let world = carry * link.world;
            let delta = if extend {
                // At full reach every free link points along the same ray.
                arc(carry * link.vector, target - root)?
            } else if seed {
                Quat::from_axis_angle(
                    perpendicular(unit(link.vector)?),
                    if index == 0 { 0.25 } else { -0.5 },
                )
            } else {
                match method {
                    Method::Fabrik => {
                        let v = carry * link.vector;
                        arc(v, (link.origin - origin).normalize_or(unit(v)?))?
                    }
                    Method::Jacobian => {
                        let torque = (tip - link.origin).cross(error) / norm;
                        Quat::from_axis_angle(
                            torque.normalize_or(Vec3::Y),
                            torque.length().min(0.5),
                        )
                    }
                }
            };
            let wanted = link.local * world.conjugate() * delta * world;
            let local = rotation(link.rest * limited(link.rest.conjugate() * wanted, link.cap)?)?;
            let next = rotation(world * link.local.conjugate() * local)?;
            carry = next * link.world.conjugate();
            link.vector = carry * link.vector;
            link.origin = origin;
            link.local = local;
            link.world = next;
            origin += link.vector;
        }
        tip = origin;
        if (target - tip).length_squared() < 1e-10 {
            break;
        }
    }
    for link in links {
        let mut t = p.get(link.joint)?;
        t.rotation = link.local;
        p.set(link.joint, t)?;
    }
    Ok(())
}

use super::*;
use pragma_animation_core::math::*;
use std::f32::consts::PI;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Grip {
    joints: [usize; 3],
    pole: usize,
    offset: usize,
    normal: usize,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Foot {
    joints: [usize; 3],
    pole: usize,
    // Player, track, down and up marker ids.
    contact: (usize, u32, u32, u32),
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) enum Op {
    TwoBone {
        joints: [usize; 3],
        target: usize,
        pole: usize,
    },
    Fabrik {
        joints: Vec<usize>,
        limits: Vec<f32>,
        target: usize,
        iterations: u8,
    },
    Jacobian {
        joints: Vec<usize>,
        limits: Vec<f32>,
        target: usize,
        iterations: u8,
    },
    LookAt {
        joint: usize,
        axis: [f32; 3],
        target: usize,
        limit: f32,
    },
    Aim {
        joints: Vec<usize>,
        weights: Vec<f32>,
        axis: [f32; 3],
        direction: usize,
        limit: f32,
    },
    Lean {
        joints: Vec<usize>,
        weights: Vec<f32>,
        axis: [f32; 3],
        angle: usize,
    },
    Hand {
        joints: [usize; 3],
        target: usize,
        pole: usize,
        normal: usize,
        second: Option<Grip>,
    },
    Feet {
        pelvis: usize,
        legs: Vec<Foot>,
        range: f32,
        travel: f32,
    },
    Spring {
        joints: [usize; 2],
        omega: f32,
    },
}

fn vector(values: &[Value], i: usize) -> Result<Vec3> {
    let Value::Vector(v) = *at(values, i)? else {
        return Err(Invalid("IK vector pin"));
    };
    Ok(Vec3::from_array(v))
}

fn axis(a: [f32; 3]) -> Result<Vec3> {
    Vec3::from_array(a)
        .try_normalize()
        .filter(|v| v.is_normalized())
        .ok_or(Invalid("IK axis"))
}

fn spine(s: &Skeleton, joints: &[usize], weights: &[f32]) -> Result<()> {
    ik::path(s, joints)?;
    let total: f32 = weights.iter().sum();
    if weights.len() != joints.len()
        || !total.is_finite()
        || total <= 0.
        || weights.iter().any(|w| *w < 0.)
    {
        return Err(Invalid("spine weights"));
    }
    Ok(())
}

impl Op {
    pub fn bind(&self, s: &Skeleton, defaults: &[Value], pins: &mut Vec<usize>) -> Result<()> {
        let cap = |x: &f32| (0. ..=PI).contains(x);
        let mut vectors = |ids: &[usize]| -> Result<()> {
            for &i in ids {
                vector(defaults, i)?;
                pins.push(i)
            }
            Ok(())
        };
        match self {
            Self::TwoBone {
                joints,
                target,
                pole,
            } => {
                ik::path(s, joints)?;
                vectors(&[*target, *pole])?;
            }
            Self::Fabrik {
                joints,
                limits,
                target,
                iterations,
            }
            | Self::Jacobian {
                joints,
                limits,
                target,
                iterations,
            } => {
                ik::path(s, joints)?;
                if !(1..=64).contains(iterations)
                    || limits.is_empty()
                    || limits.len().saturating_add(1) != joints.len()
                    || !limits.iter().all(cap)
                {
                    return Err(Invalid("chain settings"));
                }
                vectors(&[*target])?;
            }
            Self::LookAt {
                joint,
                axis: a,
                target,
                limit,
            } => {
                ik::path(s, &[*joint])?;
                axis(*a)?;
                if !cap(limit) {
                    return Err(Invalid("look limit"));
                }
                vectors(&[*target])?;
            }
            Self::Aim {
                joints,
                weights,
                axis: a,
                direction,
                limit,
            } => {
                spine(s, joints, weights)?;
                axis(*a)?;
                if !cap(limit) {
                    return Err(Invalid("aim limit"));
                }
                vectors(&[*direction])?;
            }
            Self::Lean {
                joints,
                weights,
                axis: a,
                angle,
            } => {
                spine(s, joints, weights)?;
                axis(*a)?;
                expression::number(defaults, *angle)?;
                pins.push(*angle);
            }
            Self::Hand {
                joints,
                target,
                pole,
                normal,
                second,
            } => {
                ik::path(s, joints)?;
                vectors(&[*target, *pole, *normal])?;
                if let Some(g) = second {
                    ik::path(s, &g.joints)?;
                    if g.joints.iter().any(|j| joints.contains(j)) {
                        return Err(Invalid("shared arm"));
                    }
                    vectors(&[g.pole, g.offset, g.normal])?;
                }
            }
            Self::Feet {
                pelvis,
                legs,
                range,
                travel,
            } => {
                if !(1..=2).contains(&legs.len())
                    || *range <= 0.
                    || !(*range * 2.).is_finite()
                    || *travel < 0.
                    || !travel.is_finite()
                {
                    return Err(Invalid("feet settings"));
                }
                let mut previous = None;
                for leg in legs {
                    let [a, b, c] = leg.joints;
                    ik::path(s, &[*pelvis, a, b, c])?;
                    if previous == Some(a) {
                        return Err(Invalid("shared leg"));
                    }
                    previous = Some(a);
                    vectors(&[leg.pole])?;
                }
            }
            Self::Spring { joints, omega } => {
                ik::path(s, joints)?;
                if *omega <= 0. || !omega.is_finite() {
                    return Err(Invalid("bone frequency"));
                }
            }
        }
        Ok(())
    }

    pub fn contacts(&self) -> impl Iterator<Item = (usize, u32, u32, u32)> + '_ {
        let legs: &[Foot] = match self {
            Self::Feet { legs, .. } => legs,
            _ => &[],
        };
        legs.iter().map(|l| l.contact)
    }

    pub fn stateful(&self) -> bool {
        matches!(self, Self::Spring { .. } | Self::Feet { .. })
    }

    pub fn apply(
        &self,
        p: &mut Pose,
        values: &[Value],
        ground: &dyn ik::GroundProbe,
        world: Isometry3,
        dt: f32,
        memory: Option<&mut Memory>,
    ) -> Result<()> {
        let v = |i| vector(values, i);
        match self {
            Self::TwoBone {
                joints,
                target,
                pole,
            } => ik::two_bone(p, *joints, v(*target)?, v(*pole)?),
            Self::Fabrik {
                joints,
                limits,
                target,
                iterations,
            } => ik::chain(
                p,
                joints,
                limits,
                v(*target)?,
                ik::Method::Fabrik,
                *iterations,
            ),
            Self::Jacobian {
                joints,
                limits,
                target,
                iterations,
            } => ik::chain(
                p,
                joints,
                limits,
                v(*target)?,
                ik::Method::Jacobian,
                *iterations,
            ),
            Self::LookAt {
                joint,
                axis: a,
                target,
                limit,
            } => ik::look_at(p, *joint, axis(*a)?, v(*target)?, *limit),
            Self::Aim {
                joints,
                weights,
                axis: a,
                direction,
                limit,
            } => ik::aim(p, joints, weights, axis(*a)?, v(*direction)?, *limit),
            Self::Lean {
                joints,
                weights,
                axis: a,
                angle,
            } => ik::distribute(
                p,
                joints,
                weights,
                Quat::from_axis_angle(axis(*a)?, expression::number(values, *angle)?),
            ),
            Self::Hand {
                joints,
                target,
                pole,
                normal,
                second,
            } => {
                let grip = ik::hand(p, *joints, v(*target)?, v(*pole)?, v(*normal)?)?;
                if let Some(g) = second {
                    ik::hand(
                        p,
                        g.joints,
                        grip.transform_point3(v(g.offset)?),
                        v(g.pole)?,
                        grip.rotation.mul_vec3(v(g.normal)?),
                    )?;
                }
                Ok(())
            }
            Self::Feet {
                pelvis,
                legs,
                range,
                travel,
            } => {
                let m = memory.ok_or(Layout)?;
                let mut feet = m.before.feet;
                let mut inputs = [ik::Leg {
                    joints: [0; 3],
                    pole: Vec3::ZERO,
                    stance: false,
                }; 2];
                for ((input, l), &stance) in inputs.iter_mut().zip(legs).zip(&m.stance) {
                    *input = ik::Leg {
                        joints: l.joints,
                        pole: v(l.pole)?,
                        stance,
                    };
                }
                feet.place(
                    p,
                    ground,
                    world,
                    *pelvis,
                    inputs.get(..legs.len()).ok_or(Layout)?,
                    ik::Placement {
                        range: *range,
                        travel: *travel,
                    },
                )?;
                m.after.feet = feet;
                Ok(())
            }
            Self::Spring { joints, omega } => {
                let m = memory.ok_or(Layout)?;
                let mut spring = m.before.spring;
                spring.step(p, *joints, *omega, dt)?;
                m.after.spring = spring;
                Ok(())
            }
        }
    }
}

#[derive(Debug)]
pub(super) struct Contact {
    pub source: usize,
    pub down: f32,
    pub up: f32,
    pub period: Option<f32>,
}

// Read the same start state on repeated pose passes. Only update commits a tick.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct History {
    pub feet: ik::Feet,
    pub spring: ik::Spring,
}
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Memory {
    pub before: History,
    pub after: History,
    pub stance: [bool; 2],
}

pub(super) struct Empty;
impl ik::GroundProbe for Empty {
    fn cast(&self, _: Vec3, _: f32) -> Option<ik::Hit> {
        None
    }
}

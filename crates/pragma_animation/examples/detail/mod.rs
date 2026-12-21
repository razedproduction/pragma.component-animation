//! The coordinator posts one plan before each tick. Every lane reads the same grants.
#![allow(
    clippy::arithmetic_side_effects,
    reason = "floating-point fixture geometry"
)]
use super::*;
use AnimationError::Layout;
use pragma_animation::{
    clip::*,
    core::{Lateral, Local, Mapping, Node, Rig, Role, Skeleton},
    network::*,
    retarget::*,
};
use std::sync::RwLock;
type ResultOf<T> = Result<T, AnimationError>;

const LIMB: [Role; 3] = [Role::Custom(1), Role::Custom(2), Role::Custom(3)];

fn rig(len: f32) -> ResultOf<Rig> {
    let nodes = [
        Node {
            local: Local::Trs(Transform::IDENTITY),
            children: &[1],
        },
        Node {
            local: Local::Trs(Transform::from_translation(Vec3::Y * len)),
            children: &[2],
        },
        Node {
            local: Local::Trs(Transform::from_translation(Vec3::Y * len)),
            children: &[],
        },
    ];
    let s = Skeleton::import(&nodes, &[2], &[Affine3::IDENTITY])?;
    let rows: Vec<_> = LIMB
        .into_iter()
        .enumerate()
        .map(|(joint, role)| Mapping {
            role,
            joint,
            limit: std::f32::consts::PI,
            mirror: None,
        })
        .collect();
    Rig::new(&s, &rows, Lateral::X)
}

struct Actor {
    id: usize,
    player: LodPlayer,
    result: Pose,
}

struct Work {
    actors: Vec<Actor>,
    scratch: LodScratch,
    transfer: Retarget,
    source: Rig,
    pose: Pose,
    stance: Stance,
}
impl Work {
    fn tick(&mut self, frame: usize, plan: &[Request], output: &[AtomicU64]) -> ResultOf<()> {
        let mut hash = SEED;
        for a in &mut self.actors {
            let id = a.id;
            let lod = plan.get(id).ok_or(Layout)?.granted;
            let phase = (frame.saturating_add(id) % 101) as f32 * 0.002;
            if lod != Lod::Frozen {
                if lod != Lod::Cheap {
                    a.player.instance(lod).set(0, Value::Float(phase))?;
                }
                let p = a.player.step(lod, 1. / 60., &mut self.scratch, &Slope)?;
                self.pose.copy_from(p)?;
                if a.player
                    .events()
                    .iter()
                    .any(|e| matches!(e, Event::Fault(_)))
                {
                    return Err(AnimationError::Invalid("LOD pose"));
                }
                if id % 2 == 1 {
                    self.source.mirror(&mut self.pose)?;
                }
                let grip = [Contact {
                    chain: LIMB,
                    point: Vec3::new(0.5, 2., 0.),
                    pole: Vec3::Z,
                    rotation: None,
                }];
                let contacts = if lod == Lod::Full
                    && self.stance.active(frame.saturating_add(1) as f32 / 60.)?
                {
                    grip.as_slice()
                } else {
                    &[]
                };
                self.transfer
                    .apply(&self.pose, &mut a.result, Isometry3::IDENTITY, contacts)?;
            } else {
                a.result.set_motion(Isometry3::IDENTITY)?;
            }
            if id % CHUNK == 0 {
                hash = SEED;
            }
            hash = hash_pose(fold(hash, lod as u64), &a.result)?;
            if id.saturating_add(1) % CHUNK == 0 || id.saturating_add(1) == CHARACTERS {
                output.get(id / CHUNK).ok_or(Layout)?.store(hash, Relaxed);
            }
        }
        Ok(())
    }
}

pub(super) fn run(workers: usize) -> Result<[u64; FRAMES], Box<dyn std::error::Error>> {
    let source = rig(1.)?;
    let target = rig(1.25)?;
    let transfer = Retarget::new(&source, &target, &LIMB)?;
    let s = source.skeleton();
    let clip = Clip::import(
        s,
        Source {
            tracks: vec![Track {
                node: 1,
                times: (0..=16).map(|i| i as f32 / 16.).collect(),
                values: Values::Rotation(
                    (0i32..=16)
                        .map(|i| {
                            Quat::from_rotation_z(
                                (8i32.saturating_sub(i32::abs(i.saturating_sub(8)))) as f32 * 0.1,
                            )
                            .to_array()
                        })
                        .collect(),
                ),
                interpolation: Interpolation::Linear,
            }],
            markers: vec![
                AnimEvent {
                    time: 0.25,
                    track: 1,
                    id: 1,
                },
                AnimEvent {
                    time: 0.75,
                    track: 1,
                    id: 2,
                },
            ],
            looping: true,
            ..Source::default()
        },
    )?;
    let (clip, report) = clip.compress(
        &[Endpoint {
            joint: 2,
            offset: Vec3::ZERO,
        }],
        0.001,
    )?;
    if report.after >= report.before {
        return Err("no packed keys".into());
    }
    let stance = Stance::new(&clip, 1, 1, 2)?;
    let main = NetworkDef::compile(
        r#"{"version":1,"parameters":[{"Float":0.0}],
        "expressions":[{"Const":{"Float":1}},{"Input":0}],
        "nodes":[{"Clip":{"clip":0,"rate":0}},{"IK":[0,{"Lean":{"joints":[0],"axis":[0,0,1],"weights":[1],"angle":1}}]}],"root":1}"#,
        s,
        vec![clip.clone()],
    )?;
    let cheap = NetworkDef::compile(
        r#"{"version":1,"expressions":[{"Const":{"Float":1}}],
        "nodes":[{"Clip":{"clip":0,"rate":0}}],"root":0}"#,
        s,
        vec![clip],
    )?;
    let pool = ThreadPool::new(PoolConfig::default().with_workers(workers))?;
    let chunks: Arc<[_]> = (0..CHARACTERS.div_ceil(CHUNK))
        .map(|_| AtomicU64::new(0))
        .collect();
    let barrier = Arc::new(Barrier::new(workers.saturating_add(1)));
    let ready = Arc::new(Barrier::new(workers));
    let mut budget = Some(Budget::new(CHARACTERS, [8, 5, 3, 1, 0])?);
    let plan = Arc::new(RwLock::new(
        (0..CHARACTERS)
            .map(|id| Request {
                id: id as u64,
                distance: (id % 100) as u32,
                importance: (id % 7) as u32,
                requested: Lod::Full,
                granted: Lod::Full,
            })
            .collect::<Vec<_>>(),
    ));
    let mut lanes = Vec::new();
    for lane in 0..workers {
        let mut actors = Vec::new();
        for id in 0..CHARACTERS {
            if id / CHUNK % workers == lane {
                actors.push(Actor {
                    id,
                    player: LodPlayer::new(&main, &cheap)?,
                    result: Pose::new(target.skeleton(), 0)?,
                });
            }
        }
        lanes.push(Work {
            actors,
            scratch: LodScratch::new(&main, &cheap)?,
            source: source.clone(),
            transfer: transfer.clone(),
            pose: Pose::new(s, 0)?,
            stance,
        });
    }
    let mut jobs = vec![];
    for mut work in lanes {
        let (start, ready, plan, output) =
            (barrier.clone(), ready.clone(), plan.clone(), chunks.clone());
        let mut planner = budget.take();
        jobs.push(pool.spawn(Priority::Normal, move || {
            let mut result = Ok(());
            let mut allocations = 0u64;
            for frame in 0..=FRAMES {
                let stats = allocation_counter::measure(|| {
                    start.wait();
                    if let Some(b) = &mut planner {
                        result = result.clone().and_then(|()| {
                            let mut rows = plan.write().map_err(|_| Layout)?;
                            for r in rows.iter_mut() {
                                let px = 100u32.saturating_sub(r.distance);
                                r.requested =
                                    r.requested.select(px, r.importance, [80, 60, 40, 10], 2)?;
                            }
                            let units =
                                38000u64.saturating_add(((frame % 10) as u64).saturating_mul(100));
                            let report = b.plan(&mut rows, units)?;
                            if report.requested != 39814
                                || report.spent != units
                                || report.degraded as u64 != 39814u64.saturating_sub(units)
                            {
                                return Err(AnimationError::Invalid("frame budget"));
                            }
                            Ok(())
                        });
                    }
                    ready.wait();
                    result = result.clone().and_then(|()| {
                        work.tick(frame, plan.read().map_err(|_| Layout)?.as_slice(), &output)
                    });
                    start.wait();
                });
                if frame > 0 {
                    allocations = allocations.saturating_add(stats.count_total);
                }
            }
            result.map(|()| allocations)
        }));
    }
    finish("M4", workers, barrier, chunks, jobs)
}

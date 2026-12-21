//! Replay the same crowd on one and four workers. Run with cargo run --release --example anim_sim.
#![forbid(unsafe_code)]
mod common;
mod detail;

use pragma_animation::{
    AnimationError,
    clip::{Clip, Events},
    core::{Pose, PosePool, math::*},
    ik::{GroundProbe, Hit},
    network::{CHUNK, NetworkDef, Value},
    pragma_core::jobs::{PoolConfig, Priority, ThreadPool},
};
use std::sync::{
    Arc, Barrier,
    atomic::{AtomicU64, Ordering::Relaxed},
};

const CHARACTERS: usize = 10_000;
const FRAMES: usize = 60;
const SEED: u64 = 0xcbf29ce484222325;

fn fold(hash: u64, word: u64) -> u64 {
    (hash ^ word).wrapping_mul(0x100000001b3)
}

fn hash_pose(mut hash: u64, p: &Pose) -> Result<u64, AnimationError> {
    for i in 0..p.skeleton().rest().len() {
        for value in p.get(i)?.to_array() {
            hash = fold(hash, u64::from(value.to_bits()));
        }
    }
    for value in p
        .motion()
        .to_array()
        .into_iter()
        .chain(p.curves().iter().copied())
    {
        hash = fold(hash, u64::from(value.to_bits()));
    }
    Ok(hash)
}

struct Lane {
    pool: PosePool,
    events: Events,
    walk: Clip,
    run: Clip,
}

impl Lane {
    fn chunk(&mut self, chunk: usize, frame: usize) -> Result<u64, AnimationError> {
        let [walk, run, out] = self.pool.batch()?;
        let mut hash = SEED;
        let start = chunk.saturating_mul(CHUNK);
        for id in start..start.saturating_add(CHUNK).min(CHARACTERS) {
            let t = (id % 113) as f32 / 113. + frame as f32 / 60.;
            let w = (id.saturating_add(frame) % 101) as f32 / 100.;
            self.events.clear();
            self.walk.sample(t, t + 1. / 60., walk, &mut self.events)?;
            self.run.sample(t, t + 1. / 60., run, &mut self.events)?;
            out.blend(walk, run, w, None)?;
            hash = hash_pose(hash, out)?;
        }
        Ok(hash)
    }
}

fn replay(workers: usize) -> Result<[u64; FRAMES], Box<dyn std::error::Error>> {
    let (skeleton, walk, run) = common::fixture(8)?;
    let pool = ThreadPool::new(PoolConfig::default().with_workers(workers))?;
    let chunks: Arc<[_]> = (0..CHARACTERS.div_ceil(CHUNK))
        .map(|_| AtomicU64::new(0))
        .collect();
    let barrier = Arc::new(Barrier::new(workers.saturating_add(1)));
    let mut jobs = vec![];
    // Submit once. A barrier starts and finishes each frame, including the warm-up.
    // The allocator counts per thread, so measure every lane and the reduction.
    for lane in 0..workers {
        let mut state = Lane {
            pool: PosePool::new(&skeleton, 1, 3)?,
            events: Events::new(4)?,
            walk: walk.clone(),
            run: run.clone(),
        };
        let chunks = chunks.clone();
        let barrier = barrier.clone();
        jobs.push(pool.spawn(Priority::Normal, move || {
            let mut result = Ok(());
            let mut allocations = 0u64;
            for frame in 0..=FRAMES {
                let stats = allocation_counter::measure(|| {
                    barrier.wait();
                    for (i, dst) in chunks.iter().enumerate().skip(lane).step_by(workers) {
                        match state.chunk(i, frame) {
                            Ok(hash) => dst.store(hash, Relaxed),
                            Err(e) => result = Err(e),
                        }
                    }
                    barrier.wait();
                });
                if frame > 0 {
                    allocations = allocations.saturating_add(stats.count_total);
                }
            }
            result.map(|()| allocations)
        }));
    }
    finish("M1", workers, barrier, chunks, jobs)
}

struct Slope;
impl GroundProbe for Slope {
    fn cast(&self, origin: Vec3, distance: f32) -> Option<Hit> {
        let y = 0.1 * origin.x;
        (0. ..=distance).contains(&(origin.y - y)).then_some(Hit {
            point: Vec3::new(origin.x, y, origin.z),
            normal: Vec3::new(-0.1, 1., 0.),
        })
    }
}

fn character() -> Result<Arc<NetworkDef>, AnimationError> {
    use pragma_animation::{
        clip::*,
        core::{Local, Node, Skeleton},
    };
    let joint = |translation, children| Node {
        local: Local::Trs(Transform::from_translation(translation)),
        children,
    };
    let x = |n| Vec3::new(n, 0., 0.);
    let y = |n| Vec3::new(0., n, 0.);
    let nodes = [
        joint(Vec3::ZERO, &[1]),
        joint(y(1.9), &[2, 3, 4]),
        joint(x(-0.2), &[5]),
        joint(x(0.2), &[6]),
        joint(y(0.5), &[7]),
        joint(y(-1.), &[8]),
        joint(y(-1.), &[9]),
        joint(y(0.5), &[10, 11, 12, 13]),
        joint(y(-1.), &[]),
        joint(y(-1.), &[]),
        joint(x(-0.3), &[14]),
        joint(x(0.3), &[15]),
        joint(y(0.3), &[16]),
        joint(Vec3::Z, &[17]),
        joint(x(-0.8), &[18]),
        joint(x(0.8), &[19]),
        joint(y(0.2), &[]),
        joint(y(-0.5), &[20]),
        joint(x(-0.8), &[]),
        joint(x(0.8), &[]),
        joint(y(-0.5), &[]),
    ];
    let s = Skeleton::import(&nodes, &[8, 9, 16, 18, 19, 20], &[Affine3::IDENTITY; 6])?;
    let clip = Clip::import(
        &s,
        Source {
            tracks: vec![Track {
                node: 1,
                times: vec![0., 0.5, 1.],
                interpolation: Interpolation::Linear,
                values: Values::Translation(vec![[0., 1.9, 0.], [0., 1.95, 0.], [0., 1.9, 0.]]),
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
    NetworkDef::compile(include_str!("procedural.json"), &s, vec![clip])
}

fn network(workers: usize, procedural: bool) -> Result<[u64; FRAMES], Box<dyn std::error::Error>> {
    let def = if procedural {
        character()?
    } else {
        let (skeleton, walk, run) = common::fixture(8)?;
        NetworkDef::compile(include_str!("crowd.json"), &skeleton, vec![walk, run])?
    };
    let pool = ThreadPool::new(PoolConfig::default().with_workers(workers))?;
    let chunks: Arc<[_]> = (0..CHARACTERS.div_ceil(CHUNK))
        .map(|_| AtomicU64::new(0))
        .collect();
    let barrier = Arc::new(Barrier::new(workers.saturating_add(1)));
    let start = barrier.clone();
    let output = chunks.clone();
    let jobs = def.schedule(&pool, CHARACTERS, move |mut lane| {
        let mut result = Ok(());
        let mut allocations = 0u64;
        for frame in 0..=FRAMES {
            let stats = allocation_counter::measure(|| {
                start.wait();
                let mut hash = SEED;
                let step = lane.frame_on(
                    1. / 60.,
                    &Slope,
                    |id, a| {
                        let phase = id.saturating_add(frame);
                        if procedural {
                            let lean = (phase % 101) as f32 * 0.002 - 0.1;
                            a.set_world(Isometry3::from_rotation_translation(
                                Quat::IDENTITY,
                                Vec3::new(frame as f32 * 0.005, 0., id as f32),
                            ))?;
                            a.set(0, Value::Float(lean))?;
                            return a.set(1, Value::Vector([lean - 0.25, 3., -1.]));
                        }
                        a.set(0, Value::Float((phase % 101) as f32 / 100.))?;
                        a.set(1, Value::Bool(phase % 60 < 40))
                    },
                    |id, actor, pose| {
                        if actor.dropped() != 0
                            || actor
                                .events()
                                .iter()
                                .any(|e| matches!(e, pragma_animation::network::Event::Fault(_)))
                        {
                            return Err(AnimationError::Invalid("replay event"));
                        }
                        if id % CHUNK == 0 {
                            hash = SEED;
                        }
                        hash = hash_pose(hash, pose)?;
                        if id.saturating_add(1) % CHUNK == 0 || id.saturating_add(1) == CHARACTERS {
                            output
                                .get(id / CHUNK)
                                .ok_or(AnimationError::Layout)?
                                .store(hash, Relaxed);
                        }
                        Ok(())
                    },
                );
                if step.is_err() {
                    result = step;
                }
                start.wait();
            });
            if frame > 0 {
                allocations = allocations.saturating_add(stats.count_total);
            }
        }
        result.map(|()| allocations)
    })?;
    finish(
        if procedural { "M3" } else { "M2" },
        workers,
        barrier,
        chunks,
        jobs,
    )
}

fn finish(
    label: &str,
    workers: usize,
    barrier: Arc<Barrier>,
    chunks: Arc<[AtomicU64]>,
    jobs: Vec<pragma_animation::pragma_core::jobs::JobHandle<Result<u64, AnimationError>>>,
) -> Result<[u64; FRAMES], Box<dyn std::error::Error>> {
    let mut hashes = [0; FRAMES];
    barrier.wait();
    barrier.wait();
    let mut allocations = allocation_counter::measure(|| {
        for hash in &mut hashes {
            barrier.wait();
            barrier.wait();
            *hash = chunks.iter().fold(SEED, |h, x| fold(h, x.load(Relaxed)));
        }
    })
    .count_total;
    for job in jobs {
        allocations = allocations.saturating_add(job.join()??);
    }
    println!(
        "{label} workers={workers} characters={CHARACTERS} frames={FRAMES} allocations={allocations}"
    );
    if allocations != 0 {
        return Err("warm frame allocated".into());
    }
    Ok(hashes)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    check(replay(1)?, replay(4)?, include_str!("anim_sim.hashes"))?;
    check(
        network(1, false)?,
        network(4, false)?,
        include_str!("network.hashes"),
    )?;
    check(
        network(1, true)?,
        network(4, true)?,
        include_str!("procedural.hashes"),
    )?;
    check(
        detail::run(1)?,
        detail::run(4)?,
        include_str!("detail.hashes"),
    )
}

fn check(
    one: [u64; FRAMES],
    many: [u64; FRAMES],
    expected: &str,
) -> Result<(), Box<dyn std::error::Error>> {
    let mut golden = expected.lines();
    for (frame, (a, b)) in one.into_iter().zip(many).enumerate() {
        println!("frame={} {a:016x} {b:016x}", frame.saturating_add(1));
        if a != b {
            return Err("worker hash mismatch".into());
        }
        let expected = u64::from_str_radix(golden.next().ok_or("missing golden hash")?, 16)?;
        if a != expected {
            return Err(format!(
                "golden mismatch at frame {}, expected {expected:016x}",
                frame.saturating_add(1)
            )
            .into());
        }
    }
    if golden.next().is_some() {
        return Err("unexpected extra golden hashes".into());
    }
    Ok(())
}

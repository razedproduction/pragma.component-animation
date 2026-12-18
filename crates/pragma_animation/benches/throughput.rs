//! Wall-clock throughput on one thread. Keep setup and reporting outside the loop.
#![forbid(unsafe_code)]
#[path = "../examples/common/mod.rs"]
mod common;
use pragma_animation::{clip::Events, core::PosePool};
use std::{hint::black_box, time::Instant};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    const JOINTS: usize = 64;
    let iterations = if cfg!(debug_assertions) { 100 } else { 100_000 };
    let (skeleton, walk, run) = common::fixture(JOINTS)?;
    let mut pool = PosePool::new(&skeleton, 1, 3)?;
    let [a, b, out] = pool.batch()?;
    let mut events = Events::new(8)?;
    walk.sample(0., 0.3, a, &mut events)?;
    run.sample(0., 0.6, b, &mut events)?;
    for name in ["sample", "blend"] {
        let start = Instant::now();
        for i in 0..iterations {
            let t = black_box((i % 1000) as f32 / 1000.);
            if name == "sample" {
                events.clear();
                walk.sample(t, t + 0.01, out, &mut events)?;
            } else {
                out.blend(black_box(a), black_box(b), t, None)?;
            }
            black_box(&out);
        }
        let rate = f64::from(iterations) / start.elapsed().as_secs_f64();
        println!(
            "{name} {iterations} poses x {JOINTS} joints, {rate:.0} poses/s, {:.0} joints/s",
            rate * JOINTS as f64
        );
    }
    Ok(())
}

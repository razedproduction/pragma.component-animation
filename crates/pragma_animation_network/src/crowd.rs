use super::*;
use pragma_animation_core::pragma_core::jobs::{JobHandle, Priority, ThreadPool};

/// Stable partition size regardless of worker count.
pub const CHUNK: usize = 64;

/// A worker's share of a crowd. Each chunk keeps its original index.
#[derive(Debug)]
pub struct Lane {
    chunks: Vec<(usize, Vec<NetworkInstance>)>,
    scratch: Scratch,
}

impl NetworkDef {
    /// Allocate the character states and submit a job per lane. The callback owns the
    /// lane for the entire simulation, so frames need no further submissions.
    pub fn schedule<T: Send + 'static>(
        self: &Arc<Self>,
        pool: &ThreadPool,
        count: usize,
        run: impl Fn(Lane) -> T + Send + Sync + 'static,
    ) -> Result<Vec<JobHandle<T>>> {
        let n = count.div_ceil(CHUNK);
        let workers = pool.workers().min(n);
        let mut lanes = Vec::new();
        for lane in 0..workers {
            let mut chunks = Vec::new();
            for i in (lane..n).step_by(workers) {
                let size = count.saturating_sub(i.saturating_mul(CHUNK)).min(CHUNK);
                let instances = (0..size)
                    .map(|_| self.instance())
                    .collect::<Result<Vec<_>>>()?;
                chunks.push((i, instances));
            }
            lanes.push(Lane {
                chunks,
                scratch: self.scratch()?,
            });
        }
        let run = Arc::new(run);
        Ok(lanes
            .into_iter()
            .map(|lane| {
                let run = run.clone();
                pool.spawn(Priority::Normal, move || run(lane))
            })
            .collect())
    }
}
impl Lane {
    /// Run both passes per chunk. Input and output callbacks receive global character indices.
    pub fn frame(
        &mut self,
        dt: f32,
        input: impl FnMut(usize, &mut NetworkInstance) -> Result<()>,
        output: impl FnMut(usize, &NetworkInstance, &Pose) -> Result<()>,
    ) -> Result<()> {
        self.frame_on(dt, &procedural::Empty, input, output)
    }

    /// Run a frame with a terrain view shared by this lane's characters.
    pub fn frame_on(
        &mut self,
        dt: f32,
        ground: &dyn ik::GroundProbe,
        mut input: impl FnMut(usize, &mut NetworkInstance) -> Result<()>,
        mut output: impl FnMut(usize, &NetworkInstance, &Pose) -> Result<()>,
    ) -> Result<()> {
        for (chunk, actors) in &mut self.chunks {
            let start = chunk.saturating_mul(CHUNK);
            for (i, a) in actors.iter_mut().enumerate() {
                input(start.saturating_add(i), a)?;
                a.update(dt)?;
            }
            for (i, a) in actors.iter_mut().enumerate() {
                let pose = a.pose_on(&mut self.scratch, ground)?;
                output(start.saturating_add(i), a, pose)?;
            }
        }
        Ok(())
    }
}

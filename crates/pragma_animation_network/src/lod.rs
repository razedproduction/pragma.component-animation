//! Choose the crowd's detail before dispatch. A stable id breaks ties.
use super::*;
use pragma_animation_core::math::Isometry3;
use std::cmp::Reverse;

/// Levels in decreasing order of cost.
#[derive(Clone, Copy, Debug, Eq, PartialEq, Ord, PartialOrd)]
pub enum Lod {
    /// Evaluate every tick.
    Full,
    /// Sample at half rate and interpolate the intervening poses.
    Half,
    /// Evaluate the graph without IK or procedural corrections.
    Plain,
    /// Evaluate a second, smaller graph.
    Cheap,
    /// Keep the last pose with identity motion.
    Frozen,
}

const LEVELS: [Lod; 5] = [Lod::Full, Lod::Half, Lod::Plain, Lod::Cheap, Lod::Frozen];

impl Lod {
    /// Screen height in pixels plus an importance bias. Cross each descending
    /// threshold by more than the dead band to change level.
    pub fn select(self, pixels: u32, bias: u32, thresholds: [u32; 4], band: u32) -> Result<Self> {
        if thresholds.windows(2).any(|p| matches!(p,[a,b] if a<=b)) {
            return Err(Invalid("LOD thresholds"));
        }
        let size = pixels.saturating_add(bias);
        let mut i = self as usize;
        while i > 0 && size > at(&thresholds, i.saturating_sub(1))?.saturating_add(band) {
            i = i.saturating_sub(1);
        }
        while i < thresholds.len() && size < at(&thresholds, i)?.saturating_sub(band) {
            i = i.saturating_add(1);
        }
        Ok(*at(&LEVELS, i)?)
    }
}

/// One frame's request. Keep the requested level for hysteresis independently of the grant.
#[derive(Clone, Copy, Debug)]
pub struct Request {
    /// Stable, unique character id.
    pub id: u64,
    /// Quantized camera distance, larger is farther.
    pub distance: u32,
    /// At equal distances protect the higher importance.
    pub importance: u32,
    /// Preferred level before enforcing the budget.
    pub requested: Lod,
    /// Set by [Budget::plan].
    pub granted: Lod,
}

/// Cost and number of downgraded characters for the whole frame.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Report {
    /// Cost before degradation.
    pub requested: u64,
    /// Actual units granted.
    pub spent: u64,
    /// Characters below their requested level.
    pub degraded: usize,
}

/// Reusable coordinator storage. Costs are application units in [Lod] order.
///
/// ```
/// use pragma_animation_network::{Budget,Lod,Request};
/// let mut budget=Budget::new(1,[8,5,3,1,0])?;
/// let mut requests=[Request{id:10,distance:2,importance:0,requested:Lod::Full,granted:Lod::Full}];
/// assert_eq!(budget.plan(&mut requests,3)?.spent,3);
/// assert_eq!(requests[0].granted,Lod::Plain);
/// # Ok::<(),pragma_animation_core::AnimationError>(())
/// ```
#[derive(Debug)]
pub struct Budget {
    costs: [u32; 5],
    order: Vec<usize>,
}
impl Budget {
    /// Reserve up to one million actors. Costs decrease strictly to zero.
    pub fn new(capacity: usize, costs: [u32; 5]) -> Result<Self> {
        if capacity > 1_000_000 {
            return Err(Limit("crowd"));
        }
        if costs.last() != Some(&0) || costs.windows(2).any(|p| matches!(p,[a,b] if a<=b)) {
            return Err(Invalid("LOD costs"));
        }
        Ok(Self {
            costs,
            order: Vec::with_capacity(capacity),
        })
    }
    /// Degrade the farthest actor first, all the way to frozen if necessary.
    /// Input order is preserved. Reject duplicate ids before changing any grants.
    pub fn plan(&mut self, actors: &mut [Request], units: u64) -> Result<Report> {
        if actors.len() > self.order.capacity() {
            return Err(Limit("budget storage"));
        }
        self.order.clear();
        self.order.extend(0..actors.len());
        self.order
            .sort_unstable_by_key(|&i| actors.get(i).map(|a| a.id));
        for w in self.order.windows(2) {
            if let [a, b] = w
                && at(actors, *a)?.id == at(actors, *b)?.id
            {
                return Err(Invalid("duplicate actor"));
            }
        }
        self.order.sort_unstable_by_key(|&i| {
            actors
                .get(i)
                .map(|a| (Reverse(a.distance), a.importance, Reverse(a.id)))
        });
        let cost = |l: Lod| at(&self.costs, l as usize).copied().map(u64::from);
        let mut requested = 0u64;
        for a in actors.iter_mut() {
            a.granted = a.requested;
            requested = requested.saturating_add(cost(a.requested)?);
        }
        let mut spent = requested;
        let mut degraded = 0usize;
        for &i in &self.order {
            if spent <= units {
                break;
            }
            let a = slot(actors, i)?;
            let base = spent.saturating_sub(cost(a.granted)?);
            while spent > units && a.granted != Lod::Frozen {
                a.granted = *at(&LEVELS, (a.granted as usize).saturating_add(1))?;
                spent = base.saturating_add(cost(a.granted)?);
            }
            if a.granted != a.requested {
                degraded = degraded.saturating_add(1);
            }
        }
        Ok(Report {
            requested,
            spent,
            degraded,
        })
    }
}

/// Two independent graph clocks and the poses needed for half-rate playback.
/// The inactive variant pauses. Supply current inputs to the selected graph.
#[derive(Debug)]
pub struct LodPlayer {
    main: NetworkInstance,
    cheap: NetworkInstance,
    output: Pose,
    next: Pose,
    pending: bool,
    level: Lod,
    updated: bool,
}

/// One pair of worker buffers for a crowd sharing the same two definitions.
#[derive(Debug)]
pub struct LodScratch(Scratch, Scratch);
impl LodScratch {
    /// Allocate once per worker.
    pub fn new(main: &Arc<NetworkDef>, cheap: &Arc<NetworkDef>) -> Result<Self> {
        Ok(Self(main.scratch()?, cheap.scratch()?))
    }
}
impl LodPlayer {
    /// Both graphs use the same skeleton and curve layout.
    pub fn new(main: &Arc<NetworkDef>, cheap: &Arc<NetworkDef>) -> Result<Self> {
        fn curves(d: &NetworkDef) -> impl Iterator<Item = u32> + '_ {
            d.clips.first().into_iter().flat_map(Clip::curve_ids)
        }
        if !main.skeleton.same(&cheap.skeleton) || curves(main).ne(curves(cheap)) {
            return Err(Layout);
        }
        let output = Pose::new(&main.skeleton, main.curves)?;
        Ok(Self {
            main: main.instance()?,
            cheap: cheap.instance()?,
            next: output.clone(),
            output,
            pending: false,
            level: Lod::Frozen,
            updated: false,
        })
    }
    /// Set parameters and the character transform before stepping.
    pub fn instance(&mut self, level: Lod) -> &mut NetworkInstance {
        if level == Lod::Cheap {
            &mut self.cheap
        } else {
            &mut self.main
        }
    }
    /// Events fire once on evaluation, including both ticks of a half-rate step.
    pub fn events(&self) -> &[Event] {
        if !self.updated {
            &[]
        } else if self.level == Lod::Cheap {
            self.cheap.events()
        } else {
            self.main.events()
        }
    }
    /// Advance a fixed tick. Half rate samples two ticks ahead, emits the midpoint,
    /// then the endpoint. On a level change finish an outstanding half step first.
    #[allow(
        clippy::arithmetic_side_effects,
        reason = "rigid displacement composition"
    )]
    pub fn step(
        &mut self,
        level: Lod,
        dt: f32,
        scratch: &mut LodScratch,
        ground: &dyn ik::GroundProbe,
    ) -> Result<&Pose> {
        if !dt.is_finite() || dt < 0. {
            return Err(Invalid("frame time"));
        }
        if !self.main.accepts(&scratch.0) || !self.cheap.accepts(&scratch.1) {
            return Err(Layout);
        }
        self.updated = false;
        self.level = level;
        if level == Lod::Frozen {
            self.output.set_motion(Isometry3::IDENTITY)?;
            return Ok(&self.output);
        }
        if self.pending {
            self.pending = false;
            self.output.copy_from(&self.next)?;
            return Ok(&self.output);
        }
        let pose = if level == Lod::Cheap {
            self.cheap.update(dt)?;
            self.cheap.pose_on(&mut scratch.1, ground)?
        } else {
            self.main
                .update(if level == Lod::Half { dt * 2. } else { dt })?;
            self.main
                .evaluate(&mut scratch.0, ground, level != Lod::Plain)?
        };
        if level == Lod::Half {
            self.next.copy_from(&self.output)?;
            self.output.blend(&self.next, pose, 0.5, None)?;
            let delta = pose.motion();
            let half = Isometry3::from_rotation_translation(
                Isometry3::IDENTITY.rotation.slerp(delta.rotation, 0.5),
                delta.translation * 0.5,
            );
            self.output.set_motion(half)?;
            self.next.copy_from(pose)?;
            self.next
                .set_motion((half.inverse() * delta).renormalize())?;
            self.pending = true;
        } else {
            self.output.copy_from(pose)?;
        }
        self.updated = true;
        Ok(&self.output)
    }
}

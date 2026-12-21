use super::*;
use expression::number;
use std::mem::size_of;

const CAP: usize = 64;

/// Events in deterministic update order. The first field is always the source node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// First invalid pose from this node. The pose pass used its first input or rest.
    Fault(usize),
    /// A marker crossed by a clip player.
    Marker(usize, AnimEvent),
    /// Machine and local state.
    Enter(usize, usize),
    /// Machine and local state.
    Exit(usize, usize),
    /// Machine, source state and destination state.
    Started(usize, usize, usize),
    /// Machine, source state and destination state.
    Ended(usize, usize, usize),
}

#[derive(Debug)]
struct Output {
    current: Vec<Event>,
    previous: Vec<Event>,
    dropped: usize,
    markers: Events,
}
impl Output {
    fn push(&mut self, event: Event) {
        if self.current.len() < CAP {
            self.current.push(event)
        } else {
            self.dropped = self.dropped.saturating_add(1)
        }
    }
    fn collect(&mut self, id: usize, clip: &Clip, t: Interval) -> Result<()> {
        self.markers.clear();
        clip.events(t.from, t.to, &mut self.markers)?;
        self.dropped = self.dropped.saturating_add(self.markers.dropped());
        for i in 0..self.markers.items().len() {
            self.push(Event::Marker(id, *at(self.markers.items(), i)?));
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Interval {
    from: f32,
    to: f32,
}

impl Interval {
    fn advance(&mut self, clip: &Clip, start: f32, step: f32, reset: bool) -> Result<()> {
        self.from = if reset {
            start * clip.length()
        } else if clip.looping() && clip.length() > 0. {
            scalar::rem_euclid(self.to, clip.length())
        } else {
            self.to
        };
        self.to = self.from + step;
        if !self.to.is_finite() {
            return Err(Invalid("clock"));
        }
        if !clip.looping() || clip.length() == 0. {
            self.to = self.to.clamp(0., clip.length());
        }
        Ok(())
    }
}

// A phase identifies one marker interval and a fraction along it. Keep the cycle
// number until both ends of the sample have been mapped to follower seconds.
#[derive(Clone, Copy, Debug, Default)]
struct Phase {
    index: usize,
    cycle: f64,
    fraction: f64,
}

fn mark(marks: &[AnimEvent], i: usize, length: f64) -> Result<f64> {
    if i == marks.len() {
        Ok(length + f64::from(at(marks, 0)?.time))
    } else {
        Ok(f64::from(at(marks, i)?.time))
    }
}
impl Phase {
    fn read(t: f32, marks: &[AnimEvent], length: f32) -> Result<Self> {
        let len = f64::from(length);
        let t = f64::from(t);
        let cycle = scalar::floor((t - f64::from(at(marks, 0)?.time)) / len);
        if cycle.abs() > 1025. {
            return Err(Limit("sync cycles"));
        }
        let local = t - cycle * len;
        let index = marks
            .partition_point(|m| f64::from(m.time) <= local)
            .saturating_sub(1);
        let a = mark(marks, index, len)?;
        let b = mark(marks, index.saturating_add(1), len)?;
        Ok(Self {
            index,
            cycle,
            fraction: (local - a) / (b - a),
        })
    }
    fn seconds(self, marks: &[AnimEvent], length: f32) -> Result<f32> {
        let len = f64::from(length);
        let a = mark(marks, self.index, len)?;
        let b = mark(marks, self.index.saturating_add(1), len)?;
        Ok((self.cycle * len + a + self.fraction * (b - a)) as f32)
    }
    fn units(self, count: usize) -> f64 {
        self.cycle * count as f64 + self.index as f64 + self.fraction
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Clock {
    time: Interval,
    a: Phase,
    b: Phase,
    delta: f32,
}

#[derive(Clone, Copy, Debug)]
struct Fade {
    frozen: bool,
    source: usize,
    duration: Duration,
    elapsed: f32,
    weight: f32,
}

#[derive(Clone, Copy, Debug, Default)]
struct State {
    active: bool,
    saved: bool,
    faulted: bool,
    fallback: Option<usize>,
    needed: bool,
    time: Interval,
    current: usize,
    age: f32,
    fade: Option<Fade>,
}

impl State {
    fn step(
        &mut self,
        id: usize,
        edges: &[Edge],
        values: &[Value],
        clocks: &[Clock],
        dt: f32,
        out: &mut Output,
    ) -> Result<()> {
        if self.fade.is_none() {
            for e in edges {
                if e.from.is_some_and(|s| s != self.current)
                    || e.to == self.current
                    || !at(values, e.when)?.flag()?
                    || e.after.is_some_and(|t| self.age < t)
                {
                    continue;
                }
                if let Some((node, track, key)) = e.marker
                    && !out.previous.iter().any(
                        |ev| matches!(ev,Event::Marker(n,m) if *n==node&&m.track==track&&m.id==key),
                    )
                {
                    continue;
                }
                let source = self.current;
                self.fade = Some(Fade {
                    source,
                    duration: e.duration,
                    frozen: e.frozen,
                    elapsed: 0.,
                    weight: 0.,
                });
                self.current = e.to;
                self.age = 0.;
                out.push(Event::Exit(id, source));
                out.push(Event::Started(id, source, e.to));
                out.push(Event::Enter(id, e.to));
                break;
            }
        }
        self.age += dt;
        if let Some(f) = &mut self.fade {
            let (delta, total) = match f.duration {
                Duration::Seconds(t) => (dt, t),
                Duration::Events(g, t) => (at(clocks, g)?.delta, t),
            };
            f.elapsed += delta;
            if f.elapsed >= total {
                out.push(Event::Ended(id, f.source, self.current));
                self.fade = None;
            } else {
                f.weight = f.elapsed / total;
            }
        }
        Ok(())
    }
}

#[expect(
    clippy::arithmetic_side_effects,
    reason = "all slot counts bounded at load before sizing"
)]
pub(super) fn instance_bytes(a: &Asset, n: usize) -> usize {
    size_of::<NetworkInstance>()
        + size_of::<Value>() * (a.parameters.len() + a.expressions.len())
        + size_of::<f32>() * a.expressions.len()
        + size_of::<State>() * n
        + size_of::<Clock>() * a.groups.len()
        + CAP * (2 * size_of::<Event>() + size_of::<AnimEvent>())
}

/// Mutable state for one character. Only machines with frozen transitions retain a pose.
#[derive(Debug)]
pub struct NetworkInstance {
    def: Arc<NetworkDef>,
    params: Vec<Value>,
    values: Vec<Value>,
    velocity: Vec<f32>,
    states: Vec<State>,
    saved: Vec<Pose>,
    clocks: Vec<Clock>,
    out: Output,
    ready: bool,
    memory: Vec<Memory>,
    world: pragma_animation_core::math::Isometry3,
    dt: f32,
}

/// Worker-local temporary storage shared by successive instances of the same network.
#[derive(Debug)]
pub struct Scratch {
    def: Arc<NetworkDef>,
    pool: PosePool,
    temp: Pose,
    delta: Delta,
}

impl NetworkDef {
    /// Allocate all parameter, clock, state and event storage.
    pub fn instance(self: &Arc<Self>) -> Result<NetworkInstance> {
        Ok(NetworkInstance {
            def: self.clone(),
            params: self.asset.parameters.clone(),
            values: self.defaults.clone(),
            velocity: vec![0.; self.defaults.len()],
            states: vec![State::default(); self.nodes()],
            saved: (0..self.snapshots)
                .map(|_| Pose::new(&self.skeleton, self.curves))
                .collect::<Result<_>>()?,
            clocks: vec![Clock::default(); self.asset.groups.len()],
            out: Output {
                current: Vec::with_capacity(CAP),
                previous: Vec::with_capacity(CAP),
                dropped: 0,
                markers: Events::new(CAP)?,
            },
            ready: false,
            memory: vec![Memory::default(); self.histories],
            world: pragma_animation_core::math::Isometry3::IDENTITY,
            dt: 0.,
        })
    }
    /// Reserve a pose pool and a reusable pair of layer buffers.
    pub fn scratch(self: &Arc<Self>) -> Result<Scratch> {
        let temp = Pose::new(&self.skeleton, self.curves)?;
        Ok(Scratch {
            def: self.clone(),
            pool: PosePool::new(&self.skeleton, self.curves, self.nodes())?,
            delta: Delta::new(&temp, &temp)?,
            temp,
        })
    }
    fn index(&self, id: usize) -> Result<usize> {
        Ok(*at(&self.slots, id)?)
    }
}

impl NetworkInstance {
    pub(crate) fn accepts(&self, scratch: &Scratch) -> bool {
        Arc::ptr_eq(&self.def, &scratch.def)
    }

    /// Set the model-to-world transform at the pose sample, including any
    /// displacement the engine applies this tick. Defaults to identity.
    pub fn set_world(&mut self, world: pragma_animation_core::math::Isometry3) -> Result<()> {
        if !world.is_finite() || !world.rotation.is_normalized() {
            return Err(Invalid("character frame"));
        }
        self.world = world;
        Ok(())
    }

    /// Write a parameter before the update pass. Its type must match the declared default.
    pub fn set(&mut self, i: usize, value: Value) -> Result<()> {
        let p = self.params.get_mut(i).ok_or(Invalid("parameter"))?;
        if !p.same(value) {
            return Err(Invalid("parameter type"));
        }
        *p = value.check()?;
        Ok(())
    }
    /// Events from the most recent update, followed by any pose faults.
    pub fn events(&self) -> &[Event] {
        &self.out.current
    }
    /// Events beyond the first 64 in this update.
    pub fn dropped(&self) -> usize {
        self.out.dropped
    }

    /// Evaluate expressions, transitions and playback intervals. Consume triggers once.
    pub fn update(&mut self, dt: f32) -> Result<()> {
        if !dt.is_finite() || dt < 0. {
            return Err(Invalid("frame time"));
        }
        let d = &self.def;
        let first = !self.ready;
        self.ready = false;
        std::mem::swap(&mut self.out.previous, &mut self.out.current);
        self.out.current.clear();
        self.out.dropped = 0;
        for &i in &d.program {
            let expr = at(&d.asset.expressions, i)?;
            let previous = if let Expr::Time(id) = expr {
                let s = at(&self.states, d.index(*id)?)?;
                Value::Float(if s.active { s.age } else { 0. })
            } else {
                *at(&self.values, i)?
            };
            let v = expr.eval(
                &self.params,
                &self.values,
                previous,
                slot(&mut self.velocity, i)?,
                dt,
            )?;
            *slot(&mut self.values, i)? = v;
        }
        for p in &mut self.params {
            if let Value::Trigger(b) = p {
                *b = false;
            }
        }
        let f = |i| number(&self.values, i);
        for ((clock, g), live) in self
            .clocks
            .iter_mut()
            .zip(&d.asset.groups)
            .zip(&d.live_groups)
        {
            if !live {
                continue;
            }
            let clip = at(&d.clips, g.leader)?;
            clock.time.advance(clip, g.phase, f(g.rate)? * dt, first)?;
            clock.a = Phase::read(clock.time.from, &g.marks, clip.length())?;
            clock.b = Phase::read(clock.time.to, &g.marks, clip.length())?;
            clock.delta =
                (clock.b.units(g.marks.len()) - clock.a.units(g.marks.len())).abs() as f32;
        }
        for state in &mut self.states {
            state.needed = false;
        }
        slot(&mut self.states, d.index(d.asset.root)?)?.needed = true;
        // Parents run before children. A shared child sees the union of all requests.
        for (s, &id) in d.order.iter().enumerate().rev() {
            let node = at(&d.asset.nodes, id)?;
            let state = slot(&mut self.states, s)?;
            if !state.needed {
                if state.active && matches!(node, Node::Machine { .. }) {
                    self.out.push(Event::Exit(id, state.current))
                }
                state.active = false;
                state.saved = false;
                state.age = 0.;
                continue;
            }
            let reset = !state.active;
            state.active = true;
            if !matches!(node, Node::Machine { .. }) {
                state.age += dt;
            }
            match node {
                Node::Clip { clip, rate, phase } => {
                    let c = at(&d.clips, *clip)?;
                    state.time.advance(c, *phase, f(*rate)? * dt, reset)?;
                    self.out.collect(id, c, state.time)?;
                }
                Node::Sync { clip, group, marks } => {
                    let c = at(&d.clips, *clip)?;
                    let clock = at(&self.clocks, *group)?;
                    state.time = Interval {
                        from: clock.a.seconds(marks, c.length())?,
                        to: clock.b.seconds(marks, c.length())?,
                    };
                    self.out.collect(id, c, state.time)?;
                }
                Node::Machine {
                    initial,
                    transitions,
                    ..
                } => {
                    if reset {
                        state.current = *initial;
                        state.age = 0.;
                        state.fade = None;
                        self.out.push(Event::Enter(id, *initial));
                    }
                    state.step(
                        id,
                        transitions,
                        &self.values,
                        &self.clocks,
                        dt,
                        &mut self.out,
                    )?;
                }
                _ => (),
            }
            state.fallback = None;
            let current = *state;
            let mut first_input = None;
            node.request(current, &self.values, |child| {
                first_input.get_or_insert(child);
                slot(&mut self.states, d.index(child)?)?.needed = true;
                Ok(())
            })?;
            slot(&mut self.states, s)?.fallback = first_input;
        }
        for &id in &d.order {
            let Some(i) = *at(&d.memory, id)? else {
                continue;
            };
            let m = slot(&mut self.memory, i)?;
            if !at(&self.states, d.index(id)?)?.active {
                *m = Memory::default();
                continue;
            }
            m.before = std::mem::take(&mut m.after);
            for (j, pair) in at(&d.contacts, id)?.iter().enumerate() {
                let player = at(&self.states, d.index(pair.source)?)?;
                // Count cycles from foot-down. This handles reverse playback,
                // intervals spanning the seam and ticks longer than one stride.
                let relative = |t: f32| f64::from(t) - f64::from(pair.down);
                let cycle = |t| {
                    pair.period
                        .map_or(0., |len| scalar::floor(relative(t) / f64::from(len)))
                };
                let phase = |t| {
                    pair.period.map_or(relative(t), |len| {
                        scalar::rem_euclid(relative(t), f64::from(len))
                    })
                };
                let t = phase(player.time.to);
                let stance = player.active && t >= 0. && t < phase(pair.up);
                *slot(&mut m.stance, j)? = stance;
                if !stance || cycle(player.time.from) != cycle(player.time.to) {
                    m.before.feet.release(j)?;
                }
            }
        }
        self.dt = dt;
        self.ready = true;
        Ok(())
    }
}

mod pose;

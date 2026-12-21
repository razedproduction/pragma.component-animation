use super::*;

impl Node {
    pub(super) fn request(
        &self,
        state: State,
        v: &[Value],
        mut need: impl FnMut(usize) -> Result<()>,
    ) -> Result<()> {
        let f = |i| number(v, i);
        let mut pair = |a, b, w: f32| {
            if !(0.0..=1.0).contains(&w) {
                return Err(Invalid("blend weight"));
            }
            if w < 1. {
                need(a)?
            }
            if w > 0. {
                need(b)?
            }
            Ok(())
        };
        match self {
            Node::IK(input, _) => need(*input)?,
            Node::Blend(a, b, w) => pair(*a, *b, f(*w)?)?,
            Node::Weighted(list) => {
                let mut total = 0.;
                for &(p, i) in list {
                    let w = f(i)?;
                    if w < 0. {
                        return Err(Invalid("weight"));
                    }
                    if w > 0. {
                        need(p)?;
                    }
                    total += w;
                }
                if total <= 0. || !total.is_finite() {
                    return Err(Invalid("weight sum"));
                }
            }
            Node::Space1(x, points) => {
                let (a, b, w) = space::linear(f(*x)?, points)?;
                pair(a, b, w)?;
            }
            Node::Space2(x, y, mesh) => {
                for (p, w) in space::planar(f(*x)?, f(*y)?, mesh)? {
                    if w > 0. {
                        need(p)?;
                    }
                }
            }
            Node::Layers(base, layers) => {
                need(*base)?;
                for layer in layers {
                    let w = f(layer.weight)?;
                    if !(0.0..=1.0).contains(&w) {
                        return Err(Invalid("layer weight"));
                    }
                    if w > 0. {
                        need(layer.pose)?;
                        if let Some(p) = layer.reference {
                            need(p)?;
                        }
                    }
                }
            }
            Node::Machine { states, .. } => {
                need(*at(states, state.current)?)?;
                if let Some(f) = state.fade
                    && (!f.frozen || !state.saved)
                {
                    need(*at(states, f.source)?)?;
                }
            }
            _ => (),
        }
        Ok(())
    }
}

impl NetworkInstance {
    /// Evaluate requested nodes bottom-up. The result lasts until the next use of this worker.
    pub fn pose<'a>(&mut self, scratch: &'a mut Scratch) -> Result<&'a Pose> {
        self.pose_on(scratch, &procedural::Empty)
    }

    /// Evaluate with world-space terrain queries supplied by the caller.
    pub fn pose_on<'a>(
        &mut self,
        scratch: &'a mut Scratch,
        ground: &dyn ik::GroundProbe,
    ) -> Result<&'a Pose> {
        self.evaluate(scratch, ground, true)
    }

    pub(crate) fn evaluate<'a>(
        &mut self,
        scratch: &'a mut Scratch,
        ground: &dyn ik::GroundProbe,
        procedural: bool,
    ) -> Result<&'a Pose> {
        let d = &self.def;
        if !self.ready {
            return Err(Invalid("missing update"));
        }
        if !self.accepts(scratch) {
            return Err(Layout);
        }
        let poses = scratch.pool.slots();
        let f = |i| number(&self.values, i);
        for (s, (&id, state)) in d.order.iter().zip(&mut self.states).enumerate() {
            if !state.needed {
                continue;
            }
            let (inputs, rest) = poses.split_at_mut_checked(s).ok_or(Layout)?;
            let out = rest.first_mut().ok_or(Layout)?;
            let get = |i| at(inputs, d.index(i)?);
            let pair = |out: &mut Pose, a, b, w: f32| {
                if w == 0. {
                    out.copy_from(get(a)?)
                } else if w == 1. {
                    out.copy_from(get(b)?)
                } else {
                    out.blend(get(a)?, get(b)?, w, None)
                }
            };
            let result = (|| -> Result<()> {
                match at(&d.asset.nodes, id)? {
                    Node::Rest => out.reset()?,
                    Node::IK(input, op) => {
                        out.copy_from(get(*input)?)?;
                        if !procedural {
                            return Ok(());
                        }
                        let mem = at(&d.memory, id)?
                            .map(|i| slot(&mut self.memory, i))
                            .transpose()?;
                        op.apply(out, &self.values, ground, self.world, self.dt, mem)?;
                    }
                    Node::Clip { clip, .. } | Node::Sync { clip, .. } => {
                        at(&d.clips, *clip)?.sample_pose(state.time.from, state.time.to, out)?;
                    }
                    Node::Blend(a, b, w) => pair(out, *a, *b, f(*w)?)?,
                    Node::Space1(x, points) => {
                        let (a, b, w) = space::linear(f(*x)?, points)?;
                        pair(out, a, b, w)?;
                    }
                    Node::Weighted(list) => {
                        weighted(inputs, d, out, list.iter().map(|&(i, w)| Ok((i, f(w)?))))?
                    }
                    Node::Space2(x, y, mesh) => weighted(
                        inputs,
                        d,
                        out,
                        space::planar(f(*x)?, f(*y)?, mesh)?.into_iter().map(Ok),
                    )?,
                    Node::Layers(base, layers) => {
                        out.copy_from(get(*base)?)?;
                        for layer in layers {
                            let w = f(layer.weight)?;
                            if w == 0. {
                                continue;
                            }
                            let mask = layer.mask.map(|m| at(&d.masks, m)).transpose()?;
                            let p = get(layer.pose)?;
                            if let Some(r) = layer.reference {
                                scratch.delta.update(get(r)?, p)?;
                                scratch.temp.additive(out, &scratch.delta, w, mask)?;
                            } else {
                                scratch.temp.blend(out, p, w, mask)?;
                            }
                            std::mem::swap(out, &mut scratch.temp);
                        }
                    }
                    Node::Machine { states, .. } => {
                        let target = *at(states, state.current)?;
                        let history = at(&d.history, id)?
                            .map(|i| slot(&mut self.saved, i))
                            .transpose()?;
                        if let Some(f) = state.fade
                            && f.frozen
                        {
                            let snapshot = history.ok_or(Layout)?;
                            if !state.saved {
                                snapshot.copy_from(get(*at(states, f.source)?)?)?;
                                snapshot
                                    .set_motion(pragma_animation_core::math::Isometry3::IDENTITY)?;
                                state.saved = true;
                            }
                            out.blend(snapshot, get(target)?, f.weight, None)?;
                        } else {
                            if let Some(f) = state.fade {
                                pair(out, *at(states, f.source)?, target, f.weight)?;
                            } else {
                                out.copy_from(get(target)?)?;
                            }
                            if let Some(snapshot) = history {
                                snapshot.copy_from(out)?;
                                snapshot
                                    .set_motion(pragma_animation_core::math::Isometry3::IDENTITY)?;
                                state.saved = true;
                            }
                        }
                    }
                }
                Ok(())
            })();
            // The update pass has already checked the pins and weights. Pose setters
            // reject non-finite arithmetic before it can propagate to another node.
            match result {
                Err(Invalid(_)) => {
                    if let Some(i) = state.fallback {
                        out.copy_from(get(i)?)?;
                    } else {
                        out.reset()?;
                    }
                    if !state.faulted {
                        self.out.push(Event::Fault(id));
                        state.faulted = true;
                    }
                }
                other => other?,
            }
        }
        poses.last().ok_or(Layout)
    }
}

fn weighted(
    inputs: &[Pose],
    d: &NetworkDef,
    out: &mut Pose,
    weights: impl Iterator<Item = Result<(usize, f32)>>,
) -> Result<()> {
    let mut list = [(inputs.first().ok_or(Layout)?, 0.); 16];
    let mut n = 0usize;
    for pair in weights {
        let (i, w) = pair?;
        if w > 0. {
            *slot(&mut list, n)? = (at(inputs, d.index(i)?)?, w);
            n = n.saturating_add(1);
        }
    }
    out.weighted(list.get(..n).ok_or(Layout)?)
}

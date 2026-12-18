use super::*;
use expression::number;

#[derive(Default)]
struct Pins {
    poses: Vec<usize>,
    values: Vec<usize>,
    groups: Vec<usize>,
}

fn markers(clip: &Clip, track: u32) -> Result<Vec<AnimEvent>> {
    let marks: Vec<_> = clip
        .markers()
        .iter()
        .filter(|m| m.track == track)
        .copied()
        .collect();
    if !clip.looping()
        || marks.len() < 2
        || marks.len() > 256
        || marks.iter().any(|m| m.time >= clip.length())
        || marks
            .windows(2)
            .any(|w| matches!(w,[a,b] if a.time>=b.time))
    {
        return Err(Invalid("cyclic sync track"));
    }
    Ok(marks)
}
fn phase(x: f32) -> Result<()> {
    if !(0.0..1.0).contains(&x) {
        return Err(Invalid("start phase"));
    }
    Ok(())
}

impl Node {
    fn bind(
        &mut self,
        skeleton: &Skeleton,
        clips: &[Clip],
        groups: &[Group],
        masks: &[Mask],
        defaults: &[Value],
        expressions: &[Expr],
    ) -> Result<Pins> {
        let mut pins = Pins::default();
        let mut scalar = |i| {
            number(defaults, i)?;
            pins.values.push(i);
            Ok::<_, AnimationError>(())
        };
        let unit = |i| {
            if let Expr::Const(Value::Float(x)) = at(expressions, i)?
                && !(0.0..=1.0).contains(x)
            {
                return Err(Invalid("constant weight"));
            }
            Ok(())
        };
        match self {
            Self::Rest => (),
            Self::IK(input, op) => {
                pins.poses.push(*input);
                op.bind(skeleton, defaults, &mut pins.values)?;
            }
            Self::Clip {
                clip,
                rate,
                phase: start,
            } => {
                at(clips, *clip)?;
                scalar(*rate)?;
                phase(*start)?;
            }
            Self::Sync { clip, group, marks } => {
                let g = at(groups, *group)?;
                *marks = markers(at(clips, *clip)?, g.track)?;
                if marks.iter().map(|m| m.id).ne(g.marks.iter().map(|m| m.id)) {
                    return Err(Invalid("sync marker order"));
                }
                pins.groups.push(*group);
            }
            Self::Blend(a, b, w) => {
                pins.poses.extend([*a, *b]);
                scalar(*w)?;
                unit(*w)?;
            }
            Self::Weighted(list) => {
                if list.is_empty() || list.len() > 16 {
                    return Err(Limit("weighted inputs"));
                }
                let mut fixed = true;
                let mut total = 0.;
                for &(p, w) in list.iter() {
                    if let Expr::Const(Value::Float(x)) = at(expressions, w)? {
                        if *x < 0. {
                            return Err(Invalid("negative weight"));
                        }
                        total += x;
                    } else {
                        fixed = false;
                    }
                    pins.poses.push(p);
                    scalar(w)?;
                }
                if !total.is_finite() || (fixed && total == 0.) {
                    return Err(Invalid("weight sum"));
                }
            }
            Self::Space1(x, points) => {
                scalar(*x)?;
                space::axis(points.iter().map(|(x, _)| *x))?;
                pins.poses.extend(points.iter().map(|(_, i)| *i));
            }
            Self::Space2(x, y, mesh) => {
                scalar(*x)?;
                scalar(*y)?;
                if mesh.is_empty() {
                    return Err(Invalid("empty mesh"));
                }
                for triangle in mesh {
                    space::validate(triangle)?;
                    pins.poses.extend(triangle.iter().map(|(_, _, i)| *i));
                }
            }
            Self::Layers(base, layers) => {
                pins.poses.push(*base);
                for layer in layers {
                    if let Some(m) = layer.mask {
                        at(masks, m)?;
                    }
                    pins.poses.push(layer.pose);
                    pins.poses.extend(layer.reference);
                    scalar(layer.weight)?;
                    unit(layer.weight)?;
                }
            }
            Self::Machine {
                initial,
                states,
                transitions,
            } => {
                at(states, *initial)?;
                pins.poses.extend(states.iter().copied());
                transitions.sort_by_key(|e| std::cmp::Reverse(e.priority));
                for e in transitions {
                    if let Some(i) = e.from {
                        at(states, i)?;
                    }
                    at(states, e.to)?;
                    at(defaults, e.when)?.flag()?;
                    pins.values.push(e.when);
                    let t = match e.duration {
                        Duration::Seconds(t) => t,
                        Duration::Events(g, t) => {
                            at(groups, g)?;
                            pins.groups.push(g);
                            t
                        }
                    };
                    if t < 0. || !t.is_finite() || e.after.is_some_and(|x| !x.is_finite() || x < 0.)
                    {
                        return Err(Invalid("transition time"));
                    }
                }
            }
        }
        Ok(pins)
    }
}

// Peel the leaves in rounds. Even a hostile chain never recurses on the native stack.
fn sort(pins: &[Pins]) -> Result<Vec<usize>> {
    let mut order = Vec::new();
    let mut placed = vec![false; pins.len()];
    for _ in 0..64 {
        let start = order.len();
        for (i, p) in pins.iter().enumerate() {
            if !*at(&placed, i)?
                && p.poses
                    .iter()
                    .all(|&child| placed.get(child) == Some(&true))
            {
                order.push(i)
            }
        }
        if order.len() == start {
            return Err(Invalid("network cycle"));
        }
        if order.len() == pins.len() {
            return Ok(order);
        }
        for &i in order.iter().skip(start) {
            *slot(&mut placed, i)? = true;
        }
    }
    Err(Limit("network depth"))
}

impl NetworkDef {
    /// Bind version 1 JSON to clips in asset order. All clips must share a skeleton and curve layout.
    /// The document is limited to 256 KiB, 256 pose nodes and 64 levels.
    pub fn compile(text: &str, skeleton: &Skeleton, clips: Vec<Clip>) -> Result<Arc<Self>> {
        if text.len() > 262144 {
            return Err(Limit("network bytes"));
        }
        let mut asset: Asset = serde_json::from_str(text).map_err(|_| Invalid("network JSON"))?;
        if asset.version != 1 {
            return Err(Invalid("network version"));
        }
        let n = asset.nodes.len();
        if n > 256
            || clips.len() > 256
            || asset.groups.len() > 64
            || asset.parameters.len() > 256
            || asset.expressions.len() > 1024
            || asset.masks.len() > 256
        {
            return Err(Limit("network slots"));
        }
        at(&asset.nodes, asset.root)?;
        let mut curves = 0;
        if let Some(first) = clips.first() {
            curves = first.curve_ids().len();
            for clip in &clips {
                if !clip.skeleton().same(skeleton) || clip.curve_ids().ne(first.curve_ids()) {
                    return Err(Layout);
                }
            }
        }
        let masks = std::mem::take(&mut asset.masks)
            .iter()
            .map(|w| Mask::new(skeleton, w))
            .collect::<Result<Vec<_>>>()?;
        let defaults = expression::compile(&mut asset)?;
        for g in &mut asset.groups {
            number(&defaults, g.rate)?;
            phase(g.phase)?;
            g.marks = markers(at(&clips, g.leader)?, g.track)?;
        }
        let pins = asset
            .nodes
            .iter_mut()
            .map(|node| {
                node.bind(
                    skeleton,
                    &clips,
                    &asset.groups,
                    &masks,
                    &defaults,
                    &asset.expressions,
                )
            })
            .collect::<Result<Vec<_>>>()?;
        let mut contacts: Vec<Vec<procedural::Contact>> = vec![];
        for (p, node) in pins.iter().zip(&asset.nodes) {
            let mut pairs = Vec::new();
            for &i in &p.poses {
                at(&pins, i)?;
            }
            if let Node::IK(_, op) = node {
                for (id, track, down, up) in op.contacts() {
                    let (Node::Clip { clip, .. } | Node::Sync { clip, .. }) = at(&asset.nodes, id)?
                    else {
                        return Err(Invalid("contact player"));
                    };
                    let source = at(&clips, *clip)?;
                    let mut marks = source
                        .markers()
                        .iter()
                        .filter(|m| m.track == track && (m.id == down || m.id == up));
                    let a = marks.next().ok_or(Invalid("contact track"))?;
                    let b = marks.next().ok_or(Invalid("contact track"))?;
                    if a.id == b.id
                        || a.time == b.time
                        || marks.next().is_some()
                        || source.looping() && b.time >= source.length()
                    {
                        return Err(Invalid("contact pair"));
                    }
                    let (down, up) = if a.id == down {
                        (a.time, b.time)
                    } else {
                        (b.time, a.time)
                    };
                    if !source.looping() && down > up {
                        return Err(Invalid("contact order"));
                    }
                    pairs.push(procedural::Contact {
                        source: id,
                        down,
                        up,
                        period: source.looping().then_some(source.length()),
                    });
                }
            }
            contacts.push(pairs);
            if let Node::Machine { transitions, .. } = node {
                for edge in transitions {
                    if let Some((id, track, key)) = edge.marker {
                        let (Node::Clip { clip, .. } | Node::Sync { clip, .. }) =
                            at(&asset.nodes, id)?
                        else {
                            return Err(Invalid("marker source"));
                        };
                        if !at(&clips, *clip)?
                            .markers()
                            .iter()
                            .any(|m| m.track == track && m.id == key)
                        {
                            return Err(Invalid("marker pin"));
                        }
                    }
                }
            }
        }
        let mut order = sort(&pins)?;
        let mut live = vec![false; n];
        let mut used = vec![false; defaults.len()];
        let mut live_groups = vec![false; asset.groups.len()];
        *slot(&mut live, asset.root)? = true;
        for &i in order.iter().rev() {
            if *at(&live, i)? {
                let p = at(&pins, i)?;
                for &j in &p.poses {
                    *slot(&mut live, j)? = true;
                }
                for &j in &p.values {
                    *slot(&mut used, j)? = true;
                }
                for &g in &p.groups {
                    *slot(&mut live_groups, g)? = true;
                    *slot(&mut used, at(&asset.groups, g)?.rate)? = true;
                }
            }
        }
        order.retain(|&i| live.get(i) == Some(&true));
        let mut slots = vec![usize::MAX; n];
        for (s, &id) in order.iter().enumerate() {
            *slot(&mut slots, id)? = s;
        }
        let mut program = Vec::new();
        for (i, e) in asset.expressions.iter().enumerate().rev() {
            if *at(&used, i)? && !matches!(e, Expr::Const(_)) {
                for j in e.inputs() {
                    *slot(&mut used, j)? = true;
                }
                program.push(i);
            }
        }
        program.reverse();
        for &i in &program {
            if let Expr::Time(id) = at(&asset.expressions, i)?
                && !*at(&live, *id)?
            {
                return Err(Invalid("inactive time source"));
            }
        }
        let mut memory = vec![None; n];
        let mut histories = 0usize;
        for &i in &order {
            if let Node::IK(_, op) = at(&asset.nodes, i)? {
                for (source, ..) in op.contacts() {
                    if !*at(&live, source)? {
                        return Err(Invalid("inactive contact source"));
                    }
                }
                if op.stateful() {
                    *slot(&mut memory, i)? = Some(histories);
                    histories = histories.saturating_add(1);
                }
            }
        }
        let mut history = vec![None; n];
        let mut snapshots = 0usize;
        for &i in &order {
            if let Node::Machine { transitions, .. } = at(&asset.nodes, i)? {
                for e in transitions {
                    if let Some((source, ..)) = e.marker
                        && !*at(&live, source)?
                    {
                        return Err(Invalid("inactive marker source"));
                    }
                }
                if transitions.iter().any(|e| e.frozen) {
                    *slot(&mut history, i)? = Some(snapshots);
                    snapshots = snapshots.saturating_add(1);
                }
            }
        }
        let channels = skeleton
            .rest()
            .len()
            .saturating_mul(10)
            .saturating_add(curves);
        let snapshot_bytes = channels
            .saturating_mul(size_of::<f32>())
            .saturating_add(size_of::<Pose>());
        if playback::instance_bytes(&asset, order.len())
            .saturating_add(histories.saturating_mul(size_of::<Memory>()))
            .saturating_add(snapshot_bytes.saturating_mul(snapshots))
            > 65536
        {
            return Err(Limit("instance memory"));
        }
        if channels.saturating_mul(order.len().saturating_add(2)) > 16_777_216 {
            return Err(Limit("worker channels"));
        }
        Ok(Arc::new(Self {
            skeleton: skeleton.clone(),
            curves,
            clips,
            masks,
            asset,
            order,
            slots,
            program,
            defaults,
            live_groups,
            history,
            snapshots,
            memory,
            histories,
            contacts,
        }))
    }

    /// Pose instructions after dead code removal.
    pub fn nodes(&self) -> usize {
        self.order.len()
    }
    /// Expression instructions after folding and dead code removal.
    pub fn expressions(&self) -> usize {
        self.program.len()
    }
}

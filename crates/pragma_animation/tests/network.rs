//! A scalar interpreter, contact tracks and network lifecycle checks.
#![forbid(unsafe_code)]
use pragma_animation::{
    AnimationError,
    clip::*,
    core::{math::*, *},
    network::*,
};
use proptest::prelude::*;

fn rig() -> Result<Skeleton, AnimationError> {
    let nodes = [
        Node {
            children: &[1],
            local: Local::Trs(Transform::IDENTITY),
        },
        Node {
            children: &[],
            local: Local::Trs(Transform::IDENTITY),
        },
    ];
    Skeleton::import(&nodes, &[0, 1], &[Affine3::IDENTITY; 2])
}

fn feet(s: &Skeleton, length: f32, right: f32) -> Result<Clip, AnimationError> {
    let tracks = (0..2)
        .map(|node| {
            let sign = if node == 0 { 1. } else { -1. };
            Track {
                node,
                times: vec![0., right, length],
                interpolation: Interpolation::Linear,
                values: Values::Translation(vec![[sign, 0., 0.], [-sign, 0., 0.], [sign, 0., 0.]]),
            }
        })
        .collect();
    Clip::import(
        s,
        Source {
            tracks,
            looping: true,
            markers: vec![
                AnimEvent {
                    time: 0.,
                    track: 7,
                    id: 10,
                },
                AnimEvent {
                    time: right,
                    track: 7,
                    id: 11,
                },
            ],
            ..Source::default()
        },
    )
}

const SYNC: &str = r#"{
 "version":1,"parameters":[{"Float":0},{"Float":1}],
 "expressions":[{"Input":0},{"Input":1}],
 "groups":[{"leader":0,"rate":1,"track":7}],
 "nodes":[{"Sync":{"clip":0,"group":0}},{"Sync":{"clip":1,"group":0}},{"Blend":[0,1,0]}],
 "root":2
}"#;

#[test]
fn both_feet_track_the_leader_across_weights_wraps_and_reverse() -> Result<(), AnimationError> {
    let s = rig()?;
    let d = NetworkDef::compile(SYNC, &s, vec![feet(&s, 1., 0.5)?, feet(&s, 2., 0.25)?])?;
    let mut scratch = d.scratch()?;
    for w in 0..=20 {
        let mut a = d.instance()?;
        a.set(0, Value::Float(w as f32 / 20.))?;
        for tick in 1..=64 {
            if tick == 33 {
                a.set(1, Value::Float(-1.))?;
            }
            a.update(0.0625)?;
            let t = (tick % 16) as f32 / 16.;
            let x = 4. * (t - 0.5).abs() - 1.;
            let p = a.pose(&mut scratch)?;
            assert!((p.get(0)?.translation.x - x).abs() < 1e-5);
            assert!((p.get(1)?.translation.x + x).abs() < 1e-5);
            let count = if tick % 8 != 0 {
                0
            } else if w == 0 || w == 20 {
                1
            } else {
                2
            };
            assert_eq!(a.events().len(), count);
            for e in a.events() {
                let expected = if tick % 16 == 0 { 10 } else { 11 };
                assert!(matches!(e,Event::Marker(_,m) if m.id==expected));
            }
        }
    }
    Ok(())
}

#[test]
fn nested_priority_any_state_trigger_and_event_duration() -> Result<(), AnimationError> {
    let s = rig()?;
    let text = r#"{
 "version":1,"parameters":[{"Trigger":false},{"Int":2},{"Bool":false}],
 "expressions":[{"Input":0},{"Input":1},{"Const":{"Int":2}},{"Equal":[1,2]},
 {"And":[0,3]},{"Const":{"Float":1}},{"Input":2}],
 "groups":[{"leader":0,"rate":5,"track":7}],
 "nodes":["Rest",{"Sync":{"clip":0,"group":0}},
 {"Machine":{"initial":0,"states":[0,1,0],"transitions":[
 {"from":0,"to":2,"when":0,"duration":{"Seconds":0}},
 {"to":1,"priority":1,"when":4,"duration":{"Events":[0,1]}},
 {"from":1,"to":0,"when":0,"duration":{"Seconds":0}}]}},
 {"Machine":{"initial":0,"states":[2,0],"transitions":[
 {"to":1,"when":6,"after":0.5,"duration":{"Seconds":0.5}},
 {"to":0,"when":3,"duration":{"Seconds":0}}]}}],"root":3}"#;
    let d = NetworkDef::compile(text, &s, vec![feet(&s, 1., 0.5)?])?;
    let mut a = d.instance()?;
    let mut scratch = d.scratch()?;
    assert!(a.pose(&mut scratch).is_err());
    assert!(a.set(0, Value::Bool(true)).is_err());
    a.set(0, Value::Trigger(true))?;
    a.set(2, Value::Bool(true))?;
    a.update(0.125)?;
    use Event::*;
    assert_eq!(
        a.events(),
        &[
            Enter(3, 0),
            Enter(2, 0),
            Exit(2, 0),
            Started(2, 0, 1),
            Enter(2, 1)
        ]
    );
    assert_eq!(a.pose(&mut scratch)?.get(0)?.translation.x, 0.125);
    a.update(0.375)?;
    assert!(a.events().contains(&Ended(2, 0, 1)));
    a.update(0.25)?;
    assert_eq!(a.events(), &[Exit(3, 0), Started(3, 0, 1), Enter(3, 1)]);
    a.update(0.25)?;
    assert_eq!(a.events(), &[Ended(3, 0, 1), Exit(2, 1)]);
    a.update(0.)?;
    assert!(a.events().contains(&Enter(2, 0)));
    Ok(())
}

#[test]
fn layers_spaces_expressions_and_folding() -> Result<(), AnimationError> {
    let s = rig()?;
    let text = r#"{
 "version":1,"parameters":[{"Vector":[0.25,0.5,0]}],
 "expressions":[{"Input":0},{"Component":[0,0]},{"Component":[0,1]},
 {"Const":{"Float":0.5}},{"Add":[3,3]},{"Remap":[1,[[0,0],[1,1]]]},
 {"Spring":[4,2,0]},{"Sub":[4,3]},{"Mul":[7,4]}],
 "masks":[[1,0],[0,1]],
 "nodes":[{"Layers":[1,[{"pose":2,"weight":8,"mask":0},{"pose":3,"weight":6,"mask":1,"reference":1}]]},
 "Rest",{"Space2":[5,2,[[[0,0,1],[1,0,3],[0,1,4]]]]},
 {"Clip":{"clip":0,"rate":4}},{"Weighted":[[3,4],[1,4]]},"Rest"],"root":0}"#;
    let d = NetworkDef::compile(text, &s, vec![feet(&s, 1., 0.5)?])?;
    assert_eq!((d.nodes(), d.expressions()), (5, 5));
    let mut a = d.instance()?;
    let mut scratch = d.scratch()?;
    a.update(1.)?;
    let p = a.pose(&mut scratch)?;
    assert_eq!(p.get(0)?.translation.x, 0.25);
    assert!((p.get(1)?.translation.x + 1. - 3. * scalar::exp(-2f32)).abs() < 1e-6);
    a.set(0, Value::Vector([2., 2., 0.]))?;
    a.update(0.)?;
    assert_eq!(a.pose(&mut scratch)?.get(0)?.translation.x, 0.25);
    assert!(a.set(0, Value::Vector([f32::NAN; 3])).is_err());
    Ok(())
}

#[test]
fn rejects_bad_assets_even_in_dead_code_and_limits_events() -> Result<(), AnimationError> {
    let s = rig()?;
    let clip = feet(&s, 1., 0.5)?;
    let compile = |t: &str| NetworkDef::compile(t, &s, vec![clip.clone(), clip.clone()]);
    for t in [
        SYNC.replace("version\":1", "version\":2"),
        SYNC.replace("0,1,0", "0,2,0"),
        SYNC.replace("0,1,0", "0,7,0"),
        SYNC.replace("Float\":0", "Bool\":true"),
        SYNC.replace("track\":7", "track\":9"),
        SYNC.replace("Input\":0", "Not\":1"),
        SYNC.replace("0,1,0", "0,2,0")
            .replace("root\":2", "root\":0"),
        SYNC.replace("0,1,0", "0,1,0,1"),
        " ".repeat(262145),
    ] {
        assert!(compile(&t).is_err());
    }
    let mut chain = String::from(r#""Rest""#);
    for i in 0..64 {
        chain.push_str(&format!(r#",{{"Blend":[{i},0,0]}}"#));
    }
    let deep = format!(
        r#"{{"version":1,"nodes":[{chain}],"expressions":[{{"Const":{{"Float":1}}}}],"root":64}}"#
    );
    assert!(matches!(compile(&deep), Err(AnimationError::Limit(_))));
    let other = feet(&s, 1., 0.5)?;
    let mismatch = Clip::import(
        &s,
        Source {
            looping: true,
            markers: vec![
                AnimEvent {
                    time: 0.,
                    track: 7,
                    id: 10,
                },
                AnimEvent {
                    time: 0.25,
                    track: 7,
                    id: 12,
                },
                AnimEvent {
                    time: 1.,
                    track: 0,
                    id: 0,
                },
            ],
            ..Source::default()
        },
    )?;
    assert!(NetworkDef::compile(SYNC, &s, vec![other, mismatch]).is_err());
    let mut a = compile(SYNC)?.instance()?;
    a.update(40.)?;
    assert_eq!((a.events().len(), a.dropped()), (64, 16));
    a.update(0.)?;
    assert_eq!((a.events().len(), a.dropped()), (0, 0));
    Ok(())
}

#[test]
fn frozen_exit_uses_the_previous_pose_and_stops_source_events() -> Result<(), AnimationError> {
    let s = rig()?;
    let text = r#"{
 "version":1,"expressions":[{"Const":{"Float":1}},{"Time":0},{"Const":{"Float":0}},{"Greater":[1,2]}],
 "nodes":[{"Clip":{"clip":0,"rate":0}},"Rest",
 {"Machine":{"initial":0,"states":[0,1],"transitions":[
 {"to":1,"when":3,"frozen":true,"duration":{"Seconds":0.5}}]}}],"root":2}"#;
    let d = NetworkDef::compile(text, &s, vec![feet(&s, 1., 0.5)?])?;
    let mut a = d.instance()?;
    let mut scratch = d.scratch()?;
    for expected in [0.5, 0.375, 0.25, 0.125, 0.] {
        a.update(0.125)?;
        let p = a.pose(&mut scratch)?;
        assert_eq!(p.get(0)?.translation.x, expected);
        assert!(!a.events().iter().any(|e| matches!(e, Event::Marker(..))));
    }
    assert_eq!(a.events(), &[Event::Ended(2, 0, 1)]);
    Ok(())
}

#[test]
fn invalid_layer_falls_back_to_input_and_reports_once() -> Result<(), AnimationError> {
    let s = rig()?;
    let huge = Clip::import(
        &s,
        Source {
            tracks: vec![Track {
                node: 0,
                times: vec![0.],
                values: Values::Translation(vec![[f32::MAX, 0., 0.]]),
                interpolation: Interpolation::Step,
            }],
            ..Source::default()
        },
    )?;
    let text = r#"{"version":1,"expressions":[{"Const":{"Float":1}}],
 "nodes":["Rest",{"Clip":{"clip":0,"rate":0}},{"Layers":[1,[{"pose":1,"reference":0,"weight":0}]]}],"root":2}"#;
    let d = NetworkDef::compile(text, &s, vec![huge])?;
    let mut a = d.instance()?;
    let mut scratch = d.scratch()?;
    for frame in 0..2 {
        a.update(0.25)?;
        assert_eq!(a.pose(&mut scratch)?.get(0)?.translation.x, f32::MAX);
        assert_eq!(a.events().contains(&Event::Fault(2)), frame == 0);
    }
    Ok(())
}

#[test]
fn frozen_pose_storage_counts_towards_the_instance_budget() -> Result<(), AnimationError> {
    let nodes = vec![
        Node {
            children: &[],
            local: Local::Trs(Transform::IDENTITY)
        };
        1700
    ];
    let joints: Vec<_> = (0..nodes.len()).collect();
    let s = Skeleton::import(&nodes, &joints, &vec![Affine3::IDENTITY; nodes.len()])?;
    let text = r#"{"version":1,"expressions":[{"Const":{"Bool":true}}],
      "nodes":["Rest",{"Machine":{"initial":0,"states":[0,0],"transitions":[
      {"to":1,"when":0,"frozen":true,"duration":{"Seconds":1}}]}}],"root":1}"#;
    assert!(matches!(
        NetworkDef::compile(text, &s, vec![]),
        Err(AnimationError::Limit("instance memory"))
    ));
    NetworkDef::compile(&text.replace("frozen\":true", "frozen\":false"), &s, vec![])?;
    Ok(())
}

// The oracle walks the original graph recursively. It knows only scalar translations.
// There is no compiled order, pose pool, expression bytecode or shared-node cache.
#[derive(Clone, Copy, Debug)]
enum Op {
    Rest,
    Sample,
    Mix(usize, usize),
    Space(usize, usize),
    Add(usize, usize),
}
fn interpret(graph: &[Op], id: usize, w: f32, x: f32) -> Result<f32, AnimationError> {
    let child = |i| interpret(graph, i, w, x);
    Ok(match *graph.get(id).ok_or(AnimationError::Layout)? {
        Op::Rest => 0.,
        Op::Sample => x,
        Op::Mix(a, b) => child(a)? * (1. - w) + child(b)? * w,
        Op::Space(a, b) => child(a)? * (1. - w * w) + child(b)? * w * w,
        Op::Add(a, b) => child(a)? + child(b)? * w,
    })
}

proptest! {
    #[test]
    fn compiled_dags_match_the_recursive_interpreter(
        ops in prop::collection::vec((0u8..3, 0usize..32, 0usize..32), 1..12),
        weights in prop::collection::vec(0u16..=100, 2..18)
    ) {
        compare(&ops, weights)?;
    }
}

fn compare(ops: &[(u8, usize, usize)], weights: Vec<u16>) -> Result<(), TestCaseError> {
    let s = rig()?;
    let mut graph = vec![Op::Rest, Op::Sample];
    let mut nodes = String::from(r#""Rest",{"Sync":{"clip":0,"group":0}}"#);
    for &(kind, l, r) in ops {
        let n = graph.len();
        let a = l.checked_rem(n).ok_or(AnimationError::Layout)?;
        let b = r.checked_rem(n).ok_or(AnimationError::Layout)?;
        let (op, node) = match kind {
            0 => (Op::Mix(a, b), format!(r#",{{"Blend":[{a},{b},0]}}"#)),
            1 => (
                Op::Space(a, b),
                format!(r#",{{"Space1":[2,[[0,{a}],[1,{b}]]]}}"#),
            ),
            _ => (
                Op::Add(a, b),
                format!(r#",{{"Layers":[{a},[{{"pose":{b},"weight":0,"reference":0}}]]}}"#),
            ),
        };
        nodes.push_str(&node);
        graph.push(op);
    }
    let root = graph.len().saturating_sub(1);
    let text = format!(
        r#"{{"version":1,"parameters":[{{"Float":0}}],
  "expressions":[{{"Input":0}},{{"Const":{{"Float":1}}}},{{"Mul":[0,0]}}],
  "groups":[{{"leader":0,"track":7,"rate":1}}],"nodes":[{nodes}],"root":{root}}}"#
    );
    let d = NetworkDef::compile(&text, &s, vec![feet(&s, 1., 0.5)?])?;
    let mut a = d.instance()?;
    let mut scratch = d.scratch()?;
    for (frame, k) in weights.into_iter().enumerate() {
        let w = f32::from(k) / 100.;
        a.set(0, Value::Float(w))?;
        a.update(0.125)?;
        let t = (frame.saturating_add(1) % 8) as f32 / 8.;
        let expected = interpret(&graph, root, w, 4. * (t - 0.5).abs() - 1.)?;
        let p = a.pose(&mut scratch)?;
        prop_assert!((p.get(0)?.translation.x - expected).abs() < 1e-4);
        prop_assert!((p.get(1)?.translation.x + expected).abs() < 1e-4);
    }
    Ok(())
}

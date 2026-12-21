//! Geometric and temporal invariants of the M3 pose nodes.
#![forbid(unsafe_code)]
#![allow(
    clippy::arithmetic_side_effects,
    clippy::indexing_slicing,
    reason = "fixed test fixtures and vector arithmetic"
)]
use pragma_animation::{
    AnimationError,
    core::{math::*, *},
    ik::*,
    network::*,
};
use proptest::prelude::*;
use std::f32::consts::{FRAC_PI_2, PI};
type Test = Result<(), AnimationError>;

fn line(lengths: &[f32]) -> Result<Pose, AnimationError> {
    let links: Vec<_> = (1..=lengths.len()).map(|i| [i]).collect();
    let nodes: Vec<_> = std::iter::once(0.)
        .chain(lengths.iter().copied())
        .enumerate()
        .map(|(i, len)| Node {
            local: Local::Trs(Transform::from_translation(Vec3::Y * len)),
            children: links.get(i).map_or(&[], |x| x.as_slice()),
        })
        .collect();
    Pose::new(
        &Skeleton::import(&nodes, &[lengths.len()], &[Affine3::IDENTITY])?,
        0,
    )
}
fn model(p: &Pose) -> Result<Vec<Affine3>, AnimationError> {
    let mut m = vec![Affine3::IDENTITY; p.skeleton().rest().len()];
    p.local_to_model(&mut m)?;
    Ok(m)
}
fn close(a: Vec3, b: Vec3) {
    assert!(a.abs_diff_eq(b, 3e-5), "{a:?} vs {b:?}");
}

#[test]
fn pole_selects_the_triangle_and_the_shell_clamps_both_ends() -> Test {
    for sign in [-1., 1.] {
        let mut p = line(&[3., 4.])?;
        two_bone(&mut p, [0, 1, 2], Vec3::Y * 5., Vec3::X * sign)?;
        let m = model(&p)?;
        close(m[1].translation, Vec3::new(2.4 * sign, 1.8, 0.));
        close(m[2].translation, Vec3::Y * 5.);
        two_bone(&mut p, [0, 1, 2], Vec3::X * 0.25, Vec3::X)?;
        close(model(&p)?[2].translation, Vec3::X);
        two_bone(&mut p, [0, 1, 2], -Vec3::X * 10., Vec3::ZERO)?;
        close(model(&p)?[2].translation, -Vec3::X * 7.);
    }
    let mut p = line(&[1., 1.])?;
    two_bone(&mut p, [0, 1, 2], Vec3::ZERO, Vec3::Z)?;
    close(model(&p)?[2].translation, Vec3::ZERO);
    close(model(&p)?[1].translation, Vec3::Z);
    Ok(())
}

#[test]
fn geometric_and_jacobian_reach_and_project() -> Test {
    for method in [Method::Fabrik, Method::Jacobian] {
        for target in [Vec3::X + Vec3::Y, Vec3::Y, -Vec3::Y * 2.] {
            let mut p = line(&[1., 1.])?;
            chain(&mut p, &[0, 1, 2], &[PI; 2], target, method, 64)?;
            let end = model(&p)?[2].translation;
            assert!(
                end.abs_diff_eq(target, 0.05),
                "{method:?} {target:?} got {end:?}"
            );
        }
        let mut p = line(&[1., 1.])?;
        chain(
            &mut p,
            &[0, 1, 2],
            &[0., FRAC_PI_2],
            Vec3::Y + Vec3::X,
            method,
            64,
        )?;
        close(model(&p)?[1].translation, Vec3::Y);
        assert!(
            model(&p)?[2]
                .translation
                .abs_diff_eq(Vec3::Y + Vec3::X, 0.001)
        );
    }
    Ok(())
}

proptest! {
    #[test]
    fn limits_survive_every_pass(x in -5f32..5.,y in -5f32..5.,z in -5f32..5.,caps in prop::array::uniform3(0f32..PI),n in 1u8..=64) {
        for method in [Method::Fabrik,Method::Jacobian]{
            let mut p=line(&[1.,0.75,0.5])?;
            let mut t=p.get(1)?;
            t.rotation=Quat::from_rotation_x(2.);
            p.set(1,t)?;
            chain(&mut p,&[0,1,2,3],&caps,Vec3::new(x,y,z),method,n)?;
            let m=model(&p)?;
            for (i,cap) in caps.iter().enumerate(){
                let q=p.get(i)?.rotation;
                prop_assert!(q.is_normalized());
                prop_assert!(2.*scalar::atan2(q.xyz().length(),q.w.abs())<=*cap+1e-5);
                prop_assert!(((m[i+1].translation-m[i].translation).length()-[1.,0.75,0.5][i]).abs()<1e-5);
            }
        }
    }
}

#[test]
fn aim_distributes_a_capped_turn_look_at_uses_a_point() -> Test {
    let mut p = line(&[1., 1.])?;
    aim(&mut p, &[0, 1], &[1., 3.], Vec3::Y, -Vec3::Y, 1.)?;
    for (i, angle) in [0.25, 0.75].into_iter().enumerate() {
        assert!((p.get(i)?.rotation.angle_between(Quat::IDENTITY) - angle).abs() < 1e-5)
    }
    let target = model(&p)?[2].translation + Vec3::X;
    look_at(&mut p, 2, Vec3::Y, target, PI)?;
    close(model(&p)?[2].transform_vector3(Vec3::Y), Vec3::X);
    Ok(())
}

#[test]
fn invalid_inputs_are_errors() -> Test {
    let mut p = line(&[0., 1.])?;
    assert!(two_bone(&mut p, [0, 1, 2], Vec3::Y, Vec3::X).is_err());
    let mut p = line(&[1., 1.])?;
    assert!(two_bone(&mut p, [0, 1, 2], Vec3::Y, Vec3::splat(f32::NAN)).is_err());
    assert!(two_bone(&mut p, [1, 0, 2], Vec3::Y, Vec3::X).is_err());
    assert!(look_at(&mut p, 0, Vec3::Y, Vec3::ZERO, PI).is_err());
    assert!(aim(&mut p, &[0], &[0.], Vec3::Z, Vec3::X, PI).is_err());
    assert!(chain(&mut p, &[0, 1], &[-1.], Vec3::X, Method::Fabrik, 8).is_err());
    assert!(
        Spring::default()
            .step(&mut p, [0, 1], 1., f32::NAN)
            .is_err()
    );
    let mut t = p.get(0)?;
    t.scale.x = 2.;
    p.set(0, t)?;
    assert!(two_bone(&mut p, [0, 1, 2], Vec3::X, Vec3::Y).is_err());
    Ok(())
}

#[test]
fn spring_follows_the_critical_step_without_stretching() -> Test {
    let mut p = line(&[1.])?;
    let mut spring = Spring::default();
    spring.step(&mut p, [0, 1], 4., 0.)?;
    let mut t = p.get(0)?;
    t.rotation = Quat::from_rotation_z(-FRAC_PI_2);
    for tick in 1..=16 {
        p.set(0, t)?;
        spring.step(&mut p, [0, 1], 4., 0.25)?;
        let u = tick as f32;
        let y = (1. + u) * scalar::exp(-u);
        close(
            model(&p)?[1].translation,
            Vec3::new(1. - y, y, 0.).normalize_or_zero(),
        );
    }
    Ok(())
}

#[test]
fn malformed_nodes_fail_before_instancing_and_a_fault_recovers() -> Test {
    let p = line(&[1., 1.])?;
    let json = r#"{"version":1,"parameters":[{"Vector":[0,0,0]}],"expressions":[{"Input":0}],
    "nodes":["Rest",{"IK":[0,{"LookAt":{"joint":0,"axis":[0,1,0],"target":0,"limit":2}}]}],"root":1}"#;
    for bad in [
        json.replace("0,1,0", "0,0,0"),
        json.replace("joint\":0", "joint\":3"),
        json.replace("limit\":2", "limit\":4"),
        json.replace("target\":0", "target\":7"),
        json.replace("\"Vector\":[0,0,0]", "\"Float\":1"),
    ] {
        assert!(NetworkDef::compile(&bad, p.skeleton(), vec![]).is_err())
    }
    let def = NetworkDef::compile(json, p.skeleton(), vec![])?;
    let mut a = def.instance()?;
    let mut scratch = def.scratch()?;
    for tick in 0..2 {
        a.update(0.1)?;
        close(model(a.pose(&mut scratch)?)?[1].translation, Vec3::Y);
        assert_eq!(a.events().contains(&Event::Fault(1)), tick == 0);
    }
    a.set(0, Value::Vector([1., 0., 0.]))?;
    a.update(0.1)?;
    close(model(a.pose(&mut scratch)?)?[1].translation, Vec3::X);
    Ok(())
}

#[test]
fn second_grip_follows_the_achieved_wrist() -> Test {
    let joint = |translation, children| Node {
        local: Local::Trs(Transform::from_translation(translation)),
        children,
    };
    let nodes = [
        joint(Vec3::ZERO, &[1, 2]),
        joint(Vec3::ZERO, &[3]),
        joint(Vec3::X, &[4]),
        joint(Vec3::Y, &[5]),
        joint(Vec3::Y, &[6]),
        joint(Vec3::Y, &[]),
        joint(Vec3::Y, &[]),
    ];
    let s = Skeleton::import(&nodes, &[5, 6], &[Affine3::IDENTITY; 2])?;
    let def = NetworkDef::compile(
        r#"{
        "version":1,"expressions":[
            {"Const":{"Vector":[0,8,0]}},{"Const":{"Vector":[0,0,1]}},
            {"Const":{"Vector":[0,1,0]}},{"Const":{"Vector":[1,-0.5,0]}}
        ],"nodes":["Rest",{"IK":[0,{"Hand":{
            "joints":[1,3,5],"target":0,"pole":1,"normal":2,
            "second":{"joints":[2,4,6],"pole":1,"offset":3,"normal":1}
        }}]}],"root":1}"#,
        &s,
        vec![],
    )?;
    let mut actor = def.instance()?;
    actor.update(0.1)?;
    let m = model(actor.pose(&mut def.scratch()?)?)?;
    close(m[5].translation, Vec3::Y * 2.);
    close(m[6].translation, Vec3::new(1., 1.5, 0.));
    close(m[6].transform_vector3(Vec3::Y), Vec3::Z);
    Ok(())
}

struct Slope;
impl GroundProbe for Slope {
    fn cast(&self, origin: Vec3, _: f32) -> Option<Hit> {
        Some(Hit {
            point: Vec3::new(origin.x, -0.25, origin.z),
            normal: Vec3::new(0., 4., 3.),
        })
    }
}

#[test]
fn stance_locks_the_world_frame_through_the_seam_and_releases() -> Test {
    use pragma_animation::clip::*;
    let p = line(&[1.9, -1., -1.])?;
    let clip = Clip::import(
        p.skeleton(),
        Source {
            looping: true,
            markers: vec![
                AnimEvent {
                    time: 0.25,
                    track: 2,
                    id: 11,
                },
                AnimEvent {
                    time: 0.75,
                    track: 2,
                    id: 10,
                },
                AnimEvent {
                    time: 1.,
                    track: 3,
                    id: 1,
                },
            ],
            ..Source::default()
        },
    )?;
    let json = r#"{
        "version":1,"parameters":[{"Float":1}],
        "expressions":[{"Input":0},{"Const":{"Vector":[0,0,1]}}],
        "nodes":[{"Clip":{"clip":0,"rate":0,"phase":0.75}},
        {"IK":[0,{"Feet":{"pelvis":0,"legs":[{"joints":[1,2,3],"pole":1,"contact":[0,2,10,11]}],"range":0.5,"travel":0.3}}]}],"root":1}"#;
    assert!(
        NetworkDef::compile(
            &json.replace("10,11", "10,12"),
            p.skeleton(),
            vec![clip.clone()]
        )
        .is_err()
    );
    let def = NetworkDef::compile(json, p.skeleton(), vec![clip])?;
    let mut a = def.instance()?;
    let mut scratch = def.scratch()?;
    for (tick, (dt, x, locked)) in [
        (0., 0., Some(0.)),
        (0.25, 0.2, Some(0.)),
        (0.25, 0.4, None),
        (0.5, 0.5, Some(0.5)),
        (1., 0.6, Some(0.6)),
        (0.125, 0.7, None),
    ]
    .into_iter()
    .enumerate()
    {
        if tick == 5 {
            a.set(0, Value::Float(-1.))?
        }
        let world = Isometry3::from_rotation_translation(Quat::from_rotation_y(x), Vec3::X * x);
        a.set_world(world)?;
        a.update(dt)?;
        for _ in 0..2 {
            let m = model(a.pose_on(&mut scratch, &Slope)?)?;
            let foot = m[3];
            if let Some(expected) = locked {
                close(
                    world.transform_point3(foot.translation),
                    Vec3::new(expected, -0.25, 0.),
                );
                close(
                    world.rotation * foot.transform_vector3(Vec3::Y),
                    Vec3::new(0., 0.8, 0.6),
                );
                if tick <= 1 {
                    close(world.rotation * foot.transform_vector3(Vec3::X), Vec3::X);
                }
                assert!(m[0].translation.y.abs() <= 0.3);
            } else {
                close(foot.translation, Vec3::Y * (-0.1));
            }
        }
        assert!(!a.events().iter().any(|e| matches!(e, Event::Fault(_))));
    }
    Ok(())
}

#[test]
fn spring_memory_is_per_character_and_advances_once_per_tick() -> Test {
    let p = line(&[1.])?;
    let def = NetworkDef::compile(
        r#"{
        "version":1,"parameters":[{"Float":0}],"expressions":[{"Input":0}],
        "nodes":["Rest",{"IK":[0,{"Lean":{"axis":[0,0,1],"angle":0,"joints":[0],"weights":[1]}}]},
        {"IK":[1,{"Spring":{"joints":[0,1],"omega":4}}]}],"root":2
    }"#,
        p.skeleton(),
        vec![],
    )?;
    let mut a = def.instance()?;
    let mut b = def.instance()?;
    let mut scratch = def.scratch()?;
    a.update(0.)?;
    a.pose(&mut scratch)?;
    for actor in [&mut a, &mut b] {
        actor.set(0, Value::Float(-FRAC_PI_2))?;
        actor.update(0.25)?;
    }
    let first = model(a.pose(&mut scratch)?)?[1].translation;
    assert!(first.y > 0.8 && first.x > 0.);
    close(model(b.pose(&mut scratch)?)?[1].translation, Vec3::X);
    close(model(a.pose(&mut scratch)?)?[1].translation, first);
    Ok(())
}

#[test]
fn folded_chain_can_open_along_its_own_axis() -> Test {
    for method in [Method::Fabrik, Method::Jacobian] {
        for distance in [1., -1., 2., -2., 3.] {
            let mut p = line(&[1., -1.])?;
            chain(&mut p, &[0, 1, 2], &[PI; 2], Vec3::Y * distance, method, 64)?;
            let tip = model(&p)?[2].translation;
            assert!(
                tip.abs_diff_eq(Vec3::Y * distance.min(2.), 0.01),
                "{method:?} at {distance} got {tip:?}"
            );
        }
    }
    Ok(())
}

#[test]
fn limits_use_the_local_rest_frame_under_a_rotated_parent() -> Test {
    let parent = Transform {
        translation: Vec3::new(1., 2., 3.),
        rotation: Quat::from_rotation_x(0.7),
        scale: Vec3::splat(2.),
    };
    let rest = Quat::from_rotation_z(1.);
    let nodes = [
        Node {
            local: Local::Fixed(parent.to_affine()),
            children: &[1],
        },
        Node {
            local: Local::Trs(Transform {
                rotation: rest,
                ..Transform::IDENTITY
            }),
            children: &[2],
        },
        Node {
            local: Local::Trs(Transform::from_translation(Vec3::Y)),
            children: &[3],
        },
        Node {
            local: Local::Trs(Transform::from_translation(Vec3::Y)),
            children: &[],
        },
    ];
    let s = Skeleton::import(&nodes, &[3], &[Affine3::IDENTITY])?;
    let target = parent.transform_point3(rest * (Vec3::Y + Vec3::Z));
    for method in [Method::Fabrik, Method::Jacobian] {
        let mut p = Pose::new(&s, 0)?;
        let mut t = p.get(1)?;
        t.rotation = Quat::IDENTITY;
        p.set(1, t)?;
        chain(&mut p, &[1, 2, 3], &[0., FRAC_PI_2], target, method, 64)?;
        let m = model(&p)?;
        close(m[2].translation, parent.transform_point3(rest * Vec3::Y));
        assert!(
            m[3].translation.abs_diff_eq(target, 0.001),
            "{method:?} got {:?}",
            m[3].translation
        );
    }
    let mut p = Pose::new(&s, 0)?;
    two_bone(&mut p, [1, 2, 3], target, parent.rotation * rest * Vec3::Y)?;
    let m = model(&p)?;
    close(m[2].translation, parent.transform_point3(rest * Vec3::Y));
    close(m[3].translation, target);
    Ok(())
}

#[test]
fn missed_probes_do_not_create_contacts_or_move_the_pelvis() -> Test {
    struct Miss;
    impl GroundProbe for Miss {
        fn cast(&self, _: Vec3, _: f32) -> Option<Hit> {
            None
        }
    }
    let mut feet = Feet::default();
    let mut p = line(&[1.9, -1., -1.])?;
    let mut step = |ground: &dyn GroundProbe, stance| -> Result<Vec3, AnimationError> {
        p.reset()?;
        feet.place(
            &mut p,
            ground,
            Isometry3::IDENTITY,
            0,
            &[Leg {
                joints: [1, 2, 3],
                pole: Vec3::Z,
                stance,
            }],
            Placement {
                range: 0.5,
                travel: 0.2,
            },
        )?;
        Ok(model(&p)?[0].translation)
    };
    close(step(&Miss, true)?, Vec3::ZERO);
    close(step(&Slope, true)?, Vec3::Y * (-0.15));
    close(step(&Miss, true)?, Vec3::Y * (-0.15));
    close(step(&Miss, false)?, Vec3::ZERO);
    close(step(&Miss, true)?, Vec3::ZERO);
    Ok(())
}

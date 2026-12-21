//! Rig, contact, compression and crowd invariants.
#![forbid(unsafe_code)]
#![allow(
    clippy::indexing_slicing,
    clippy::arithmetic_side_effects,
    reason = "bounded test fixtures and vector arithmetic"
)]

use Role::*;
use Side::*;
use pragma_animation::{
    AnimationError,
    clip::*,
    core::{math::*, *},
    ik,
    network::*,
    retarget::*,
};
use proptest::prelude::*;
use std::f32::consts::PI;
type Test = Result<(), AnimationError>;

fn row(role: Role, joint: usize) -> Mapping {
    Mapping {
        role,
        joint,
        limit: PI,
        mirror: None,
    }
}
fn limb(a: f32, b: f32) -> Result<Skeleton, AnimationError> {
    let node = |len, children| Node {
        local: Local::Trs(Transform::from_translation(Vec3::Y * len)),
        children,
    };
    Skeleton::import(
        &[node(0., &[1]), node(a, &[2]), node(b, &[])],
        &[2],
        &[Affine3::IDENTITY],
    )
}

#[test]
fn editor_rows_and_mirror_are_reciprocal() -> Test {
    let node = |x, children| Node {
        local: Local::Trs(Transform::from_translation(Vec3::X * x)),
        children,
    };
    let s = Skeleton::import(
        &[node(0., &[1, 2]), node(-1., &[]), node(2., &[])],
        &[1, 2],
        &[Affine3::IDENTITY; 2],
    )?;
    let mut rows = [row(Root, 0), row(Hand(Left), 1), row(Hand(Right), 2)];
    rows[1].mirror = Some(Hand(Right));
    assert!(Rig::new(&s, &rows, Lateral::X).is_err());
    rows[2].mirror = Some(Hand(Left));
    let rig = Rig::new(&s, &rows, Lateral::X)?;
    assert_eq!(rig.check().len(), 3);
    let r = rig.joint(Hand(Right))?;
    assert_eq!(r.model.translation, Vec3::X * 2.);
    assert_eq!(r.mapping.mirror, Some(Hand(Left)));
    assert_eq!(r.mapping.limit, PI);
    for invalid in [
        row(Root, 1),
        row(Head, 0),
        row(Head, 3),
        Mapping {
            limit: f32::NAN,
            ..row(Head, 1)
        },
    ] {
        assert!(Rig::new(&s, &[rows[0], invalid], Lateral::X).is_err());
    }
    let mut p = Pose::new(&s, 1)?;
    let q = Quat::from_rotation_y(0.7);
    let t = Transform {
        rotation: q,
        translation: Vec3::new(-1.5, 1., 0.),
        scale: Vec3::splat(1.2),
    };
    p.set(1, t)?;
    p.set_motion(Isometry3::from_rotation_translation(q, Vec3::X))?;
    p.set_curve(0, 0.3)?;
    rig.mirror(&mut p)?;
    assert_eq!(p.get(2)?.translation, Vec3::new(2.5, 1., 0.));
    assert_eq!(p.get(2)?.rotation, q.conjugate());
    assert_eq!(p.motion().translation, -Vec3::X);
    assert_eq!(p.motion().rotation, q.conjugate());
    rig.mirror(&mut p)?;
    assert_eq!(p.get(1)?, t);
    assert_eq!(p.curves(), &[0.3]);
    Ok(())
}

#[test]
fn different_proportions_and_world_grip_with_rotated_parent() -> Test {
    let chain = [UpperArm(Left), Forearm(Left), Hand(Left)];
    let rows = [row(chain[0], 0), row(chain[1], 1), row(chain[2], 2)];
    let s = limb(1., 1.)?;
    let src = Rig::new(&s, &rows, Lateral::X)?;
    let mut p = Pose::new(&s, 0)?;
    p.set_motion(Isometry3::from_rotation_translation(
        Quat::IDENTITY,
        Vec3::Z,
    ))?;
    p.set(
        1,
        Transform {
            translation: Vec3::Y * 1.1,
            rotation: Quat::from_rotation_x(0.4),
            ..p.get(1)?
        },
    )?;
    for (a, b) in [(0.3, 0.7), (1., 1.), (3., 4.), (4., 2.)] {
        let t = limb(a, b)?;
        let mut out = Pose::new(&t, 0)?;
        let rig = Rig::new(&t, &rows, Lateral::X)?;
        let transfer = Retarget::new(&src, &rig, &chain)?;
        let world =
            Isometry3::from_rotation_translation(Quat::from_rotation_z(1.2), Vec3::new(2., 3., 1.));
        transfer.apply(&p, &mut out, world, &[])?;
        assert_eq!(out.motion().translation, Vec3::Z * ((a + b) / 2.));
        assert!((out.get(1)?.translation.y - 1.1 * a).abs() < 1e-6);
        assert!(out.get(1)?.rotation.abs_diff_eq(p.get(1)?.rotation, 1e-6));
        let point = world.transform_point3(Vec3::Y * ((a + b) * 0.75));
        let contact = Contact {
            chain,
            point,
            pole: Vec3::Z,
            rotation: Some(Quat::IDENTITY),
        };
        let d = transfer.apply(&p, &mut out, world, &[contact])?;
        let tip = ik::model(&out, 2)?;
        assert!(
            d < 1e-5
                && world
                    .transform_point3(tip.translation)
                    .abs_diff_eq(point, 1e-5)
        );
        assert!(((world.rotation * tip.rotation) * Vec3::X).abs_diff_eq(Vec3::X, 1e-5));
        let mut locked = rows;
        locked[0].limit = 0.;
        locked[1].limit = 0.1;
        let limited = Retarget::new(&src, &Rig::new(&t, &locked, Lateral::X)?, &chain)?;
        assert!(limited.apply(&p, &mut out, world, &[contact])? > 0.1);
        assert!(out.get(0)?.rotation.abs_diff_eq(Quat::IDENTITY, 1e-6));
        assert!(out.get(1)?.rotation.angle_between(Quat::IDENTITY) < 0.101);
        assert!(transfer.apply(&out, &mut p, world, &[]).is_err());
    }
    Ok(())
}

fn motion(s: &Skeleton) -> Result<Clip, AnimationError> {
    let times: Vec<_> = (0..=32).map(|i| i as f32 / 32.).collect();
    let track = |node, values| Track {
        node,
        times: times.clone(),
        values,
        interpolation: Interpolation::Linear,
    };
    Clip::import(
        s,
        Source {
            tracks: vec![
                track(
                    0,
                    Values::Translation(times.iter().map(|&t| [t, 0., 0.]).collect()),
                ),
                track(
                    1,
                    Values::Rotation(
                        times
                            .iter()
                            .map(|&t| Quat::from_rotation_z(1.2 * t * t).to_array())
                            .collect(),
                    ),
                ),
                track(
                    1,
                    Values::Translation(times.iter().map(|&t| [t, 1., 0.]).collect()),
                ),
                track(2, Values::Scale(vec![[1.; 3]; 33])),
            ],
            extraction: Extraction::Translation(0),
            looping: true,
            markers: vec![
                AnimEvent {
                    time: 0.25,
                    track: 1,
                    id: 0,
                },
                AnimEvent {
                    time: 0.75,
                    track: 1,
                    id: 1,
                },
            ],
            ..Source::default()
        },
    )
}

#[test]
fn world_space_error_across_knots_loops_and_random_seeks() -> Test {
    let s = limb(1., 4.)?;
    let src = motion(&s)?;
    let tip = Endpoint {
        joint: 2,
        offset: Vec3::Y,
    };
    let (packed, r) = src.compress(&[tip], 0.002)?;
    assert_eq!(r.before, 4 * 33 * 20);
    assert_eq!(r.after, 33 * 20 + (33 + 17) * 12 + 2 * 32);
    assert!(r.bound <= 0.002 && r.measured > 0.);
    assert_eq!(r.samples, 129);
    let mut a = Pose::new(&s, 0)?;
    let mut b = a.clone();
    let mut peak = 0f32;
    for i in 0..=4096 {
        let t = ((i * 2039) % 4097) as f32 / 1024. - 2.;
        src.sample_pose(0., t, &mut a)?;
        packed.sample_pose(0., t, &mut b)?;
        assert_eq!(a.motion(), b.motion());
        let world = Isometry3::from_rotation_translation(
            Quat::from_rotation_x(0.42),
            Vec3::new(3., 2., 1.),
        ) * a.motion();
        let point = |p: &Pose| -> Result<Vec3, AnimationError> {
            let mut model = [Affine3::IDENTITY; 3];
            p.local_to_model(&mut model)?;
            Ok(world.transform_point3(model[2].transform_point3(tip.offset)))
        };
        peak = peak.max((point(&a)? - point(&b)?).length());
    }
    println!("4097 seeks {r:?}, peak {peak}");
    assert!(peak > 0. && peak <= r.bound);
    for tolerance in [0., 1e-8] {
        let (_, exact) = src.compress(&[tip], tolerance)?;
        assert_eq!((exact.after, exact.bound), (r.before, 0.));
    }
    let (_, long) = src.compress(
        &[Endpoint {
            offset: Vec3::Y * 200.,
            ..tip
        }],
        0.002,
    )?;
    assert_eq!(long.after, r.before);
    assert!(src.compress(&[], 0.1).is_err());
    assert!(src.compress(&[tip], f32::NAN).is_err());
    assert!(src.compress(&[Endpoint { joint: 3, ..tip }], 1.).is_err());
    let phase = Stance::new(&packed, 1, 1, 0)?;
    for (t, expected) in [
        (-0.25, true),
        (0., true),
        (0.25, false),
        (1.5, false),
        (3.75, true),
    ] {
        assert_eq!(phase.active(t)?, expected);
    }
    assert!(Stance::new(&packed, 1, 0, 0).is_err());
    assert!(phase.active(f32::NAN).is_err());
    Ok(())
}

#[test]
fn a_discarded_peak_must_force_a_retry() -> Test {
    let s = limb(1., 1.)?;
    let clip = Clip::import(
        &s,
        Source {
            tracks: vec![Track {
                node: 1,
                times: (0..=8).map(|i| i as f32 / 8.).collect(),
                interpolation: Interpolation::Linear,
                values: Values::Translation(
                    (0..=8)
                        .map(|i| [if i == 3 { 1. } else { 0. }, 1., 0.])
                        .collect(),
                ),
            }],
            ..Source::default()
        },
    )?;
    let (packed, stats) = clip.compress(
        &[Endpoint {
            joint: 2,
            offset: Vec3::ZERO,
        }],
        0.001,
    )?;
    assert_eq!(stats.after, 9 * 12 + 32);
    let mut p = Pose::new(&s, 0)?;
    packed.sample_pose(0., 0.375, &mut p)?;
    assert_eq!(p.get(1)?.translation.x, 1.);
    Ok(())
}

struct Empty;
impl ik::GroundProbe for Empty {
    fn cast(&self, _: Vec3, _: f32) -> Option<ik::Hit> {
        None
    }
}

#[test]
fn every_level_changes_playback_and_half_steps_compose() -> Test {
    let s = limb(1., 1.)?;
    let clip = motion(&s)?;
    let main = NetworkDef::compile(
        r#"{"version":1,"expressions":[{"Const":{"Float":1}}],
        "nodes":[{"Clip":{"clip":0,"rate":0}},{"IK":[0,{"Lean":{"joints":[0],"axis":[0,0,1],"weights":[1],"angle":0}}]}],"root":1}"#,
        &s,
        vec![clip],
    )?;
    let cheap = NetworkDef::compile(r#"{"version":1,"nodes":["Rest"],"root":0}"#, &s, vec![])?;
    let mut worker = LodScratch::new(&main, &cheap)?;
    let mut player = LodPlayer::new(&main, &cheap)?;
    let mid = player.step(Lod::Half, 0.125, &mut worker, &Empty)?;
    assert_eq!(mid.motion().translation.x, 0.125);
    assert_eq!(mid.get(1)?.translation.x, 0.125);
    assert!(
        mid.get(0)?
            .rotation
            .abs_diff_eq(Quat::from_rotation_z(0.5), 1e-5)
    );
    assert_eq!(player.events().len(), 1);
    let frozen = player.step(Lod::Frozen, 0.125, &mut worker, &Empty)?;
    assert_eq!(frozen.motion(), Isometry3::IDENTITY);
    assert_eq!(frozen.get(1)?.translation.x, 0.125);
    let end = player.step(Lod::Half, 0.125, &mut worker, &Empty)?;
    assert_eq!(end.get(1)?.translation.x, 0.25);
    assert_eq!(end.motion().translation.x, 0.125);
    assert!(player.events().is_empty());
    let plain = player.step(Lod::Plain, 0.125, &mut worker, &Empty)?;
    assert_eq!(plain.get(0)?.rotation, Quat::IDENTITY);
    assert_eq!(plain.get(1)?.translation.x, 0.375);
    let rest = player.step(Lod::Cheap, 0.125, &mut worker, &Empty)?;
    assert_eq!(rest.get(1)?.translation.x, 0.);
    let full = player.step(Lod::Full, 0.125, &mut worker, &Empty)?;
    assert_eq!(full.get(1)?.translation.x, 0.5);
    assert!(
        full.get(0)?
            .rotation
            .abs_diff_eq(Quat::from_rotation_z(1.), 1e-5)
    );
    Ok(())
}

fn request(id: u64, distance: u32, importance: u32) -> Request {
    Request {
        id,
        distance,
        importance,
        requested: Lod::Full,
        granted: Lod::Full,
    }
}

#[test]
fn budget_ties_and_hysteresis() -> Test {
    let mut budget = Budget::new(4, [8, 5, 3, 1, 0])?;
    let mut actors = [
        request(0, 1, 0),
        request(3, 3, 1),
        request(2, 3, 1),
        request(1, 3, 0),
    ];
    let r = budget.plan(&mut actors, 19)?;
    assert_eq!(
        r,
        Report {
            requested: 32,
            spent: 19,
            degraded: 2
        }
    );
    assert_eq!(
        actors.map(|a| a.granted),
        [Lod::Full, Lod::Plain, Lod::Full, Lod::Frozen]
    );
    assert_eq!(budget.plan(&mut actors, 0)?.spent, 0);
    assert!(actors.iter().all(|a| a.granted == Lod::Frozen));
    actors[1] = actors[0];
    assert!(budget.plan(&mut actors, 32).is_err());
    assert!(Budget::new(4, [8, 3, 3, 1, 0]).is_err());
    let levels = [100, 80, 40, 10];
    assert_eq!(Lod::Full.select(96, 0, levels, 5)?, Lod::Full);
    assert_eq!(Lod::Half.select(104, 0, levels, 5)?, Lod::Half);
    assert_eq!(Lod::Half.select(104, 2, levels, 5)?, Lod::Full);
    assert_eq!(Lod::Full.select(0, 0, levels, 5)?, Lod::Frozen);
    Ok(())
}

proptest! {
    #[test]
    fn budget_is_independent_of_submission_order(rows in prop::collection::vec((0..20u32,0..3u32),1..128),units in 0..1024u64,shift in 0..128usize) {
        let mut a:Vec<_>=rows.iter().enumerate().map(|(i,&(d,p))|request(i as u64,d,p)).collect();
        let mut b=a.clone();
        b.reverse();
        b.rotate_left(shift%a.len());
        let mut budget=Budget::new(a.len(),[8,5,3,1,0])?;
        let x=budget.plan(&mut a,units)?;
        let y=budget.plan(&mut b,units)?;
        prop_assert_eq!(x,y);
        prop_assert!(x.spent<=units);
        prop_assert_eq!(x.spent,a.iter().map(|r|[8u64,5,3,1,0][r.granted as usize]).sum::<u64>());
        for r in b {prop_assert_eq!(r.granted,a[r.id as usize].granted);}
    }
}

#[test]
fn roles_follow_the_other_slot_and_keep_its_rest_rotation() -> Test {
    let s = limb(1., 1.)?;
    let src = Rig::new(
        &s,
        &[row(Pelvis, 0), row(Spine(0), 1), row(Head, 2)],
        Lateral::X,
    )?;
    let q = Quat::from_rotation_z(0.5);
    let node = |children, rotation| Node {
        children,
        local: Local::Trs(Transform {
            translation: Vec3::Y,
            rotation,
            ..Transform::IDENTITY
        }),
    };
    let t = Skeleton::import(
        &[
            node(&[1], Quat::IDENTITY),
            node(&[2], Quat::IDENTITY),
            node(&[3], q),
            node(&[], Quat::IDENTITY),
        ],
        &[3],
        &[Affine3::IDENTITY],
    )?;
    let dst = Rig::new(
        &t,
        &[row(Head, 3), row(Spine(0), 2), row(Pelvis, 1)],
        Lateral::X,
    )?;
    let map = Retarget::new(&src, &dst, &[Pelvis, Spine(0), Head])?;
    let mut a = Pose::new(&s, 1)?;
    let mut b = Pose::new(&t, 1)?;
    let delta = Quat::from_rotation_x(0.7);
    a.set(
        1,
        Transform {
            rotation: delta,
            ..a.get(1)?
        },
    )?;
    a.set_curve(0, 0.2)?;
    map.apply(&a, &mut b, Isometry3::IDENTITY, &[])?;
    assert_eq!(b.get(1)?.rotation, Quat::IDENTITY);
    assert!(b.get(2)?.rotation.abs_diff_eq(q * delta, 1e-6));
    assert_eq!(b.curves(), &[0.2]);
    assert!(Retarget::new(&src, &dst, &[Pelvis, Head]).is_err());
    Ok(())
}

proptest! {
    #[test]
    fn bounds_cover_random_arcs_and_nonuniform_scales(
        angles in prop::collection::vec(-3.2f32..3.2,9),
        t in 0f32..8.,length in 0.1f32..20.
    ){
        let s=limb(1.,length)?;
        let track=|values|Track{node:0,times:(0..9).map(|i|i as f32).collect(),values,interpolation:Interpolation::Linear};
        let raw=Clip::import(&s,Source{tracks:vec![
            track(Values::Rotation(angles.iter().map(|&x|(Quat::from_rotation_x(x)*Quat::from_rotation_y(x*0.2)).to_array()).collect())),
            track(Values::Scale(angles.iter().map(|&x|[0.5,1.5+x*0.2,2.]).collect()))
        ],..Source::default()})?;
        let tip=Endpoint{joint:2,offset:Vec3::X};
        let (packed,r)=raw.compress(&[tip],0.05)?;
        let point=|clip:&Clip|->Result<Vec3,AnimationError>{
            let mut p=Pose::new(&s,0)?;
            clip.sample_pose(0.,t,&mut p)?;
            let mut model=[Affine3::IDENTITY;3];
            p.local_to_model(&mut model)?;
            Ok(model[2].transform_point3(tip.offset))
        };
        let d=(point(&raw)?-point(&packed)?).length();
        prop_assert!(d<=r.bound && r.bound<=0.05,"{d} vs {r:?}");
    }
}

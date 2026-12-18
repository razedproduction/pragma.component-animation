//! Runtime clip invariants and analytic samples.
#![forbid(unsafe_code)]
use pragma_animation::{
    AnimationError,
    clip::*,
    core::{math::*, *},
};

fn skeleton() -> Result<Skeleton, AnimationError> {
    let node = Node {
        local: Local::Trs(Transform::from_scale(Vec3::new(-1., 1., 1.))),
        children: &[],
    };
    Skeleton::import(&[node, node], &[0], &[Affine3::IDENTITY])
}

fn linear() -> Track {
    Track {
        node: 0,
        times: vec![0., 2.],
        interpolation: Interpolation::Linear,
        values: Values::Translation(vec![[0.; 3], [2., 0., 0.]]),
    }
}

fn source(tracks: Vec<Track>) -> Source {
    Source {
        tracks,
        ..Source::default()
    }
}

#[test]
fn step_slerp_and_missing_properties() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let rotation = Track {
        values: Values::Rotation(vec![
            Quat::IDENTITY.to_array(),
            Quat::from_rotation_y(2.).to_array(),
        ]),
        ..linear()
    };
    let step = Track {
        interpolation: Interpolation::Step,
        ..linear()
    };
    let unrelated = Track {
        node: 1,
        times: vec![0., 4.],
        ..linear()
    };
    let clip = Clip::import(&s, source(vec![rotation, step, unrelated]))?;
    assert_eq!(clip.length(), 4.);
    let mut p = Pose::new(&s, 0)?;
    let mut events = Events::new(0)?;
    clip.sample(-1., 0.5, &mut p, &mut events)?;
    let t = p.get(0)?;
    assert_eq!(t.translation, Vec3::ZERO);
    assert_eq!(t.scale.x, -1.);
    assert!(t.rotation.abs_diff_eq(Quat::from_rotation_y(0.5), 1e-5));
    clip.sample(0.5, 2., &mut p, &mut events)?;
    assert_eq!(p.get(0)?.translation.x, 2.);
    clip.sample(2., 10., &mut p, &mut events)?;
    assert_eq!(p.get(0)?.translation.x, 2.);
    Ok(())
}

#[test]
fn cubic_tangents_are_per_second_and_only_values_are_unit() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let mode = Interpolation::CubicSpline;
    let translation = Track {
        interpolation: mode,
        values: Values::Translation(vec![[0.; 3], [0.; 3], [4.; 3], [0.; 3], [2.; 3], [0.; 3]]),
        ..linear()
    };
    let mut keys = vec![[0.; 4]; 6];
    keys[1] = Quat::IDENTITY.to_array();
    keys[4] = [0., 1., 0., 0.];
    let rotation = Track {
        interpolation: mode,
        values: Values::Rotation(keys),
        ..linear()
    };
    let curve = Curve {
        id: 42,
        times: vec![0., 2.],
        interpolation: mode,
        values: vec![0., 0., 0., 4., 2., 0.],
    };
    let clip = Clip::import(
        &s,
        Source {
            curves: vec![curve],
            ..source(vec![translation, rotation])
        },
    )?;
    let mut p = Pose::new(&s, 1)?;
    clip.sample(0., 1., &mut p, &mut Events::new(0)?)?;
    assert_eq!(clip.curve(42), Some(0));
    assert_eq!(p.curves(), &[0.]);
    assert_eq!(p.get(0)?.translation, Vec3::splat(2.));
    assert!(
        p.get(0)?
            .rotation
            .abs_diff_eq(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2), 1e-5)
    );
    Ok(())
}

#[test]
fn rigid_cycles_turn_the_next_displacement_and_reverse_it() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let turn = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
    let rotation = Track {
        values: Values::Rotation(vec![Quat::IDENTITY.to_array(), turn.to_array()]),
        ..linear()
    };
    let clip = Clip::import(
        &s,
        Source {
            looping: true,
            extraction: Extraction::TranslationYaw(0),
            ..source(vec![linear(), rotation])
        },
    )?;
    let mut p = Pose::new(&s, 0)?;
    let mut events = Events::new(0)?;
    clip.sample(0., 4., &mut p, &mut events)?;
    let forward = p.motion();
    assert!(
        forward
            .translation
            .abs_diff_eq(Vec3::new(2., 0., -2.), 1e-5)
    );
    clip.sample(4., 0., &mut p, &mut events)?;
    assert!(p.motion().abs_diff_eq(forward.inverse(), 1e-5));
    clip.sample(1.75, 2.25, &mut p, &mut events)?;
    assert!(p.get(0)?.translation.abs_diff_eq(Vec3::ZERO, 1e-5));
    assert!(p.get(0)?.rotation.abs_diff_eq(Quat::IDENTITY, 1e-5));
    Ok(())
}

#[test]
fn extraction_leaves_initial_offset_and_unselected_rotation() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let tilt = Quat::from_rotation_x(0.6);
    let rotation = Track {
        values: Values::Rotation(vec![Quat::IDENTITY.to_array(), tilt.to_array()]),
        ..linear()
    };
    let translation = Track {
        values: Values::Translation(vec![[3., 0., 0.], [5., 0., 0.]]),
        ..linear()
    };
    let mut p = Pose::new(&s, 0)?;
    for extraction in [
        Extraction::TranslationYaw(0),
        Extraction::Translation(0),
        Extraction::Rigid(0),
    ] {
        let clip = Clip::import(
            &s,
            Source {
                extraction,
                ..source(vec![translation.clone(), rotation.clone()])
            },
        )?;
        clip.sample(1., 3., &mut p, &mut Events::new(0)?)?;
        assert!(
            p.get(0)?
                .translation
                .abs_diff_eq(Vec3::new(3., 0., 0.), 1e-5)
        );
        assert_eq!(p.motion().translation.x, 1.);
        let expected = if matches!(extraction, Extraction::Rigid(_)) {
            Quat::IDENTITY
        } else {
            tilt
        };
        assert!(p.get(0)?.rotation.abs_diff_eq(expected, 1e-5));
    }
    Ok(())
}

#[test]
fn marker_boundaries_reverse_order_and_overflow() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let event = |time, id| AnimEvent { time, track: 7, id };
    let clip = Clip::import(
        &s,
        Source {
            looping: true,
            markers: vec![event(1., 2), event(0., 1), event(1., 3), event(2., 4)],
            ..source(vec![linear()])
        },
    )?;
    let mut events = Events::new(3)?;
    let mut p = Pose::new(&s, 0)?;
    clip.sample(0., 1., &mut p, &mut events)?;
    clip.sample(1., 2., &mut p, &mut events)?;
    assert_eq!(events.items(), &[event(1., 2), event(1., 3), event(2., 4)]);
    assert_eq!(events.dropped(), 1);
    events.clear();
    clip.sample(2., 1., &mut p, &mut events)?;
    assert_eq!(events.items(), &[event(1., 3), event(1., 2)]);
    events.clear();
    clip.sample(1., 0., &mut p, &mut events)?;
    assert_eq!(events.items(), &[event(0., 1), event(2., 4)]);
    events.clear();
    clip.sample(-0.25, 4.25, &mut p, &mut events)?;
    assert_eq!(events.dropped(), 7);
    clip.sample(4.25, 4.25, &mut p, &mut events)?;
    assert_eq!(events.dropped(), 7);
    Ok(())
}

#[test]
fn malformed_tracks_and_excessive_intervals_are_errors() -> Result<(), AnimationError> {
    let s = skeleton()?;
    for track in [
        Track {
            node: 2,
            ..linear()
        },
        Track {
            times: vec![0., 0.],
            ..linear()
        },
        Track {
            times: vec![-1., 2.],
            ..linear()
        },
        Track {
            times: vec![0., f32::NAN],
            ..linear()
        },
        Track {
            values: Values::Rotation(vec![[0.; 4]; 2]),
            ..linear()
        },
        Track {
            values: Values::Scale(vec![[f32::INFINITY; 3]; 2]),
            ..linear()
        },
        Track {
            interpolation: Interpolation::CubicSpline,
            ..linear()
        },
    ] {
        assert!(Clip::import(&s, source(vec![track])).is_err());
    }
    assert!(Clip::import(&s, source(vec![linear(), linear()])).is_err());
    let clip = Clip::import(
        &s,
        Source {
            looping: true,
            ..source(vec![linear()])
        },
    )?;
    let mut p = Pose::new(&s, 0)?;
    for t in [f32::NAN, f32::INFINITY, 2050., f32::MAX] {
        assert!(clip.sample(0., t, &mut p, &mut Events::new(1)?).is_err());
    }
    Ok(())
}

#[test]
fn baked_layer_recovers_the_absolute_clip_from_its_reference() -> Result<(), AnimationError> {
    let s = skeleton()?;
    let mut reference = Pose::new(&s, 1)?;
    reference.set(
        0,
        Transform {
            translation: Vec3::Y,
            rotation: Quat::from_rotation_x(0.7),
            scale: Vec3::splat(2.),
        },
    )?;
    reference.set_curve(0, 3.)?;
    let rotation = Track {
        interpolation: Interpolation::CubicSpline,
        values: Values::Rotation(vec![
            [0.; 4],
            Quat::IDENTITY.to_array(),
            [0., 2., 0., 0.],
            [0.; 4],
            Quat::from_rotation_y(1.).to_array(),
            [0.; 4],
        ]),
        ..linear()
    };
    let curve = Curve {
        id: 1,
        times: vec![0., 2.],
        values: vec![0., 4.],
        interpolation: Interpolation::Linear,
    };
    let clip = Clip::import(
        &s,
        Source {
            curves: vec![curve],
            ..source(vec![linear(), rotation])
        },
    )?;
    let layer = clip.clone().into_additive(&reference)?;
    let mut delta = Delta::new(&reference, &reference)?;
    let mut direct = Pose::new(&s, 1)?;
    let mut composed = Pose::new(&s, 1)?;
    let mut events = Events::new(0)?;
    for t in [0., 0.5, 1., 2.] {
        clip.sample(0., t, &mut direct, &mut events)?;
        layer.sample(0., t, &mut delta, &mut events)?;
        composed.additive(&reference, &delta, 1., None)?;
        assert!(direct.get(0)?.abs_diff_eq(composed.get(0)?, 1e-5));
        assert_eq!(direct.curves(), composed.curves());
    }
    Ok(())
}

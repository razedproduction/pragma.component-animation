//! A small synthetic chain shared by the replay and throughput runs.
use pragma_animation::{
    AnimationError,
    clip::*,
    core::{math::*, *},
};

pub fn fixture(n: usize) -> Result<(Skeleton, Clip, Clip), AnimationError> {
    let children: Vec<_> = (1..n).map(|i| [i]).collect();
    let nodes: Vec<_> = (0..n)
        .map(|i| Node {
            local: Local::Trs(if i == 0 {
                Transform::IDENTITY
            } else {
                Transform::from_translation(Vec3::Y)
            }),
            children: children.get(i).map_or(&[], |c| c.as_slice()),
        })
        .collect();
    let skeleton = Skeleton::import(&nodes, &[n.saturating_sub(1)], &[Affine3::IDENTITY])?;
    let make = |speed: f32| {
        let mut tracks = vec![Track {
            node: 0,
            times: vec![0., 1.],
            interpolation: Interpolation::Linear,
            values: Values::Translation(vec![[0.; 3], [0., 0., -speed]]),
        }];
        for node in 1..n {
            let turn = Quat::from_rotation_x(speed * 0.1 * (node % 5) as f32);
            tracks.push(Track {
                node,
                times: vec![0., 0.5, 1.],
                interpolation: Interpolation::Linear,
                values: Values::Rotation(vec![
                    Quat::IDENTITY.to_array(),
                    turn.to_array(),
                    Quat::IDENTITY.to_array(),
                ]),
            });
        }
        Clip::import(
            &skeleton,
            Source {
                tracks,
                looping: true,
                extraction: Extraction::TranslationYaw(0),
                curves: vec![Curve {
                    id: 1,
                    times: vec![0., 0.5, 1.],
                    values: vec![0., speed, 0.],
                    interpolation: Interpolation::Linear,
                }],
                markers: vec![
                    AnimEvent {
                        time: 0.25,
                        track: 1,
                        id: 1,
                    },
                    AnimEvent {
                        time: 0.75,
                        track: 1,
                        id: 2,
                    },
                ],
            },
        )
    };
    let walk = make(1.)?;
    let run = make(3.)?;
    Ok((skeleton, walk, run))
}

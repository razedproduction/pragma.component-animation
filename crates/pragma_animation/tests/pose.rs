//! Skin binding, coordinate spaces and pose arithmetic.
#![forbid(unsafe_code)]
use pragma_animation::{
    AnimationError,
    core::{math::*, *},
};

fn node(children: &[usize]) -> Node<'_> {
    Node {
        children,
        local: Local::Trs(Transform::IDENTITY),
    }
}

#[test]
fn palette_is_independent_of_topology_and_fixed_nodes_preserve_shear() -> Result<(), AnimationError>
{
    let shear = Affine3::from_mat3(Mat3::from_cols(Vec3::X, Vec3::new(0.5, 1., 0.), Vec3::Z));
    let fixed = Node {
        children: &[0],
        local: Local::Fixed(shear),
    };
    let bind = Affine3::from_translation(Vec3::Z);
    let s = Skeleton::import(
        &[node(&[]), node(&[]), node(&[3]), fixed],
        &[0, 2],
        &[bind, Affine3::IDENTITY],
    )?;
    assert_eq!(s.joint(1)?, None);
    assert_eq!(s.joint(0)?, Some(2));
    assert_eq!(s.parents(), &[None, Some(0), Some(1)]);
    assert_eq!(s.palette()[0].joint, 2);
    assert_eq!(s.palette()[0].inverse_bind, bind);
    let mut p = Pose::new(&s, 0)?;
    assert!(p.set(1, Transform::IDENTITY).is_err());
    p.set(0, Transform::from_scale(Vec3::new(-2., 3., 1.)))?;
    p.set(
        2,
        Transform::from_rotation_translation(Quat::from_rotation_y(0.3), Vec3::Y),
    )?;
    let mut model = [Affine3::IDENTITY; 3];
    p.local_to_model(&mut model)?;
    assert_eq!(model[2].translation, Vec3::new(-1., 3., 0.));
    p.reset()?;
    p.model_to_local(&model)?;
    let mut copy = [Affine3::IDENTITY; 3];
    p.local_to_model(&mut copy)?;
    for (x, y) in model.into_iter().zip(copy) {
        assert!(x.abs_diff_eq(y, 1e-5));
    }
    model[1] = Affine3::IDENTITY;
    assert!(p.model_to_local(&model).is_err());
    assert!(p.local_to_model(&mut []).is_err());
    Ok(())
}

#[test]
fn invalid_forests_and_palettes_fail_before_sampling() {
    let import = |nodes: &[Node<'_>]| Skeleton::import(nodes, &[0], &[Affine3::IDENTITY]);
    assert!(import(&[node(&[1]), node(&[0])]).is_err());
    assert!(import(&[node(&[1]), node(&[]), node(&[1])]).is_err());
    assert!(import(&[node(&[1])]).is_err());
    assert!(import(&vec![node(&[]); 65537]).is_err());
    assert!(Skeleton::import(&[node(&[])], &[0, 0], &[Affine3::IDENTITY; 2]).is_err());
    assert!(Skeleton::import(&[node(&[])], &[0], &[]).is_err());
}

fn pair() -> Result<Skeleton, AnimationError> {
    Skeleton::import(&[node(&[1]), node(&[])], &[1], &[Affine3::IDENTITY])
}

#[test]
fn scratch_is_bounded_and_layout_checked() -> Result<(), AnimationError> {
    let s = pair()?;
    let mut pool = PosePool::new(&s, 1, 2)?;
    assert!(matches!(pool.batch::<3>(), Err(AnimationError::Exhausted)));
    pool.batch::<1>()?[0].set_curve(0, 7.)?;
    let [a, b] = pool.batch()?;
    assert_eq!(a.curves(), &[7.]);
    let other = Pose::new(&pair()?, 1)?;
    assert!(b.blend(a, &other, 0.5, None).is_err());
    assert!(b.weighted(&[(a, 0.)]).is_err());
    assert!(b.weighted(&[(a, -1.)]).is_err());
    assert!(Mask::new(&s, &[0., f32::NAN]).is_err());
    assert!(a.set_curve(0, f32::INFINITY).is_err());
    assert!(a.set(2, Transform::IDENTITY).is_err());
    assert!(Pose::new(&s, 1025).is_err());
    Ok(())
}

#[test]
fn masks_deltas_and_weighted_lists_preserve_pose_payloads() -> Result<(), AnimationError> {
    let s = pair()?;
    let mut pool = PosePool::new(&s, 1, 4)?;
    let [a, b, c, out] = pool.batch()?;
    let target = Transform {
        translation: Vec3::new(4., 0., 0.),
        scale: Vec3::splat(2.),
        rotation: Quat::from_rotation_z(1.),
    };
    b.set(0, target)?;
    b.set(1, target)?;
    b.set_curve(0, 4.)?;
    b.set_motion(target.rigid_part())?;
    let mask = Mask::new(&s, &[0., 0.5])?;
    out.blend(a, b, 0.5, Some(&mask))?;
    assert_eq!(out.get(0)?, Transform::IDENTITY);
    assert_eq!(out.get(1)?.translation, Vec3::X);
    assert_eq!(out.curves(), &[2.]);
    assert_eq!(out.motion().translation.x, 2.);
    let delta = Delta::new(a, b)?;
    c.set(1, Transform::from_translation(Vec3::Y))?;
    out.additive(c, &delta, 1., Some(&mask))?;
    assert_eq!(out.get(1)?.translation, Vec3::new(2., 1., 0.));
    assert_eq!(out.get(1)?.scale, Vec3::splat(1.5));
    assert!(
        out.get(1)?
            .rotation
            .abs_diff_eq(Quat::from_rotation_z(0.5), 1e-5)
    );
    assert_eq!(out.motion().translation.x, 4.);
    c.set(
        1,
        Transform::from_rotation(Quat::from_array(target.rotation.to_array().map(|x| -x))),
    )?;
    out.weighted(&[(a, 0.), (b, 1.), (c, 3.)])?;
    assert!(out.get(1)?.rotation.abs_diff_eq(target.rotation, 1e-5));
    assert_eq!(out.get(1)?.translation, Vec3::X);
    assert_eq!(out.curves(), &[1.]);
    assert_eq!(out.motion().translation.x, 1.);
    Ok(())
}

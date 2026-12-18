use crate::{AnimationError::*, Local, Result, Skeleton, math::*, skeleton::validate};

/// Local transforms in separate arrays, with the curves and motion of the same sample.
#[derive(Clone, Debug)]
pub struct Pose {
    pub(crate) skeleton: Skeleton,
    translations: Vec<Vec3>,
    rotations: Vec<Quat>,
    scales: Vec<Vec3>,
    pub(crate) curves: Vec<f32>,
    pub(crate) motion: Isometry3,
}

impl Pose {
    /// Allocate once, at rest. Each pose has at most 1024 curve slots.
    pub fn new(skeleton: &Skeleton, curves: usize) -> Result<Self> {
        if curves > 1024 {
            return Err(Limit("curves"));
        }
        let n = skeleton.rest().len();
        let mut pose = Self {
            skeleton: skeleton.clone(),
            translations: vec![Vec3::ZERO; n],
            rotations: vec![Quat::IDENTITY; n],
            scales: vec![Vec3::ONE; n],
            curves: vec![0.; curves],
            motion: Isometry3::IDENTITY,
        };
        pose.reset()?;
        Ok(pose)
    }
    /// Reset to rest, clearing motion and curves.
    pub fn reset(&mut self) -> Result<()> {
        for (i, &local) in self.skeleton.rest().iter().enumerate() {
            if let Local::Trs(t) = local {
                *self.translations.get_mut(i).ok_or(Layout)? = t.translation;
                *self.rotations.get_mut(i).ok_or(Layout)? = t.rotation;
                *self.scales.get_mut(i).ok_or(Layout)? = t.scale;
            }
        }
        self.curves.fill(0.);
        self.motion = Isometry3::IDENTITY;
        Ok(())
    }
    /// Copy a compatible pose without replacing the destination buffers.
    pub fn copy_from(&mut self, other: &Self) -> Result<()> {
        if !self.skeleton.same(&other.skeleton) || self.curves.len() != other.curves.len() {
            return Err(Layout);
        }
        self.copy_channels(other);
        Ok(())
    }

    pub(crate) fn copy_channels(&mut self, other: &Self) {
        self.translations.copy_from_slice(&other.translations);
        self.rotations.copy_from_slice(&other.rotations);
        self.scales.copy_from_slice(&other.scales);
        self.curves.copy_from_slice(&other.curves);
        self.motion = other.motion;
    }

    /// Skeleton shared by all compatible poses.
    pub fn skeleton(&self) -> &Skeleton {
        &self.skeleton
    }
    /// Read an animatable joint. For a fixed slot use the matrix in [Skeleton::rest].
    pub fn get(&self, i: usize) -> Result<Transform> {
        self.check(i)?;
        Ok(Transform {
            translation: *self.translations.get(i).ok_or(Layout)?,
            rotation: *self.rotations.get(i).ok_or(Layout)?,
            scale: *self.scales.get(i).ok_or(Layout)?,
        })
    }
    fn check(&self, i: usize) -> Result<()> {
        match self.skeleton.rest().get(i) {
            Some(Local::Trs(_)) => Ok(()),
            _ => Err(Invalid("TRS slot")),
        }
    }
    /// Replace an animatable local transform.
    pub fn set(&mut self, i: usize, t: Transform) -> Result<()> {
        self.check(i)?;
        validate(Local::Trs(t))?;
        *self.translations.get_mut(i).ok_or(Layout)? = t.translation;
        *self.rotations.get_mut(i).ok_or(Layout)? = t.rotation;
        *self.scales.get_mut(i).ok_or(Layout)? = t.scale;
        Ok(())
    }
    /// Float values in clip curve order.
    pub fn curves(&self) -> &[f32] {
        &self.curves
    }
    /// Write one finite curve value.
    pub fn set_curve(&mut self, i: usize, v: f32) -> Result<()> {
        if !v.is_finite() {
            return Err(Invalid("curve"));
        }
        *self.curves.get_mut(i).ok_or(Layout)? = v;
        Ok(())
    }
    /// Rigid displacement since the previous sample, in character space.
    pub fn motion(&self) -> Isometry3 {
        self.motion
    }
    /// Set a finite displacement with a unit rotation.
    pub fn set_motion(&mut self, motion: Isometry3) -> Result<()> {
        if !motion.is_finite() || !motion.rotation.is_normalized() {
            return Err(Invalid("root motion"));
        }
        self.motion = motion;
        Ok(())
    }
    /// Compose exact affine matrices, retaining shear under nonuniform scales.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point pragma_math operators"
    )]
    pub fn local_to_model(&self, out: &mut [Affine3]) -> Result<()> {
        if out.len() != self.skeleton.rest().len() {
            return Err(Layout);
        }
        for (i, (&local, &parent)) in self
            .skeleton
            .rest()
            .iter()
            .zip(self.skeleton.parents())
            .enumerate()
        {
            let matrix = match local {
                Local::Trs(_) => self.get(i)?.to_affine(),
                Local::Fixed(m) => m,
            };
            let model = parent_matrix(out, parent)? * matrix;
            if !model.is_finite() {
                return Err(Invalid("model matrix"));
            }
            *out.get_mut(i).ok_or(Layout)? = model;
        }
        Ok(())
    }
    /// Recover local TRS from a model pose. Reject singular parents, local shear
    /// and edits to fixed nodes. Reflections can have several equivalent TRS forms.
    #[expect(
        clippy::arithmetic_side_effects,
        reason = "floating-point pragma_math operators"
    )]
    pub fn model_to_local(&mut self, model: &[Affine3]) -> Result<()> {
        if model.len() != self.skeleton.rest().len() {
            return Err(Layout);
        }
        for (i, &m) in model.iter().enumerate() {
            let parent = *self.skeleton.parents().get(i).ok_or(Layout)?;
            let local = parent_matrix(model, parent)?
                .try_inverse()
                .ok_or(Invalid("singular parent"))?
                * m;
            match self.skeleton.rest().get(i).ok_or(Layout)? {
                Local::Fixed(f) if f.abs_diff_eq(local, 1e-4) => (),
                Local::Fixed(_) => return Err(Invalid("fixed node")),
                Local::Trs(_) => {
                    let t = Transform::try_from_affine(local).ok_or(Invalid("singular local"))?;
                    if !t.to_affine().abs_diff_eq(local, 1e-4) {
                        return Err(Invalid("local shear"));
                    }
                    self.set(i, t)?;
                }
            }
        }
        Ok(())
    }
}

fn parent_matrix(model: &[Affine3], parent: Option<usize>) -> Result<Affine3> {
    match parent {
        Some(p) => model.get(p).copied().ok_or(Layout),
        None => Ok(Affine3::IDENTITY),
    }
}

/// Scratch storage owned by one worker. Borrowing a batch keeps its poses disjoint.
#[derive(Debug)]
pub struct PosePool(Vec<Pose>);

impl PosePool {
    /// Reserve up to 256 buffers before the first frame.
    pub fn new(skeleton: &Skeleton, curves: usize, count: usize) -> Result<Self> {
        if count == 0 || count > 256 {
            return Err(Limit("pose buffers"));
        }
        Ok(Self(vec![Pose::new(skeleton, curves)?; count]))
    }
    /// Borrow the pool for a dynamically sized evaluation order.
    pub fn slots(&mut self) -> &mut [Pose] {
        &mut self.0
    }

    /// Borrow the first N slots until the batch goes out of scope. Slots keep their contents.
    pub fn batch<const N: usize>(&mut self) -> Result<&mut [Pose; N]> {
        self.0.first_chunk_mut().ok_or(Exhausted)
    }
}

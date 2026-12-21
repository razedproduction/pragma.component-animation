use crate::{AnimationError::*, Result, math::*};
use std::sync::Arc;

/// One neutral scene node. Children are document indices.
#[derive(Clone, Copy, Debug)]
pub struct Node<'a> {
    /// The local rest transform.
    pub local: Local,
    /// Outgoing edges in the scene forest.
    pub children: &'a [usize],
}

/// A matrix-only node keeps its exact affine transform, including shear.
#[derive(Clone, Copy, Debug)]
pub enum Local {
    /// An animatable node with signed scales.
    Trs(Transform),
    /// A constant ancestor or joint.
    Fixed(Affine3),
}

/// One entry in vertex palette order.
#[derive(Clone, Copy, Debug)]
pub struct Binding {
    /// Index in the pose.
    pub joint: usize,
    /// Inverse bind transform for this palette slot.
    pub inverse_bind: Affine3,
}

#[derive(Debug)]
struct Data {
    parents: Vec<Option<usize>>,
    rest: Vec<Local>,
    remap: Vec<Option<usize>>,
    palette: Vec<Binding>,
}

/// A skin and all its ancestors, in parent-first order.
#[derive(Clone, Debug)]
pub struct Skeleton(Arc<Data>);

impl Skeleton {
    /// Import a forest of at most 65 536 nodes and a nonempty skin of at most 4096
    /// joints including ancestors. Each node has at most one parent.
    pub fn import(nodes: &[Node<'_>], joints: &[usize], inverse: &[Affine3]) -> Result<Self> {
        if nodes.len() > 65536 || joints.len() > 4096 {
            return Err(Limit("skin"));
        }
        if joints.is_empty() || joints.len() != inverse.len() {
            return Err(Invalid("palette"));
        }
        let mut parents = vec![None; nodes.len()];
        for (i, node) in nodes.iter().enumerate() {
            validate(node.local)?;
            for &child in node.children {
                if parents
                    .get_mut(child)
                    .ok_or(Invalid("child"))?
                    .replace(i)
                    .is_some()
                {
                    return Err(Invalid("multiple parents"));
                }
            }
        }
        let mut order: Vec<_> = parents
            .iter()
            .enumerate()
            .filter_map(|(i, p)| p.is_none().then_some(i))
            .collect();
        for cursor in 0..nodes.len() {
            let i = *order.get(cursor).ok_or(Invalid("cycle"))?;
            order.extend_from_slice(nodes.get(i).ok_or(Invalid("node"))?.children);
        }
        let mut keep = vec![false; nodes.len()];
        for &i in joints {
            let slot = keep.get_mut(i).ok_or(Invalid("joint"))?;
            if *slot {
                return Err(Invalid("duplicate joint"));
            }
            *slot = true;
        }
        for &i in order.iter().rev() {
            if !*keep.get(i).ok_or(Layout)? {
                continue;
            }
            if let Some(p) = parents.get(i).copied().flatten() {
                *keep.get_mut(p).ok_or(Layout)? = true;
            }
        }
        let mut data = Data {
            parents: vec![],
            rest: vec![],
            remap: vec![None; nodes.len()],
            palette: vec![],
        };
        for i in order {
            if !*keep.get(i).ok_or(Layout)? {
                continue;
            }
            if data.rest.len() >= 4096 {
                return Err(Limit("ancestors"));
            }
            let parent = parents
                .get(i)
                .copied()
                .flatten()
                .and_then(|p| data.remap.get(p).copied().flatten());
            *data.remap.get_mut(i).ok_or(Layout)? = Some(data.rest.len());
            data.parents.push(parent);
            data.rest.push(nodes.get(i).ok_or(Layout)?.local);
        }
        for (&i, &inverse_bind) in joints.iter().zip(inverse) {
            if !inverse_bind.is_finite() {
                return Err(Invalid("inverse bind matrix"));
            }
            data.palette.push(Binding {
                joint: data.remap.get(i).copied().flatten().ok_or(Layout)?,
                inverse_bind,
            });
        }
        Ok(Self(Arc::new(data)))
    }

    /// The original skin order, for building skinning matrices.
    pub fn palette(&self) -> &[Binding] {
        &self.0.palette
    }
    /// Map a document node to a pose slot. Unrelated nodes have no slot.
    pub fn joint(&self, node: usize) -> Result<Option<usize>> {
        self.0
            .remap
            .get(node)
            .copied()
            .ok_or(Invalid("track target"))
    }
    /// The local rest transforms, one per pose slot.
    pub fn rest(&self) -> &[Local] {
        &self.0.rest
    }
    /// Parent slots in pose order. A root has no parent.
    pub fn parents(&self) -> &[Option<usize>] {
        &self.0.parents
    }
    /// Whether both handles refer to the same import.
    pub fn same(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

pub(crate) fn validate(local: Local) -> Result<()> {
    match local {
        Local::Trs(t) if t.is_finite() && t.rotation.is_normalized() => Ok(()),
        Local::Fixed(m) if m.is_finite() => Ok(()),
        _ => Err(Invalid("local transform")),
    }
}

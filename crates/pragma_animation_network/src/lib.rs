//! Choreographic Networks. Compile the JSON asset once with [NetworkDef::compile].
//! Each character owns a [NetworkInstance]. A worker reuses one [Scratch] for its poses.
//!
//! ```
//! use pragma_animation_network::{NetworkDef, Value};
//! use pragma_animation_core::{Local, Node, Skeleton, math::*};
//! let root = Node { local: Local::Trs(Transform::IDENTITY), children: &[] };
//! let rig = Skeleton::import(&[root], &[0], &[Affine3::IDENTITY])?;
//! let def = NetworkDef::compile(r#"{
//!   "version":1, "parameters":[{"Float":0.0}], "expressions":[{"Input":0}],
//!   "nodes":["Rest",{"Blend":[0,0,0]}], "root":1
//! }"#, &rig, vec![])?;
//! let mut actor = def.instance()?;
//! let mut scratch = def.scratch()?;
//! actor.set(0, Value::Float(0.5))?;
//! actor.update(1.0 / 60.0)?;
//! let pose = actor.pose(&mut scratch)?;
//! assert_eq!(pose.get(0)?.translation, Vec3::ZERO);
//! # Ok::<(), pragma_animation_core::AnimationError>(())
//! ```
#![forbid(unsafe_code)]

use pragma_animation_clip::{AnimEvent, Clip, Events};
use pragma_animation_core::{
    AnimationError::{self, *},
    Delta, Mask, Pose, PosePool, Skeleton,
    math::scalar,
};
use serde::Deserialize;
use std::sync::Arc;

mod compile;
mod crowd;
mod lod;
pub use lod::*;
mod expression;
mod playback;
mod procedural;
mod space;
pub use crowd::*;
use expression::Expr;
pub use expression::Value;
pub use playback::{Event, NetworkInstance, Scratch};
use pragma_animation_ik as ik;
use procedural::{Memory, Op};
use space::Triangle;

type Result<T> = std::result::Result<T, AnimationError>;
fn at<T>(xs: &[T], i: usize) -> Result<&T> {
    xs.get(i).ok_or(Invalid("network slot"))
}
fn slot<T>(xs: &mut [T], i: usize) -> Result<&mut T> {
    xs.get_mut(i).ok_or(Layout)
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Asset {
    version: u32,
    #[serde(default)]
    parameters: Vec<Value>,
    #[serde(default)]
    expressions: Vec<Expr>,
    #[serde(default)]
    groups: Vec<Group>,
    #[serde(default)]
    masks: Vec<Vec<f32>>,
    nodes: Vec<Node>,
    root: usize,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Group {
    leader: usize,
    track: u32,
    rate: usize,
    #[serde(default)]
    phase: f32,
    #[serde(skip)]
    marks: Vec<AnimEvent>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
enum Node {
    Rest,
    Clip {
        clip: usize,
        rate: usize,
        #[serde(default)]
        phase: f32,
    },
    Sync {
        clip: usize,
        group: usize,
        #[serde(skip)]
        marks: Vec<AnimEvent>,
    },
    IK(usize, Box<Op>),
    Blend(usize, usize, usize),
    Weighted(Vec<(usize, usize)>),
    Space1(usize, Vec<(f32, usize)>),
    Space2(usize, usize, Vec<Triangle>),
    Layers(usize, Vec<Layer>),
    Machine {
        initial: usize,
        states: Vec<usize>,
        transitions: Vec<Edge>,
    },
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Layer {
    pose: usize,
    weight: usize,
    mask: Option<usize>,
    reference: Option<usize>,
}
#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Edge {
    #[serde(default)]
    frozen: bool,
    after: Option<f32>,
    marker: Option<(usize, u32, u32)>,
    from: Option<usize>,
    to: usize,
    when: usize,
    #[serde(default)]
    priority: i32,
    duration: Duration,
}
#[derive(Debug, Deserialize, Clone, Copy)]
enum Duration {
    Seconds(f32),
    Events(usize, f32),
}

/// Immutable code and bound clips. Slot numbers in events refer to the source document.
#[derive(Debug)]
pub struct NetworkDef {
    skeleton: Skeleton,
    curves: usize,
    clips: Vec<Clip>,
    masks: Vec<Mask>,
    asset: Asset,
    order: Vec<usize>,
    slots: Vec<usize>,
    program: Vec<usize>,
    defaults: Vec<Value>,
    live_groups: Vec<bool>,
    history: Vec<Option<usize>>,
    snapshots: usize,
    memory: Vec<Option<usize>>,
    histories: usize,
    contacts: Vec<Vec<procedural::Contact>>,
}

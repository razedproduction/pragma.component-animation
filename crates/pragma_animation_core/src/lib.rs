//! Skeletons, rigs, poses, masks and errors of the pragma animation system (Choreia).
//!
//! **Status: M0, repository foundation.** This crate holds the error type of the component. The
//! data model of architecture §2 lands in M1 (`docs/roadmap.md` in the repository):
//!
//! - **`Skeleton`**: joints with parents in topological order and a rest pose; immutable, shared.
//! - **`Pose`**: local transforms per joint in SoA layout, a root motion delta and curve values,
//!   from a per-thread pose pool, so a warm frame allocates nothing (DECISIONS.md #5).
//! - **`Rig`** (M4): a skeleton mapped to semantic roles, limits and mirror pairs (#8).
//! - **`Mask`**: weights per joint or per role for partial blends and layers.
//!
//! It re-exports [`pragma_core`], so every crate of the component uses the same version.
#![forbid(unsafe_code)]

mod error;

pub use error::AnimationError;
pub use pragma_core;

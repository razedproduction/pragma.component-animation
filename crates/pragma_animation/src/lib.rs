//! **Choreia**: the pure-Rust animation system of the pragma ecosystem, built on the approach
//! named **Choreographic Networks** (DECISIONS.md #14, #15).
//!
//! **Status: M0, repository foundation.** This crate is the facade over the component's crates
//! (architecture §13). Today it re-exports the error type; each crate fills in with its milestone
//! (`docs/roadmap.md` in the repository):
//!
//! | Milestone | Crate | Contents |
//! |---|---|---|
//! | M1 | [`core`], [`clip`] | skeletons, poses, clips, sampling, blending, root motion, events |
//! | M2 | [`network`] | networks: state machines, blend trees, sync groups, parallel evaluation |
//! | M3 | [`ik`] | IK and procedural nodes |
//! | M4 | [`retarget`] | rigs, retargeting, compression, levels of detail |
//! | M5 | [`network`] | the extension node API and the Soma bridge |
//! | M6 | [`matching`] | motion matching and inertialization |
//!
//! ```
//! use pragma_animation::AnimationError;
//! use pragma_animation::pragma_core::base::BaseError;
//!
//! let error = AnimationError::from(BaseError::CapacityExhausted);
//! assert!(!error.is_out_of_memory());
//! ```
#![forbid(unsafe_code)]

pub use pragma_animation_clip as clip;
pub use pragma_animation_core::{self as core, AnimationError, pragma_core};
pub use pragma_animation_ik as ik;
pub use pragma_animation_matching as matching;
pub use pragma_animation_network as network;
pub use pragma_animation_retarget as retarget;

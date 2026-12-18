//! The shared skeleton, pose buffers and local-space blends of Choreia.
//! A skeleton owns the binding. Clones share it, so a pose can check its layout in constant time.
#![forbid(unsafe_code)]

mod blend;
mod error;
mod pose;
mod rig;
mod skeleton;
pub use rig::*;

pub use blend::*;
pub use error::AnimationError;
pub use pose::*;
pub use pragma_core;
pub use pragma_math as math;
pub use skeleton::*;

type Result<T> = std::result::Result<T, AnimationError>;

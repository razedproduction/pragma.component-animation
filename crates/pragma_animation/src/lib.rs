//! **Choreia**: the pure-Rust animation system of the pragma ecosystem, built on the approach
//! named **Choreographic Networks** (DECISIONS.md #14, #15).
//!
//! **M4** adds [core::Rig], [retarget::Retarget], [clip::Clip::compress]
//! and [network::Budget] for crowds with several levels of detail.
//! Start with [network::NetworkDef]. For terrain, supply an [ik::GroundProbe]
//! to [network::NetworkInstance::pose_on] or [network::Lane::frame_on].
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
//! use pragma_animation::{AnimationError, clip::*, core::{*, math::*}};
//!
//! let node = Node { local: Local::Trs(Transform::IDENTITY), children: &[] };
//! let skeleton = Skeleton::import(&[node], &[0], &[Affine3::IDENTITY])?;
//! let walk = Clip::import(&skeleton, Source {
//!     tracks: vec![Track {
//!         node: 0,
//!         times: vec![0., 1.],
//!         interpolation: Interpolation::Linear,
//!         values: Values::Translation(vec![[0.; 3], [1., 0., 0.]]),
//!     }],
//!     extraction: Extraction::TranslationYaw(0),
//!     ..Source::default()
//! })?;
//! let mut pose = Pose::new(&skeleton, 0)?;
//! walk.sample(0., 0.25, &mut pose, &mut Events::new(4)?)?;
//! assert_eq!(pose.motion().translation.x, 0.25);
//! assert_eq!(pose.get(0)?.translation, Vec3::ZERO);
//! # Ok::<(), AnimationError>(())
//! ```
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

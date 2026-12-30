# Changelog

The format is [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), versioning is [SemVer](https://semver.org/).

## [Unreleased]

### Added

- Design: a ready human profile, bones found by themselves, transfer between skeletons with other axes (DECISIONS #26).
- M4 (0.4.0). Check and mirror a rig, scale motion between rigs and
  restore marked contacts. Pack clips against a world-space tolerance.
  Plan a crowd in units per frame and play it at five levels of detail.
  The fourth replay checks the grants and the resulting poses.

- M3 (0.3.0). Solve limbs and limited chains, aim along the spine, place
  hands and feet and animate spring bones in a network. The caller supplies
  terrain through `GroundProbe`. A third `anim_sim` replay checks these nodes.

- M2 (0.2.0). Compile versioned JSON networks and run them in fixed chunks. Blend
  synchronized clips across spaces and masked layers. Drive nested state machines
  with typed expressions, springs, timers and clip markers.
- A second `anim_sim` replay with its own hashes, an interpreter comparison and
  contact tests on two clips with different strides.

- M1 (0.1.0). Import a skin and uncompressed clips from neutral data. Sample local poses,
  float curves, event tracks and root motion into reusable buffers. Blend two poses, a list
  or a reference-relative layer. Convert local poses to model space and back.
- The `anim_sim` replay, per-frame hashes in CI and the sampling and blending benchmarks.

- Neutral skeleton and clip data agreed with pragma.component-assets (DECISIONS #17,
  architecture §5). This completes M0.

- Design (M0): README, DECISIONS #1–#13, `docs/architecture.md`, `docs/roadmap.md`. The animation
  system of the pragma engine: networks of state machines, blend trees, IK and procedural nodes,
  retargeting, motion matching, and an extension API through which Soma's behaviours run as nodes.
- Public name **Choreia**, approach **Choreographic Networks** (DECISIONS #14, #15).
- M0 workspace (DECISIONS #16): seven crates in layers, `AnimationError` in
  `pragma_animation_core`, the facade `pragma_animation`; toolchain, lints, `deny.toml`,
  `layers.toml`, the audit script, CI on Windows and Linux (check, MSRV, cargo-deny, audit).

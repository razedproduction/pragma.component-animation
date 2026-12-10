# Changelog

The format is [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), versioning is [SemVer](https://semver.org/).

## [Unreleased]

### Added

- Design (M0): README, DECISIONS #1–#13, `docs/architecture.md`, `docs/roadmap.md`. The animation
  system of the pragma engine: networks of state machines, blend trees, IK and procedural nodes,
  retargeting, motion matching, and an extension API through which Soma's behaviours run as nodes.
- Public name **Choreia**, approach **Choreographic Networks** (DECISIONS #14, #15).
- M0 workspace (DECISIONS #16): seven crates in layers, `AnimationError` in
  `pragma_animation_core`, the facade `pragma_animation`; toolchain, lints, `deny.toml`,
  `layers.toml`, the audit script, CI on Windows and Linux (check, MSRV, cargo-deny, audit).

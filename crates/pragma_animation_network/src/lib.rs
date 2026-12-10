//! Animation networks of the pragma animation system (Choreia).
//!
//! **Status: M0, repository foundation; no code yet.** Planned (architecture §3, §4, §9,
//! `docs/roadmap.md` in the repository): network assets compiled once into a `NetworkDef` and
//! instanced per character as a `NetworkInstance` (DECISIONS.md #4); blend trees, blend spaces,
//! state machines and sync groups by event tracks (#6); the update and pose passes in parallel on
//! the pragma.core pool (#5) — M2. The versioned extension node API through which Soma's
//! behaviours run as nodes (#7) — M5. The inspection API for the editor's live debugger (#12) — M7.
#![forbid(unsafe_code)]

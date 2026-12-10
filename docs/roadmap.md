# Choreia (pragma.component-animation) roadmap

The principle, as in the other components: **a vertical slice before breadth**. From M1 on, a
headless example (`anim_sim`) evaluates many characters on synthetic parameters with a per-frame
pose hash on 1 and N workers, and every later milestone is verified on it.

The editor-first plan (pragma.engine `docs/roadmap.md`) does not need animation for stages E0–E3;
this component starts after them or in parallel, without blocking them.

Legend: ✅ done · 🚧 in progress · 📋 planned

| Milestone | Version | Essence | Status |
|---|---|---|---|
| M0 | 0.0.1 | Foundation and design | 🚧 |
| M1 | 0.1.0 | Skeletons, poses, clips: import from neutral data, sampling, blending, root motion, events, the pose pool, `anim_sim` | 📋 |
| M2 | 0.2.0 | Networks: assets, compilation, instances, blend trees, state machines, sync groups, parameters, the update and pose passes in parallel | 📋 |
| M3 | 0.3.0 | IK and procedural: two-bone, chains, look-at, aim, foot placement with `GroundProbe`, hands, spring bones | 📋 |
| M4 | 0.4.0 | Rigs and retargeting, mirroring, compression with world-space error bounds, LOD and budgets | 📋 |
| M5 | 0.5.0 | Extension API and the Soma bridge: behaviours as nodes, pose matching, get-up | 📋 |
| M6 | 0.6.0 | Motion matching and inertialization | 📋 |
| M7 | 0.7.0 | Tools: the inspection API for the editor's network editor and live debugger, text and binary formats with migrations | 📋 |
| M8 | 0.8.0 | Hardening: fuzzing of assets, bench gate, soak, semver | 📋 |
| M9 | 1.0.0 | Stable API, publication | 📋 |

---

## M0 — Foundation and design

- [x] README, DECISIONS #1–#13, architecture, roadmap
- [x] Workspace and CI with the siblings' rules; the crates of architecture §13 as empty layers
      (DECISIONS #16)
- [x] Public name Choreia, approach Choreographic Networks (DECISIONS #14, #15)
- [ ] Neutral skeleton and clip data agreed with pragma.component-assets (its `GltfScene` gains
      skins and animations)

## M1 — Skeletons, poses, clips (0.1.0)

- [ ] `Skeleton`, `Pose` (SoA), the per-thread pose pool, local ↔ model space
- [ ] Clips from neutral data; uncompressed runtime format first; sampling with interpolation
- [ ] Blending: two-way, weighted lists, additive, masks
- [ ] Root motion extraction; event tracks; float curves
- [ ] `anim_sim`: 10 000 characters, per-frame pose hash equal on 1 and N workers; a warm frame
      allocates nothing
- [ ] Benchmarks: sampling and blending throughput

## M2 — Networks (0.2.0)

- [ ] Network asset (text), validation with limits, compilation to `NetworkDef`; instances
- [ ] Nodes: clip player, blends, 1D and 2D blend spaces, partial and layered blends
- [ ] State machines: conditions, priorities, timed and event-timed transitions, nesting,
      any-state transitions, entry and exit events
- [ ] Sync groups by event tracks (#6)
- [ ] Parameters, expressions, damped smoothing
- [ ] The update and pose passes; parallel evaluation in fixed chunks
- [ ] Tests: compiled networks against a naive interpreter (proptest); sync keeps feet in phase
      across blend weights

## M3 — IK and procedural (0.3.0)

- [ ] Two-bone with poles; chains with limits; look-at and aim along the spine
- [ ] Foot placement and locking through `GroundProbe`; pelvis adjustment
- [ ] Hand placement; spring bones
- [ ] Tests: solvers against analytic cases and limit invariants

## M4 — Rigs, retargeting, compression, LOD (0.4.0)

- [ ] Rigs with roles, limits, mirror pairs; the rig check data for the editor
- [ ] Retargeting by roles with proportion scaling and contact restoration
- [ ] Compression with world-space error bounds at end effectors
- [ ] LOD levels and the per-frame unit budget

## M5 — Extension API and Soma (0.5.0)

- [ ] The versioned extension node API (#7): pins, memory, update, pose, inspect; registration and
      validation; containment of faulting extensions
- [ ] Pose matching node; get-up support (pick, align, blend back)
- [ ] With Soma: behaviours as extension nodes (Soma #12); an example network moving between
      animated and physical states

## M6 — Motion matching (0.6.0)

- [ ] Feature databases built offline; brute-force SIMD search with pruning
- [ ] Inertialization for matching jumps and state machine transitions
- [ ] Trajectory prediction node

## M7 — Tools (0.7.0)

- [ ] Inspection API: states, transitions, weights, times, events, per-node poses
- [ ] Binary format for shipping; migrations of the text format
- [ ] With pragma.component-editor: the network editor and the live debugger over this API

## M8 — Hardening (0.8.0)

- [ ] Fuzzing of network and clip assets; soak with many instances and hot reload
- [ ] Bench gate; `cargo semver-checks`

## M9 — 1.0.0

- [ ] API review; every public item documented with an example; publication

## Out of scope

Physics and physical behaviour (Physis, Soma), GPU skinning (the renderer), file decoding
(assets), editor UI (editor), ECS (the engine) — DECISIONS #1. Facial animation from audio and
learned controllers are growth paths after 1.0.

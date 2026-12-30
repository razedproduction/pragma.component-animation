# Choreia (pragma.component-animation) roadmap

The principle, as in the other components: **a vertical slice before breadth**. From M1 on, a
headless example (`anim_sim`) evaluates many characters on synthetic parameters with a per-frame
pose hash on 1 and N workers, and every later milestone is verified on it.

The editor-first plan (pragma.engine `docs/roadmap.md`) does not need animation for stages E0–E3;
this component starts after them or in parallel, without blocking them.

**Engine integration.** From M1 on, each milestone also has an integration test in
`pragma.engine`. In M1, load a character through Assets, play and blend clips, and check that
the character moves by the extracted root motion. Extend the test as each milestone lands.
Run it headless where possible and inspect the scene once the renderer can show the result.
Record the scene or test, how to run it and the result in the milestone report. If an engine
subsystem is missing, leave the affected check open under the milestone here, name the missing
subsystem and run the check when it ships.

Legend: ✅ done · 🚧 in progress · 📋 planned

| Milestone | Version | Essence | Status |
|---|---|---|---|
| M0 | 0.0.1 | Foundation and design | ✅ |
| M1 | 0.1.0 | Skeletons, poses, clips: import from neutral data, sampling, blending, root motion, events, the pose pool, `anim_sim` | ✅ |
| M2 | 0.2.0 | Networks: assets, compilation, instances, blend trees, state machines, sync groups, parameters, the update and pose passes in parallel | ✅ |
| M3 | 0.3.0 | IK and procedural: two-bone, chains, look-at, aim, foot placement with `GroundProbe`, hands, spring bones | ✅ |
| M4 | 0.4.0 | Rigs and retargeting, mirroring, compression with world-space error bounds, LOD and budgets | ✅ |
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
- [x] Neutral skeleton and clip data agreed with pragma.component-assets (its `GltfScene` gains
      skins and animations, DECISIONS #17, architecture §5, Assets #14)

### M0 verification (2026-12-18)

On Windows, fmt, Clippy, workspace tests, rustdoc, 1.88 all-target and doc tests,
audit and offline cargo-deny passed. Assets checked the contract on generated glTF and GLB
files and the static sample models. The first engine check belongs to M1.

## M1 — Skeletons, poses, clips (0.1.0)

- [x] `Skeleton`, `Pose` (SoA), the per-thread pose pool, local ↔ model space
- [x] Clips from neutral data; uncompressed runtime format first; sampling with interpolation
- [x] Blending: two-way, weighted lists, additive, masks
- [x] Root motion extraction; event tracks; float curves
- [x] `anim_sim`: 10 000 characters, per-frame pose hash equal on 1 and N workers; a warm frame
      allocates nothing
- [x] Benchmarks: sampling and blending throughput
- [x] Engine integration, headless. Load a skinned character through Assets, play two
      clips, blend them and move a runtime entity by the extracted root motion.
- [x] Inspect the animated mesh and extracted displacement in the engine's local
      GPU test. See the M1–M3 visual review below.

### M1 verification (2026-12-18)

On Windows, fmt, Clippy, workspace tests (12 tests and 4 doc tests), rustdoc,
1.88 all-target and doc tests, the workspace audit and offline cargo-deny passed.

```bash
cargo run --locked --release --example anim_sim
cargo bench --locked --bench throughput
```

The replay samples two clips and blends eight joints for each of 10 000 characters
in chunks of 64. One warm-up frame precedes 60 measured frames. All 60 pose hashes
matched on one and four workers and against `crates/pragma_animation/examples/anim_sim.hashes`.
The first was `2f4c26e258501a68`, the last `7259a6134df9675b`. The counters on the
workers and the coordinating thread recorded zero allocations in both runs. Pool setup,
job submission and printing are outside the measured frames.

The single-thread benchmark ran 100 000 poses of 64 joints per operation. Sampling
reached 102 532 poses/s (6 562 069 joints/s), two-way blending 156 662 poses/s
(10 026 398 joints/s). These are local measurements. The bench gate belongs to M8.

From `pragma.engine` with the sibling Animation and Assets working trees (engine #34):

```bash
cargo test --locked --manifest-path tests/choreia/Cargo.toml
```

`actor_moves_once_and_the_palette_follows_the_blend` passed on 1.99 and 1.89. The
Assets server loaded `actor.gltf` and its buffer from the VFS. Four quarter-second
steps at 75% walk (1 m/s) and 25% run (3 m/s) moved the entity 1.5 m. The test
checked the stationary pose root and the first palette matrix through a reflected,
animated parent at each step. The local test workspace keeps the engine's application
pins intact. The main engine workspace still fails offline cargo-deny on the
unmaintained `ttf-parser` 0.25.1 (RUSTSEC-2026-0192). The test dependency graph passed.

## M2 — Networks (0.2.0)

- [x] Network asset (text), validation with limits, compilation to `NetworkDef`; instances
- [x] Nodes: clip player, blends, 1D and 2D blend spaces, partial and layered blends
- [x] State machines: conditions, priorities, timed and event-timed transitions, nesting,
      any-state transitions, entry and exit events
- [x] Sync groups by event tracks (#6)
- [x] Parameters, expressions, damped smoothing
- [x] The update and pose passes; parallel evaluation in fixed chunks
- [x] Tests: compiled networks against a naive interpreter (proptest); sync keeps feet in phase
      across blend weights
- [x] Engine integration, headless. Check a marker-triggered transition, its duration
      in sync intervals, root displacement and the palette through a loop.
- [x] Inspect the transition and loop on the courier in the engine's local GPU test.

### M2 verification (2026-12-18)

On Windows, fmt, Clippy, workspace tests (20 tests and 5 doc tests), rustdoc,
1.88 all-target and doc tests, the workspace audit and cargo-deny passed.
The [asset reference](architecture.md#m2-runtime) gives the schema and limits.

```bash
PROPTEST_CASES=4096 cargo test --locked --test network compiled_dags_match_the_recursive_interpreter
cargo run --locked --release --example anim_sim
cargo bench --locked --bench throughput
```

The interpreter comparison passed on 4096 generated graphs with changing weights.
It checks both joint translations for blends, 1D spaces and additive layers over a
shared clock. The contact test swept 21 weights over 64 ticks each, forward and
backward. The leader steps at 0 and 0.5 seconds in a one-second loop. The follower
steps at 0 and 0.25 seconds in a two-second loop. Both feet and the marker ids
agreed through the seams.

Each replay used 10 000 characters, eight joints, chunks of 64, one warm-up frame
and 60 measured frames. All hashes matched on one and four workers and against the
two files in `crates/pragma_animation/examples`. The counters include all workers
and the coordinating thread, with setup, job submission and printing outside the frame.

| Replay | First hash | Last hash | Allocations on 1 / 4 workers |
|---|---|---|---|
| M1, unchanged `anim_sim.hashes` | `2f4c26e258501a68` | `7259a6134df9675b` | 0 / 0 |
| M2, `network.hashes` | `7af47e48c02f7da4` | `b4cdb64a799a0faf` | 0 / 0 |

On 100 000 poses of 64 joints, sampling reached 102 426 poses/s and blending
156 952 poses/s in the single-thread M1 benchmark.

From `pragma.engine` with the same sibling checkouts as M1 (engine #35):

```bash
cargo test --locked --manifest-path tests/choreia/Cargo.toml
cargo +1.89 test --locked --manifest-path tests/choreia/Cargo.toml
```

Both tests passed on 1.99 and 1.89. In
`marker_timed_network_advances_the_entity_and_wraps_the_pose` the first contact
starts a half-second transition on the next update. The runtime entity reached
0.25, 0.625, 1.125 and 1.625 m. The pose root stayed fixed and the palette
returned to the initial height on the fourth step. The integration graph passed
cargo-deny. The main engine workspace still reports RUSTSEC-2026-0192 as in M1.

## M3 — IK and procedural (0.3.0)

- [x] Two-bone with poles; chains with limits; look-at and aim along the spine
- [x] Foot placement and locking through `GroundProbe`; pelvis adjustment
- [x] Hand placement; spring bones
- [x] Tests: solvers against analytic cases and limit invariants
- [x] Network replay with the M1 and M2 regressions. Headless engine test with a Physis ray.
- [x] Inspect the planted foot and lift-off on the courier in the engine's local GPU test.

### M3 verification (2026-12-18)

Range from the accepted M2 working tree on `68abb16` to M3, including the
untracked sources. The facade exposes the solvers in `ik`. Version 1 networks
accept [procedural pose nodes](architecture.md#m3-runtime). The engine owns
the probe (#22). No new external dependency or unsafe code.

On Windows, fmt, Clippy, workspace tests (33 tests and 6 doc tests), rustdoc,
1.88 all-target and doc tests, the workspace audit and cargo-deny passed.

```bash
PROPTEST_CASES=4096 cargo test --locked --test ik limits_survive_every_pass
PROPTEST_CASES=4096 cargo test --locked --test network compiled_dags_match_the_recursive_interpreter
cargo run --locked --release --example anim_sim
cargo bench --locked --bench throughput
```

The two poles gave opposite bends of a 3–4–5 triangle. Both chain solvers
opened a folded arm along its own axis and reached a point directly behind
a straight arm. The limit tests include a rotated parent and a nonidentity
rest pose. Both solvers preserved link lengths and stayed within the local
angular caps in 4096 generated cases with 1 to 64 iterations. The tests also
check bad inputs, fault recovery, a second grip at full reach, the critical
spring step, missed probes and a planted foot through a turn, a loop and
reverse playback.

The [M3 network](../crates/pragma_animation/examples/procedural.json) runs on
21 joints with a sloping ground plane. Each replay used 10 000 characters,
chunks of 64, one warm-up and 60 measured frames. All hashes matched on one
and four workers and against the saved files. M1 and M2 kept their baselines.
The counters cover the workers and coordinator as in M2.

| Replay | First hash | Last hash | Allocations on 1 / 4 workers |
|---|---|---|---|
| M1 | `2f4c26e258501a68` | `7259a6134df9675b` | 0 / 0 |
| M2 | `7af47e48c02f7da4` | `b4cdb64a799a0faf` | 0 / 0 |
| M3, `procedural.hashes` | `cfef2065b41fb06b` | `a272c1894e4d976c` | 0 / 0 |

The single-thread M1 benchmark ran 100 000 poses of 64 joints. Sampling
reached 101 992 poses/s and blending 156 199 poses/s on this machine.

From `pragma.engine` with the sibling working trees (engine #36):

```bash
cargo test --locked --manifest-path tests/choreia/Cargo.toml
cargo +1.89 test --locked --manifest-path tests/choreia/Cargo.toml
```

All three tests passed on 1.99 and 1.89. In
`planted_palette_slot_stays_on_the_collider_until_lift_off` the entity moved
0.25 m per tick. The first palette slot stayed at x = 0.25 m on the collider
at y = −0.15 m for two ticks, lifted at x = 0.75 m and planted again at
x = 1.25 m. The integration graph passed cargo-deny. The main engine
workspace still reports RUSTSEC-2026-0192 as in M1.

### M1–M3 visual review (2026-12-18)

From the M3 working tree on `68abb16`, verification only. The animation API
and dependencies stay unchanged. Engine #37 uses the sibling Renderer
`8a0d112` on E4 and the Assets working tree. The application's standard
renderer pin `0c6a5d8` still lacks skinning.

From `pragma.engine` run
`cargo test --locked --manifest-path tests/choreia/Cargo.toml --test character -- --include-ignored --nocapture --test-threads=1`.
All six tests passed. Inspected all 18 PNGs in `docs/assets/choreia` on
Windows with Vulkan on a GTX 650. At 0.25 s the blended stride fell between
walk and run and the actor reached 0.5 m. The network changed stride across
the transition and crossed the loop without resetting displacement. The
cyan sole stayed at (0.25, 0, 0.28) m while the actor moved from x = 0.25
to 0.625 m. It lifted to y = 0.325 m on release. The support was stationary.

Reran fmt, strict Clippy, tests, docs, MSRV, audit, deny, `anim_sim` and
the throughput benchmark. Standard application integration awaits shared pins.

## M4 — Rigs, retargeting, compression, LOD (0.4.0)

- [x] Rigs with roles, limits, mirror pairs; the rig check data for the editor
- [x] Retargeting by roles with proportion scaling and contact restoration
- [x] Compression with world-space error bounds at end effectors
- [x] LOD levels and the per-frame unit budget
- [x] Mirror a stride. Compare the fourth crowd on one and four workers.
- [x] Check a shorter source leg against the courier headless and inspect the GPU frames.

### M4 verification (2026-12-18)

From the accepted M0–M3 snapshot `003f3e2` to local `codex/choreia-m4`.
The facade exposes the rig in core, marker windows and transfer in retarget,
packing in clip and crowd policy and playback in network. See the
[M4 runtime](architecture.md#m4-runtime). No new external dependency or
unsafe code. The M1–M3 hashes are unchanged.

On Windows with Rust 1.99, fmt, strict Clippy, 42 tests, 9 doc tests,
rustdoc, audit and cargo-deny passed. The 1.88 all-target and doc tests
passed. In addition to [the standard checks](../CONTRIBUTING.md) run

```bash
PROPTEST_CASES=4096 cargo test --locked --test detail -- --nocapture
PROPTEST_CASES=4096 cargo test --locked --test ik limits_survive_every_pass
PROPTEST_CASES=4096 cargo test --locked --test network compiled_dags_match_the_recursive_interpreter
```

- The rig check rejected duplicate slots, missing partners and bad limits.
  Mirroring twice restored the pose. A role moved to a different slot
  with a rotated rest frame. Four arm lengths (1, 2, 7 and 6 m) reached
  the world grip within 10 µm. Locking the shoulder and limiting the
  elbow left a measurable residual.
- The 33-key test reduced joint data from 2640 to 1324 bytes. At a 2 mm
  tolerance the envelope was 0.33704 mm. The 129 offline samples peaked
  at 0.048405 mm. An independent sweep of 4097 scrambled times through
  four cycles with a rotated world frame reached 0.048429 mm. A longer
  lever and a tighter tolerance each caused exact fallback. A peak at
  a removed key forced a retry. The random arc and nonuniform scale
  test passed 4096 cases.
- All five levels ran, including freeze between half steps. The budget
  test permuted 4096 crowds and checked each grant by id and the sum of
  costs. The [fourth replay](../crates/pragma_animation/examples/detail/mod.rs)
  requested 39 814 units. Each frame spent exactly its 38 000 to 38 900
  units, downgrading 914 to 1814 characters. The hash includes the grants.

`cargo run --locked --release --example anim_sim` ran 10 000 characters
per crowd in chunks of 64. One warm-up preceded 60 measured frames.
Every hash matched its saved file and the other worker count. Allocation
counts include the coordinator and all workers. The M4 plan runs inside
the measurement. Setup, submission and printing stay outside.

| Replay | First hash | Last hash | Allocations on 1 / 4 workers |
|---|---|---|---|
| M1 | `2f4c26e258501a68` | `7259a6134df9675b` | 0 / 0 |
| M2 | `7af47e48c02f7da4` | `b4cdb64a799a0faf` | 0 / 0 |
| M3 | `cfef2065b41fb06b` | `a272c1894e4d976c` | 0 / 0 |
| M4, `detail.hashes` | `f4333a1e91b6caee` | `fb6ced65a344dec6` | 0 / 0 |

`cargo bench --locked --bench throughput` on 100 000 poses of 64 joints
gave 98 257 poses/s sampling and 157 758 blending when run alone. During
the engine release build the same run gave 86 382 and 144 786.

From `pragma.engine` with the sibling trees (engine #38) run

```bash
cargo test --locked --manifest-path tests/choreia/Cargo.toml
cargo test --locked --manifest-path tests/choreia/Cargo.toml --test character -- --include-ignored --nocapture --test-threads=1
```

Five headless tests and the doc test passed on 1.99 and 1.89. All eight
character tests passed on Vulkan with a GTX 650 and Renderer `8a0d112`.
Inspected `docs/assets/choreia/m4-walk.png`, `m4-mirror.png` and
`m4-transfer-1.png` through `m4-transfer-6.png`. A 1.5 m leg drove a 2 m
leg. The sole held at x = 7/12 m while the actor advanced 0.5 m and
lifted to 0.244835 m. All 26 images reproduced byte for byte. The main
application still pins Renderer `0c6a5d8`. Main cargo-deny still reports
RUSTSEC-2026-0192. The integration workspace passed cargo-deny.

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
- [ ] The profile **Human** (owner, 2026-12-30, DECISIONS #26): a ready set of roles with limits and mirror pairs; fingers, toes, eyes and
      jaw are optional. A developer can change it, make an own one for people or animals, or use none
- [ ] Bones found by themselves for a profile: by names (Mixamo, Blender Rigify, Unreal, Unity, Godot, VRM, Humanoit), then by the
      shape of the skeleton. The result is a proposal with a reason and a certainty for each bone. What is missing or
      doubtful is named; nothing is guessed in silence, and a mapping made by hand always wins
- [ ] Transfer between skeletons whose bone axes and rest poses differ (T-pose, A-pose, other roll): today `Retarget` needs
      corresponding local axes. The correction is worked out once with the rig and costs a playing clip nothing more
- [ ] Morph weights in clips by name, so that a face moves with the body; a map of names between faces
- [ ] From a mapped skeleton, plain data for a first physical body: links, lengths and limits. Shapes and masses belong to
      physics and Soma, and the developer corrects them
- [ ] Tests: one walk on five skeletons with other names, axes, rest poses and proportions, with the error of feet and hands in
      metres; a skeleton with missing bones; an animal, which must not be taken for a human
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

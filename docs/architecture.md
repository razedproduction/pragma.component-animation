# Choreia (pragma.component-animation) architecture

Status: **design** (M0). Decisions: [DECISIONS.md](../DECISIONS.md). "#N" is a decision of this
component; "Soma #N" is a decision of the Soma plugin (pragma.plugins-characters).

## 0. Goal and sources

The animation system of the pragma engine (#1): what the body of a character, a creature or a
machine should do — from clips, blends, state machines, IK, procedural rules and motion matching —
evaluated for thousands of characters in parallel, deterministically, with networks authored and
debugged in the editor. Physical behaviour (balance, falls, reactions) is Soma's and runs as
extension nodes of the same networks (#2, #7).

The bar is the animation systems of shipped AAA games. We learn from public material only (#3):
the research and talks of §14, public documentation of commercial systems, and released games
observed as black boxes. Proprietary source code is never used in any form, including leaked or
decompiled copies.

## 1. Place in the stack

```
game                       networks, parameters from gameplay and AI, extension nodes of its own
pragma.engine              pragma_engine_animation: instances per entity, phases, skinning matrices
Soma                       behaviours as extension nodes (Soma #12)
pragma_animation           networks, clips, rigs, IK, retargeting, motion matching, inspection
pragma.component-assets    glTF skeletons and clips decoded into neutral data
pragma_core, pragma_math   the pool, the executor, math types
```

The component depends on pragma_core and pragma_math only. It does not know the ECS, the renderer,
Physis or Soma; ground probes for foot placement come through a trait the engine implements over
Physis casts (§7).

## 2. Data model

| Type | What it is |
|---|---|
| `Skeleton` | joints with parents in topological order, rest pose; immutable, shared |
| `Rig` | a skeleton mapped to semantic roles (pelvis, spine chain, limbs, head, hands, feet, toes), limits, rest pose (#8) |
| `Pose` | local transforms per joint (SoA: translations, rotations, scales), plus a root motion delta and curve values; from a per-thread pool |
| `Clip` | compressed tracks per joint, float curves, event tracks, root motion, length, loop flag (#11) |
| `NetworkDef` | a compiled network: node arrays, connections, state machines, typed parameter slots, evaluation order (#4) |
| `NetworkInstance` | per character: parameter values, state machine states, node times and phases, per-node memory, the random seed (#4, #10) |
| `Mask` | weights per joint or per role, for partial blends and layers |
| `AnimEvent` | a typed event out of the update pass: clip markers, state entered or left, transition started or ended, custom |

## 3. Networks

A network is a graph of nodes with typed pins: **pose** pins, **parameter** pins (float, int, bool,
vector, trigger) and **event** pins. Node families:

- **Sources:** clip player (rate, loop, start phase, mirror), pose from a snapshot, bind pose.
- **Blends:** two-way blend, blend by weight list, 1D and 2D blend spaces (triangulated for 2D),
  additive (with a reference pose), partial by masks, layered blend.
- **State machines:** states contain sub-networks; transitions with conditions over parameters,
  events and node times, priorities, durations in seconds or in sync events, blend modes
  (crossfade, frozen, inertialized, §8); any-state transitions, nested machines, state-entry and
  exit events.
- **Synchronization (#6):** a sync group gives its members a shared normalized phase from event
  tracks (foot down / foot up); leaders and followers; transition timing by events.
- **Procedural and IK (§7):** two-bone, chain, look-at, aim, foot placement, hand placement, lean,
  spring bones.
- **Motion matching (§8)** and **pose matching** (pick the clip and time closest to a given pose).
- **Extension nodes (#7, §9).**
- **Parameters and expressions:** arithmetic, comparisons, smoothing (damped springs), remapping
  curves — evaluated in the update pass, cheap and typed.

Networks are compiled on load (#4): types checked, cycles rejected, unused nodes removed, constants
folded, the update and pose orders flattened into arrays. Limits (node count, depth, memory per
instance) are part of the asset validation.

## 4. Evaluation

Per frame, after gameplay and AI wrote parameters and before the physics tick reads targets:

1. **Update pass** (per instance): parameters applied; state machines evaluate conditions and step;
   transitions start or end; active nodes advance time and phase in sync groups; events emitted in
   a deterministic order; the set of nodes whose poses are needed is decided.
2. **Pose pass** (per instance): needed nodes evaluated bottom-up into pooled pose buffers; local
   space throughout; model space computed once at the end where IK or matching asks for it.
3. **Output:** the final local pose, root motion, curves and events; the engine turns the pose into
   skinning matrices for the renderer and into targets for Soma's nodes or Physis takeover.

Instances are independent tasks on the pragma.core pool in fixed chunks (#5). A warm frame
allocates nothing: pose buffers and per-node memory are pooled, events go to a bounded per-instance
buffer with overflow counters.

**Levels of detail:** full rate; reduced rate with interpolation; skipped IK and procedural nodes;
a cheaper network variant; frozen. Chosen by the engine from screen size and importance, with
hysteresis. **Budget:** a per-frame unit budget degrades far characters first and reports it.

## 5. Clips

- **Import:** skeletons and clips from glTF through pragma.component-assets (neutral data), then
  built into the runtime format here (#11). Additive clips are stored as deltas against a reference.
- **Compression:** per-track quantization with error bounds checked in world space at end
  effectors, constant-track removal, key reduction; decompression is SIMD-friendly and stateless
  per sample, so random access (scrubbing, matching) costs the same as playback.
- **Root motion:** extracted per clip (translation and yaw by default, configurable), delivered as a
  delta per frame; the engine decides whether it drives the transform, the character controller or
  nothing.
- **Event tracks and curves:** markers for sync and gameplay (footsteps for audio, hit windows),
  float curves for blend weights, facial values or anything a game reads.
- **Mirroring** by the rig's left/right roles, at no extra memory.

## 6. Retargeting and rigs

Rigs map skeletons to roles (#8). Retargeting a clip from one rig to another copies rotations by
role, scales the root and chains by proportions, and restores contacts with IK (feet on the ground,
hands on props) where the clip marks them. A **rig check** in the editor shows the mapping, rest
pose, mirror pairs and limits before anything plays. Non-humanoid rigs (quadrupeds, creatures,
machines) use the same mechanism with their own role sets.

## 7. IK and procedural animation

- **Solvers:** analytic two-bone with pole vectors; chains (FABRIK-style and Jacobian-based, with
  joint limits from the rig); look-at and aim with weight distribution along the spine.
- **Foot placement:** ground probes through a `GroundProbe` trait (implemented by the engine over
  Physis casts); foot locking during stance phases from event tracks; pelvis adjustment; slope
  alignment.
- **Hands:** hand placement on props and surfaces, two-handed weapon constraints.
- **Secondary motion:** spring bones and simple dynamics for tails, hair strands, straps — purely
  kinematic; anything that must collide with the world is Physis's or Soma's.

## 8. Motion matching and inertialization

A matching node (#9) owns a **feature database** built offline from a set of clips: pose features
(selected joint positions and velocities) and trajectory features (future positions and facing),
normalized per feature. Each N frames, or on a strong input change, it searches for the best
frame (brute force with SIMD and pruning first; acceleration structures if measurements ask) and
jumps there with an **inertialized** transition: the difference between the old and the new pose
decays over a short time instead of crossfading two animations. Inertialization is also available
to state machine transitions. Trajectory prediction from gameplay input is a parameter node with
damped springs.

## 9. Extension nodes and Soma

The extension API (#7) is how physical behaviour and game logic join the network:

- An extension declares pins, per-instance memory size and alignment, and implements `update` and
  `pose` (and optionally `inspect` for the debugger).
- **Soma** registers its behaviours as extension nodes (Soma #12): a node takes the animated pose
  from its input as a target, the simulated body follows it with muscles under the behaviour's
  control, and the node outputs the simulated pose read from the last physics step. Weights and
  masks blend it with the rest of the network; state machines move between animated and physical
  states; get-up uses pose matching (§3) to pick the clip and blend back.
- Order within a frame: the network writes targets before the physics tick and reads simulated
  poses after it; the engine's integration module arranges the two halves in the runtime's phases.
- Faults: a panicking extension is contained; its node passes its input through and reports.

## 10. Authoring and debugging

- **Network editor** (pragma.component-editor): graph view, state machine view, blend space view,
  parameter panel, live preview on a character in the viewport (#12).
- **Live debugger:** the inspection API exposes a running instance — active states and
  transitions, weights, node times and phases, events, per-node poses; the editor overlays them on
  the graph and draws poses as skeletons.
- **Replay:** recorded sessions (runtime record and replay, Kairos's Moment Replay) replay networks
  exactly, so a wrong blend seen once is stepped through frame by frame.
- **Asset format:** versioned text for authoring with migrations, binary for shipping; both fuzzed.

## 11. Integration with the pragma components

| Component | Use |
|---|---|
| pragma.core | instances as tasks of the pool; no own threads |
| pragma.component-math | vectors, quaternions, transforms |
| pragma.component-assets | glTF skeletons and clips decoded into neutral data; network assets; hot reload |
| pragma.engine (`pragma_engine_animation`) | instances per entity, parameters from components, phases, skinning matrices to the renderer, root motion, events to gameplay and audio, `GroundProbe` over Physis |
| Soma (plugins-characters) | behaviours as extension nodes (§9) |
| Physis (physics) | through the engine: ground probes; kinematic takeover via Soma |
| pragma.component-renderer | receives skinning matrices; animation never talks to the GPU |
| pragma.component-audio | footsteps and markers as events, through the engine |
| pragma.component-ai | parameters and trajectory goals, through the engine |
| pragma.component-editor | the network editor, the rig check, the live debugger (§10) |

## 12. Fault tolerance

Assets are untrusted: network and clip loaders validate with limits and typed errors. A network
that fails to compile is reported and the previous version kept on hot reload. A faulting
extension node is contained (§9). Non-finite values in a pose are caught at node boundaries and
replaced by the input pose, reported once per node. Nothing in the component panics.

## 13. Crates (planned)

| Layer | Crate | Contents |
|---|---|---|
| 0 | `pragma_animation_core` | skeletons, rigs, poses, masks, errors, the pose pool |
| 1 | `pragma_animation_clip` | the runtime clip format, compression, sampling, root motion, events |
| 1 | `pragma_animation_ik` | IK solvers and procedural helpers |
| 2 | `pragma_animation_network` | network assets, compilation, instances, evaluation, state machines, sync, extension API |
| 2 | `pragma_animation_retarget` | rig mapping, retargeting, rig check |
| 3 | `pragma_animation_matching` | feature databases, matching, inertialization |
| 4 | `pragma_animation` | the facade |

## 14. Sources (public)

- L. Kovar, M. Gleicher, F. Pighin. *Motion Graphs.* SIGGRAPH 2002.
- S. Clavet. *Motion Matching and The Road to Next-Gen Animation.* GDC 2016.
- D. Bollo. *Inertialization: High-Performance Animation Transitions in Gears of War.* GDC 2018.
- D. Holden, O. Kanoun, M. Perepichka, T. Popa. *Learned Motion Matching.* SIGGRAPH 2020.
- A. Aristidou, J. Lasenby. *FABRIK: A fast, iterative solver for the Inverse Kinematics problem.* 2011.
- M. Gleicher. *Retargetting Motion to New Characters.* SIGGRAPH 1998.
- R. Kulpa, F. Multon, B. Arnaldi. *Morphology-independent representation of motions for interactive human-like animation.* Eurographics 2005.
- Public talks on animation state machines, blend spaces and synchronized locomotion from shipped
  titles (GDC and SIGGRAPH courses).

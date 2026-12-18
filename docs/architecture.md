# Choreia (pragma.component-animation) architecture

**M4** covers skeletons, poses, clips, blends, networks, procedural animation, rigs,
retargeting, clip compression and crowd budgets. Later milestones describe the design. Decisions: [DECISIONS.md](../DECISIONS.md). "#N" is a decision of this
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

### M2 runtime

[The crowd asset](../crates/pragma_animation/examples/crowd.json) is a complete
version 1 network. Pass its JSON text, the skeleton and a vector of bound clips to
`NetworkDef::compile`. All clips share the skeleton and curve layout. Keep the
returned `Arc` and create one instance per character. For a reload, compile the
replacement before swapping out the old definition.

The document requires `version`, `nodes` and the index of the output node, `root`.
The other arrays default to empty. All indices start at zero. Pose connections can
point in either direction in the file. Expression operands refer to earlier rows
of `expressions`. The loader checks even disconnected nodes, removes unused
instructions from the passes and folds constant expressions. The pose order runs
from leaves to root. Update walks it backwards so a shared node sees every request.

The limits are 256 KiB of text, 256 nodes, 256 clips, 256 masks, 256 parameters,
1024 expressions, 64 levels in either graph and 64 groups. The compiler budgets
64 KiB of instance data including saved poses and 16 777 216 scalar channels per
worker including layer scratch. These figures exclude allocator overhead.

#### Parameters and expressions

`parameters` holds typed defaults. Each entry has one key, `Float`, `Int`, `Bool`,
`Vector` (three floats) or `Trigger` (a boolean cleared after update reads it).
`NetworkInstance::set` checks the slot type and rejects non-finite numbers.
Expressions also use one key per row.

| Expression | Operand |
|---|---|
| `Input`, `Const` | Parameter index or typed literal respectively |
| `Time` | Node index. Seconds active at the previous tick, or time in the current state for a machine. Inactive nodes read zero. |
| `Component` | Vector expression and component index |
| `Add`, `Sub`, `Mul`, `Greater` | Two scalar expressions |
| `Equal`, `And`, `Not` | A pair of like types, a pair of conditions, or one condition |
| `Remap` | Scalar expression and increasing `[input, output]` points. Linear between points and constant outside. |
| `Spring` | Target expression, positive angular frequency and initial value. A critically damped step holds the target constant over the tick. |

#### Pose nodes

A weight, rate or coordinate below is a scalar expression index. A pose is a node
index. Use `"Rest"` for the bind pose.

| Node | Payload |
|---|---|
| `Clip` | Object with `clip`, `rate` and optional start `phase` in [0, 1). The clip supplies its loop flag. A player restarts on activation. |
| `Sync` | Object with `clip` and `group`. The group supplies the clock. |
| `Blend` | Two poses and a weight in [0, 1] |
| `Weighted` | Up to 16 `[pose, weight]` pairs with nonnegative weights and a positive sum |
| `Space1` | Coordinate and at least two increasing `[position, pose]` pairs. Clamp at the endpoints. |
| `Space2` | Two coordinates and a list of triangles. Each triangle has three `[x, y, pose]` vertices. Use barycentric weights in the first containing triangle. Outside the mesh use the nearest edge. |
| `Layers` | Base pose and an ordered array of layers. Each layer has `pose`, `weight` and optional `mask` and `reference`. A mask selects one array of joint influences in `masks`. A reference pose makes the layer additive. |
| `Machine` | Object with `initial`, `states` and `transitions`. Each state names a pose, which can itself be a machine. |

#### State changes and foot contacts

A transition supplies local state indices `from` and `to`, a condition expression
`when` and a `duration`. Omit `from` to match any other state. Optional `after`
sets a minimum state age in seconds. Optional `marker` requires a
`[player, track, id]` event in the previous update. Higher `priority` wins, with
file order breaking ties. A machine takes at most one edge in a tick and finishes
the fade before testing another edge. It emits exit, transition start and entry
when the target changes, then transition end when the duration elapses. With
`frozen` set to true the source holds the last evaluated pose with zero motion.
On the first tick it takes a snapshot from the source if none exists yet.

Each entry in `groups` names a `leader` clip, a marker `track`, a `rate` and an
optional start `phase`. Use 2 to 256 strictly ordered markers before the loop end
with matching ids in the same order on every clip. The phase advances one unit
between adjacent markers, including the interval across the seam. Dividing by
the marker count gives the normalized cycle. Each follower maps both interval
ends to its own seconds before sampling. The group keeps time even at zero
weight. A duration is either `{"Seconds":0.2}` or, for one interval in group zero,
`{"Events":[0,1]}`. Reverse playback also advances the fade.

Call `update` once per tick, then `pose` with a worker's `Scratch`. Consume the
result before reusing the scratch. The instance holds the first 64 events and
counts the rest. An invalid pose falls back to the first requested input or rest
and raises `Fault` once per node. For crowds, `NetworkDef::schedule` assigns chunks
of 64 to jobs on the caller's pool. Each job can drive `Lane::frame` repeatedly.
The input and output callbacks receive global character indices.

## 4. Evaluation

Per frame, after gameplay and AI wrote parameters and before the physics tick reads targets:

1. **Update pass** (per instance): parameters applied; state machines evaluate conditions and step;
   transitions start or end; active nodes advance time and phase in sync groups; events emitted in
   a deterministic order; the set of nodes whose poses are needed is decided.
2. **Pose pass** (per instance): needed nodes evaluated bottom-up into pooled pose buffers; local
   space between nodes. An IK node composes the model transforms of the branches it edits.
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

### Neutral data from Assets (#17)

The engine reads `GltfScene` (pragma.component-assets #14). Indices are local to the document.
Names are optional labels. The engine needs no glTF accessors at this boundary.

- **Skeleton.** Follow `Node.children` to recover parents. Keep the ancestors of the joints,
  including intermediate nodes outside the skin. A node has a local column-major matrix and,
  where authored as TRS, the original translation, xyzw rotation and signed scale with defaults.
  Keep a matrix-only node as a fixed transform.
- **Binding.** `Node.skin` selects a skin for one mesh instance. `Skin.skeleton` is an optional
  root node. `Skin.joints` lists node indices in palette order, with one inverse bind matrix
  per entry (identity by default). For example, with joints `[2, 0]` and the chain 0 → 1 → 2,
  vertex palette index 0 means node 2. M1 must remap it after sorting parents first.
- **Clip.** Each entry of `GltfScene.animations` carries tracks keyed by node and property.
  Use the local rest components for missing tracks. Times are seconds, translations metres.
  Step and linear tracks have one value per key (spherical interpolation for rotations).
  Cubic splines have three entries per key in incoming derivative, value, outgoing derivative
  order. Derivatives are per second. Only the quaternion values have unit length.

### M1 runtime

The engine test in `tests/choreia` shows the conversion. Pass the whole forest to
`Skeleton::import`, the selected skin's joint indices and its inverse bind matrices.
`Skeleton::joint` maps document indices to pose slots. `Skeleton::palette` keeps each
slot with its inverse bind in vertex order. A joint outside the skin can still drive
a descendant. Channels on other branches contribute to clip duration only.

A worker borrows a batch from its `PosePool`. Each buffer holds separate translation,
rotation and scale arrays. Fixed nodes use the skeleton's matrices. `local_to_model`
composes affine matrices in parent order. The reverse conversion rejects singular
transforms, edits to fixed nodes and local shear that TRS cannot represent.

`Clip::sample` takes the previous and current times in seconds. Leave them unwrapped
when looping. Forward playback emits markers in (previous, current], reverse playback
in [current, previous). The end of one cycle precedes the start of the next at the
same instant. Clear the event buffer once per frame. When full it counts lost events.
Curves have a game-defined id and a slot in source order. Give clips that blend the
same curve layout.

Select a top-level TRS node by document index for root motion. `TranslationYaw` takes
translation and the turn about +Y. Translation alone and full rigid motion are also
available. With extraction off, all motion stays in the pose. If P(t) is the selected
part of the local transform, X(t) = P(t) P(0)⁻¹ keeps the initial offset in the pose.
Across k cycles the character receives X(a)⁻¹ X(length)ᵏ X(b), with a and b the two
local times. Apply that delta on the right of the character transform.

Two-way and additive blends use shortest-arc spherical interpolation. A weighted list
normalizes the weights and aligns quaternions to the first contributing pose before
summing. A mask multiplies the layer weight at each joint. Curves and motion use the
global weight. For in-place layers, `Clip::into_additive` stores differences of vector
and scalar keys and rotates quaternion keys and their derivatives into reference space.
For a moving layer, `Delta::update` takes the difference after extraction.

## 6. Retargeting and rigs

Rigs map skeletons to roles (#8). Retargeting a clip from one rig to another copies rotations by
role, scales the root and chains by proportions, and restores contacts with IK (feet on the ground,
hands on props) where the clip marks them. A **rig check** in the editor shows the mapping, rest
pose, mirror pairs and limits before anything plays. Non-humanoid rigs (quadrupeds, creatures,
machines) use the same mechanism with their own role sets.

### M4 runtime

#### Rig check and transfer

Build a `core::Rig` from explicit `Mapping` rows. The joint is a pose slot.
Use `Skeleton::joint` at the import boundary. Each role and joint occurs
once. A row needs a TRS joint and an angular cap from zero to π. Both
members of a mirror pair name each other. Use numbered spine links or
application-defined keys for a longer chain or a different body plan.
`Rig::check` gives the editor the validated rows in role order with local
rest transforms and model matrices. The skeleton still lists unbound slots.

`Rig::mirror` works in place on the sampled pose. Choose X or Z as the
lateral axis. Each pair exchanges local offsets from rest. Reflection
negates the lateral translation and the other two components of a
quaternion's vector part. Central roles reflect in place. The same
reflection applies to rigid displacement. Unmapped joints and scalar
curves stay as sampled. Applications that give markers a side should
exchange those ids when routing events.

Compile `Retarget` once for two rigs with corresponding local axes.
Every destination role must exist on the source. Unmapped destination
slots start at rest. Apply the source rotation relative to rest in the
destination's rest frame and cap the result. A translation offset scales
by the ratio of local rest lengths. For the root and zero-length source
offsets use the ratio of the two chain lengths in model space. The caller
selects a contiguous path of 2 to 33 roles, usually a leg. Its ratio also
scales extracted translation. Scale offsets, curves and turns keep their units.

Resolve a `Stance` from two unique marker ids. Test the unwrapped time
against the half-open interval, including across a loop. While active,
supply a `Contact` with three consecutive destination roles, a world
point, a pole and optionally a tip orientation. Pass the destination
transform after root motion. A planted foot keeps the same target. A
grip follows the prop. The solver takes up to 32 targets in order, applies
the rig limits after each solve and measures the largest final position
error. Reach, shared joints and tight limits can leave a residual. The
scale restrictions of the M3 solvers still apply.

#### Packing and error checks

Call `Clip::compress` on an imported clip with 1 to 4096 endpoints and a
tolerance in metres. An endpoint gives a joint and a local offset. Check
the actual point of interest, for example the toe instead of the ankle.
Rigid placement preserves distances. The bound covers playback before
blending, retargeting or IK. Recheck a different skeleton or a scaled
instance in its own metric.

Step and linear tracks store contiguous four-lane unsigned 16-bit keys
with a minimum and step per component. Time stays in seconds. Binary search
and decoding the neighbouring keys need no playback cursor. Normalize
decoded quaternions. Remove constant rest tracks, store other constants
once, collapse step runs and try dropping alternate interior vector keys.
Cubic splines, extracted root tracks, scalar curves and markers stay exact.

For each track compare the keys, including removed knots. A linear vector
difference reaches its maximum at an interval boundary. Keep the rotation
times and reject a change of short arc or of the near-parallel interpolation
branch. Allow eight times the quaternion chord error for its action on a
unit vector, with a floating-point margin. Propagate from the socket to the
root. Start with the offset length `r` and error `e = 0`. At each link let
`s` bound the stretch of either transform and `t` the source translation
length. Use the local translation, scale and rotation errors `dt`, `ds`
and `dq` in that order.

```
e = dt + s * e + (ds + s * dq) * r
r = t + s * r
```

A cubic translation or scale on the protected path forces exact fallback.
A second check compares composed affine poses at the union of key times,
the clip ends and three equally spaced interior samples per interval.
The verification limit is eight million knot times multiplied by the
combined number of joints, channels, curves and endpoints. If a candidate
misses the tolerance, retry without decimation and then keep the original.
Zero tolerance keeps the original directly. `Compression` reports the
envelope, sampled maximum, sample count and joint key payload sizes.
A fallback reports zero samples and equal sizes.

#### Frame budget

Keep the preferred level from `Lod::select` for the next screen-size
decision. Add an importance bias in pixels and cross the dead band around
each threshold before changing levels. Keep this history separate from
temporary budget cuts. `Budget::plan` takes up to one million unique ids
and strictly descending costs ending at zero. It cuts the farthest first,
then lower importance, then larger id. Finish downgrading one character
before moving to the next. The report gives requested and granted units
and the number affected. Costs are estimates set by the application.

Each `LodPlayer` owns the two instances and interpolation buffers. Each
worker borrows one `LodScratch`. Supply inputs to the selected instance.

| Level | Work on a fixed tick |
|---|---|
| Full | Run both passes. |
| Half | Advance by two ticks and output the midpoint, then the saved endpoint. Split the displacement so the two deltas compose to the full motion. Both ticks' events arrive on evaluation. |
| Plain | Run the main graph with each procedural node passing through its input. |
| Cheap | Run a separate graph with the same skeleton and curve ids. The other graph pauses. |
| Frozen | Hold the output with zero displacement and no events. |

A frozen player keeps a pending endpoint until it resumes. Finish a pending
step before switching graphs. Choose half rate where the earlier events and
prediction of the second tick's inputs are acceptable.

## 7. IK and procedural animation

- **Solvers:** analytic two-bone with pole vectors; chains (FABRIK-style and Jacobian-based, with
  joint limits from the rig); look-at and aim with weight distribution along the spine.
- **Foot placement:** ground probes through a `GroundProbe` trait (implemented by the engine over
  Physis casts); foot locking during stance phases from event tracks; pelvis adjustment; slope
  alignment.
- **Hands:** hand placement on props and surfaces, two-handed weapon constraints.
- **Secondary motion:** spring bones and simple dynamics for tails, hair strands, straps — purely
  kinematic; anything that must collide with the world is Physis's or Soma's.

### M3 runtime

Add a pose node of the form `{"IK":[input, operation]}` to a version 1 network.
The [crowd example](../crates/pragma_animation/examples/procedural.json) uses
all nine operations. The update pass requests the input. The pose pass copies
it into the node's own slot before making any changes. Other consumers still
see the original pose. Curves and extracted motion pass through unchanged.
Use a blend or a masked layer to fade a correction.

Joint numbers are **pose slots**. Use `Skeleton::joint` to translate a document
index at import. List contiguous joints from parent to child. M3 takes explicit
limits and axes on the node. Role mapping belongs to M4. The solvers use
metres and radians. They compose the branch up to the root, including fixed
ancestors. Each edited joint must have a TRS channel. A branch with shear,
reflection or nonuniform scale cannot be solved in this metric. At run time
a bad transform, zero-length link or undefined direction gives the input pose
and the first such failure raises `Fault` on that node.

Each operation has one key. In the table, `target`, `pole`, `direction`,
`normal` and `offset` index vector expressions. A pole is a bend direction.
Points and directions are in model space except for the second grip.
An `axis` is a literal triple. Weights are nonnegative with a positive sum.

| Operation | Fields and result |
|---|---|
| `TwoBone` | `joints` (three), `target`, `pole`. Solve the triangle in the pole plane. Clamp reach between the difference and sum of the lengths. A parallel pole uses the previous bend or a deterministic perpendicular. |
| `Fabrik`, `Jacobian` | `joints` (2–33), `target`, `iterations` (1–64), `limits` (one angle per link, 0 to π). FABRIK reaches backwards from the target. The Jacobian transpose uses lever arms and the tip error. Both project the forward pass onto the allowed local rotations about rest, including the root. The tip has no outgoing link. Neither solver stretches a link to reach a distant target. |
| `LookAt` | `joint`, local `axis`, `target`, `limit` (0 to π). Turn from the current orientation towards the point. |
| `Aim` | `joints`, `weights`, local `axis`, `direction`, `limit` (0 to π). Spread the capped turn of the last joint's axis along the spine. |
| `Lean` | `joints`, `weights`, model `axis`, `angle` (scalar expression). Spread a signed turn along the spine. |
| `Hand` | `joints` (three), `target`, `pole`, `normal`. Align wrist +Y to the normal. Optional `second` supplies the other arm's `joints` and `pole` and an `offset` and `normal` in the achieved first wrist frame. Each arm keeps its own reach. |
| `Feet` | `pelvis`, `legs` (one or two), positive `range` and nonnegative `travel`. Each leg has `joints` (hip, knee, ankle), `pole` and `contact`. The hip is a direct child of the pelvis. |
| `Spring` | `joints` (parent and child), positive `omega` in radians/s. A critically damped tip follows the animated position in model space. Project its direction onto the bone, keeping the length. The spring has no collision response. |

#### Foot contacts

A `contact` is `[player, track, down, up]`. Give the track one marker of each
id. Stance starts at down and ends just before up. The compiler resolves both
times. Update reads the active player's interval, so a sync follower, reverse
playback and a full event buffer all use the same rule. Count cycles from down
to keep a stance across the loop boundary and release it across a skipped swing.

Set `NetworkInstance::set_world` to the character transform at the sample.
Call `pose_on` or `Lane::frame_on` with a `GroundProbe`. The ordinary `pose` and
`frame` calls supply no new hits. A ray starts `range` above the animated ankle
and ends that far below it along world −Y. A hit gives a point and an upward
normal. During stance keep the first hit and the aligned sole orientation in
world space. A swinging foot clears the surface. The lowest required correction
sets the pelvis height, accounting for the horizontal reach of a planted leg.
Clamp the change to ±`travel`. A target outside the remaining reach can slip.

Each active spring or foot node reads the same starting state on repeated
pose calls in one tick. The next update takes the last result. Deactivation
clears the history. The instance memory limit includes both copies (#22).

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

## 13. Crates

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

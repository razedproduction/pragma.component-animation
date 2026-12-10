# pragma.component-animation

**pragma.component-animation** is the pure-Rust animation system of the pragma ecosystem: animation
**networks** of state machines, blend trees, IK and procedural nodes, evaluated in parallel on the
pragma.core pool; clips, skeletons and retargeting between bodies of any proportions; motion
matching with inertialized transitions; and an extension API through which physical behaviour —
the Soma plugin — runs as nodes of the same network.

## Status

**0.0.1: design (M0).** There is no code yet. See the [architecture](docs/architecture.md), the
[roadmap](docs/roadmap.md) and the [decision log](DECISIONS.md).

## Place in the pragma ecosystem

```
game                       networks authored in the editor, parameters set by gameplay and AI
pragma.engine              pragma_engine_animation: networks per entity, phases, skinning output
Soma (plugins-characters)  dynamic body behaviour as extension nodes of the network
pragma_animation           <- this repository: networks, clips, IK, retargeting, motion matching
pragma_core, pragma_math   the pool and the executor; math types
```

The animation component owns **what the body should do**; Soma owns **what a simulated body does
when physics has a say** (DECISIONS #2). The visual network editor and the live network debugger
are panels of pragma.component-editor over this component's data and inspection API.

## Design at a glance

- **Networks** of nodes: clip players, blend trees (1D, 2D, additive, partial by masks), state
  machines with conditions and timed transitions, IK and procedural nodes, motion matching, and
  extension nodes. A network is data (a versioned asset), compiled once, instanced per character.
- **Synchronized blending** by event tracks (foot phases), so walk and run never cross their feet.
- **Evaluation as a task graph** on the pool: many characters in parallel, pose buffers from a
  pool, no allocation per frame, levels of detail from full to frozen.
- **Retargeting** between skeletons through rig definitions; **any proportions**, as in Soma.
- **IK and procedural animation**: two-bone, chain, look-at, aim, foot placement on uneven ground
  with Physis casts, hand placement.
- **Motion matching** with a feature database and inertialization.
- **Deterministic** like the rest of pragma: a network's output is a function of its inputs, so
  replays and Moment Replay (Kairos) work for animation too.

## Reliability

The ecosystem's rules: pure Rust, no panics in the library, typed errors, no own threads,
deterministic results on any worker count, untrusted assets with limits, CI on Windows and Linux.

## License

[MIT](LICENSE) © 2026 razed

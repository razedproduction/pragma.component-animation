<p align=center>
<img width="160" alt="ChoreiaAsset-24@4 167x" src="https://github.com/user-attachments/assets/9b715668-ea78-4b2a-a9cf-69a3b2bd00d6" />
</p>

# Choreia

**Choreia** (Greek χορεία, "the dance in unison": many movements kept in step) is the pure-Rust
animation system of the pragma ecosystem: animation
**networks** of state machines, blend trees, IK and procedural nodes, evaluated in parallel on the
pragma.core pool; clips, skeletons and retargeting between bodies of any proportions; motion
matching with inertialized transitions; and an extension API through which physical behaviour —
the Soma plugin — runs as nodes of the same network.

The approach is named **Choreographic Networks**: the movement of a body is composed, not played
back — clips, blends, state machines, IK, procedural rules, motion matching and physical behaviour
are nodes of one network, kept in step by shared phases (DECISIONS #14, #15). The repository is
`pragma.component-animation`, the crate is `pragma_animation`.

## Status

**0.4.0 (M4).** A [rig](docs/architecture.md#m4-runtime) gives joints roles,
mirror partners and angular limits. Transfer a pose to a different body,
check compressed clips at the hands and feet and fit a crowd to a frame budget.

A [network](crates/pragma_animation/examples/procedural.json)
can plant a foot on a slope, aim along the spine and keep both hands on a prop.
The [pose nodes](docs/architecture.md#m3-runtime) use the solvers in `ik`.
The engine supplies the ground query. Each character keeps its own contacts
and springs alongside the clocks and state machines of [M2](docs/architecture.md#m2-runtime).

```bash
cargo run --locked --release --example anim_sim
cargo bench --locked --bench throughput
```

The example runs four crowds of 10 000 characters. M4 adds a
[budgeted replay](crates/pragma_animation/examples/detail/mod.rs) to the M1 clips,
M2 network and M3 procedural network.
Each frame must match on one and four workers and agree with its saved hash. See the [roadmap](docs/roadmap.md) for
the engine test, the [architecture](docs/architecture.md) for the import contract and
the [decision log](DECISIONS.md) for the dependencies.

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

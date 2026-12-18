# Contributing

## Before a PR

```bash
cargo fmt --all
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo doc --workspace --no-deps --all-features
cargo run --locked --release --example anim_sim
cargo bench --locked --bench throughput
python tools/audit_workspace.py .
cargo deny check
```

## Where code goes

The crates and their layers are in `layers.toml` (architecture §13). A crate depends only on lower
layers. The component never depends on Soma, Physis, the ECS, the renderer or the editor
(DECISIONS #1, #2, #7): what they need from it is a public API here; what it needs from them is a
trait the engine implements (for example `GroundProbe`, architecture §7).

## Rules

- No panics in library crates: no `unwrap`/`expect`/`panic!`/indexing; typed errors
  (`AnimationError`, `#[non_exhaustive]`). Assets are untrusted input: validate with limits.
- No allocation in a warm frame: pose buffers and per-node memory come from pools (DECISIONS #5).
- Determinism (DECISIONS #10, from M1): output is a function of the network, the instance state
  and the inputs; math through `pragma_math`; fixed chunking; the pose hashes of `anim_sim` on 1
  and N workers must not change unless the PR says why.
- Sources (DECISIONS #3): public research, public documentation and black-box observation of
  released games only. Never proprietary SDK source in any form, including leaked or decompiled
  copies. Third-party trademarks stay out of the API and the docs.

## `unsafe`

Forbidden (`#![forbid(unsafe_code)]`, DECISIONS #13). Changing that needs a decision record first.

## Dependencies

- Pure Rust only (`deny.toml`). A new dependency needs a row in `DECISIONS.md`.
- Versions go only into `[workspace.dependencies]`; in the crate, `{ workspace = true }`.

## Commits

[Conventional Commits](https://www.conventionalcommits.org/): `feat(network): ...`,
`fix(clip): ...`, `docs: ...`, `ci: ...`. A breaking change is `feat(network)!: ...` plus an entry
in `CHANGELOG.md`.

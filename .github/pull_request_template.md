## What and why

<!-- Briefly: what changes and which roadmap milestone (M0–M9) / task it closes. -->

## Checklist

- [ ] `cargo fmt`, `clippy -D warnings`, `cargo test` pass locally
- [ ] `python tools/audit_workspace.py .` is clean
- [ ] New public items are documented, with a doctest example
- [ ] No panics, no allocation in a warm frame on the evaluation path
- [ ] Pose hashes unchanged, or the change is explained (from M1)
- [ ] No `unsafe` (`#![forbid(unsafe_code)]`)
- [ ] A new dependency or exception is recorded in `DECISIONS.md`
- [ ] `CHANGELOG.md` is updated (for notable changes)

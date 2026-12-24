# VigNav

Deterministic navigation for RTS games, in Rust: navmesh, pathfinding and
steering that give the same result on every machine in a lockstep match.
A personal project of the owner's.

`README.md` is the source of truth for what VigNav does, its conventions, its
limits and the roadmap. Read it before any work, and keep it current in the
same commit as each change. This file holds the working rules.

## Working rules ("I" is the owner, "you" is Claude)

1. No branches and no pull requests (2026-12-18). Commit on `main` in small,
   clearly described commits. Ask me before each push, then run
   `git push origin main` yourself and read CI with `gh`. Do not hand me
   commands to run.
2. Write every question to me in ASD-STE100 (Simplified Technical English):
   short sentences, active voice, one topic a sentence (2026-12-04).
3. Plan and supervise on Fable at Extra effort. Build with Sonnet subagents at
   Extra effort, and review what they return before you report (2026-12-04).
4. Before building a milestone, show me the plan and wait for my OK (as for
   Milestone 4, 2026-12-16).

## Rules of the code

These come from the README's Conventions, and every change keeps them:

- Coordinates are integer millimetres (`i32`). Everything the simulation reads
  uses exact integer arithmetic: no floats, no platform math library.
- No iteration over hash containers. Ties break by polygon id.
- Results match bit for bit on Linux, macOS and Windows.
- Zero dependencies. `unsafe` is denied in the crate. The one `unsafe` in the
  repository is the counting allocator in `examples/timing.rs`.
- Rust edition 2024, toolchain pinned in `rust-toolchain.toml`.

## Before each commit

```bash
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --check
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps
```

- **Fingerprints.** `tests/suite/determinism.rs` holds the recorded
  fingerprints (`RECORDED`, `RECORDED_GROUND`, `RECORDED_MOTION`,
  `RECORDED_STEERING`, `RECORDED_GROUPS`, `RECORDED_COSTS`,
  `RECORDED_COST_MOTION`, `RECORDED_TOWN`, `RECORDED_HEIGHTS`,
  `RECORDED_TURNING`, `RECORDED_SIDES`, `RECORDED_ORDERS`). Change one only
  when the change in behaviour is meant, and say in the commit message which
  ones changed and why.
  They are checked on Linux and Windows only by CI, after a push; until then
  they are "not checked".
- **Speed.** For a change that touches speed, run
  `cargo run --release --example timing` and compare with the README's
  figures. Timings on a busy machine are noisy: check `uptime` and say what the
  load was.
- **Experiments.** Remove experiment code before the commit.

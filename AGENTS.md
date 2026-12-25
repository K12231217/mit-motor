# mit-motor

Repository source code is truth. Entry points: `cargo xtask help`, `cargo xtask verify`.
Run `cargo xtask verify` as the single atomic offline gate before finishing; partial subcommands alone do not prove readiness. Do not modify Tier-1 frozen paths listed in `governance/policy.json`.

## Hard priors (no_std Cortex-M4F, <= 15 lines)

- Pure crates (`foc-fast-core`, `algorithms`, `motor-safety`) forbid `unsafe`, `unwrap`/`expect`, and runtime indexing (`a[i]`): use destructuring, iterators, `.get()`, or compile-time literal indexing.
- In ARM `no_std` Release builds, `f32::clamp`, `slice::rotate_right`, and dynamic sub-slicing pull in `core::fmt`/`flt2dec` panic paths (+7-20 KiB Flash): use explicit `if/else` clamps and explicit shifts.
- Keep 20 kHz ISR-reachable paths free of soft-float/soft-int-div (`__aeabi_f*`/`__aeabi_d*`/`__aeabi_*div*`), `cpsid` (use `BASEPRI` only), `wfi`/`wfe`, `udf`/`bkpt`, heap allocation, and indirect calls.
- Preserve `init()` hardware/startup call ordering, `.ccmram.text` placement, `#[inline(never)]` frame boundaries, atomic `Ordering`, sealed fields, and `compile_fail` doctests; keep cognitive complexity <= 20.
- Comments state current physics/contracts only (no history/patch justifications or `/* ... */`).

## YAGNI project rule

Apply [`docs/yagni-rule.md`](docs/yagni-rule.md) to all code generation, changes, refactoring, review, and requirement implementation. Priority: explicit existing project specifications > YAGNI rule > general coding style.

## Project skills

- [`yagni-embedded-code-review`](.agents/skills/yagni-embedded-code-review/SKILL.md): embedded YAGNI code review.

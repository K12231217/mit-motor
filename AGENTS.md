# mit-motor

Repository source code is truth. Entry points: `cargo xtask help`, `cargo xtask verify`.
Run relevant `cargo test -p <crate>` after edits. Do not modify Tier-1 frozen paths listed in `governance/policy.json`.

## YAGNI project rule

Apply [`docs/yagni-rule.md`](docs/yagni-rule.md) to all code generation, changes, refactoring, review, and requirement implementation. Priority: explicit existing project specifications > YAGNI rule > general coding style.

## Project skills

- [`yagni-embedded-code-review`](.agents/skills/yagni-embedded-code-review/SKILL.md): embedded YAGNI code review.

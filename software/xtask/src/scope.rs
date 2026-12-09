//! Tier-1 / Tier-2 / Role path-scope diff gate (`cargo xtask scope-check`).
//!
//! Mechanically enforces:
//! - Tier-1 Physical Survival Lock (`software/bsp/**`, `memory.x`, `policy.json`, etc.)
//!   frozen across `prod`, `explore`, and `adjudicator` modes (exit 42).
//! - Tier-2 Architecture & Oracle Lock (`contracts`, `xtask`, `.agents`, `AGENTS.md`,
//!   `quotas.json`, `**/tests.rs`) locked in `prod` mode, plus `--allow` allowlist and
//!   zero new `#[allow(...)]` / `unsafe` in added diff lines (exit 42).
//! - Exploration isolation (`explore` stamps `.scratch/EXPLORATION_ONLY`; `merge` rejects it).
//! - Adjudicator read-only on business code (`adjudicator` cannot edit business `.rs` files).
//! - Read-only impact probe (`probe` passes only on an empty changed set).
//! - Agent read-only bench receipt (`governance/bench-receipt.json` survives every agent mode).

use std::collections::BTreeSet;
use std::path::Path;
use std::process::Command;

use crate::fs::code_only;
use crate::policy::{
    is_known_sandbox_role, matches_any, resolve_allow_paths, resolve_role, Policy, SandboxRole,
};
use crate::{TaskError, EXIT_CIRCUIT_SCOPE};

/// Marker written by `explore` mode so exploratory worktrees can never be merged cleanly.
pub const EXPLORATION_MARKER: &str = ".scratch/EXPLORATION_ONLY";

/// Receipts only a non-sandbox human may rewrite; agents can read but never tamper.
pub const AGENT_READONLY_RECEIPT_PATHS: [&str; 1] = ["governance/bench-receipt.json"];

/// Iron Plate read-only anchors: physics ground truth that execution agents may never rewrite.
///
/// Built into `xtask` so the lock survives a lost/edited `governance/policy.json`; the
/// Tier-1 mirror is a separate human-approved change.
pub const IRON_PLATE_PATHS: [&str; 3] = [
    "anchors/hardware_golden/",
    "governance/provenance.json",
    "software/sim-replay/tests/physics_anchors.rs",
];

fn is_iron_plate(path: &str) -> bool {
    IRON_PLATE_PATHS
        .iter()
        .any(|entry| crate::policy::matches_path(path, entry))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Prod,
    Explore,
    Probe,
    Adjudicator,
    Merge,
}

impl Mode {
    fn parse(s: &str) -> Result<Self, String> {
        match s {
            "prod" => Ok(Mode::Prod),
            "explore" => Ok(Mode::Explore),
            "probe" => Ok(Mode::Probe),
            "adjudicator" => Ok(Mode::Adjudicator),
            "merge" => Ok(Mode::Merge),
            other => Err(format!(
                "invalid --mode `{other}` (expected prod|explore|probe|adjudicator|merge)"
            )),
        }
    }
}

pub struct ScopeOpts {
    pub mode: Mode,
    pub base: Option<String>,
    pub allow: Vec<String>,
    pub committed_only: bool,
    pub allow_constitutional: bool,
}

/// CLI entry: `cargo xtask scope-check --mode <prod|explore|probe|adjudicator|merge> ...`.
pub fn run(args: &[String]) -> Result<(), TaskError> {
    let opts = parse_args(args).map_err(TaskError::generic)?;
    check(&opts)
}

pub fn check(opts: &ScopeOpts) -> Result<(), TaskError> {
    let policy = Policy::load().map_err(TaskError::generic)?;
    let disk_role = SandboxRole::load_default();
    let env_role = std::env::var("MIT_MOTOR_ROLE").ok();
    let role = resolve_role(env_role.as_deref(), disk_role.as_ref());

    let mut allow = opts.allow.clone();
    if allow.is_empty() {
        let env_allow = std::env::var("MIT_MOTOR_ALLOW_PATHS").ok();
        allow = resolve_allow_paths(env_allow.as_deref(), disk_role.as_ref());
    }

    if opts.mode == Mode::Merge && Path::new(EXPLORATION_MARKER).exists() {
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: EXPLORATION_NOT_MERGEABLE ({EXPLORATION_MARKER} exists; \
                 discard exploratory code and re-implement cleanly in a prod sandbox)"
            ),
        ));
    }

    let base_ref = resolve_base(opts.base.as_deref()).map_err(TaskError::generic)?;
    let changed = collect_changed_paths(base_ref.as_deref(), opts.committed_only)
        .map_err(TaskError::generic)?;

    let violations = evaluate_scope(
        &policy,
        opts.mode,
        &changed,
        &allow,
        opts.allow_constitutional,
        &role,
    )?;

    if !violations.is_empty() {
        println!("FAIL  scope-check ({:?})", opts.mode);
        for v in &violations {
            println!("          {v}");
        }
        let tag = match opts.mode {
            Mode::Adjudicator => "CIRCUIT_BREAK: ADJUDICATOR_NO_BIZ_PATCH",
            _ => "CIRCUIT_BREAK: OUT_OF_SCOPE",
        };
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!("{tag} ({} violation(s))", violations.len()),
        ));
    }

    if opts.mode == Mode::Prod {
        let added_hits = scan_added_diff_lines(base_ref.as_deref(), &changed, opts.committed_only)
            .map_err(TaskError::generic)?;
        if !added_hits.is_empty() {
            println!("FAIL  scope-check (prod added-line guard)");
            for h in &added_hits {
                println!("          {h}");
            }
            return Err(TaskError::with_code(
                EXIT_CIRCUIT_SCOPE,
                format!(
                    "CIRCUIT_BREAK: OUT_OF_SCOPE (forbidden #[allow]/unsafe in {} added line(s))",
                    added_hits.len()
                ),
            ));
        }
    }

    if opts.mode == Mode::Explore {
        if let Some(parent) = Path::new(EXPLORATION_MARKER).parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let _ = std::fs::write(
            EXPLORATION_MARKER,
            "EXPLORATION WORKTREE — deliver conclusions only; do NOT merge.\n",
        );
    }

    println!(
        "PASS  scope-check ({:?}): {} path(s) verified",
        opts.mode,
        changed.len()
    );
    Ok(())
}

/// Pure policy evaluator (unit-tested directly without shelling out to git).
pub fn evaluate_scope(
    policy: &Policy,
    mode: Mode,
    changed: &[String],
    allow: &[String],
    allow_constitutional: bool,
    role: &str,
) -> Result<Vec<String>, TaskError> {
    if role.starts_with("sandbox") && !is_known_sandbox_role(role) {
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: UNKNOWN_SANDBOX_ROLE (`{role}` fails closed; \
                 expected sandbox-prod|sandbox-explore|sandbox-probe)"
            ),
        ));
    }

    // Read-only impact probe: any repository mutation (tracked or untracked) is a hard stop.
    if mode == Mode::Probe && !changed.is_empty() {
        println!("FAIL  scope-check (read-only impact probe)");
        for path in changed {
            println!("          mutated path: {path}");
        }
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: PROBE_READ_ONLY_VIOLATION ({} path(s) mutated)",
                changed.len()
            ),
        ));
    }

    let is_agent_role = role.starts_with("sandbox") || role == "adjudicator";
    let constitutional_ok = mode == Mode::Merge && allow_constitutional && !is_agent_role;

    let mut receipt_hits = Vec::new();
    for path in changed {
        if AGENT_READONLY_RECEIPT_PATHS
            .iter()
            .any(|entry| crate::policy::matches_path(path, entry))
            && !constitutional_ok
        {
            receipt_hits.push(format!(
                "AGENT_READONLY_RECEIPT: {path} is agent read-only (human constitutional merge only)"
            ));
        }
    }
    if !receipt_hits.is_empty() {
        println!("FAIL  scope-check (agent read-only bench receipt)");
        for h in &receipt_hits {
            println!("          {h}");
        }
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: AGENT_READONLY_RECEIPT ({} file(s))",
                receipt_hits.len()
            ),
        ));
    }

    // Iron Plate lock applies in every mode: `prod`/`explore` unconditionally, and
    // adjudicator too, so only a human constitutional `merge` can rewrite ground truth.
    // Checked before generic Tier-1 so callers always see the specific IRON_PLATE_LOCK reason.
    let mut iron_hits = Vec::new();
    for path in changed {
        if is_iron_plate(path) && !constitutional_ok {
            iron_hits.push(format!(
                "IRON_PLATE_LOCK: {path} is a read-only physics/hardware anchor"
            ));
        }
    }
    if !iron_hits.is_empty() {
        println!("FAIL  scope-check (Iron Plate read-only lock)");
        for h in &iron_hits {
            println!("          {h}");
        }
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!(
                "CIRCUIT_BREAK: IRON_PLATE_LOCK ({} file(s))",
                iron_hits.len()
            ),
        ));
    }

    let mut tier1_hits = Vec::new();
    for path in changed {
        if policy.is_tier1(path) && !constitutional_ok {
            tier1_hits.push(format!("Tier-1 frozen path modified: {path}"));
        }
    }
    if !tier1_hits.is_empty() {
        println!("FAIL  scope-check (Tier-1 Physical Survival Lock)");
        for h in &tier1_hits {
            println!("          {h}");
        }
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            format!("CIRCUIT_BREAK: TIER1_FROZEN ({} file(s))", tier1_hits.len()),
        ));
    }

    let mut violations = Vec::new();

    match mode {
        Mode::Prod => {
            if allow.is_empty() {
                return Err(TaskError::generic(
                    "scope-check --mode prod requires at least one --allow <path-prefix> (or MIT_MOTOR_ALLOW_PATHS)"
                        .to_string(),
                ));
            }
            for path in changed {
                if policy.is_tier2(path) {
                    violations.push(format!("Tier-2 locked path forbidden in prod: {path}"));
                    continue;
                }
                if policy.is_oracle(path) {
                    violations.push(format!("Oracle test file locked in prod: {path}"));
                    continue;
                }
                if !matches_any(path, allow) {
                    violations.push(format!(
                        "path outside assigned sandbox allowlist ({}): {path}",
                        allow.join(", ")
                    ));
                }
            }
        }
        Mode::Explore => {
            // Tier-1 already checked above; Tier-2 is open in explore mode.
        }
        Mode::Probe => {
            // Read-only: an empty changed set was already verified above.
        }
        Mode::Adjudicator => {
            for path in changed {
                if policy.is_business_code(path) {
                    violations.push(format!(
                        "Adjudicator is read-only on business code (re-dispatch sandbox instead): {path}"
                    ));
                } else if !policy.is_adjudicator_writable(path) {
                    violations.push(format!("path outside adjudicator_writable_paths: {path}"));
                }
            }
        }
        Mode::Merge => {
            // Tier-1 and EXPLORATION_ONLY marker already verified above.
        }
    }

    Ok(violations)
}

fn parse_args(args: &[String]) -> Result<ScopeOpts, String> {
    let mut mode: Option<Mode> = None;
    let mut base: Option<String> = None;
    let mut allow: Vec<String> = Vec::new();
    let mut committed_only = false;
    let mut allow_constitutional = false;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => {
                let val = args.get(i + 1).ok_or_else(usage)?;
                mode = Some(Mode::parse(val)?);
                i += 2;
            }
            "--base" => {
                let val = args.get(i + 1).ok_or_else(usage)?;
                base = Some(val.clone());
                i += 2;
            }
            "--allow" => {
                let val = args.get(i + 1).ok_or_else(usage)?;
                allow.push(val.replace('\\', "/"));
                i += 2;
            }
            "--committed-only" => {
                committed_only = true;
                i += 1;
            }
            "--allow-constitutional" => {
                allow_constitutional = true;
                i += 1;
            }
            other => return Err(format!("unexpected argument `{other}`\n{}", usage())),
        }
    }

    let mode = mode.ok_or_else(usage)?;
    Ok(ScopeOpts {
        mode,
        base,
        allow,
        committed_only,
        allow_constitutional,
    })
}

fn usage() -> String {
    "usage: cargo xtask scope-check --mode <prod|explore|probe|adjudicator|merge> [--base <ref>] [--allow <path-prefix>]... [--committed-only] [--allow-constitutional]"
        .to_string()
}

fn resolve_base(explicit: Option<&str>) -> Result<Option<String>, String> {
    if let Some(b) = explicit {
        if b.bytes().all(|c| c == b'0') {
            return Ok(None);
        }
        return Ok(Some(b.to_string()));
    }
    if let Ok(env_base) = std::env::var("TIER_BASE") {
        if !env_base.is_empty() && !env_base.bytes().all(|c| c == b'0') {
            return Ok(Some(env_base));
        }
    }
    let ok = Command::new("git")
        .args(["rev-parse", "--verify", "origin/main"])
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false);
    if ok {
        Ok(Some("origin/main".to_string()))
    } else {
        Ok(Some("HEAD".to_string()))
    }
}

pub(crate) fn collect_changed_paths(
    base: Option<&str>,
    committed_only: bool,
) -> Result<Vec<String>, String> {
    let mut set = BTreeSet::new();

    if let Some(b) = base {
        let range = format!("{b}...HEAD");
        let out = Command::new("git")
            .args(["diff", "--name-only", &range])
            .output()
            .map_err(|e| format!("cannot run git diff: {e}"))?;
        if !out.status.success() {
            return Err(format!(
                "git diff {range} failed: {}",
                String::from_utf8_lossy(&out.stderr).trim()
            ));
        }
        for line in String::from_utf8_lossy(&out.stdout).lines() {
            let p = line.trim().replace('\\', "/");
            if !p.is_empty() && !is_ignored_scratch_or_target(&p) {
                set.insert(p);
            }
        }
    }

    if !committed_only {
        let out = Command::new("git")
            .args(["status", "--porcelain", "-uall"])
            .output()
            .map_err(|e| format!("cannot run git status: {e}"))?;
        if !out.status.success() {
            return Err(format!(
                "git status failed: {}",
                String::from_utf8_lossy(&out.stderr).trim()
            ));
        }
        for line in String::from_utf8_lossy(&out.stdout).lines() {
            if line.len() < 4 {
                continue;
            }
            let raw = line[3..].trim();
            // Handle rename syntax `old -> new`.
            let p = raw
                .rsplit_once(" -> ")
                .map(|(_, new)| new)
                .unwrap_or(raw)
                .trim_matches('"')
                .replace('\\', "/");
            if !p.is_empty() && !is_ignored_scratch_or_target(&p) {
                set.insert(p);
            }
        }
    }

    Ok(set.into_iter().collect())
}

fn is_ignored_scratch_or_target(path: &str) -> bool {
    if path.starts_with(".scratch/") && path != ".scratch/handoff.md" {
        return true;
    }
    path == "target"
        || path.starts_with("target/")
        || path.contains("/target/")
        || path.starts_with(".embeddedskills/")
}

/// Scan added Rust diff lines (and new untracked `.rs` files) for forbidden `#[allow` / `unsafe`.
fn scan_added_diff_lines(
    base: Option<&str>,
    changed: &[String],
    committed_only: bool,
) -> Result<Vec<String>, String> {
    let rs_files: Vec<&String> = changed.iter().filter(|p| p.ends_with(".rs")).collect();
    if rs_files.is_empty() {
        return Ok(Vec::new());
    }

    let mut hits = Vec::new();
    let rev = base.unwrap_or("HEAD");
    let mut cmd = Command::new("git");
    cmd.args(["diff", "-U0"]);
    if committed_only {
        cmd.arg(format!("{rev}...HEAD"));
    } else {
        cmd.arg(rev);
    }
    cmd.arg("--");
    for f in &rs_files {
        cmd.arg(f);
    }
    let out = cmd
        .output()
        .map_err(|e| format!("cannot run git diff for added-line scan: {e}"))?;
    if out.status.success() {
        let diff_text = String::from_utf8_lossy(&out.stdout);
        hits.extend(scan_diff_text_for_forbidden(&diff_text));
    }

    // Also scan untracked `.rs` files (not shown in `git diff <rev>`).
    if !committed_only {
        let untracked = Command::new("git")
            .args(["ls-files", "--others", "--exclude-standard"])
            .output()
            .map_err(|e| format!("cannot run git ls-files: {e}"))?;
        if untracked.status.success() {
            for line in String::from_utf8_lossy(&untracked.stdout).lines() {
                let p = line.trim().replace('\\', "/");
                if !p.ends_with(".rs") || is_ignored_scratch_or_target(&p) {
                    continue;
                }
                if let Ok(src) = std::fs::read_to_string(&p) {
                    for (idx, l) in src.lines().enumerate() {
                        if let Some(reason) = forbidden_added_code_line(l) {
                            hits.push(format!("{p}:{}: {reason}: {}", idx + 1, l.trim()));
                        }
                    }
                }
            }
        }
    }

    Ok(hits)
}

fn scan_diff_text_for_forbidden(diff: &str) -> Vec<String> {
    let mut hits = Vec::new();
    let mut cur_file = String::new();
    for raw in diff.lines() {
        let line = raw.trim_end_matches('\r');
        if let Some(rest) = line.strip_prefix("+++ b/") {
            cur_file = rest.to_string();
            continue;
        }
        if let Some(added) = line.strip_prefix('+') {
            if line.starts_with("+++") {
                continue;
            }
            if let Some(reason) = forbidden_added_code_line(added) {
                hits.push(format!("{cur_file}: {reason}: {}", added.trim()));
            }
        }
    }
    hits
}

fn forbidden_added_code_line(line: &str) -> Option<&'static str> {
    let code = code_only(line);
    if code.contains("#[allow(") || code.contains("#![allow(") {
        return Some("unauthorized #[allow(...)]");
    }
    if code.contains("unsafe") && !code.contains("unsafe_code") {
        return Some("unauthorized unsafe");
    }
    None
}

#[cfg(test)]
mod tests {
    use super::{evaluate_scope, scan_diff_text_for_forbidden, Mode, IRON_PLATE_PATHS};
    use crate::policy::load_repo_policy;
    use crate::EXIT_CIRCUIT_SCOPE;

    #[test]
    fn tier1_bsp_is_frozen_in_all_agent_modes() {
        let policy = load_repo_policy();
        let changed = vec!["software/bsp/src/motor/bus_pwm.rs".to_string()];
        let allow = vec!["software/bsp/".to_string()];

        for mode in [Mode::Prod, Mode::Explore, Mode::Adjudicator] {
            let err = evaluate_scope(&policy, mode, &changed, &allow, true, "sandbox-prod")
                .expect_err("Tier-1 bsp must fail");
            assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        }

        // Merge without constitutional flag also fails.
        let err = evaluate_scope(&policy, Mode::Merge, &changed, &[], false, "")
            .expect_err("merge without constitutional approval must fail");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);

        // Merge WITH human constitutional flag succeeds.
        let ok = evaluate_scope(&policy, Mode::Merge, &changed, &[], true, "")
            .expect("human constitutional merge");
        assert!(ok.is_empty());
    }

    #[test]
    fn prod_mode_locks_tier2_oracles_and_enforces_allowlist() {
        let policy = load_repo_policy();
        let allow = vec!["software/foc-fast-core/src/motor/chain_pid.rs".to_string()];

        // Allowed module passes.
        let ok = evaluate_scope(
            &policy,
            Mode::Prod,
            &["software/foc-fast-core/src/motor/chain_pid.rs".to_string()],
            &allow,
            false,
            "sandbox-prod",
        )
        .expect("allowed edit");
        assert!(ok.is_empty());

        // Tier-2 contract edit fails.
        let hits = evaluate_scope(
            &policy,
            Mode::Prod,
            &["software/contracts/src/motor/protocol_types.rs".to_string()],
            &allow,
            false,
            "sandbox-prod",
        )
        .expect("returns violations");
        assert!(!hits.is_empty());

        // Oracle tests.rs edit fails even inside same folder.
        let dir_allow = vec!["software/foc-fast-core/src/motor/chain_pid".to_string()];
        let hits = evaluate_scope(
            &policy,
            Mode::Prod,
            &["software/foc-fast-core/src/motor/chain_pid/tests.rs".to_string()],
            &dir_allow,
            false,
            "sandbox-prod",
        )
        .expect("returns violations");
        assert!(!hits.is_empty());

        // Out-of-sandbox module edit fails.
        let hits = evaluate_scope(
            &policy,
            Mode::Prod,
            &["software/foc-fast-core/src/motor/chain_svpwm.rs".to_string()],
            &allow,
            false,
            "sandbox-prod",
        )
        .expect("returns violations");
        assert!(!hits.is_empty());
    }

    #[test]
    fn adjudicator_can_edit_contracts_and_tests_but_never_business_code() {
        let policy = load_repo_policy();

        let ok = evaluate_scope(
            &policy,
            Mode::Adjudicator,
            &[
                "software/contracts/src/motor/protocol_types.rs".to_string(),
                "software/foc-fast-core/src/motor/chain_pid/tests.rs".to_string(),
                "governance/quotas.json".to_string(),
            ],
            &[],
            false,
            "adjudicator",
        )
        .expect("adjudicator allowed");
        assert!(ok.is_empty());

        let hits = evaluate_scope(
            &policy,
            Mode::Adjudicator,
            &["software/foc-fast-core/src/motor/chain_pid.rs".to_string()],
            &[],
            false,
            "adjudicator",
        )
        .expect("violations");
        assert!(!hits.is_empty());
    }

    #[test]
    fn iron_plates_are_frozen_in_prod_and_explore_even_with_allowlist() {
        let policy = load_repo_policy();
        let changed = IRON_PLATE_PATHS.map(|p| {
            if p.ends_with('/') {
                format!("{p}MANIFEST.json")
            } else {
                p.to_string()
            }
        });
        let allow = vec![
            "software/sim-replay/".to_string(),
            "anchors/".to_string(),
            "governance/".to_string(),
            "software/".to_string(),
        ];

        for mode in [Mode::Prod, Mode::Explore] {
            for path in &changed {
                let err = evaluate_scope(
                    &policy,
                    mode,
                    std::slice::from_ref(path),
                    &allow,
                    false,
                    "sandbox-prod",
                )
                .expect_err("iron plate must stay read-only");
                assert_eq!(err.code, EXIT_CIRCUIT_SCOPE, "path={path}");
                assert!(
                    err.message.contains("IRON_PLATE_LOCK"),
                    "path={path}: {}",
                    err.message
                );
            }
        }
    }

    #[test]
    fn iron_plates_need_human_constitutional_merge_not_agent_flag() {
        let policy = load_repo_policy();
        let changed = IRON_PLATE_PATHS.map(|p| {
            if p.ends_with('/') {
                format!("{p}MANIFEST.json")
            } else {
                p.to_string()
            }
        });

        for path in &changed {
            let err = evaluate_scope(
                &policy,
                Mode::Adjudicator,
                std::slice::from_ref(path),
                &[],
                true,
                "adjudicator",
            )
            .expect_err("adjudicator cannot rewrite ground truth");
            assert!(err.message.contains("IRON_PLATE_LOCK"), "{path}");

            let err = evaluate_scope(
                &policy,
                Mode::Merge,
                std::slice::from_ref(path),
                &[],
                false,
                "",
            )
            .expect_err("merge without approval must fail");
            assert!(err.message.contains("IRON_PLATE_LOCK"), "{path}");

            let ok = evaluate_scope(
                &policy,
                Mode::Merge,
                std::slice::from_ref(path),
                &[],
                true,
                "",
            )
            .expect("human constitutional merge");
            assert!(ok.is_empty(), "{path}");
        }
    }

    #[test]
    fn added_diff_guard_catches_allow_and_unsafe() {
        let diff = "\
+++ b/software/foc-fast-core/src/motor/chain_pid.rs
+@@ -10,0 +11,2 @@
+// comment mentioning #[allow(clippy::unwrap_used)] is ignored
+#[allow(clippy::indexing_slicing)]
+unsafe fn sneak() {}
";
        let hits = scan_diff_text_for_forbidden(diff);
        assert_eq!(hits.len(), 2);
    }

    #[test]
    fn probe_mode_only_passes_on_an_empty_changed_set() {
        let policy = load_repo_policy();

        let ok = evaluate_scope(&policy, Mode::Probe, &[], &[], false, "sandbox-probe")
            .expect("clean probe");
        assert!(ok.is_empty());

        let err = evaluate_scope(
            &policy,
            Mode::Probe,
            &["software/contracts/src/lib.rs".to_string()],
            &["software/contracts/".to_string()],
            false,
            "sandbox-probe",
        )
        .expect_err("any mutation breaks read-only probe");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        assert!(err.message.contains("PROBE_READ_ONLY_VIOLATION"));
    }

    #[test]
    fn bench_receipt_is_agent_readonly_and_human_constitutional_only() {
        let policy = load_repo_policy();
        let changed = vec!["governance/bench-receipt.json".to_string()];
        let allow = vec!["governance/".to_string()];

        for (mode, role) in [
            (Mode::Prod, "sandbox-prod"),
            (Mode::Explore, "sandbox-explore"),
            (Mode::Probe, "sandbox-probe"),
            (Mode::Adjudicator, "adjudicator"),
        ] {
            let err = evaluate_scope(&policy, mode, &changed, &allow, false, role)
                .expect_err("agents may never rewrite the bench receipt");
            assert_eq!(err.code, EXIT_CIRCUIT_SCOPE, "role={role}");
        }

        let err = evaluate_scope(&policy, Mode::Merge, &changed, &[], true, "sandbox-prod")
            .expect_err("agents cannot self-authorize a receipt rewrite");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);

        let ok = evaluate_scope(&policy, Mode::Merge, &changed, &[], true, "")
            .expect("human constitutional merge");
        assert!(ok.is_empty());
    }

    #[test]
    fn unknown_sandbox_roles_fail_closed() {
        let policy = load_repo_policy();
        let err = evaluate_scope(&policy, Mode::Explore, &[], &[], false, "sandbox-rogue")
            .expect_err("unknown sandbox roles must never inherit explore permissions");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        assert!(err.message.contains("UNKNOWN_SANDBOX_ROLE"));
    }

    #[test]
    fn guardrails_hook_enforces_tier1_tier2_adjudicator_and_hw_command_blocks() {
        use std::io::Write;
        use std::path::Path;
        use std::process::{Command, Stdio};

        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(Path::parent)
            .expect("repo root");
        let hook = root
            .join(".agents")
            .join("hooks")
            .join("guardrails_hook.py");

        let python = if Command::new("python").arg("--version").output().is_ok() {
            "python"
        } else {
            "python3"
        };

        let run_hook = |role: &str, allow: &str, payload: &str| -> String {
            let mut child = Command::new(python)
                .arg(&hook)
                .current_dir(root)
                .env("MIT_MOTOR_ROLE", role)
                .env("MIT_MOTOR_ALLOW_PATHS", allow)
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .spawn()
                .expect("spawn guardrails_hook.py");
            child
                .stdin
                .as_mut()
                .expect("stdin")
                .write_all(payload.as_bytes())
                .expect("write stdin");
            let out = child.wait_with_output().expect("wait hook");
            assert!(out.status.success(), "hook must exit 0");
            String::from_utf8_lossy(&out.stdout).into_owned()
        };

        // 1. Tier-1 bsp edit denied in sandbox-prod, sandbox-explore, and adjudicator.
        let bsp_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"software/bsp/src/motor/bus_pwm.rs"}}}"#;
        for role in ["sandbox-prod", "sandbox-explore", "adjudicator"] {
            let out = run_hook(role, "software/bsp/", bsp_payload);
            assert!(out.contains("\"deny\""), "role={role} must deny bsp: {out}");
        }

        // 2. Tier-2 contract & Oracle test denied in sandbox-prod; assigned module allowed.
        let contract_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"software/contracts/src/motor/config_hw.rs"}}}"#;
        assert!(run_hook(
            "sandbox-prod",
            "software/foc-fast-core/src/motor/chain_pid.rs",
            contract_payload
        )
        .contains("\"deny\""));

        let oracle_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"software/foc-fast-core/src/motor/chain_pid/tests.rs"}}}"#;
        assert!(run_hook(
            "sandbox-prod",
            "software/foc-fast-core/src/motor/chain_pid",
            oracle_payload
        )
        .contains("\"deny\""));

        let ok_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"software/foc-fast-core/src/motor/chain_pid.rs"}}}"#;
        assert!(run_hook(
            "sandbox-prod",
            "software/foc-fast-core/src/motor/chain_pid.rs",
            ok_payload
        )
        .contains("\"allow\""));

        // 3. Adjudicator denied on business code, allowed on tests.rs and quotas.json.
        assert!(run_hook("adjudicator", "", ok_payload).contains("\"deny\""));
        assert!(run_hook("adjudicator", "", oracle_payload).contains("\"allow\""));
        let quotas_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"governance/quotas.json"}}}"#;
        assert!(run_hook("adjudicator", "", quotas_payload).contains("\"allow\""));

        // 4. Sandbox roles denied on hardware commands (probe-rs, openocd, ovp_check.py, xtask bench).
        for cmd in [
            "probe-rs run --chip STM32G474RB main",
            "python tools/ovp_check.py",
            "cargo xtask bench --enable-zero",
            "cargo xtask flash",
        ] {
            let cmd_payload = format!(
                r#"{{"hookEventName":"PreToolUse","toolCall":{{"name":"run_command","args":{{"CommandLine":"{cmd}"}}}}}}"#
            );
            let out = run_hook("sandbox-prod", "", &cmd_payload);
            assert!(out.contains("\"deny\""), "sandbox must deny `{cmd}`: {out}");
        }
        // Adjudicator allowed to run bench.
        let bench_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"run_command","args":{"CommandLine":"cargo xtask bench"}}}"#;
        assert!(run_hook("adjudicator", "", bench_payload).contains("\"allow\""));

        // 5. `sandbox-probe` may write only the read-only impact-probe artifacts.
        let probe_ok = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":".scratch/impact-probe.json"}}}"#;
        assert!(run_hook("sandbox-probe", "", probe_ok).contains("\"allow\""));
        let probe_md = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":".scratch/impact-probe.md"}}}"#;
        assert!(run_hook("sandbox-probe", "", probe_md).contains("\"allow\""));
        assert!(run_hook("sandbox-probe", "", ok_payload).contains("\"deny\""));

        // 6. Unknown `sandbox-*` roles fail closed instead of falling through to human prompts.
        assert!(run_hook("sandbox-rogue", "", ok_payload).contains("\"deny\""));
        let contract_ok_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"software/contracts/src/motor/config_hw.rs"}}}"#;
        assert!(run_hook("sandbox-rogue", "", contract_ok_payload).contains("\"deny\""));

        // 7. Agent roles can never rewrite the HIL/bench receipts.
        let receipt_payload = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":"governance/bench-receipt.json"}}}"#;
        for role in [
            "sandbox-prod",
            "sandbox-explore",
            "sandbox-probe",
            "adjudicator",
        ] {
            let out = run_hook(role, "", receipt_payload);
            assert!(
                out.contains("\"deny\""),
                "role={role} must deny receipt: {out}"
            );
        }
        let hil_receipt = r#"{"hookEventName":"PreToolUse","toolCall":{"name":"edit_file","args":{"Path":".scratch/hil/bench-receipt.json"}}}"#;
        assert!(run_hook("adjudicator", "", hil_receipt).contains("\"deny\""));
    }
}

//! Tier-1/Tier-2/role path-scope diff gate (`cargo xtask scope-check`).
//!
//! Enforces the frozen surfaces mechanically: Tier-1 Physical Survival Lock, Tier-2
//! contract/oracle lock, Iron Plate anchors, agent read-only bench receipts, exploration
//! isolation, read-only probe, Adjudicator read-only business code, and the added-line
//! `#[allow]`/`unsafe` guard (exit 42).

use std::collections::BTreeSet;
use std::path::Path;
use std::process::Command;

use crate::fs::code_only;
use crate::policy::{
    is_known_sandbox_role, matches_any, matches_path, resolve_allow_paths, resolve_role, Policy,
    SandboxRole,
};
use crate::support::git;
use crate::{TaskError, EXIT_CIRCUIT_SCOPE};

pub const EXPLORATION_MARKER: &str = ".scratch/EXPLORATION_ONLY";

pub const AGENT_READONLY_RECEIPT_PATHS: [&str; 1] = ["governance/bench-receipt.json"];

/// Physics ground truth built into `xtask` so the lock survives an edited policy file.
pub const IRON_PLATE_PATHS: [&str; 3] = [
    "anchors/hardware_golden/",
    "governance/provenance.json",
    "software/sim-replay/tests/physics_anchors.rs",
];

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

fn usage() -> String {
    "usage: cargo xtask scope-check --mode <prod|explore|probe|adjudicator|merge> [--base <ref>] [--allow <path-prefix>]... [--committed-only] [--allow-constitutional]".to_string()
}

fn break_scope(tag: &str, title: &str, hits: &[String]) -> TaskError {
    println!("FAIL  scope-check ({title})");
    for hit in hits {
        println!("          {hit}");
    }
    TaskError::with_code(
        EXIT_CIRCUIT_SCOPE,
        format!("{tag} ({} violation(s))", hits.len()),
    )
}

pub fn run(args: &[String]) -> Result<(), TaskError> {
    check(&parse_args(args).map_err(TaskError::generic)?)
}

fn parse_args(args: &[String]) -> Result<ScopeOpts, String> {
    let mut opts = ScopeOpts {
        mode: Mode::Prod,
        base: None,
        allow: Vec::new(),
        committed_only: false,
        allow_constitutional: false,
    };
    let mut mode = None;
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        let value = || args.get(i + 1).map(String::as_str).ok_or_else(usage);
        match arg {
            "--mode" => {
                mode = Some(Mode::parse(value()?)?);
                i += 2;
            }
            "--base" => {
                opts.base = Some(value()?.to_string());
                i += 2;
            }
            "--allow" => {
                opts.allow.push(value()?.replace('\\', "/"));
                i += 2;
            }
            "--committed-only" => {
                opts.committed_only = true;
                i += 1;
            }
            "--allow-constitutional" => {
                opts.allow_constitutional = true;
                i += 1;
            }
            other => return Err(format!("unexpected argument `{other}`\n{}", usage())),
        }
    }
    opts.mode = mode.ok_or_else(usage)?;
    Ok(opts)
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
            format!("CIRCUIT_BREAK: EXPLORATION_NOT_MERGEABLE ({EXPLORATION_MARKER} exists; discard exploratory code and re-implement cleanly in a prod sandbox)"),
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
        let tag = match opts.mode {
            Mode::Adjudicator => "CIRCUIT_BREAK: ADJUDICATOR_NO_BIZ_PATCH",
            _ => "CIRCUIT_BREAK: OUT_OF_SCOPE",
        };
        return Err(break_scope(tag, &format!("{:?}", opts.mode), &violations));
    }

    if opts.mode == Mode::Prod {
        let added = scan_added_diff_lines(base_ref.as_deref(), &changed, opts.committed_only)
            .map_err(TaskError::generic)?;
        if !added.is_empty() {
            return Err(break_scope(
                "CIRCUIT_BREAK: OUT_OF_SCOPE",
                "prod added-line guard",
                &added,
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

/// Pure policy evaluator (unit-tested without shelling out to git).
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
            format!("CIRCUIT_BREAK: UNKNOWN_SANDBOX_ROLE (`{role}` fails closed; expected sandbox-prod|sandbox-explore|sandbox-probe)"),
        ));
    }

    if mode == Mode::Probe && !changed.is_empty() {
        let hits: Vec<String> = changed
            .iter()
            .map(|p| format!("mutated path: {p}"))
            .collect();
        return Err(break_scope(
            "CIRCUIT_BREAK: PROBE_READ_ONLY_VIOLATION",
            "read-only impact probe",
            &hits,
        ));
    }

    let is_agent_role = role.starts_with("sandbox") || role == "adjudicator";
    let constitutional_ok = mode == Mode::Merge && allow_constitutional && !is_agent_role;

    let receipt_hits: Vec<String> = changed
        .iter()
        .filter(|p| {
            AGENT_READONLY_RECEIPT_PATHS
                .iter()
                .any(|e| matches_path(p, e))
                && !constitutional_ok
        })
        .map(|p| {
            format!(
                "AGENT_READONLY_RECEIPT: {p} is agent read-only (human constitutional merge only)"
            )
        })
        .collect();
    if !receipt_hits.is_empty() {
        return Err(break_scope(
            "CIRCUIT_BREAK: AGENT_READONLY_RECEIPT",
            "agent read-only bench receipt",
            &receipt_hits,
        ));
    }

    let iron_hits: Vec<String> = changed
        .iter()
        .filter(|p| IRON_PLATE_PATHS.iter().any(|e| matches_path(p, e)) && !constitutional_ok)
        .map(|p| format!("IRON_PLATE_LOCK: {p} is a read-only physics/hardware anchor"))
        .collect();
    if !iron_hits.is_empty() {
        return Err(break_scope(
            "CIRCUIT_BREAK: IRON_PLATE_LOCK",
            "Iron Plate read-only lock",
            &iron_hits,
        ));
    }

    let tier1_hits: Vec<String> = changed
        .iter()
        .filter(|p| policy.is_tier1(p) && !constitutional_ok)
        .map(|p| format!("Tier-1 frozen path modified: {p}"))
        .collect();
    if !tier1_hits.is_empty() {
        return Err(break_scope(
            "CIRCUIT_BREAK: TIER1_FROZEN",
            "Tier-1 Physical Survival Lock",
            &tier1_hits,
        ));
    }

    let mut violations = Vec::new();
    match mode {
        Mode::Prod => {
            if allow.is_empty() {
                return Err(TaskError::generic(
                    "scope-check --mode prod requires at least one --allow <path-prefix> (or MIT_MOTOR_ALLOW_PATHS)".to_string(),
                ));
            }
            for path in changed {
                if policy.is_tier2(path) {
                    violations.push(format!("Tier-2 locked path forbidden in prod: {path}"));
                } else if policy.is_oracle(path) {
                    violations.push(format!("Oracle test file locked in prod: {path}"));
                } else if !matches_any(path, allow) {
                    violations.push(format!(
                        "path outside assigned sandbox allowlist ({}): {path}",
                        allow.join(", ")
                    ));
                }
            }
        }
        Mode::Explore | Mode::Probe | Mode::Merge => {}
        Mode::Adjudicator => {
            for path in changed {
                if policy.is_business_code(path) {
                    violations.push(format!("Adjudicator is read-only on business code (re-dispatch sandbox instead): {path}"));
                } else if !policy.is_adjudicator_writable(path) {
                    violations.push(format!("path outside adjudicator_writable_paths: {path}"));
                }
            }
        }
    }
    Ok(violations)
}

fn resolve_base(explicit: Option<&str>) -> Result<Option<String>, String> {
    let usable = |b: &str| !b.is_empty() && !b.bytes().all(|c| c == b'0');
    if let Some(b) = explicit {
        return Ok(usable(b).then(|| b.to_string()));
    }
    if let Ok(env_base) = std::env::var("TIER_BASE") {
        if usable(&env_base) {
            return Ok(Some(env_base));
        }
    }
    let base = if crate::support::git_ok(Path::new("."), &["rev-parse", "--verify", "origin/main"])
    {
        "origin/main"
    } else {
        "HEAD"
    };
    Ok(Some(base.to_string()))
}

pub(crate) fn collect_changed_paths(
    base: Option<&str>,
    committed_only: bool,
) -> Result<Vec<String>, String> {
    let mut set = BTreeSet::new();
    if let Some(b) = base {
        let range = format!("{b}...HEAD");
        for line in git(Path::new("."), &["diff", "--name-only", &range])?.lines() {
            let p = line.trim().replace('\\', "/");
            if !p.is_empty() && !is_ignored(&p) {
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
            let p = raw
                .rsplit_once(" -> ")
                .map(|(_, new)| new)
                .unwrap_or(raw)
                .trim_matches('"')
                .replace('\\', "/");
            if !p.is_empty() && !is_ignored(&p) {
                set.insert(p);
            }
        }
    }
    Ok(set.into_iter().collect())
}

fn is_ignored(path: &str) -> bool {
    if path.starts_with(".scratch/") && path != ".scratch/handoff.md" {
        return true;
    }
    path == "target"
        || path.starts_with("target/")
        || path.contains("/target/")
        || path.starts_with(".embeddedskills/")
}

/// Scan added Rust diff lines (and new untracked `.rs` files) for `#[allow` / `unsafe`.
fn scan_added_diff_lines(
    base: Option<&str>,
    changed: &[String],
    committed_only: bool,
) -> Result<Vec<String>, String> {
    let rs_files: Vec<&String> = changed.iter().filter(|p| p.ends_with(".rs")).collect();
    if rs_files.is_empty() {
        return Ok(Vec::new());
    }
    let rev = base.unwrap_or("HEAD");
    let mut cmd = Command::new("git");
    cmd.args(["diff", "-U0"]);
    match committed_only {
        true => cmd.arg(format!("{rev}...HEAD")),
        false => cmd.arg(rev),
    };
    cmd.arg("--").args(&rs_files);
    let mut hits = Vec::new();
    if let Ok(out) = cmd.output() {
        if out.status.success() {
            hits.extend(scan_diff_text_for_forbidden(&String::from_utf8_lossy(
                &out.stdout,
            )));
        }
    }
    if !committed_only {
        let untracked = Command::new("git")
            .args(["ls-files", "--others", "--exclude-standard"])
            .output();
        if let Ok(out) = untracked {
            if out.status.success() {
                for line in String::from_utf8_lossy(&out.stdout).lines() {
                    let p = line.trim().replace('\\', "/");
                    if !p.ends_with(".rs") || is_ignored(&p) {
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
    }
    Ok(hits)
}

fn scan_diff_text_for_forbidden(diff: &str) -> Vec<String> {
    let mut hits = Vec::new();
    let mut cur_file = String::new();
    for line in diff.lines().map(|l| l.trim_end_matches('\r')) {
        if let Some(rest) = line.strip_prefix("+++ b/") {
            cur_file = rest.to_string();
        } else if let Some(added) = line.strip_prefix('+').filter(|_| !line.starts_with("+++")) {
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
    (code.contains("unsafe") && !code.contains("unsafe_code")).then_some("unauthorized unsafe")
}

#[cfg(test)]
mod tests {
    use std::io::Write;
    use std::path::Path;
    use std::process::{Command, Stdio};

    use super::{evaluate_scope, scan_diff_text_for_forbidden, Mode, IRON_PLATE_PATHS};
    use crate::policy::load_repo_policy;
    use crate::EXIT_CIRCUIT_SCOPE;

    fn scope(
        mode: Mode,
        changed: &[&str],
        allow: &[&str],
        constitutional: bool,
        role: &str,
    ) -> Result<Vec<String>, crate::TaskError> {
        let changed: Vec<String> = changed.iter().map(|s| s.to_string()).collect();
        let allow: Vec<String> = allow.iter().map(|s| s.to_string()).collect();
        evaluate_scope(
            &load_repo_policy(),
            mode,
            &changed,
            &allow,
            constitutional,
            role,
        )
    }

    #[test]
    fn tier1_bsp_is_frozen_in_all_agent_modes() {
        let changed = ["software/bsp/src/motor/bus_pwm.rs"];
        let allow = ["software/bsp/"];
        for mode in [Mode::Prod, Mode::Explore, Mode::Adjudicator] {
            let err = scope(mode, &changed, &allow, true, "sandbox-prod")
                .expect_err("Tier-1 bsp must fail");
            assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        }
        assert_eq!(
            scope(Mode::Merge, &changed, &[], false, "")
                .unwrap_err()
                .code,
            EXIT_CIRCUIT_SCOPE
        );
        assert!(scope(Mode::Merge, &changed, &[], true, "")
            .expect("human constitutional merge")
            .is_empty());
    }

    #[test]
    fn prod_mode_locks_tier2_oracles_and_enforces_allowlist() {
        let allow = ["software/foc-fast-core/src/motor/chain_pid.rs"];
        assert!(scope(Mode::Prod, &allow, &allow, false, "sandbox-prod")
            .expect("allowed edit")
            .is_empty());
        let dir_allow = ["software/foc-fast-core/src/motor/chain_pid"];
        for (changed, allow) in [
            ("software/contracts/src/motor/protocol_types.rs", &allow[..]),
            (
                "software/foc-fast-core/src/motor/chain_pid/tests.rs",
                &dir_allow[..],
            ),
            (
                "software/foc-fast-core/src/motor/chain_svpwm.rs",
                &allow[..],
            ),
        ] {
            assert!(
                !scope(Mode::Prod, &[changed], allow, false, "sandbox-prod")
                    .expect("returns violations")
                    .is_empty(),
                "{changed}"
            );
        }
    }

    #[test]
    fn adjudicator_can_edit_contracts_and_tests_but_never_business_code() {
        let ok = scope(
            Mode::Adjudicator,
            &[
                "software/contracts/src/motor/protocol_types.rs",
                "software/foc-fast-core/src/motor/chain_pid/tests.rs",
                "governance/quotas.json",
            ],
            &[],
            false,
            "adjudicator",
        )
        .expect("adjudicator allowed");
        assert!(ok.is_empty());
        assert!(!scope(
            Mode::Adjudicator,
            &["software/foc-fast-core/src/motor/chain_pid.rs"],
            &[],
            false,
            "adjudicator"
        )
        .expect("violations")
        .is_empty());
    }

    #[test]
    fn iron_plates_are_frozen_in_prod_and_explore_even_with_allowlist() {
        let changed = IRON_PLATE_PATHS.map(|p| {
            if p.ends_with('/') {
                format!("{p}MANIFEST.json")
            } else {
                p.to_string()
            }
        });
        let allow = [
            "software/sim-replay/",
            "anchors/",
            "governance/",
            "software/",
        ];
        for mode in [Mode::Prod, Mode::Explore] {
            for path in &changed {
                let err = scope(mode, &[path], &allow, false, "sandbox-prod")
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
        let changed = IRON_PLATE_PATHS.map(|p| {
            if p.ends_with('/') {
                format!("{p}MANIFEST.json")
            } else {
                p.to_string()
            }
        });
        for path in &changed {
            let err = scope(Mode::Adjudicator, &[path], &[], true, "adjudicator")
                .expect_err("adjudicator cannot rewrite ground truth");
            assert!(err.message.contains("IRON_PLATE_LOCK"), "{path}");
            let err = scope(Mode::Merge, &[path], &[], false, "")
                .expect_err("merge without approval must fail");
            assert!(err.message.contains("IRON_PLATE_LOCK"), "{path}");
            assert!(
                scope(Mode::Merge, &[path], &[], true, "")
                    .expect("human constitutional merge")
                    .is_empty(),
                "{path}"
            );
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
        assert_eq!(scan_diff_text_for_forbidden(diff).len(), 2);
    }

    #[test]
    fn probe_mode_only_passes_on_an_empty_changed_set() {
        assert!(scope(Mode::Probe, &[], &[], false, "sandbox-probe")
            .expect("clean probe")
            .is_empty());
        let err = scope(
            Mode::Probe,
            &["software/contracts/src/lib.rs"],
            &["software/contracts/"],
            false,
            "sandbox-probe",
        )
        .expect_err("any mutation breaks read-only probe");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        assert!(err.message.contains("PROBE_READ_ONLY_VIOLATION"));
    }

    #[test]
    fn bench_receipt_is_agent_readonly_and_human_constitutional_only() {
        let changed = ["governance/bench-receipt.json"];
        let allow = ["governance/"];
        for (mode, role) in [
            (Mode::Prod, "sandbox-prod"),
            (Mode::Explore, "sandbox-explore"),
            (Mode::Probe, "sandbox-probe"),
            (Mode::Adjudicator, "adjudicator"),
        ] {
            assert_eq!(
                scope(mode, &changed, &allow, false, role)
                    .expect_err("agents may never rewrite the bench receipt")
                    .code,
                EXIT_CIRCUIT_SCOPE,
                "role={role}"
            );
        }
        assert_eq!(
            scope(Mode::Merge, &changed, &[], true, "sandbox-prod")
                .unwrap_err()
                .code,
            EXIT_CIRCUIT_SCOPE
        );
        assert!(scope(Mode::Merge, &changed, &[], true, "")
            .expect("human constitutional merge")
            .is_empty());
    }

    #[test]
    fn unknown_sandbox_roles_fail_closed() {
        let err = scope(Mode::Explore, &[], &[], false, "sandbox-rogue")
            .expect_err("unknown sandbox roles must fail closed");
        assert_eq!(err.code, EXIT_CIRCUIT_SCOPE);
        assert!(err.message.contains("UNKNOWN_SANDBOX_ROLE"));
    }

    #[test]
    fn guardrails_hook_enforces_tier1_tier2_adjudicator_and_hw_command_blocks() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(Path::parent)
            .expect("repo root");
        let hook = root.join(".agents/hooks/guardrails_hook.py");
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
        let edit = |path: &str| {
            format!(
                r#"{{"hookEventName":"PreToolUse","toolCall":{{"name":"edit_file","args":{{"Path":"{path}"}}}}}}"#
            )
        };
        let cmd = |line: &str| {
            format!(
                r#"{{"hookEventName":"PreToolUse","toolCall":{{"name":"run_command","args":{{"CommandLine":"{line}"}}}}}}"#
            )
        };
        let produce = |label: &str, out: String| assert!(out.contains(label), "{out}");

        for role in ["sandbox-prod", "sandbox-explore", "adjudicator"] {
            produce(
                "\"deny\"",
                run_hook(
                    role,
                    "software/bsp/",
                    &edit("software/bsp/src/motor/bus_pwm.rs"),
                ),
            );
        }
        produce(
            "\"deny\"",
            run_hook(
                "sandbox-prod",
                "software/foc-fast-core/src/motor/chain_pid.rs",
                &edit("software/contracts/src/motor/config_hw.rs"),
            ),
        );
        produce(
            "\"deny\"",
            run_hook(
                "sandbox-prod",
                "software/foc-fast-core/src/motor/chain_pid",
                &edit("software/foc-fast-core/src/motor/chain_pid/tests.rs"),
            ),
        );
        let ok_edit = edit("software/foc-fast-core/src/motor/chain_pid.rs");
        produce(
            "\"allow\"",
            run_hook(
                "sandbox-prod",
                "software/foc-fast-core/src/motor/chain_pid.rs",
                &ok_edit,
            ),
        );

        produce("\"deny\"", run_hook("adjudicator", "", &ok_edit));
        produce(
            "\"allow\"",
            run_hook(
                "adjudicator",
                "",
                &edit("software/foc-fast-core/src/motor/chain_pid/tests.rs"),
            ),
        );
        produce(
            "\"allow\"",
            run_hook("adjudicator", "", &edit("governance/quotas.json")),
        );

        for line in [
            "probe-rs run --chip STM32G474RB main",
            "python tools/ovp_check.py",
            "cargo xtask bench --enable-zero",
            "cargo xtask flash",
        ] {
            produce("\"deny\"", run_hook("sandbox-prod", "", &cmd(line)));
        }
        produce(
            "\"allow\"",
            run_hook("adjudicator", "", &cmd("cargo xtask bench")),
        );

        produce(
            "\"allow\"",
            run_hook("sandbox-probe", "", &edit(".scratch/impact-probe.json")),
        );
        produce(
            "\"allow\"",
            run_hook("sandbox-probe", "", &edit(".scratch/impact-probe.md")),
        );
        produce("\"deny\"", run_hook("sandbox-probe", "", &ok_edit));
        produce("\"deny\"", run_hook("sandbox-rogue", "", &ok_edit));
        produce(
            "\"deny\"",
            run_hook(
                "sandbox-rogue",
                "",
                &edit("software/contracts/src/motor/config_hw.rs"),
            ),
        );

        for role in [
            "sandbox-prod",
            "sandbox-explore",
            "sandbox-probe",
            "adjudicator",
        ] {
            produce(
                "\"deny\"",
                run_hook(role, "", &edit("governance/bench-receipt.json")),
            );
        }
        produce(
            "\"deny\"",
            run_hook("adjudicator", "", &edit(".scratch/hil/bench-receipt.json")),
        );
    }
}

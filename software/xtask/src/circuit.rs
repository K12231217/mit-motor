//! Mechanical Sandbox Circuit Breaker (`cargo xtask sandbox-check` & `cargo xtask circuit-reset`).
//!
//! Enforces two hard stop conditions for Local Production Sandboxes:
//! 1. **1 scope/Tier violation** -> lock `.scratch/circuit-state.json` and exit **42**.
//! 2. **2..=3 consecutive identical failure signatures** -> lock `.scratch/circuit-state.json`
//!    and exit **43**, forcing an immediate halt back to the Adjudicator.
//!
//! A full pass clears `.scratch/circuit-state.json` automatically.

use std::path::Path;

use crate::policy::{json_escape, parse_json, runtime_role};
use crate::scope::{self, Mode, ScopeOpts};
use crate::{TaskError, EXIT_CIRCUIT_REPEAT, EXIT_CIRCUIT_SCOPE};

pub const CIRCUIT_STATE_PATH: &str = ".scratch/circuit-state.json";
const DEFAULT_MAX_RETRIES: u64 = 2;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CircuitState {
    pub last_sig: String,
    pub consecutive_count: u64,
    pub locked: bool,
    pub reason: String,
}

/// CLI entry: `cargo xtask circuit-reset` (Adjudicator / human only).
pub fn run_reset(args: &[String]) -> Result<(), TaskError> {
    if !args.is_empty() {
        return Err(TaskError::generic(
            "usage: cargo xtask circuit-reset (takes no arguments)".to_string(),
        ));
    }
    let role = runtime_role();
    if role.starts_with("sandbox") {
        return Err(TaskError::with_code(
            EXIT_CIRCUIT_SCOPE,
            "CIRCUIT_BREAK: sandbox agents may not reset their own circuit breaker; return to Adjudicator"
                .to_string(),
        ));
    }
    let path = Path::new(CIRCUIT_STATE_PATH);
    if path.exists() {
        std::fs::remove_file(path)
            .map_err(|e| TaskError::generic(format!("cannot remove {CIRCUIT_STATE_PATH}: {e}")))?;
        println!("circuit-reset: cleared {CIRCUIT_STATE_PATH}");
    } else {
        println!("circuit-reset: no active circuit lock");
    }
    Ok(())
}

/// CLI entry: `cargo xtask sandbox-check --allow <path>... [--base <ref>] [--max-retries <2|3>] [--crate <foc-fast-core|algorithms|motor-safety>]`.
pub fn run_sandbox_check(args: &[String]) -> Result<(), TaskError> {
    let mut allow: Vec<String> = Vec::new();
    let mut base: Option<String> = None;
    let mut max_retries = DEFAULT_MAX_RETRIES;
    let mut target_crate: Option<String> = None;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--allow" => {
                let val = args.get(i + 1).ok_or_else(|| TaskError::generic(usage()))?;
                allow.push(val.replace('\\', "/"));
                i += 2;
            }
            "--base" => {
                let val = args.get(i + 1).ok_or_else(|| TaskError::generic(usage()))?;
                base = Some(val.clone());
                i += 2;
            }
            "--max-retries" => {
                let val = args.get(i + 1).ok_or_else(|| TaskError::generic(usage()))?;
                let parsed: u64 = val
                    .parse()
                    .map_err(|_| TaskError::generic(format!("invalid --max-retries `{val}`")))?;
                if !(2..=3).contains(&parsed) {
                    return Err(TaskError::generic(
                        "--max-retries must be 2 or 3".to_string(),
                    ));
                }
                max_retries = parsed;
                i += 2;
            }
            "--crate" => {
                let val = args.get(i + 1).ok_or_else(|| TaskError::generic(usage()))?;
                target_crate = Some(val.clone());
                i += 2;
            }
            other => {
                return Err(TaskError::generic(format!(
                    "unexpected argument `{other}`\n{}",
                    usage()
                )))
            }
        }
    }

    let state_path = Path::new(CIRCUIT_STATE_PATH);
    if let Some(prev) = load_state(state_path) {
        if prev.locked {
            let code = if prev.reason.contains("OUT_OF_SCOPE") || prev.reason.contains("TIER1") {
                EXIT_CIRCUIT_SCOPE
            } else {
                EXIT_CIRCUIT_REPEAT
            };
            return Err(TaskError::with_code(
                code,
                format!(
                    "CIRCUIT_BREAK: worktree is locked ({}; last_sig=`{}`, count={}). \
                     Halt immediately and return to Adjudicator (only Adjudicator may run `cargo xtask circuit-reset`).",
                    prev.reason, prev.last_sig, prev.consecutive_count
                ),
            ));
        }
    }

    // 1. Scope & Tier-1/Tier-2 check first: 1 violation triggers immediate circuit break (exit 42).
    let scope_opts = ScopeOpts {
        mode: Mode::Prod,
        base,
        allow,
        committed_only: false,
        allow_constitutional: false,
    };
    if let Err(err) = scope::check(&scope_opts) {
        if err.code == EXIT_CIRCUIT_SCOPE {
            let _ = save_state(
                state_path,
                &CircuitState {
                    last_sig: "scope-check".to_string(),
                    consecutive_count: 1,
                    locked: true,
                    reason: err.message.clone(),
                },
            );
        }
        return Err(err);
    }

    // 2. Host + target ELF/ASM/stack gates (zero hardware access).
    let mut steps: Vec<(&str, Vec<String>)> = vec![
        ("fmt-check", vec![]),
        ("clippy", vec![]),
        ("test", vec![]),
        ("rel", vec![]),
        ("arch", vec![]),
        ("audit", vec![]),
        ("stack", vec![]),
    ];
    match target_crate.as_deref() {
        Some(c) => {
            steps.push(("audit", vec!["--crate".to_string(), c.to_string()]));
            steps.push(("stack", vec!["--crate".to_string(), c.to_string()]));
        }
        None => {
            steps.push((
                "audit",
                vec!["--crate".to_string(), "foc-fast-core".to_string()],
            ));
            steps.push((
                "audit",
                vec!["--crate".to_string(), "algorithms".to_string()],
            ));
            steps.push((
                "stack",
                vec!["--crate".to_string(), "foc-fast-core".to_string()],
            ));
        }
    }
    steps.push(("hygiene", vec![]));

    for (cmd, extra) in &steps {
        let label = if extra.is_empty() {
            (*cmd).to_string()
        } else {
            format!("{cmd} {}", extra.join(" "))
        };
        println!("sandbox-check: running `{label}`");
        if let Err(err) = crate::dispatch(cmd, extra) {
            let sig = normalize_signature(&label, &err.message);
            return Err(record_failure(state_path, &sig, max_retries));
        }
    }

    // Full pass clears any prior failure counter.
    let _ = std::fs::remove_file(state_path);
    println!("sandbox-check: PASS (all scoped host + target ELF/ASM/stack gates green)");
    Ok(())
}

/// Record a gate failure signature and trip exit 43 once `max_retries` consecutive identical failures hit.
pub fn record_failure(state_path: &Path, sig: &str, max_retries: u64) -> TaskError {
    let prev = load_state(state_path);
    let count = match prev {
        Some(p) if p.last_sig == sig => p.consecutive_count + 1,
        _ => 1,
    };
    let locked = count >= max_retries;
    let reason = if locked {
        format!("CIRCUIT_BREAK: REPEATED_FAILURE (`{sig}` failed {count}/{max_retries} consecutive times)")
    } else {
        format!("gate failed (`{sig}`, attempt {count}/{max_retries})")
    };

    let _ = save_state(
        state_path,
        &CircuitState {
            last_sig: sig.to_string(),
            consecutive_count: count,
            locked,
            reason: reason.clone(),
        },
    );

    if locked {
        TaskError::with_code(
            EXIT_CIRCUIT_REPEAT,
            format!("{reason} — halt immediately and escalate/return to Adjudicator"),
        )
    } else {
        TaskError::generic(reason)
    }
}

pub fn load_state(path: &Path) -> Option<CircuitState> {
    let text = std::fs::read_to_string(path).ok()?;
    let json = parse_json(&text).ok()?;
    Some(CircuitState {
        last_sig: json.string_field("last_sig").ok()?,
        consecutive_count: json.u64_field("consecutive_count").ok()?,
        locked: json.bool_field("locked").ok()?,
        reason: json.string_field("reason").ok().unwrap_or_default(),
    })
}

pub fn save_state(path: &Path, state: &CircuitState) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    let body = format!(
        "{{\n  \"last_sig\": \"{}\",\n  \"consecutive_count\": {},\n  \"locked\": {},\n  \"reason\": \"{}\"\n}}\n",
        json_escape(&state.last_sig),
        state.consecutive_count,
        state.locked,
        json_escape(&state.reason),
    );
    std::fs::write(path, body).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn normalize_signature(step: &str, detail: &str) -> String {
    let first_line = detail
        .lines()
        .find(|l| !l.trim().is_empty())
        .unwrap_or("failed")
        .trim();
    let clipped: String = first_line.chars().take(120).collect();
    format!("{step}::{clipped}")
}

fn usage() -> String {
    "usage: cargo xtask sandbox-check --allow <path-prefix>... [--base <ref>] [--max-retries <2|3>] [--crate <foc-fast-core|algorithms|motor-safety>]"
        .to_string()
}

#[cfg(test)]
mod tests {
    use super::{load_state, record_failure};
    use crate::EXIT_CIRCUIT_REPEAT;

    #[test]
    fn repeated_identical_failures_trip_circuit_breaker_at_threshold() {
        let dir = std::env::temp_dir().join(format!("mit-motor-circuit-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let state_file = dir.join("circuit-state.json");

        // 1st failure: exit 1, not locked yet.
        let e1 = record_failure(&state_file, "test::chain_pid_overshoot", 2);
        assert_eq!(e1.code, 1);
        let s1 = load_state(&state_file).expect("state saved");
        assert!(!s1.locked);
        assert_eq!(s1.consecutive_count, 1);

        // 2nd identical failure: exit 43 and locked.
        let e2 = record_failure(&state_file, "test::chain_pid_overshoot", 2);
        assert_eq!(e2.code, EXIT_CIRCUIT_REPEAT);
        let s2 = load_state(&state_file).expect("state saved");
        assert!(s2.locked);
        assert_eq!(s2.consecutive_count, 2);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn different_failure_signature_resets_consecutive_counter() {
        let dir = std::env::temp_dir().join(format!("mit-motor-circuit2-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let state_file = dir.join("circuit-state.json");

        let e1 = record_failure(&state_file, "clippy::warn", 2);
        assert_eq!(e1.code, 1);
        let e2 = record_failure(&state_file, "audit::quota", 2);
        assert_eq!(e2.code, 1);
        let s = load_state(&state_file).expect("state saved");
        assert!(!s.locked);
        assert_eq!(s.consecutive_count, 1);

        let _ = std::fs::remove_dir_all(&dir);
    }
}

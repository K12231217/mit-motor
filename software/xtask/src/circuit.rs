//! Mechanical sandbox circuit breaker (`sandbox-check` & `circuit-reset`).
//!
//! 1 scope/Tier violation locks `.scratch/circuit-state.json` (exit 42);
//! `max-retries` consecutive identical gate failures lock it (exit 43); a full pass clears it.

use std::path::Path;

use crate::policy::{parse_json, runtime_role};
use crate::scope::{self, Mode, ScopeOpts};
use crate::support::{jobject, jstr};
use crate::{TaskError, EXIT_CIRCUIT_REPEAT, EXIT_CIRCUIT_SCOPE};

const CIRCUIT_STATE_PATH: &str = ".scratch/circuit-state.json";
const DEFAULT_MAX_RETRIES: u64 = 2;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CircuitState {
    pub last_sig: String,
    pub consecutive_count: u64,
    pub locked: bool,
    pub reason: String,
}

fn usage() -> String {
    "usage: cargo xtask sandbox-check --allow <path-prefix>... [--base <ref>] [--max-retries <2|3>] [--crate <foc-fast-core|algorithms|motor-safety>]".to_string()
}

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
            "CIRCUIT_BREAK: sandbox agents may not reset their own circuit breaker; return to Adjudicator".to_string(),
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

pub fn run_sandbox_check(args: &[String]) -> Result<(), TaskError> {
    let mut allow: Vec<String> = Vec::new();
    let mut base: Option<String> = None;
    let mut max_retries = DEFAULT_MAX_RETRIES;
    let mut target_crate: Option<String> = None;
    let mut i = 0usize;
    while i < args.len() {
        let flag = args[i].as_str();
        let value = || {
            args.get(i + 1)
                .cloned()
                .ok_or_else(|| TaskError::generic(usage()))
        };
        match flag {
            "--allow" => {
                allow.push(value()?.replace('\\', "/"));
                i += 2;
            }
            "--base" => {
                base = Some(value()?);
                i += 2;
            }
            "--max-retries" => {
                let raw = value()?;
                let parsed: u64 = raw
                    .parse()
                    .map_err(|_| TaskError::generic(format!("invalid --max-retries `{raw}`")))?;
                if !(2..=3).contains(&parsed) {
                    return Err(TaskError::generic(
                        "--max-retries must be 2 or 3".to_string(),
                    ));
                }
                max_retries = parsed;
                i += 2;
            }
            "--crate" => {
                target_crate = Some(value()?);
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
    if let Some(prev) = load_state(state_path).filter(|s| s.locked) {
        let code = if prev.reason.contains("OUT_OF_SCOPE") || prev.reason.contains("TIER1") {
            EXIT_CIRCUIT_SCOPE
        } else {
            EXIT_CIRCUIT_REPEAT
        };
        return Err(TaskError::with_code(
            code,
            format!(
                "CIRCUIT_BREAK: worktree is locked ({}; last_sig=`{}`, count={}). Halt immediately and return to Adjudicator (only Adjudicator may run `cargo xtask circuit-reset`).",
                prev.reason, prev.last_sig, prev.consecutive_count
            ),
        ));
    }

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

    let mut steps: Vec<(&str, Vec<String>)> = vec![
        ("fmt-check", vec![]),
        ("clippy", vec![]),
        ("test", vec![]),
        ("rel", vec![]),
        ("arch", vec![]),
        ("audit", vec![]),
        ("stack", vec![]),
    ];
    let crates: Vec<String> = match target_crate {
        Some(c) => vec![c],
        None => ["foc-fast-core", "algorithms", "motor-safety"]
            .iter()
            .map(|c| c.to_string())
            .collect(),
    };
    for c in crates {
        steps.push(("audit", vec!["--crate".to_string(), c.clone()]));
        steps.push(("stack", vec!["--crate".to_string(), c]));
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
            return Err(record_failure(
                state_path,
                &normalize_signature(&label, &err.message),
                max_retries,
            ));
        }
    }
    let _ = std::fs::remove_file(state_path);
    println!("sandbox-check: PASS (all scoped host + target ELF/ASM/stack gates green)");
    Ok(())
}

/// Record a failure signature; trip exit 43 at `max_retries` consecutive identical failures.
pub fn record_failure(state_path: &Path, sig: &str, max_retries: u64) -> TaskError {
    let count = match load_state(state_path) {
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
    let json = parse_json(&std::fs::read_to_string(path).ok()?).ok()?;
    Some(CircuitState {
        last_sig: json.string_field("last_sig").ok()?,
        consecutive_count: json.u64_field("consecutive_count").ok()?,
        locked: json.bool_field("locked").ok()?,
        reason: json.string_field("reason").ok().unwrap_or_default(),
    })
}

pub fn save_state(path: &Path, state: &CircuitState) -> Result<(), String> {
    let body = jobject(&[
        ("last_sig", jstr(&state.last_sig)),
        ("consecutive_count", state.consecutive_count.to_string()),
        ("locked", state.locked.to_string()),
        ("reason", jstr(&state.reason)),
    ]);
    crate::support::write_atomic(path, &body)
}

fn normalize_signature(step: &str, detail: &str) -> String {
    let first = detail
        .lines()
        .find(|l| !l.trim().is_empty())
        .unwrap_or("failed")
        .trim();
    format!("{step}::{}", first.chars().take(120).collect::<String>())
}

#[cfg(test)]
mod tests {
    use super::{load_state, record_failure};
    use crate::EXIT_CIRCUIT_REPEAT;

    fn state_file(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("mit-motor-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir.join("circuit-state.json")
    }

    #[test]
    fn repeated_identical_failures_trip_circuit_breaker_at_threshold() {
        let path = state_file("circuit");
        let e1 = record_failure(&path, "test::chain_pid_overshoot", 2);
        assert_eq!(e1.code, 1);
        let s1 = load_state(&path).expect("state saved");
        assert!(!s1.locked);
        assert_eq!(s1.consecutive_count, 1);

        let e2 = record_failure(&path, "test::chain_pid_overshoot", 2);
        assert_eq!(e2.code, EXIT_CIRCUIT_REPEAT);
        let s2 = load_state(&path).expect("state saved");
        assert!(s2.locked);
        assert_eq!(s2.consecutive_count, 2);
        let _ = std::fs::remove_dir_all(path.parent().expect("parent"));
    }

    #[test]
    fn different_failure_signature_resets_consecutive_counter() {
        let path = state_file("circuit2");
        assert_eq!(record_failure(&path, "clippy::warn", 2).code, 1);
        assert_eq!(record_failure(&path, "audit::quota", 2).code, 1);
        let s = load_state(&path).expect("state saved");
        assert!(!s.locked);
        assert_eq!(s.consecutive_count, 1);
        let _ = std::fs::remove_dir_all(path.parent().expect("parent"));
    }
}

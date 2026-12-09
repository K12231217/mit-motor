//! End-to-end falsification for `cargo xtask orchestrate` and the on-disk role fallback.
//!
//! Every test builds a throwaway git repository, copies the real governance policy, and drives
//! the real `xtask` binary with `--mock-runner tests/mock_runner.py`: no network, no tokens.

use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};

struct ToyRepo {
    dir: PathBuf,
    run_id: String,
}

impl ToyRepo {
    fn new(name: &str) -> Self {
        let dir =
            std::env::temp_dir().join(format!("mit-motor-orch-{}-{}", std::process::id(), name));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).expect("temp repo");
        let root = repo_root();
        for rel in [
            "governance/policy.json",
            "governance/quotas.json",
            ".gitignore",
        ] {
            let dest = dir.join(rel);
            fs::create_dir_all(dest.parent().expect("parent")).expect("mkdir");
            fs::copy(root.join(rel), &dest).expect("copy governance file");
        }
        for (rel, body) in [
            (
                "docs/FOC_CONTRACT.md",
                "# FOC contract\n\n20 kHz physical spine.\n",
            ),
            (
                "software/contracts/src/lib.rs",
                "pub const CONTRACT_REV: u32 = 0;\n",
            ),
            (
                "software/algorithms/src/lib.rs",
                "pub const ALGORITHMS_REV: u32 = 0;\n",
            ),
            (
                "software/foc-fast-core/src/motor/allowed.rs",
                "pub const ALLOWED_REV: u32 = 0;\n",
            ),
        ] {
            write(&dir, rel, body);
        }
        git(&dir, &["init", "-q"]);
        git(&dir, &["config", "user.name", "Orchestrate Test"]);
        git(
            &dir,
            &["config", "user.email", "orchestrate@example.invalid"],
        );
        git(&dir, &["add", "-A"]);
        git(&dir, &["commit", "-qm", "toy baseline"]);
        Self {
            dir,
            run_id: format!("e2e-{name}"),
        }
    }

    fn run(&self, args: &[&str], envs: &[(&str, &str)]) -> Output {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_xtask"));
        cmd.current_dir(&self.dir)
            .args(args)
            .env_remove("MIT_MOTOR_ROLE")
            .env_remove("MIT_MOTOR_ALLOW_PATHS")
            .env("MIT_MOTOR_ORCHESTRATE_RUN_ID", &self.run_id);
        for (key, value) in envs {
            cmd.env(key, value);
        }
        cmd.output().expect("spawn xtask")
    }

    fn run_code(&self, args: &[&str], envs: &[(&str, &str)]) -> i32 {
        let out = self.run(args, envs);
        out.status.code().expect("process exit code")
    }

    fn ok(&self, args: &[&str], envs: &[(&str, &str)]) {
        let out = self.run(args, envs);
        assert!(
            out.status.success(),
            "expected success, got {:?}\nstdout:\n{}\nstderr:\n{}",
            out.status.code(),
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
    }

    fn git(&self, args: &[&str]) -> Output {
        Command::new("git")
            .current_dir(&self.dir)
            .args(args)
            .output()
            .expect("spawn git")
    }

    fn git_ok(&self, args: &[&str]) -> String {
        let out = self.git(args);
        assert!(
            out.status.success(),
            "git {args:?} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        String::from_utf8_lossy(&out.stdout).into_owned()
    }

    fn run_dir(&self) -> PathBuf {
        self.dir
            .join(".scratch")
            .join("orchestrate")
            .join(&self.run_id)
    }

    fn branch(&self, pattern: &str) -> String {
        self.git_ok(&[
            "branch",
            "--list",
            &format!("orchestrate/{}/{}", self.run_id, pattern),
        ])
    }

    fn worktrees(&self) -> String {
        self.git_ok(&["worktree", "list"])
    }

    fn role_file(&self, role: &str, allow: &[&str]) {
        let allow_json = allow
            .iter()
            .map(|p| format!("\"{p}\""))
            .collect::<Vec<_>>()
            .join(",");
        write(
            &self.dir,
            ".scratch/sandbox-role.json",
            &format!(
                "{{\"role\":\"{role}\",\"allow_paths\":[{allow_json}],\"run_id\":\"{}\"}}\n",
                self.run_id
            ),
        );
    }
}

impl Drop for ToyRepo {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("repo root")
        .to_path_buf()
}

fn mock_runner() -> String {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("mock_runner.py")
        .to_string_lossy()
        .into_owned()
}

fn write(dir: &Path, rel: &str, text: &str) {
    let path = dir.join(rel);
    fs::create_dir_all(path.parent().expect("parent")).expect("mkdir");
    fs::write(path, text).expect("write");
}

fn append(dir: &Path, rel: &str, text: &str) {
    fs::OpenOptions::new()
        .append(true)
        .open(dir.join(rel))
        .expect("open append")
        .write_all(text.as_bytes())
        .expect("append");
}

fn git(dir: &Path, args: &[&str]) {
    let out = Command::new("git")
        .current_dir(dir)
        .args(args)
        .output()
        .expect("spawn git");
    assert!(
        out.status.success(),
        "git {args:?} failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
}

fn python() -> String {
    let ok = Command::new("python")
        .arg("--version")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok();
    if ok {
        "python".to_string()
    } else {
        "python3".to_string()
    }
}

fn run_hook(repo: &ToyRepo, hook: &Path, payload: &str, envs: &[(&str, &str)]) -> String {
    let mut cmd = Command::new(python());
    cmd.arg(hook)
        .current_dir(&repo.dir)
        .env_remove("MIT_MOTOR_ROLE")
        .env_remove("MIT_MOTOR_ALLOW_PATHS")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped());
    for (key, value) in envs {
        cmd.env(key, value);
    }
    let mut child = cmd.spawn().expect("spawn hook");
    child
        .stdin
        .as_mut()
        .expect("stdin")
        .write_all(payload.as_bytes())
        .expect("write hook stdin");
    let out = child.wait_with_output().expect("wait hook");
    assert!(out.status.success(), "hook must exit 0");
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn edit(path: &str) -> String {
    format!(
        r#"{{"hookEventName":"PreToolUse","toolCall":{{"name":"edit_file","args":{{"Path":"{path}"}}}}}}"#
    )
}

#[test]
fn xtask_scope_falls_back_to_sandbox_role_json_when_env_is_unset() {
    let repo = ToyRepo::new("role-fallback");
    let allowed = "software/foc-fast-core/src/motor/allowed.rs";
    repo.role_file("sandbox-prod", &[allowed]);
    append(&repo.dir, allowed, "// edit in allowlist\n");
    repo.ok(&["scope-check", "--mode", "prod", "--base", "HEAD"], &[]);

    write(
        &repo.dir,
        "software/foc-fast-core/src/motor/outside.rs",
        "pub const OUTSIDE: u32 = 1;\n",
    );
    assert_eq!(
        repo.run_code(&["scope-check", "--mode", "prod", "--base", "HEAD"], &[]),
        42
    );

    git(&repo.dir, &["reset", "--hard", "-q", "HEAD"]);
    let _ = fs::remove_file(repo.dir.join("software/foc-fast-core/src/motor/outside.rs"));
    repo.role_file("adjudicator", &[]);
    append(
        &repo.dir,
        "software/contracts/src/lib.rs",
        "// adjudicator contract edit\n",
    );
    repo.ok(
        &["scope-check", "--mode", "adjudicator", "--base", "HEAD"],
        &[],
    );
    append(&repo.dir, allowed, "// adjudicator business patch\n");
    assert_eq!(
        repo.run_code(
            &["scope-check", "--mode", "adjudicator", "--base", "HEAD"],
            &[]
        ),
        42
    );
}

#[test]
fn guardrails_hook_falls_back_to_sandbox_role_json_and_env_still_wins() {
    let repo = ToyRepo::new("hook-role-fallback");
    let hook_src = repo_root().join(".agents/hooks/guardrails_hook.py");
    let hook = repo.dir.join(".agents/hooks/guardrails_hook.py");
    fs::create_dir_all(hook.parent().expect("parent")).expect("mkdir");
    fs::copy(hook_src, &hook).expect("copy hook");
    let allowed = edit("software/foc-fast-core/src/motor/allowed.rs");
    let outside = edit("software/foc-fast-core/src/motor/outside.rs");

    repo.role_file(
        "sandbox-prod",
        &["software/foc-fast-core/src/motor/allowed.rs"],
    );
    assert!(run_hook(&repo, &hook, &allowed, &[]).contains("\"allow\""));
    assert!(run_hook(&repo, &hook, &outside, &[]).contains("\"deny\""));

    repo.role_file("adjudicator", &[]);
    assert!(run_hook(&repo, &hook, &allowed, &[]).contains("\"deny\""));
    assert!(run_hook(
        &repo,
        &hook,
        &edit("software/foc-fast-core/src/motor/chain/tests.rs"),
        &[]
    )
    .contains("\"allow\""));

    // Environment wins over the file: explore allows contracts, prod denies them.
    repo.role_file("sandbox-explore", &[]);
    let contract = edit("software/contracts/src/lib.rs");
    assert!(run_hook(&repo, &hook, &contract, &[]).contains("\"allow\""));
    assert!(run_hook(
        &repo,
        &hook,
        &contract,
        &[("MIT_MOTOR_ROLE", "sandbox-prod")]
    )
    .contains("\"deny\""));

    // Read-only probe: only `.scratch/impact-probe.*` is writable.
    repo.role_file("sandbox-probe", &[]);
    assert!(run_hook(&repo, &hook, &edit(".scratch/impact-probe.json"), &[]).contains("\"allow\""));
    assert!(run_hook(&repo, &hook, &allowed, &[]).contains("\"deny\""));
    assert!(run_hook(
        &repo,
        &hook,
        &allowed,
        &[("MIT_MOTOR_ROLE", "sandbox-rogue")]
    )
    .contains("\"deny\""));

    // Agent roles can never rewrite the bench receipts.
    let receipt = edit("governance/bench-receipt.json");
    for role in ["sandbox-prod", "sandbox-probe", "adjudicator"] {
        assert!(
            run_hook(&repo, &hook, &receipt, &[("MIT_MOTOR_ROLE", role)]).contains("\"deny\""),
            "role={role}"
        );
    }
    assert!(run_hook(
        &repo,
        &hook,
        &edit(".scratch/hil/bench-receipt.json"),
        &[("MIT_MOTOR_ROLE", "adjudicator")]
    )
    .contains("\"deny\""));
}

#[test]
fn orchestrate_full_destroys_explorers_freezes_contract_and_verifies() {
    let repo = ToyRepo::new("full");
    repo.ok(
        &[
            "orchestrate",
            "full",
            "--task",
            "mock full task",
            "--explorers",
            "3",
            "--mock-runner",
            &mock_runner(),
        ],
        &[],
    );

    let run_dir = repo.run_dir();
    assert!(run_dir.join("REPORT.md").is_file());
    let summary = fs::read_to_string(run_dir.join("summary.json")).expect("summary");
    assert!(
        summary.contains("\"status\": \"PASS\"") && summary.contains("\"attempts\": 1"),
        "{summary}"
    );
    let conclusions = fs::read_dir(run_dir.join("conclusions"))
        .expect("conclusions")
        .filter_map(Result::ok)
        .filter(|e| e.path().extension().is_some_and(|x| x == "json"))
        .count();
    assert_eq!(conclusions, 3);
    assert!(repo.branch("tmp-explore-*").trim().is_empty());
    let verified = format!("orchestrate/{}/verified", repo.run_id);
    assert!(!repo
        .git_ok(&["branch", "--list", &verified])
        .trim()
        .is_empty());
    for file in [
        "software/foc-fast-core/src/motor/mock_slice_1.rs",
        "software/algorithms/src/motor/mock_slice_2.rs",
        "software/contracts/src/motor/mock_contract.rs",
    ] {
        assert!(
            repo.git_ok(&["show", &format!("{verified}:{file}")])
                .contains("MOCK"),
            "{file}"
        );
    }
    let prototype = repo.git(&[
        "cat-file",
        "-e",
        &format!("{verified}:software/foc-fast-core/src/motor/orchestrate_prototype.rs"),
    ]);
    assert!(
        !prototype.status.success(),
        "prototype leaked into verified"
    );
    assert_eq!(
        fs::read_dir(run_dir.join("sandboxes"))
            .map(|e| e.count())
            .unwrap_or(0),
        0,
        "sandbox worktrees must be removed"
    );
}

#[test]
fn adjudicator_business_patch_is_blocked_with_exit_42() {
    let repo = ToyRepo::new("adjudicator-biz");
    let code = repo.run_code(
        &[
            "orchestrate",
            "explore",
            "--task",
            "mock business patch",
            "--mock-runner",
            &mock_runner(),
        ],
        &[("MOCK_ADJ_BIZ_EDIT", "1")],
    );
    assert_eq!(code, 42);
    assert!(
        repo.branch("prod-*").trim().is_empty(),
        "prod must never start"
    );
    assert!(
        !repo
            .worktrees()
            .contains(&format!("{}/sandboxes/adjudicator", repo.run_id)),
        "adjudicator worktree must be destroyed"
    );
}

#[test]
fn prod_gate_failure_redispatches_one_slice_and_passes_round_two() {
    let repo = ToyRepo::new("redispatch");
    repo.ok(
        &[
            "orchestrate",
            "full",
            "--task",
            "mock redispatch",
            "--mock-runner",
            &mock_runner(),
        ],
        &[
            ("MOCK_FAIL_GATE_SLICE", "slice-1"),
            ("MOCK_FAIL_GATE_ROUND", "1"),
        ],
    );
    let run_dir = repo.run_dir();
    assert!(fs::read_to_string(run_dir.join("summary.json"))
        .expect("summary")
        .contains("\"attempts\": 2"));
    assert!(
        !repo.branch("triage-1").trim().is_empty(),
        "triage branch missing"
    );
    assert!(run_dir.join("triage-1.json").is_file());
    let log = fs::read_to_string(run_dir.join("logs").join("prod-slice-1-round-1.log"))
        .expect("prod round 1 log");
    assert!(log.contains("ORCHESTRATE FAILURE"), "{log}");
    let blob = repo.git_ok(&[
        "show",
        &format!(
            "orchestrate/{}/verified:software/foc-fast-core/src/motor/mock_slice_1.rs",
            repo.run_id
        ),
    ]);
    assert!(blob.contains("MOCK_SLICE"), "{blob}");
}

#[test]
fn two_triage_rounds_without_closure_escalate_with_exit_44() {
    let repo = ToyRepo::new("two-round-escalate");
    let code = repo.run_code(
        &[
            "orchestrate",
            "green",
            "--slice",
            "software/foc-fast-core/src/motor/mock_slice_1.rs::none::implement mock slice",
            "--max-triage-rounds",
            "2",
            "--mock-runner",
            &mock_runner(),
        ],
        &[("MOCK_FAIL_VERIFY", "always")],
    );
    assert_eq!(code, 44);
    let escalation = fs::read_to_string(repo.run_dir().join("ESCALATION.md")).expect("escalation");
    assert!(escalation.contains("RED_LINE_4"), "{escalation}");
    assert!(
        repo.run_dir().join("triage-1.json").is_file()
            && repo.run_dir().join("triage-2.json").is_file()
    );
    assert!(repo.branch("verified").trim().is_empty(), "must not verify");
}

#[test]
fn adjudicator_escalate_verdict_stops_before_production() {
    let repo = ToyRepo::new("verdict-escalate");
    let code = repo.run_code(
        &[
            "orchestrate",
            "full",
            "--task",
            "mock constitutional escalation",
            "--mock-runner",
            &mock_runner(),
        ],
        &[("MOCK_VERDICT", "ESCALATE")],
    );
    assert_eq!(code, 44);
    assert!(fs::read_to_string(repo.run_dir().join("ESCALATION.md"))
        .expect("escalation")
        .contains("RED_LINE_3"));
    assert!(repo.branch("prod-*").trim().is_empty());
}

#[test]
fn orchestrate_probe_mode_writes_impact_probe_and_destroys_worktree() {
    let repo = ToyRepo::new("probe");
    repo.ok(
        &[
            "orchestrate",
            "probe",
            "--task",
            "mock impact probe",
            "--mock-runner",
            &mock_runner(),
        ],
        &[],
    );
    let run_dir = repo.run_dir();
    assert!(run_dir.join("impact-probe.json").is_file() && run_dir.join("REPORT.md").is_file());
    assert!(fs::read_to_string(run_dir.join("summary.json"))
        .expect("summary")
        .contains("\"mode\": \"probe\""));
    assert!(
        repo.branch("tmp-probe*").trim().is_empty(),
        "probe branch survived"
    );
    assert!(
        !repo
            .worktrees()
            .contains(&format!("{}/sandboxes/probe", repo.run_id)),
        "probe worktree survived"
    );
    assert!(
        repo.branch("tmp-explore-*").trim().is_empty(),
        "no explorer may launch"
    );
}

#[test]
fn probe_mutation_is_blocked_with_exit_42_before_explorers() {
    let repo = ToyRepo::new("probe-mutate");
    let code = repo.run_code(
        &[
            "orchestrate",
            "full",
            "--task",
            "mock probe mutation",
            "--mock-runner",
            &mock_runner(),
        ],
        &[("MOCK_PROBE_MUTATE", "1")],
    );
    assert_eq!(code, 42);
    assert!(
        repo.branch("tmp-explore-*").trim().is_empty(),
        "explorers must never start"
    );
    assert!(
        repo.branch("tmp-probe").trim().is_empty(),
        "probe branch must be destroyed"
    );
}

#[test]
fn probe_invalid_json_fails_before_explorers() {
    let repo = ToyRepo::new("probe-bad-json");
    assert!(
        repo.run_code(
            &[
                "orchestrate",
                "full",
                "--task",
                "mock invalid probe",
                "--mock-runner",
                &mock_runner()
            ],
            &[("MOCK_PROBE_BAD_JSON", "1")]
        ) != 0
    );
    assert!(
        repo.branch("tmp-explore-*").trim().is_empty(),
        "explorers must never start"
    );
}

#[test]
fn prod_second_order_contradiction_flows_into_contract_flaw_handoff() {
    let repo = ToyRepo::new("contract-flaw");
    let code = repo.run_code(
        &[
            "orchestrate",
            "green",
            "--slice",
            "software/foc-fast-core/src/motor/mock_slice_1.rs::none::implement mock slice",
            "--mock-runner",
            &mock_runner(),
        ],
        &[
            ("MOCK_PROD_CONTRADICTION", "1"),
            ("MOCK_TRIAGE", "CONTRACT_FLAW"),
        ],
    );
    assert_eq!(code, 44);
    let run_dir = repo.run_dir();
    assert!(
        run_dir
            .join("logs")
            .join("contradiction-slice-1-round-1.json")
            .is_file(),
        "contradiction must be preserved"
    );
    let bundle =
        fs::read_to_string(run_dir.join("logs").join("triage-1-failure.md")).expect("bundle");
    assert!(
        bundle.contains("SECOND-ORDER CONTRADICTION") && bundle.contains("boundary_hit"),
        "{bundle}"
    );
    assert!(fs::read_to_string(run_dir.join("CONTRACT_FLAW.md"))
        .expect("contract flaw")
        .contains("CONTRACT_FLAW"));
    assert!(
        !run_dir.join("ESCALATION.md").is_file(),
        "contract flaws must not masquerade as generic escalations"
    );
}

#[test]
fn triage_escalate_action_returns_exit_44() {
    let repo = ToyRepo::new("triage-escalate");
    let code = repo.run_code(
        &[
            "orchestrate",
            "green",
            "--slice",
            "software/foc-fast-core/src/motor/mock_slice_1.rs::none::implement mock slice",
            "--mock-runner",
            &mock_runner(),
        ],
        &[("MOCK_FAIL_VERIFY", "1"), ("MOCK_TRIAGE", "ESCALATE")],
    );
    assert_eq!(code, 44);
    assert!(fs::read_to_string(repo.run_dir().join("ESCALATION.md"))
        .expect("escalation")
        .contains("mock contract flaw"));
}

//! One-click exploration / adjudication / clean-room production orchestrator.
//!
//! `full|explore|probe|green` walks the governance ratchet: a read-only impact probe, parallel
//! blind explorers, an Adjudicator that freezes the contract, clean `prod` sandboxes, and a
//! deterministic integration worktree that runs `verify`. Every sandbox is a linked git
//! worktree with an on-disk `.scratch/sandbox-role.json`, so role locks survive subshells.
//!
//! `--mock-runner <path>` replaces the agent (and the heavy gates) with
//! `<runner> <role> <worktree> <prompt>`; the e2e suite uses it for deterministic coverage.

use std::collections::BTreeSet;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::policy::{parse_json, parse_path_list, Json, SandboxRole};
use crate::scope::EXPLORATION_MARKER;
use crate::support::{clip, git, jstr, read_str, tail};
use crate::{TaskError, EXIT_CIRCUIT_REPEAT, EXIT_CIRCUIT_SCOPE, EXIT_CONSTITUTIONAL};

const DEFAULT_EXPLORERS: usize = 3;
const DEFAULT_TIMEOUT_SECS: u64 = 900;
const DEFAULT_TRIAGE_ROUNDS: u64 = 2;
const TRIAGE_JSON: &str = ".scratch/triage.json";
const VERDICT_JSON: &str = ".scratch/verdict.json";
const CONCLUSION_JSON: &str = ".scratch/conclusion.json";
const IMPACT_PROBE_JSON: &str = ".scratch/impact-probe.json";
const CONTRADICTION_JSON: &str = ".scratch/contradiction.json";
const MAX_LOG_TAIL: usize = 6000;

const TASK_CONTRACT: &str = "\
## Task contract

A task is **Goal & Why + Preset boundary + Definition of Done**. Never schedule or expect a
supervising agent to review individual steps; make the whole slice correct and prove it end to end.
Write minimal comments: encode intent in types, names and module structure, not prose.
";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    Full,
    Explore,
    Probe,
    Green,
}

impl Mode {
    fn as_str(self) -> &'static str {
        match self {
            Mode::Full => "full",
            Mode::Explore => "explore",
            Mode::Probe => "probe",
            Mode::Green => "green",
        }
    }
}

#[derive(Clone, Debug)]
struct SliceSpec {
    id: String,
    allow_paths: Vec<String>,
    crate_audit: Option<String>,
    spec: String,
}

fn parse_slice_specs(items: &[Json]) -> Vec<SliceSpec> {
    items
        .iter()
        .enumerate()
        .map(|(idx, item)| SliceSpec {
            id: item
                .get("id")
                .and_then(Json::as_str)
                .map(str::to_string)
                .unwrap_or_else(|| format!("slice-{}", idx + 1)),
            allow_paths: item
                .get("allow_paths")
                .and_then(Json::as_array)
                .map(|paths| {
                    paths
                        .iter()
                        .filter_map(Json::as_str)
                        .flat_map(parse_path_list)
                        .collect()
                })
                .unwrap_or_default(),
            crate_audit: item
                .get("crate_audit")
                .and_then(Json::as_str)
                .map(str::trim)
                .filter(|c| !c.is_empty() && *c != "none")
                .map(str::to_string),
            spec: item
                .get("spec")
                .and_then(Json::as_str)
                .unwrap_or_default()
                .trim()
                .to_string(),
        })
        .collect()
}

#[derive(Debug)]
struct Options {
    mode: Mode,
    task: String,
    explorers: usize,
    max_triage_rounds: u64,
    agent_cmd: String,
    explorer_models: Vec<String>,
    adjudicator_model: Option<String>,
    prod_model: Option<String>,
    timeout_secs: u64,
    with_bench: bool,
    apply: bool,
    mock_runner: Option<PathBuf>,
    base: String,
    slices: Vec<SliceSpec>,
}

struct Ctx {
    repo: PathBuf,
    opts: Options,
    base_ref: String,
    mock: Option<PathBuf>,
    agent_program: String,
    run_id: String,
    run_dir: PathBuf,
}

struct CmdResult {
    success: bool,
    code: Option<i32>,
    log_tail: String,
}

struct Call<'a> {
    role: &'a str,
    worktree: &'a Path,
    allow: &'a [String],
    phase: &'a str,
    prompt: &'a Path,
    model: Option<&'a str>,
    round: u64,
    slice_id: Option<&'a str>,
    log: &'a Path,
    target: &'a Path,
}

struct Xtask<'a> {
    worktree: &'a Path,
    args: &'a [&'a str],
    role: &'a str,
    allow: &'a [String],
    target: &'a Path,
    log: &'a Path,
    header: &'a str,
}

struct ProdPrep {
    spec: SliceSpec,
    path: PathBuf,
    branch: String,
    base: String,
    log: PathBuf,
    prompt: PathBuf,
    round: u64,
}

struct SliceRun {
    spec: SliceSpec,
    branch: String,
    ok: bool,
    failure: String,
    log: PathBuf,
    contradiction: Option<PathBuf>,
}

struct Verdict {
    outcome: String,
    rationale: String,
    escalation_reason: String,
    slices: Vec<SliceSpec>,
    preset_red_lines: Vec<String>,
}

impl Verdict {
    fn parse(text: &str) -> Result<Self, String> {
        let json = parse_json(text)?;
        let outcome = json.string_field("outcome")?.to_uppercase();
        if !matches!(outcome.as_str(), "PASS" | "ESCALATE" | "REJECT") {
            return Err(format!(
                "verdict outcome must be PASS|ESCALATE|REJECT (got `{outcome}`)"
            ));
        }
        let rationale = json.string_field("rationale").unwrap_or_default();
        if rationale.trim().is_empty() && outcome != "REJECT" {
            return Err("verdict `rationale` must contain experimental evidence".to_string());
        }
        let escalation_reason = json.string_field("escalation_reason").unwrap_or_default();
        if outcome == "ESCALATE" && escalation_reason.trim().is_empty() {
            return Err("ESCALATE verdict requires `escalation_reason`".to_string());
        }
        let slices = json
            .get("slices")
            .and_then(Json::as_array)
            .map(parse_slice_specs)
            .unwrap_or_default();
        let preset_red_lines: Vec<String> = json
            .get("preset_red_lines")
            .and_then(Json::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(Json::as_str)
                    .map(str::trim)
                    .filter(|l| !l.is_empty())
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default();
        if outcome == "PASS" && preset_red_lines.is_empty() {
            return Err(
                "PASS verdict requires a non-empty `preset_red_lines` contract red-line list"
                    .to_string(),
            );
        }
        Ok(Self {
            outcome,
            rationale,
            escalation_reason,
            slices,
            preset_red_lines,
        })
    }
}

enum TriageAction {
    Redispatch { slice_id: String, guidance: String },
    Escalate { reason: String, details: String },
    ContractFlaw { reason: String, details: String },
}

impl TriageAction {
    fn parse(text: &str) -> Result<Self, String> {
        let json = parse_json(text)?;
        let action = json.string_field("action")?.to_uppercase();
        let reason = json
            .string_field("reason")
            .unwrap_or_else(|_| action.clone());
        let details = json.string_field("details").unwrap_or_default();
        match action.as_str() {
            "REDISPATCH_SLICE" => {
                let slice_id = json.string_field("slice_id")?;
                if slice_id.trim().is_empty() {
                    return Err("REDISPATCH_SLICE requires a non-empty slice_id".to_string());
                }
                Ok(TriageAction::Redispatch {
                    slice_id: slice_id.trim().to_string(),
                    guidance: json.string_field("guidance").unwrap_or_default(),
                })
            }
            "ESCALATE" => Ok(TriageAction::Escalate { reason, details }),
            "CONTRACT_FLAW" => Ok(TriageAction::ContractFlaw { reason, details }),
            other => Err(format!(
                "triage action must be REDISPATCH_SLICE|ESCALATE|CONTRACT_FLAW (got `{other}`)"
            )),
        }
    }
}

pub fn run(args: &[String]) -> Result<(), TaskError> {
    let (mode, rest) = match args.first().map(String::as_str) {
        Some("full") => (Mode::Full, &args[1..]),
        Some("explore") => (Mode::Explore, &args[1..]),
        Some("probe") => (Mode::Probe, &args[1..]),
        Some("green") => (Mode::Green, &args[1..]),
        Some("help" | "-h" | "--help") => {
            println!("{}", usage_text());
            return Ok(());
        }
        Some(other) => {
            return Err(TaskError::generic(format!(
                "unknown orchestrate mode `{other}` (expected full|explore|probe|green)\n{}",
                usage_text()
            )))
        }
        None => return Err(TaskError::generic(usage_text())),
    };
    let opts = parse_options(mode, rest).map_err(TaskError::generic)?;
    let repo = std::env::current_dir()
        .map_err(|e| TaskError::generic(format!("cannot read current directory: {e}")))?;
    let base_ref = git(
        &repo,
        &[
            "rev-parse",
            "--verify",
            &format!("{}^{{commit}}", opts.base),
        ],
    )
    .map_err(TaskError::generic)?
    .trim()
    .to_string();
    let mock = opts
        .mock_runner
        .clone()
        .or_else(|| {
            std::env::var("MIT_MOTOR_ORCHESTRATE_RUNNER")
                .ok()
                .map(|p| PathBuf::from(p.trim()))
                .filter(|p| !p.as_os_str().is_empty())
        })
        .map(|p| if p.is_absolute() { p } else { repo.join(p) });
    let agent_program = resolve_agent(&opts.agent_cmd);
    let run_id = make_run_id();
    let ctx = Ctx {
        run_dir: repo.join(".scratch").join("orchestrate").join(&run_id),
        repo,
        opts,
        base_ref,
        mock,
        agent_program,
        run_id,
    };
    ctx.execute().inspect_err(|_| {
        let _ = ctx.cleanup_worktrees();
    })
}

impl Ctx {
    fn execute(&self) -> Result<(), TaskError> {
        for dir in ["logs", "prompts", "conclusions"] {
            std::fs::create_dir_all(self.run_dir.join(dir)).map_err(|e| {
                TaskError::generic(format!(
                    "cannot create {}: {e}",
                    self.run_dir.join(dir).display()
                ))
            })?;
        }
        println!(
            "orchestrate: run_id={} mode={} base={}",
            self.run_id,
            self.opts.mode.as_str(),
            &self.base_ref[..self.base_ref.len().min(12)]
        );
        println!("orchestrate: artifacts at {}", self.run_dir.display());
        match self.opts.mode {
            Mode::Probe => {
                let probe = self.probe_stage()?;
                self.write_probe_report(&probe)?;
                println!("orchestrate: probe complete (read-only impact surface mapped; no explorers launched)");
                Ok(())
            }
            Mode::Explore => {
                let probe = self.probe_stage()?;
                let conclusions = self.exploration_stage(&probe)?;
                let verdict = self.adjudicator_stage(&conclusions, &probe)?;
                self.write_explore_report(&conclusions, &verdict)?;
                println!("orchestrate: explore complete (contract frozen; no clean-room prod)");
                Ok(())
            }
            Mode::Full => {
                let probe = self.probe_stage()?;
                let conclusions = self.exploration_stage(&probe)?;
                let Verdict {
                    slices,
                    preset_red_lines,
                    ..
                } = self.adjudicator_stage(&conclusions, &probe)?;
                self.production_stage(slices, &preset_red_lines, Some(probe.as_path()))
            }
            Mode::Green => self.production_stage(self.opts.slices.clone(), &[], None),
        }
    }

    /// Stage 0: read-only impact probe; any mutation exits 42 and destroys the worktree first.
    fn probe_stage(&self) -> Result<PathBuf, TaskError> {
        println!("orchestrate: stage 0 — read-only impact-surface probe");
        let branch = format!("orchestrate/{}/tmp-probe", self.run_id);
        let path = self.sandboxes_dir().join("probe");
        self.reset_sandbox(&path, &branch, &self.base_ref, "sandbox-probe", &[])?;
        create_dir(&path.join(".scratch"))?;
        let prompt = self.write_prompt(
            "probe.md",
            &probe_prompt(&self.opts.task, &path, &self.run_dir, &self.base_ref),
        )?;
        let log = self.log_path("probe.log");
        let target = self.slot_target(89);
        let result = self.invoke_agent(&Call {
            role: "sandbox-probe",
            worktree: &path,
            allow: &[],
            phase: "probe",
            prompt: &prompt,
            model: None,
            round: 0,
            slice_id: None,
            log: &log,
            target: &target,
        })?;
        if !result.success {
            let _ = self.remove_worktree(&path, Some(&branch));
            return Err(TaskError::generic(format!(
                "impact probe agent failed: {}",
                result.log_tail
            )));
        }
        let gate = self.run_xtask(&Xtask {
            worktree: &path,
            args: &[
                "scope-check",
                "--mode",
                "probe",
                "--base",
                self.base_ref.as_str(),
            ],
            role: "sandbox-probe",
            allow: &[],
            target: &target,
            log: &log,
            header: "scope-check read-only impact probe",
        })?;
        if !gate.success {
            let _ = self.remove_worktree(&path, Some(&branch));
            return Err(gate_error(gate, "PROBE_SCOPE_VIOLATION"));
        }
        let source = path.join(IMPACT_PROBE_JSON);
        let text = std::fs::read_to_string(&source).map_err(|e| {
            let _ = self.remove_worktree(&path, Some(&branch));
            TaskError::generic(format!("probe did not write {IMPACT_PROBE_JSON}: {e}"))
        })?;
        let summary = validate_impact_probe(&text).map_err(|e| {
            let _ = self.remove_worktree(&path, Some(&branch));
            TaskError::generic(format!("invalid {IMPACT_PROBE_JSON}: {e}"))
        })?;
        let dest = self.run_dir.join("impact-probe.json");
        std::fs::copy(&source, &dest).map_err(|e| {
            TaskError::generic(format!(
                "cannot copy impact probe to {}: {e}",
                dest.display()
            ))
        })?;
        let md = path.join(".scratch").join("impact-probe.md");
        if md.is_file() {
            let _ = std::fs::copy(&md, self.run_dir.join("impact-probe.md"));
        }
        self.remove_worktree(&path, Some(&branch))?;
        println!("orchestrate: impact probe — {summary}");
        Ok(dest)
    }

    fn exploration_stage(&self, impact_probe: &Path) -> Result<Vec<PathBuf>, TaskError> {
        let count = self.opts.explorers;
        println!("orchestrate: stage 1 — {count} parallel blind explorer(s)");
        let mut preps = Vec::new();
        for idx in 0..count {
            let number = idx + 1;
            let branch = format!("orchestrate/{}/tmp-explore-{number}", self.run_id);
            let path = self.sandboxes_dir().join(format!("explore-{number}"));
            self.reset_sandbox(&path, &branch, &self.base_ref, "sandbox-explore", &[])?;
            create_dir(&path.join(".scratch"))?;
            std::fs::write(
                path.join(EXPLORATION_MARKER),
                "EXPLORATION WORKTREE — deliver conclusions only; do NOT merge.\n",
            )
            .map_err(|e| TaskError::generic(format!("cannot write exploration marker: {e}")))?;
            let prompt = self.write_prompt(
                &format!("explore-{number}.md"),
                &explorer_prompt(
                    &self.opts.task,
                    idx,
                    count,
                    &path,
                    &self.run_dir,
                    &self.base_ref,
                    impact_probe,
                ),
            )?;
            preps.push((
                number,
                branch,
                path,
                prompt,
                self.log_path(&format!("explore-{number}.log")),
            ));
        }

        let failures = thread::scope(|scope| {
            let handles: Vec<_> = preps
                .iter()
                .map(|(number, _branch, path, prompt, log)| {
                    let (path, prompt, log) = (path.clone(), prompt.clone(), log.clone());
                    let model = self.opts.explorer_models.get(*number - 1).cloned();
                    let target = self.slot_target(*number as u64);
                    let number = *number;
                    scope.spawn(move || {
                        self.invoke_agent(&Call {
                            role: "sandbox-explore",
                            worktree: &path,
                            allow: &[],
                            phase: "explore",
                            prompt: &prompt,
                            model: model.as_deref(),
                            round: 1,
                            slice_id: None,
                            log: &log,
                            target: &target,
                        })
                        .map(|r| (number, r))
                    })
                })
                .collect();
            handles
                .into_iter()
                .filter_map(|handle| match handle.join() {
                    Ok(Ok((_, r))) if r.success => None,
                    Ok(Ok((number, r))) => Some(format!("explore-{number}: {}", r.log_tail)),
                    Ok(Err(e)) => Some(format!("explorer: {e}")),
                    Err(_) => Some("explorer thread panicked".to_string()),
                })
                .collect::<Vec<_>>()
        });
        if !failures.is_empty() {
            return Err(TaskError::generic(format!(
                "explorer(s) failed:\n{}",
                failures.join("\n")
            )));
        }

        let mut copied = Vec::new();
        for (number, _branch, path, _prompt, log) in &preps {
            let gate = self.run_xtask(&Xtask {
                worktree: path,
                args: &[
                    "scope-check",
                    "--mode",
                    "explore",
                    "--base",
                    self.base_ref.as_str(),
                ],
                role: "sandbox-explore",
                allow: &[],
                target: &self.slot_target(*number as u64),
                log,
                header: &format!("scope-check explore-{number}"),
            })?;
            if !gate.success {
                return Err(gate_error(gate, "EXPLORER_SCOPE_VIOLATION"));
            }
            let conclusion = path.join(CONCLUSION_JSON);
            let text = std::fs::read_to_string(&conclusion).map_err(|e| {
                TaskError::generic(format!(
                    "explore-{number} did not write {CONCLUSION_JSON}: {e}"
                ))
            })?;
            let (title, summary) = validate_conclusion(&text).map_err(|e| {
                TaskError::generic(format!("explore-{number} conclusion invalid: {e}"))
            })?;
            let dest = self
                .run_dir
                .join("conclusions")
                .join(format!("explore-{number}.json"));
            std::fs::copy(&conclusion, &dest).map_err(|e| {
                TaskError::generic(format!("cannot copy conclusion to {}: {e}", dest.display()))
            })?;
            let md = path.join(".scratch").join("conclusion.md");
            if md.is_file() {
                let _ = std::fs::copy(
                    &md,
                    self.run_dir
                        .join("conclusions")
                        .join(format!("explore-{number}.md")),
                );
            }
            println!("orchestrate: explore-{number} conclusion: {title} — {summary}");
            copied.push(dest);
        }

        for (_number, branch, path, _prompt, _log) in &preps {
            self.remove_worktree(path, Some(branch))?;
        }
        let left = git(
            &self.repo,
            &[
                "branch",
                "--list",
                &format!("orchestrate/{}/tmp-explore-*", self.run_id),
            ],
        )?;
        if !left.trim().is_empty() {
            return Err(TaskError::generic(format!(
                "exploration branches survived destruction:\n{}",
                left.trim()
            )));
        }
        println!(
            "orchestrate: stage 1 destroyed {} exploration worktree(s) and branches",
            preps.len()
        );
        Ok(copied)
    }

    fn adjudicator_stage(
        &self,
        conclusions: &[PathBuf],
        impact_probe: &Path,
    ) -> Result<Verdict, TaskError> {
        if conclusions.is_empty() {
            return Err(TaskError::generic(
                "no exploration conclusions were extracted".to_string(),
            ));
        }
        println!("orchestrate: stage 2 — independent Adjudicator shootout & contract freeze");
        let branch = format!("orchestrate/{}/contract", self.run_id);
        let path = self.sandboxes_dir().join("adjudicator");
        self.reset_sandbox(&path, &branch, &self.base_ref, "adjudicator", &[])?;
        let prompt = self.write_prompt(
            "adjudicator.md",
            &adjudicator_prompt(
                &self.opts.task,
                &path,
                &self.run_dir,
                &self.base_ref,
                impact_probe,
            ),
        )?;
        let log = self.log_path("adjudicator.log");
        let target = self.slot_target(90);
        let result = self.invoke_agent(&Call {
            role: "adjudicator",
            worktree: &path,
            allow: &[],
            phase: "adjudicate",
            prompt: &prompt,
            model: self.opts.adjudicator_model.as_deref(),
            round: 1,
            slice_id: None,
            log: &log,
            target: &target,
        })?;
        if !result.success {
            let _ = self.remove_worktree(&path, None);
            return Err(TaskError::generic(format!(
                "adjudicator failed: {}",
                result.log_tail
            )));
        }
        self.commit_if_dirty(&path, "orchestrate: freeze contract and quotas")?;
        let gate = self.run_xtask(&Xtask {
            worktree: &path,
            args: &[
                "scope-check",
                "--mode",
                "adjudicator",
                "--base",
                self.base_ref.as_str(),
                "--committed-only",
            ],
            role: "adjudicator",
            allow: &[],
            target: &target,
            log: &log,
            header: "scope-check adjudicator",
        })?;
        if !gate.success {
            let _ = self.remove_worktree(&path, None);
            return Err(gate_error(gate, "ADJUDICATOR_SCOPE_VIOLATION"));
        }

        let verdict_path = path.join(VERDICT_JSON);
        let text = std::fs::read_to_string(&verdict_path).map_err(|e| {
            TaskError::generic(format!("adjudicator did not write {VERDICT_JSON}: {e}"))
        })?;
        let verdict = Verdict::parse(&text).map_err(TaskError::generic)?;
        let _ = std::fs::copy(&verdict_path, self.run_dir.join("verdict.json"));
        let cleanup = || self.remove_worktree(&path, None);

        match verdict.outcome.as_str() {
            "PASS" => {
                validate_slices(&verdict.slices).map_err(TaskError::generic)?;
                cleanup()?;
                println!(
                    "orchestrate: adjudicator PASS — {} slice(s), branch {branch}",
                    verdict.slices.len()
                );
                Ok(verdict)
            }
            "ESCALATE" => {
                let reason = if verdict.escalation_reason.trim().is_empty() {
                    "Adjudicator requested constitutional escalation".to_string()
                } else {
                    verdict.escalation_reason.clone()
                };
                let details = format!(
                    "Adjudicator verdict: ESCALATE\n\nRationale:\n{}\n\nArtifacts: {}",
                    verdict.rationale,
                    self.run_dir.display()
                );
                self.write_escalation(&reason, &details)?;
                cleanup()?;
                Err(TaskError::with_code(
                    EXIT_CONSTITUTIONAL,
                    format!("CONSTITUTIONAL_ESCALATION: {reason}"),
                ))
            }
            "REJECT" => {
                self.write_reject_report(&verdict)?;
                cleanup()?;
                Err(TaskError::generic(format!(
                    "adjudicator REJECT — re-open exploration with more evidence: {}",
                    verdict.rationale
                )))
            }
            _ => unreachable!("Verdict::parse validates outcome"),
        }
    }

    fn production_stage(
        &self,
        slices: Vec<SliceSpec>,
        red_lines: &[String],
        impact_probe: Option<&Path>,
    ) -> Result<(), TaskError> {
        validate_slices(&slices).map_err(TaskError::generic)?;
        println!(
            "orchestrate: stage 3 — {} clean-room prod sandbox(es)",
            slices.len()
        );
        let contract_ref = self.contract_base();
        let mut runs =
            self.launch_slices(&slices, &contract_ref, red_lines, impact_probe, 1, None)?;
        let mut attempt = 1u64;

        loop {
            println!("orchestrate: stage 4 — integration attempt {attempt} from {contract_ref}");
            let candidate = self.candidate_worktree(&contract_ref)?;
            let mut failure_reasons: Vec<String> = runs
                .iter()
                .filter(|run| !run.ok)
                .map(|run| {
                    format!(
                        "slice `{}` failed its sandbox gate: {}",
                        run.spec.id, run.failure
                    )
                })
                .collect();
            if runs.iter().all(|run| run.ok) {
                if let Err(e) = self.merge_runs(&candidate, &runs) {
                    failure_reasons.push(e);
                }
            }
            let mut verify_failed = false;
            if failure_reasons.is_empty() {
                let result = self.verify_candidate(&candidate, attempt, &contract_ref)?;
                if !result.success {
                    verify_failed = true;
                    failure_reasons.push(format!("integration verify failed: {}", result.log_tail));
                }
            }
            if failure_reasons.is_empty() {
                let verified = self.finalize_pass(&candidate)?;
                self.write_report(&runs, &verified, attempt)?;
                self.cleanup_worktrees()?;
                println!(
                    "orchestrate: PASS — branch orchestrate/{}/verified @ {verified}",
                    self.run_id
                );
                return Ok(());
            }

            let details = failure_reasons.join("\n\n");
            println!("orchestrate: attempt {attempt} failed:\n{details}");
            let bundle = self.write_failure_bundle(attempt, &candidate, &runs, &details)?;
            self.remove_worktree(
                &candidate,
                Some(&format!("orchestrate/{}/candidate", self.run_id)),
            )?;

            if attempt > self.opts.max_triage_rounds {
                let reason = format!(
                    "RED_LINE_4: {attempt} consecutive integration attempt(s) failed; max-triage-rounds={}",
                    self.opts.max_triage_rounds
                );
                let body = format!(
                    "Constitutional Red Line 4 triggered (no closure after {} triage round(s)).\n\nLast failure bundle: {}\n\n{details}",
                    self.opts.max_triage_rounds,
                    bundle.display()
                );
                self.write_escalation(&reason, &body)?;
                self.cleanup_worktrees()?;
                return Err(TaskError::with_code(
                    EXIT_CONSTITUTIONAL,
                    format!("CONSTITUTIONAL_ESCALATION: {reason}"),
                ));
            }

            println!("orchestrate: read-only Adjudicator triage round {attempt} (failed verify: {verify_failed})");
            if let TriageAction::Redispatch { slice_id, guidance } =
                self.triage(attempt, &bundle, &runs, &contract_ref)?
            {
                let run = runs
                    .iter_mut()
                    .find(|run| run.spec.id == slice_id)
                    .ok_or_else(|| {
                        TaskError::generic(format!("triage requested unknown slice `{slice_id}`"))
                    })?;
                self.remove_worktree(
                    &self.sandboxes_dir().join(format!("prod-{slice_id}")),
                    Some(&run.branch),
                )?;
                *run = self.launch_slice(
                    &run.spec.clone(),
                    &contract_ref,
                    red_lines,
                    impact_probe,
                    attempt + 1,
                    Some(&guidance),
                )?;
            }
            attempt += 1;
        }
    }

    fn launch_slices(
        &self,
        slices: &[SliceSpec],
        base: &str,
        red_lines: &[String],
        impact_probe: Option<&Path>,
        round: u64,
        guidance: Option<&str>,
    ) -> Result<Vec<SliceRun>, TaskError> {
        let preps = slices
            .iter()
            .map(|spec| self.prepare_slice(spec, base, red_lines, impact_probe, round, guidance))
            .collect::<Result<Vec<_>, _>>()?;
        let results = thread::scope(|scope| {
            let handles: Vec<_> = preps
                .iter()
                .map(|prep| scope.spawn(move || self.execute_slice(prep)))
                .collect();
            handles
                .into_iter()
                .map(|handle| {
                    handle
                        .join()
                        .unwrap_or_else(|_| Err("prod slice thread panicked".to_string()))
                })
                .collect::<Vec<_>>()
        });
        let mut runs = Vec::new();
        let mut errors = Vec::new();
        for (prep, result) in preps.into_iter().zip(results) {
            match result {
                Ok(run) => runs.push(run),
                Err(e) => errors.push(format!("{}: {e}", prep.spec.id)),
            }
        }
        if !errors.is_empty() {
            return Err(TaskError::generic(format!(
                "prod sandbox setup failed:\n{}",
                errors.join("\n")
            )));
        }
        for run in &runs {
            println!(
                "orchestrate: prod {} -> {}",
                run.spec.id,
                if run.ok { "PASS" } else { "FAIL" }
            );
        }
        Ok(runs)
    }

    fn prepare_slice(
        &self,
        spec: &SliceSpec,
        base: &str,
        red_lines: &[String],
        impact_probe: Option<&Path>,
        round: u64,
        guidance: Option<&str>,
    ) -> Result<ProdPrep, String> {
        let branch = format!("orchestrate/{}/prod-{}", self.run_id, spec.id);
        let path = self.sandboxes_dir().join(format!("prod-{}", spec.id));
        self.reset_sandbox(&path, &branch, base, "sandbox-prod", &spec.allow_paths)?;
        let prompt = self.write_prompt(
            &format!("prod-{}-round-{round}.md", spec.id),
            &prod_prompt(
                &self.opts.task,
                spec,
                round,
                guidance,
                base,
                red_lines,
                impact_probe,
            ),
        )?;
        let log = self.log_path(&format!("prod-{}-round-{round}.log", spec.id));
        Ok(ProdPrep {
            spec: spec.clone(),
            path,
            branch,
            base: base.to_string(),
            log,
            prompt,
            round,
        })
    }

    fn launch_slice(
        &self,
        spec: &SliceSpec,
        base: &str,
        red_lines: &[String],
        impact_probe: Option<&Path>,
        round: u64,
        guidance: Option<&str>,
    ) -> Result<SliceRun, TaskError> {
        let prep = self
            .prepare_slice(spec, base, red_lines, impact_probe, round, guidance)
            .map_err(TaskError::generic)?;
        self.execute_slice(&prep).map_err(TaskError::generic)
    }

    fn execute_slice(&self, prep: &ProdPrep) -> Result<SliceRun, String> {
        let prod_base = self.contract_base();
        let target = self.slot_target_for(&prep.spec.id);
        let agent = self.invoke_agent(&Call {
            role: "sandbox-prod",
            worktree: &prep.path,
            allow: &prep.spec.allow_paths,
            phase: "prod",
            prompt: &prep.prompt,
            model: self.opts.prod_model.as_deref(),
            round: prep.round,
            slice_id: Some(&prep.spec.id),
            log: &prep.log,
            target: &target,
        })?;
        self.commit_if_dirty(
            &prep.path,
            &format!("orchestrate: prod {} round {}", prep.spec.id, prep.round),
        )?;
        let contradiction = self.preserve_contradiction(&prep.path, &prep.spec.id, prep.round);

        let mut failure = String::new();
        if !agent.success {
            failure = format!("agent failed: {}", agent.log_tail);
        } else if git(
            &prep.path,
            &["rev-list", "--count", &format!("{}..HEAD", prep.base)],
        )?
        .trim()
            == "0"
        {
            failure = format!(
                "agent finished without committing any change on top of `{}`",
                prep.base
            );
        }

        if failure.is_empty() {
            let scope_args = slice_scope_args(&prep.spec, &prod_base);
            let scope_refs: Vec<&str> = scope_args.iter().map(String::as_str).collect();
            let gate = self.run_xtask(&Xtask {
                worktree: &prep.path,
                args: &scope_refs,
                role: "sandbox-prod",
                allow: &prep.spec.allow_paths,
                target: &target,
                log: &prep.log,
                header: &format!("scope-check prod {} round {}", prep.spec.id, prep.round),
            })?;
            if !gate.success {
                failure = format!("scope-check failed: {}", gate.log_tail);
            }
        }

        if failure.is_empty() {
            let gate = match self.mock.is_some() {
                true => {
                    let prompt = self.write_prompt(
                        &format!("gate-{}-round-{}.md", prep.spec.id, prep.round),
                        &format!(
                            "mock sandbox gate for slice `{}` round {}\nallow_paths={}\n",
                            prep.spec.id,
                            prep.round,
                            prep.spec.allow_paths.join(",")
                        ),
                    )?;
                    self.invoke_mock(&Call {
                        role: "gate",
                        worktree: &prep.path,
                        allow: &prep.spec.allow_paths,
                        phase: "gate",
                        prompt: &prompt,
                        model: None,
                        round: prep.round,
                        slice_id: Some(&prep.spec.id),
                        log: &prep.log,
                        target: &target,
                    })?
                }
                false => {
                    let mut args = vec![
                        "sandbox-check".to_string(),
                        "--base".to_string(),
                        prod_base.clone(),
                    ];
                    for path in &prep.spec.allow_paths {
                        args.extend(["--allow".to_string(), path.clone()]);
                    }
                    if let Some(krate) = &prep.spec.crate_audit {
                        args.extend(["--crate".to_string(), krate.clone()]);
                    }
                    let refs: Vec<&str> = args.iter().map(String::as_str).collect();
                    self.run_xtask(&Xtask {
                        worktree: &prep.path,
                        args: &refs,
                        role: "sandbox-prod",
                        allow: &prep.spec.allow_paths,
                        target: &target,
                        log: &prep.log,
                        header: &format!(
                            "sandbox-check prod {} round {}",
                            prep.spec.id, prep.round
                        ),
                    })?
                }
            };
            if !gate.success {
                failure = format!("sandbox-check failed: {}", gate.log_tail);
            }
        }

        if !failure.is_empty() {
            let mut file = OpenOptions::new()
                .create(true)
                .append(true)
                .open(&prep.log)
                .map_err(|e| format!("cannot open {}: {e}", prep.log.display()))?;
            let _ = writeln!(file, "\nORCHESTRATE FAILURE: {failure}");
        }
        Ok(SliceRun {
            spec: prep.spec.clone(),
            branch: prep.branch.clone(),
            ok: failure.is_empty(),
            failure,
            log: prep.log.clone(),
            contradiction,
        })
    }

    fn preserve_contradiction(
        &self,
        worktree: &Path,
        slice_id: &str,
        round: u64,
    ) -> Option<PathBuf> {
        let source = worktree.join(CONTRADICTION_JSON);
        if !source.is_file() {
            return None;
        }
        let dest = self.log_path(&format!("contradiction-{slice_id}-round-{round}.json"));
        std::fs::copy(&source, &dest).ok()?;
        Some(dest)
    }

    fn contract_base(&self) -> String {
        match self.opts.mode {
            Mode::Full => format!("orchestrate/{}/contract", self.run_id),
            _ => self.base_ref.clone(),
        }
    }

    fn candidate_worktree(&self, base: &str) -> Result<PathBuf, TaskError> {
        let path = self.sandboxes_dir().join("candidate");
        self.reset_sandbox(
            &path,
            &format!("orchestrate/{}/candidate", self.run_id),
            base,
            "adjudicator",
            &[],
        )?;
        Ok(path)
    }

    fn merge_runs(&self, candidate: &Path, runs: &[SliceRun]) -> Result<(), String> {
        for run in runs {
            let out = Command::new("git")
                .current_dir(candidate)
                .args(["merge", "--no-edit", &run.branch])
                .output()
                .map_err(|e| format!("cannot run git merge: {e}"))?;
            if !out.status.success() {
                let _ = Command::new("git")
                    .current_dir(candidate)
                    .args(["merge", "--abort"])
                    .output();
                return Err(format!(
                    "merge conflict for slice `{}` branch `{}`: {}",
                    run.spec.id,
                    run.branch,
                    String::from_utf8_lossy(&out.stderr).trim()
                ));
            }
        }
        Ok(())
    }

    fn verify_candidate(
        &self,
        candidate: &Path,
        round: u64,
        contract_ref: &str,
    ) -> Result<CmdResult, TaskError> {
        let target = self.slot_target(91);
        let log = self.log_path(&format!("verify-round-{round}.log"));
        let mock = |phase: &str, prompt_body: String| -> Result<CmdResult, String> {
            let prompt = self.write_prompt(&format!("{phase}-round-{round}.md"), &prompt_body)?;
            self.invoke_mock(&Call {
                role: "verify",
                worktree: candidate,
                allow: &[],
                phase,
                prompt: &prompt,
                model: None,
                round,
                slice_id: None,
                log: &log,
                target: &target,
            })
        };
        if self.mock.is_some() {
            if self.opts.with_bench {
                mock("bench", format!("mock bench attempt {round}\n"))?;
            }
            return mock(
                "verify",
                format!(
                    "mock verify attempt {round}; with_bench={}\n",
                    self.opts.with_bench
                ),
            )
            .map_err(TaskError::generic);
        }
        if self.opts.with_bench {
            let bench = self.run_xtask(&Xtask {
                worktree: candidate,
                args: &["bench"],
                role: "adjudicator",
                allow: &[],
                target: &target,
                log: &log,
                header: "bench (before verify so tier sees a fresh receipt)",
            })?;
            if !bench.success {
                return Ok(bench);
            }
        }
        self.run_xtask(&Xtask {
            worktree: candidate,
            args: &["verify", contract_ref],
            role: "adjudicator",
            allow: &[],
            target: &target,
            log: &log,
            header: &format!("verify attempt {round}"),
        })
        .map_err(TaskError::generic)
    }

    fn triage(
        &self,
        round: u64,
        bundle: &Path,
        runs: &[SliceRun],
        contract_ref: &str,
    ) -> Result<TriageAction, TaskError> {
        let branch = format!("orchestrate/{}/triage-{round}", self.run_id);
        let path = self.sandboxes_dir().join(format!("triage-{round}"));
        self.reset_sandbox(&path, &branch, contract_ref, "adjudicator", &[])?;

        let slice_list = runs
            .iter()
            .map(|run| {
                format!(
                    "- `{}`: {} (branch `{}`)",
                    run.spec.id,
                    if run.ok { "gate PASS" } else { "gate FAIL" },
                    run.branch
                )
            })
            .collect::<Vec<_>>()
            .join("\n");
        let prompt = self.write_prompt(
            &format!("triage-{round}.md"),
            &triage_prompt(&self.opts.task, bundle, &slice_list, contract_ref),
        )?;
        let log = self.log_path(&format!("triage-{round}.log"));
        let target = self.slot_target(92);
        let result = self.invoke_agent(&Call {
            role: "adjudicator",
            worktree: &path,
            allow: &[],
            phase: "triage",
            prompt: &prompt,
            model: self.opts.adjudicator_model.as_deref(),
            round,
            slice_id: None,
            log: &log,
            target: &target,
        })?;
        if !result.success {
            let _ = self.remove_worktree(&path, None);
            return Err(TaskError::generic(format!(
                "triage adjudicator failed: {}",
                result.log_tail
            )));
        }
        self.commit_if_dirty(&path, "orchestrate: triage regression lock")?;
        let gate = self.run_xtask(&Xtask {
            worktree: &path,
            args: &[
                "scope-check",
                "--mode",
                "adjudicator",
                "--base",
                contract_ref,
                "--committed-only",
            ],
            role: "adjudicator",
            allow: &[],
            target: &target,
            log: &log,
            header: "scope-check triage adjudicator",
        })?;
        if !gate.success {
            let _ = self.remove_worktree(&path, None);
            return Err(gate_error(gate, "TRIAGE_ADJUDICATOR_SCOPE_VIOLATION"));
        }

        let triage_path = path.join(TRIAGE_JSON);
        let text = std::fs::read_to_string(&triage_path).map_err(|e| {
            TaskError::generic(format!(
                "triage adjudicator did not write {TRIAGE_JSON}: {e}"
            ))
        })?;
        let action = TriageAction::parse(&text).map_err(TaskError::generic)?;
        let _ = std::fs::copy(
            &triage_path,
            self.run_dir.join(format!("triage-{round}.json")),
        );

        match &action {
            TriageAction::Redispatch { slice_id, .. }
                if !runs.iter().any(|run| run.spec.id == *slice_id) =>
            {
                let _ = self.remove_worktree(&path, None);
                return Err(TaskError::generic(format!(
                    "triage requested unknown slice `{slice_id}`"
                )));
            }
            TriageAction::ContractFlaw { reason, details } => {
                let body = format!(
                    "Triage adjudicator flagged a second-order contract contradiction after round {round}.\n\nThe slice honoured `allow_paths` and stopped instead of breaching the frozen contract.\n\nReason: {reason}\n\n{details}"
                );
                self.write_contract_flaw(reason, &body)?;
                let _ = self.remove_worktree(&path, None);
                return Err(TaskError::with_code(
                    EXIT_CONSTITUTIONAL,
                    format!("CONTRACT_FLAW_ESCALATION: {reason}"),
                ));
            }
            TriageAction::Escalate { reason, details } => {
                self.write_escalation(reason, &format!("Triage adjudicator escalated after round {round}.\n\nReason: {reason}\n\n{details}"))?;
                let _ = self.remove_worktree(&path, None);
                return Err(TaskError::with_code(
                    EXIT_CONSTITUTIONAL,
                    format!("CONSTITUTIONAL_ESCALATION: {reason}"),
                ));
            }
            TriageAction::Redispatch { .. } => {}
        }
        if self.opts.mode == Mode::Full {
            self.fast_forward_contract(&branch, contract_ref)?;
        }
        self.remove_worktree(&path, None)?;
        Ok(action)
    }

    /// Fold a locked regression commit on the triage branch back into the contract branch.
    fn fast_forward_contract(&self, triage_branch: &str, contract_ref: &str) -> Result<(), String> {
        if git(
            &self.repo,
            &[
                "rev-list",
                "--count",
                &format!("{contract_ref}..{triage_branch}"),
            ],
        )?
        .trim()
            == "0"
        {
            return Ok(());
        }
        if crate::support::git_ok(
            &self.repo,
            &["merge-base", "--is-ancestor", contract_ref, triage_branch],
        ) {
            git(&self.repo, &["branch", "-f", contract_ref, triage_branch])?;
        }
        Ok(())
    }

    fn finalize_pass(&self, candidate: &Path) -> Result<String, TaskError> {
        let head = git(candidate, &["rev-parse", "HEAD"])
            .map_err(TaskError::generic)?
            .trim()
            .to_string();
        let verified = format!("orchestrate/{}/verified", self.run_id);
        git(&self.repo, &["branch", "-f", &verified, &head]).map_err(TaskError::generic)?;
        if self.opts.apply {
            let branch = git(&self.repo, &["symbolic-ref", "--quiet", "--short", "HEAD"])
                .unwrap_or_default()
                .trim()
                .to_string();
            let dirty = git(&self.repo, &["status", "--porcelain", "-uno"]).unwrap_or_default();
            if branch.is_empty() {
                println!("orchestrate: --apply skipped (detached HEAD)");
            } else if !dirty.trim().is_empty() {
                println!("orchestrate: --apply skipped (tracked working tree is dirty)");
            } else {
                let ff = Command::new("git")
                    .current_dir(&self.repo)
                    .args(["merge", "--ff-only", &verified])
                    .output()
                    .map_err(|e| TaskError::generic(format!("cannot run git merge: {e}")))?;
                if !ff.status.success() {
                    git(&self.repo, &["merge", "--no-edit", &verified])
                        .map_err(TaskError::generic)?;
                }
                println!("orchestrate: --apply merged {verified} into {branch}");
            }
        }
        Ok(head)
    }

    fn write_report(&self, runs: &[SliceRun], verified: &str, attempts: u64) -> Result<(), String> {
        let rows: String = runs
            .iter()
            .map(|run| {
                format!(
                    "| `{}` | {} | `{}` | `{}` |\n",
                    run.spec.id,
                    if run.ok { "PASS" } else { "FAIL" },
                    run.spec.crate_audit.as_deref().unwrap_or("none"),
                    run.spec.allow_paths.join(", ")
                )
            })
            .collect();
        let body = format!(
            "# Orchestrate report — {}\n\n- status: **PASS**\n- mode: `{}`\n- base: `{}`\n- intro attempt(s): {attempts}\n- verified branch: `orchestrate/{}/verified`\n- verified commit: `{verified}`\n- artifacts: `{}`\n\n## Slices\n\n| slice | gate | crate_audit | allow_paths |\n|---|---|---|---|\n{rows}\n## Next\n\n```sh\ngit show orchestrate/{}/verified --stat\ngit merge --ff-only orchestrate/{}/verified\n```\n",
            self.run_id,
            self.opts.mode.as_str(),
            self.base_ref,
            self.run_id,
            self.run_dir.display(),
            self.run_id,
            self.run_id,
        );
        std::fs::write(self.run_dir.join("REPORT.md"), body)
            .map_err(|e| format!("cannot write REPORT.md: {e}"))?;
        let slices: String = runs
            .iter()
            .map(|run| {
                format!(
                    "{{\"id\":{},\"ok\":{},\"crate_audit\":{},\"allow_paths\":[{}]}}",
                    jstr(&run.spec.id),
                    run.ok,
                    run.spec
                        .crate_audit
                        .as_deref()
                        .map_or("null".to_string(), jstr),
                    run.spec
                        .allow_paths
                        .iter()
                        .map(|p| jstr(p))
                        .collect::<Vec<_>>()
                        .join(",")
                )
            })
            .collect::<Vec<_>>()
            .join(",");
        let summary = format!(
            "{{\n  \"run_id\": {},\n  \"status\": \"PASS\",\n  \"mode\": {},\n  \"base\": {},\n  \"attempts\": {attempts},\n  \"verified_branch\": \"orchestrate/{}/verified\",\n  \"verified_commit\": {},\n  \"with_bench\": {},\n  \"slices\": [{slices}]\n}}\n",
            jstr(&self.run_id),
            jstr(self.opts.mode.as_str()),
            jstr(&self.base_ref),
            self.run_id,
            jstr(verified),
            self.opts.with_bench,
        );
        std::fs::write(self.run_dir.join("summary.json"), summary)
            .map_err(|e| format!("cannot write summary.json: {e}"))
    }

    fn write_probe_report(&self, impact_probe: &Path) -> Result<(), TaskError> {
        let body = format!(
            "# Orchestrate probe report — {}\n\n- status: **PROBE_PASS**\n- mode: `probe`\n- base: `{}`\n- impact probe: `{}`\n- artifacts: `{}`\n\nRead-only impact-surface probe complete. No explorer or prod sandbox was launched.\n",
            self.run_id,
            self.base_ref,
            impact_probe.display(),
            self.run_dir.display()
        );
        write_report_file(&self.run_dir.join("REPORT.md"), &body)?;
        let summary = format!(
            "{{\n  \"run_id\": {},\n  \"status\": \"PROBE_PASS\",\n  \"mode\": \"probe\",\n  \"base\": {},\n  \"impact_probe\": {}\n}}\n",
            jstr(&self.run_id),
            jstr(&self.base_ref),
            jstr(&impact_probe.to_string_lossy())
        );
        write_report_file(&self.run_dir.join("summary.json"), &summary)
    }

    fn write_explore_report(
        &self,
        conclusions: &[PathBuf],
        verdict: &Verdict,
    ) -> Result<(), TaskError> {
        let list = conclusions
            .iter()
            .map(|p| format!("- `{}`", p.display()))
            .collect::<Vec<_>>()
            .join("\n");
        let body = format!(
            "# Orchestrate explore report — {}\n\n- status: **EXPLORE_PASS**\n- base: `{}`\n- contract branch: `orchestrate/{}/contract`\n- verdict: `{}`\n\n## Conclusions\n\n{list}\n\n## Adjudicator rationale\n\n{}\n\n## Next\n\nRun `cargo xtask orchestrate full --task @<task.md>` to execute the frozen contract in clean-room production sandboxes.\n",
            self.run_id, self.base_ref, self.run_id, verdict.outcome, verdict.rationale
        );
        write_report_file(&self.run_dir.join("REPORT.md"), &body)?;
        println!(
            "orchestrate: explore report {}",
            self.run_dir.join("REPORT.md").display()
        );
        Ok(())
    }

    fn write_reject_report(&self, verdict: &Verdict) -> Result<(), TaskError> {
        let body = format!(
            "# Orchestrate report — {}\n\n- status: **REJECT**\n- rationale:\n\n{}\n",
            self.run_id, verdict.rationale
        );
        write_report_file(&self.run_dir.join("REPORT.md"), &body)
    }

    fn write_failure_bundle(
        &self,
        round: u64,
        candidate: &Path,
        runs: &[SliceRun],
        details: &str,
    ) -> Result<PathBuf, String> {
        let base = self.contract_base();
        let mut body = format!(
            "# Triage bundle — run {} round {round}\n\n## Failures\n\n{details}\n\n## Slices\n\n",
            self.run_id
        );
        for run in runs {
            body.push_str(&format!(
                "### `{}` — {}\n\nbranch `{}`, allow `{}`\n\n",
                run.spec.id,
                if run.ok { "PASS" } else { "FAIL" },
                run.branch,
                run.spec.allow_paths.join(",")
            ));
            if let Some(contradiction) = &run.contradiction {
                body.push_str(&format!(
                    "## ⚠ SECOND-ORDER CONTRADICTION — slice `{}`\n\nThe slice stopped at the frozen contract boundary instead of breaching `allow_paths`:\n\n```json\n{}\n```\n\n",
                    run.spec.id,
                    tail(contradiction, 4_000)
                ));
            }
            body.push_str(&format!("```\n{}\n```\n\n", tail(&run.log, MAX_LOG_TAIL)));
            if !run.ok {
                let range = format!("{base}...{}", run.branch);
                let stat = git(candidate, &["diff", "--stat", &range]).unwrap_or_default();
                let diff = git(candidate, &["diff", &range]).unwrap_or_default();
                body.push_str(&format!(
                    "Failed slice diff vs `{base}`:\n\n```\n{stat}\n```\n\n```diff\n{}\n```\n\n",
                    clip(&diff, 8_000)
                ));
            }
        }
        let stat =
            git(candidate, &["diff", "--stat", &format!("{base}...HEAD")]).unwrap_or_default();
        let diff = clip(
            &git(candidate, &["diff", &format!("{base}...HEAD")]).unwrap_or_default(),
            20_000,
        );
        body.push_str(&format!(
            "## Diff from frozen base\n\n```\n{stat}\n```\n\n```diff\n{diff}\n```\n"
        ));
        let path = self.log_path(&format!("triage-{round}-failure.md"));
        std::fs::write(&path, body).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        Ok(path)
    }

    fn write_contract_flaw(&self, reason: &str, details: &str) -> Result<(), String> {
        let body = format!(
            "# CONTRACT_FLAW — {}\n\nA second-order contradiction breached the frozen contract boundary. Human Owner adjudication is required.\n\n- reason: **{reason}**\n- base: `{}`\n- artifacts: `{}`\n\n## Evidence\n\n{details}\n\n## Recommended action\n\nRe-open the Exploration Lane with the contradiction as the task, or revise the internal contract / `governance/quotas.json` explicitly. Do not re-dispatch the same slice against an unchanged contract.\n",
            self.run_id, self.base_ref, self.run_dir.display()
        );
        write_report_file(&self.run_dir.join("CONTRACT_FLAW.md"), &body).map_err(|e| e.message)
    }

    fn write_escalation(&self, reason: &str, details: &str) -> Result<(), String> {
        let body = format!(
            "# ESCALATION — {}\n\nConstitutional Red Line triggered. Human Owner adjudication is required.\n\n- reason: **{reason}**\n- base: `{}`\n- artifacts: `{}`\n\n## Evidence\n\n{details}\n\nDo not auto-merge. Review the evidence, amend the constitution explicitly, then re-run.\n",
            self.run_id, self.base_ref, self.run_dir.display()
        );
        write_report_file(&self.run_dir.join("ESCALATION.md"), &body).map_err(|e| e.message)
    }

    fn invoke_agent(&self, call: &Call<'_>) -> Result<CmdResult, String> {
        if self.mock.is_some() {
            return self.invoke_mock(call);
        }
        let mut cmd = Command::new(&self.agent_program);
        cmd.args([
            "-p",
            "--wait-async",
            "--auto-approve",
            "--no-session",
            "--max-time",
            &format!("{}s", self.opts.timeout_secs),
            "--cwd",
        ])
        .arg(call.worktree);
        if let Some(model) = call.model.filter(|m| !m.trim().is_empty()) {
            cmd.arg("--model").arg(model);
        }
        cmd.arg(format!("@{}", call.prompt.display()))
            .current_dir(call.worktree);
        self.configure_child(&mut cmd, call);
        self.run_logged(
            cmd,
            call.log,
            &format!("agent role={} phase={}", call.role, call.phase),
        )
    }

    fn invoke_mock(&self, call: &Call<'_>) -> Result<CmdResult, String> {
        let script = self
            .mock
            .as_ref()
            .ok_or_else(|| "mock runner not configured".to_string())?;
        let (program, prefix) = if script.extension().is_some_and(|ext| ext == "py") {
            (python_program(), Some(script.clone()))
        } else {
            (script.to_string_lossy().into_owned(), None)
        };
        let mut cmd = Command::new(program);
        if let Some(script) = prefix {
            cmd.arg(script);
        }
        cmd.arg(call.role)
            .arg(call.worktree)
            .arg(call.prompt)
            .current_dir(call.worktree);
        self.configure_child(&mut cmd, call);
        cmd.env("MIT_MOTOR_ORCHESTRATE_MOCK", "1");
        self.run_logged(
            cmd,
            call.log,
            &format!("mock role={} phase={}", call.role, call.phase),
        )
    }

    fn configure_child(&self, cmd: &mut Command, call: &Call<'_>) {
        cmd.env("MIT_MOTOR_ROLE", call.role)
            .env("MIT_MOTOR_ALLOW_PATHS", call.allow.join(","))
            .env("CARGO_TARGET_DIR", call.target)
            .env("MIT_MOTOR_ORCHESTRATE_RUN_ID", &self.run_id)
            .env("MIT_MOTOR_ORCHESTRATE_PHASE", call.phase)
            .env("MIT_MOTOR_ORCHESTRATE_ROUND", call.round.to_string());
        match call.slice_id {
            Some(slice) => cmd.env("MIT_MOTOR_ORCHESTRATE_SLICE", slice),
            None => cmd.env_remove("MIT_MOTOR_ORCHESTRATE_SLICE"),
        };
        let ref_root = self.repo.join("docs").join("ref");
        if ref_root.is_dir() {
            cmd.env("MIT_MOTOR_REF_ROOT", &ref_root);
        }
        if let Some(path) = sanitized_path() {
            cmd.env("PATH", path);
        }
        cmd.env("PYTHONIOENCODING", "utf-8");
    }

    fn run_xtask(&self, call: &Xtask<'_>) -> Result<CmdResult, String> {
        std::fs::create_dir_all(call.target)
            .map_err(|e| format!("cannot create target dir {}: {e}", call.target.display()))?;
        let exe =
            std::env::current_exe().map_err(|e| format!("cannot locate xtask binary: {e}"))?;
        let mut cmd = Command::new(exe);
        cmd.args(call.args).current_dir(call.worktree);
        cmd.env("MIT_MOTOR_ROLE", call.role)
            .env("MIT_MOTOR_ALLOW_PATHS", call.allow.join(","))
            .env("CARGO_TARGET_DIR", call.target)
            .env("MIT_MOTOR_ORCHESTRATE_RUN_ID", &self.run_id);
        if let Some(path) = sanitized_path() {
            cmd.env("PATH", path);
        }
        self.run_logged(cmd, call.log, call.header)
    }

    fn run_logged(&self, mut cmd: Command, log: &Path, header: &str) -> Result<CmdResult, String> {
        if let Some(parent) = log.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let mut file = OpenOptions::new()
            .create(true)
            .append(true)
            .open(log)
            .map_err(|e| format!("cannot open {}: {e}", log.display()))?;
        let _ = writeln!(file, "\n=== {header} ===");
        let _ = file.flush();
        let (stdout, stderr) = (
            file.try_clone()
                .map_err(|e| format!("cannot clone log handle: {e}"))?,
            file.try_clone()
                .map_err(|e| format!("cannot clone log handle: {e}"))?,
        );
        cmd.stdout(Stdio::from(stdout))
            .stderr(Stdio::from(stderr))
            .stdin(Stdio::null());
        let mut child = cmd
            .spawn()
            .map_err(|e| format!("cannot spawn `{:?}`: {e}", cmd.get_program()))?;
        let started = Instant::now();
        let mut timed_out = false;
        let status = loop {
            match child.try_wait() {
                Ok(Some(status)) => break Some(status),
                Ok(None) if started.elapsed() >= Duration::from_secs(self.opts.timeout_secs) => {
                    let _ = child.kill();
                    let _ = child.wait();
                    timed_out = true;
                    break None;
                }
                Ok(None) => thread::sleep(Duration::from_millis(100)),
                Err(e) => return Err(format!("cannot poll child: {e}")),
            }
        };
        drop(file);
        let log_tail = tail(log, MAX_LOG_TAIL);
        if timed_out {
            return Ok(CmdResult {
                success: false,
                code: None,
                log_tail: format!(
                    "timed out after {}s; log {}:\n{log_tail}",
                    self.opts.timeout_secs,
                    log.display()
                ),
            });
        }
        let status = status.ok_or_else(|| "child exited without a status".to_string())?;
        Ok(CmdResult {
            success: status.success(),
            code: status.code(),
            log_tail,
        })
    }

    fn commit_if_dirty(&self, dir: &Path, message: &str) -> Result<bool, String> {
        if git(dir, &["status", "--porcelain"])?.trim().is_empty() {
            return Ok(false);
        }
        git(dir, &["add", "-A"])?;
        if crate::support::git_ok(dir, &["diff", "--cached", "--quiet"]) {
            return Ok(false);
        }
        git(dir, &["commit", "-m", message])?;
        Ok(true)
    }

    fn reset_sandbox(
        &self,
        path: &Path,
        branch: &str,
        base: &str,
        role: &str,
        allow: &[String],
    ) -> Result<(), String> {
        self.remove_worktree(path, Some(branch))?;
        self.create_worktree(path, branch, base)?;
        SandboxRole::write_to(
            &path.join(crate::policy::SANDBOX_ROLE_PATH),
            role,
            allow,
            &self.run_id,
        )
    }

    fn log_path(&self, name: &str) -> PathBuf {
        self.run_dir.join("logs").join(name)
    }

    fn write_prompt(&self, name: &str, body: &str) -> Result<PathBuf, String> {
        let path = self.run_dir.join("prompts").join(name);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        std::fs::write(&path, body).map_err(|e| format!("cannot write {}: {e}", path.display()))?;
        Ok(path)
    }

    fn create_worktree(&self, path: &Path, branch: &str, base: &str) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        git(
            &self.repo,
            &[
                "worktree",
                "add",
                "-b",
                branch,
                &path.to_string_lossy(),
                base,
            ],
        )
        .map(|_| ())
    }

    fn remove_worktree(&self, path: &Path, branch: Option<&str>) -> Result<(), String> {
        if path.exists() {
            let _ = Command::new("git")
                .current_dir(&self.repo)
                .args(["worktree", "remove", "--force", &path.to_string_lossy()])
                .output();
        }
        let _ = Command::new("git")
            .current_dir(&self.repo)
            .args(["worktree", "prune"])
            .output();
        if let Some(branch) = branch {
            let _ = Command::new("git")
                .current_dir(&self.repo)
                .args(["branch", "-D", branch])
                .output();
        }
        Ok(())
    }

    fn cleanup_worktrees(&self) -> Result<(), String> {
        if let Ok(entries) = std::fs::read_dir(self.sandboxes_dir()) {
            for path in entries.flatten().map(|e| e.path()).filter(|p| p.is_dir()) {
                let _ = Command::new("git")
                    .current_dir(&self.repo)
                    .args(["worktree", "remove", "--force", &path.to_string_lossy()])
                    .output();
            }
        }
        let _ = Command::new("git")
            .current_dir(&self.repo)
            .args(["worktree", "prune"])
            .output();
        Ok(())
    }

    fn sandboxes_dir(&self) -> PathBuf {
        self.run_dir.join("sandboxes")
    }

    fn slot_target(&self, slot: u64) -> PathBuf {
        self.repo
            .join(".scratch")
            .join("target-slots")
            .join(format!("slot-{slot}"))
    }

    fn slot_target_for(&self, slice_id: &str) -> PathBuf {
        let hash = slice_id
            .bytes()
            .fold(0u64, |h, b| h.wrapping_mul(31).wrapping_add(u64::from(b)));
        self.slot_target(100 + hash % 10_000)
    }
}

fn create_dir(path: &Path) -> Result<(), TaskError> {
    std::fs::create_dir_all(path)
        .map_err(|e| TaskError::generic(format!("cannot create {}: {e}", path.display())))
}

fn write_report_file(path: &Path, body: &str) -> Result<(), TaskError> {
    std::fs::write(path, body)
        .map_err(|e| TaskError::generic(format!("cannot write {}: {e}", path.display())))
}

fn parse_options(mode: Mode, args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        mode,
        task: String::new(),
        explorers: DEFAULT_EXPLORERS,
        max_triage_rounds: DEFAULT_TRIAGE_ROUNDS,
        agent_cmd: "omp".to_string(),
        explorer_models: Vec::new(),
        adjudicator_model: None,
        prod_model: None,
        timeout_secs: DEFAULT_TIMEOUT_SECS,
        with_bench: false,
        apply: false,
        mock_runner: None,
        base: "HEAD".to_string(),
        slices: Vec::new(),
    };
    let (mut task_raw, mut slice_args, mut slices_file) = (None, Vec::new(), None);
    let mut i = 0;
    while i < args.len() {
        let flag = args[i].as_str();
        let value = || {
            args.get(i + 1)
                .map(String::as_str)
                .ok_or_else(|| format!("`{flag}` needs a value"))
        };
        match flag {
            "--task" if mode != Mode::Green => {
                task_raw = Some(value()?.to_string());
                i += 2;
            }
            "--explorers" if matches!(mode, Mode::Full | Mode::Explore) => {
                let n: usize = value()?
                    .parse()
                    .map_err(|_| format!("invalid --explorers `{}`", args[i + 1]))?;
                if !(1..=8).contains(&n) {
                    return Err("--explorers must be 1..=8".to_string());
                }
                opts.explorers = n;
                i += 2;
            }
            "--max-triage-rounds" if matches!(mode, Mode::Full | Mode::Green) => {
                let n: u64 = value()?
                    .parse()
                    .map_err(|_| format!("invalid --max-triage-rounds `{}`", args[i + 1]))?;
                if !(1..=2).contains(&n) {
                    return Err("--max-triage-rounds must be 1 or 2".to_string());
                }
                opts.max_triage_rounds = n;
                i += 2;
            }
            "--agent-cmd" => {
                opts.agent_cmd = value()?.to_string();
                i += 2;
            }
            "--explorer-models" if matches!(mode, Mode::Full | Mode::Explore) => {
                opts.explorer_models = parse_path_list(value()?);
                i += 2;
            }
            "--adjudicator-model" => {
                opts.adjudicator_model = Some(value()?.to_string());
                i += 2;
            }
            "--prod-model" if matches!(mode, Mode::Full | Mode::Green) => {
                opts.prod_model = Some(value()?.to_string());
                i += 2;
            }
            "--timeout-secs" => {
                let n: u64 = value()?
                    .parse()
                    .map_err(|_| format!("invalid --timeout-secs `{}`", args[i + 1]))?;
                if n == 0 {
                    return Err("--timeout-secs must be positive".to_string());
                }
                opts.timeout_secs = n;
                i += 2;
            }
            "--with-bench" if matches!(mode, Mode::Full | Mode::Green) => {
                opts.with_bench = true;
                i += 1;
            }
            "--apply" if matches!(mode, Mode::Full | Mode::Green) => {
                opts.apply = true;
                i += 1;
            }
            "--mock-runner" => {
                opts.mock_runner = Some(PathBuf::from(value()?));
                i += 2;
            }
            "--base" if mode == Mode::Green => {
                opts.base = value()?.to_string();
                i += 2;
            }
            "--slice" if mode == Mode::Green => {
                slice_args.push(value()?.to_string());
                i += 2;
            }
            "--slices-file" if mode == Mode::Green => {
                slices_file = Some(value()?.to_string());
                i += 2;
            }
            other => {
                return Err(format!(
                    "unexpected argument `{other}` for mode `{}`\n{}",
                    mode.as_str(),
                    usage_text()
                ))
            }
        }
    }

    if mode != Mode::Green {
        let raw =
            task_raw.ok_or_else(|| format!("`{}` requires --task <text|@file>", mode.as_str()))?;
        opts.task = read_task(&raw)?;
        if opts.task.trim().is_empty() {
            return Err("--task is empty".to_string());
        }
    } else if !slice_args.is_empty() && slices_file.is_some() {
        return Err("green accepts either --slice or --slices-file, not both".to_string());
    }

    if mode == Mode::Green {
        match slices_file {
            Some(file) => opts.slices = parse_slices_file(Path::new(&file))?,
            None => {
                for (idx, raw) in slice_args.iter().enumerate() {
                    opts.slices.push(parse_slice_cli(raw, idx + 1)?);
                }
            }
        }
        if opts.slices.is_empty() {
            return Err("green requires at least one --slice \"<allow_csv>::<crate|none>::<spec>\" or --slices-file <json_path>".to_string());
        }
    }
    Ok(opts)
}

fn parse_slice_cli(raw: &str, index: usize) -> Result<SliceSpec, String> {
    let mut parts = raw.splitn(3, "::");
    let allow = parts.next().unwrap_or_default();
    let crate_part = parts
        .next()
        .ok_or_else(|| "slice must be `<allow_csv>::<crate|none>::<spec>`".to_string())?;
    let spec = parts
        .next()
        .ok_or_else(|| "slice must be `<allow_csv>::<crate|none>::<spec>`".to_string())?;
    let allow_paths = parse_path_list(allow);
    if allow_paths.is_empty() {
        return Err(format!("slice #{index} has an empty allowlist"));
    }
    if spec.trim().is_empty() {
        return Err(format!("slice #{index} has an empty spec"));
    }
    Ok(SliceSpec {
        id: format!("slice-{index}"),
        allow_paths,
        crate_audit: match crate_part.trim() {
            "" | "none" => None,
            other => Some(other.to_string()),
        },
        spec: spec.trim().to_string(),
    })
}

fn parse_slices_file(path: &Path) -> Result<Vec<SliceSpec>, String> {
    let json = parse_json(&read_str(path)?)?;
    let items = json
        .as_array()
        .or_else(|| json.get("slices").and_then(Json::as_array))
        .ok_or_else(|| "slices file must be a JSON array or an object with `slices`".to_string())?;
    let out = parse_slice_specs(items);
    validate_slices(&out)?;
    Ok(out)
}

fn validate_slices(slices: &[SliceSpec]) -> Result<(), String> {
    if slices.is_empty() {
        return Err("verdict/slices contains no production slices".to_string());
    }
    let mut ids = BTreeSet::new();
    for slice in slices {
        if slice.id.trim().is_empty()
            || !slice
                .id
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        {
            return Err(format!(
                "slice id `{}` must be a non-empty [A-Za-z0-9._-] branch component",
                slice.id
            ));
        }
        if !ids.insert(slice.id.clone()) {
            return Err(format!("duplicate slice id `{}`", slice.id));
        }
        if slice.allow_paths.is_empty() {
            return Err(format!("slice `{}` has an empty allow_paths", slice.id));
        }
        if slice.spec.trim().is_empty() {
            return Err(format!("slice `{}` has an empty spec", slice.id));
        }
    }
    Ok(())
}

fn validate_impact_probe(text: &str) -> Result<String, String> {
    let json = parse_json(text)?;
    for key in [
        "summary",
        "affected_files",
        "boundaries_and_red_lines",
        "second_order_risks",
        "recommended_allow_paths",
    ] {
        require_non_empty(&json, key)?;
    }
    validate_oss_constraint_map(&json)?;
    json.string_field("summary")
}

/// Every probe/explorer conclusion must carry verified open-source divergences.
fn validate_oss_constraint_map(json: &Json) -> Result<(), String> {
    let entries = json
        .get("oss_constraint_map")
        .and_then(Json::as_array)
        .filter(|arr| !arr.is_empty())
        .ok_or_else(|| "`oss_constraint_map` must be a non-empty array".to_string())?;
    for (idx, entry) in entries.iter().enumerate() {
        for key in [
            "divergence",
            "ref_choice",
            "why_ref_chose",
            "mit_motor_decision",
        ] {
            if entry
                .get(key)
                .and_then(Json::as_str)
                .map(str::trim)
                .is_none_or(str::is_empty)
            {
                return Err(format!(
                    "`oss_constraint_map[{idx}].{key}` must be a non-empty string"
                ));
            }
        }
        match entry.get("pain_point_exists_here") {
            Some(Json::Bool(_)) => {}
            Some(Json::Str(v)) if !v.trim().is_empty() => {}
            _ => return Err(format!("`oss_constraint_map[{idx}].pain_point_exists_here` must be a bool or non-empty string")),
        }
    }
    Ok(())
}

fn validate_conclusion(text: &str) -> Result<(String, String), String> {
    let json = parse_json(text)?;
    for key in [
        "title",
        "summary",
        "math_and_state_spec",
        "physical_assumptions",
        "failure_boundaries",
        "estimated_resources",
    ] {
        require_non_empty(&json, key)?;
    }
    validate_oss_constraint_map(&json)?;
    let torture = json
        .get("torture_scenarios")
        .and_then(Json::as_array)
        .filter(|arr| !arr.is_empty())
        .ok_or_else(|| "`torture_scenarios` must be a non-empty array".to_string())?;
    if torture
        .iter()
        .any(|item| !matches!(item, Json::Str(s) if !s.trim().is_empty()))
    {
        return Err("`torture_scenarios` entries must be non-empty strings".to_string());
    }
    Ok((json.string_field("title")?, json.string_field("summary")?))
}

fn require_non_empty(json: &Json, key: &str) -> Result<(), String> {
    match json.get(key) {
        Some(Json::Str(s)) if !s.trim().is_empty() => Ok(()),
        Some(Json::Array(items)) if !items.is_empty() => Ok(()),
        Some(Json::Object(map)) if !map.is_empty() => Ok(()),
        Some(_) => Err(format!(
            "`{key}` must be a non-empty string, array, or object"
        )),
        None => Err(format!("missing required field `{key}`")),
    }
}

fn read_task(raw: &str) -> Result<String, String> {
    match raw.strip_prefix('@') {
        Some(path) => std::fs::read_to_string(path)
            .map_err(|e| format!("cannot read task file `{path}`: {e}")),
        None => Ok(raw.to_string()),
    }
}

fn gate_error(result: CmdResult, tag: &str) -> TaskError {
    let code = match result.code {
        Some(c) if c == i32::from(EXIT_CIRCUIT_SCOPE) || c == i32::from(EXIT_CIRCUIT_REPEAT) => {
            c as u8
        }
        _ => 1,
    };
    TaskError::with_code(code, format!("{tag}: {}", result.log_tail))
}

fn slice_scope_args(spec: &SliceSpec, base: &str) -> Vec<String> {
    let mut args = vec![
        "scope-check".to_string(),
        "--mode".to_string(),
        "prod".to_string(),
        "--base".to_string(),
        base.to_string(),
        "--committed-only".to_string(),
    ];
    for path in &spec.allow_paths {
        args.extend(["--allow".to_string(), path.clone()]);
    }
    args
}

fn probe_prompt(task: &str, worktree: &Path, run_dir: &Path, base: &str) -> String {
    format!(
        "# Read-only impact-surface probe (Stage 0)\n\nWorktree: `{}`\nRun artifacts: `{}`\n\nRole: `sandbox-probe`. STRICTLY READ-ONLY: any tracked or untracked mutation fails\n`scope-check --mode probe` with exit 42 and destroys this worktree. You may write ONLY\n`.scratch/impact-probe.json` (optional `.scratch/impact-probe.md`). Never run hardware,\nnever commit, merge, or edit source/docs. References: `$MIT_MOTOR_REF_ROOT` (read-only).\n\n{TASK_CONTRACT}\n## Task\n\n{task}\n\n## Required work\n\n1. Map exact impacted files/modules (read-only search).\n2. Identify Tier-1 / Tier-2 / Oracle boundaries and preset contract red lines.\n3. Identify second-order risks: cross-module signatures, quotas, safety margins, 20 kHz budget, CAN semantics.\n4. Compare mature open-source references and record each verified divergence in `oss_constraint_map`.\n5. Recommend the minimal `recommended_allow_paths` a prod slice needs.\n\n## Required output\n\nWrite `.scratch/impact-probe.json` with NON-EMPTY fields:\n- `summary` (string)\n- `affected_files` (array)\n- `boundaries_and_red_lines` (array)\n- `second_order_risks` (array)\n- `recommended_allow_paths` (array of repo paths)\n- `oss_constraint_map`: non-empty array of objects, each with non-empty `divergence`,\n`ref_choice`, `why_ref_chose`, `mit_motor_decision`, and `pain_point_exists_here`\n(bool or non-empty string)\n\nFinish with `cargo xtask scope-check --mode probe --base {base}`.\n",
        worktree.display(),
        run_dir.display()
    )
}

fn explorer_prompt(
    task: &str,
    index: usize,
    total: usize,
    worktree: &Path,
    run_dir: &Path,
    base: &str,
    impact_probe: &Path,
) -> String {
    let lens = [
        "minimal cycles / worst-case stack / numerical stability; quantify fixed-point rounding",
        "parameter mismatch and disturbance robustness; derive destructive non-ideal operating cases",
        "mature open-source reference analysis under docs/ref; separate physics facts from business compromises",
    ][index % 3];
    format!(
        "# Blind explorer {}/{} — {lens}\n\nWorktree: `{}`\nRun artifacts: `{}`\nRead-only impact probe (authoritative): `{}`\n\nRole: `sandbox-explore`. Tier-1 is frozen; Tier-2 is open for prototypes. Throwaway\nprototype code will be destroyed. Do NOT commit or merge. No real hardware.\n\n{TASK_CONTRACT}\n## Task\n\n{task}\n\n## Required deliverable\n\nWrite `.scratch/conclusion.json` with NON-EMPTY fields:\n- `title`, `summary`\n- `math_and_state_spec`: exact formulas, types, units, invariants sufficient for a clean-room implementation without prototype code\n- `physical_assumptions`, `failure_boundaries`\n- `estimated_resources` (cycles, stack bytes, flash/RAM, CPU budget)\n- `torture_scenarios`: array with at least one concrete destructive non-ideal test case\n- `oss_constraint_map`: non-empty array of objects, each with non-empty `divergence`,\n`ref_choice`, `why_ref_chose`, `mit_motor_decision`, and `pain_point_exists_here`\n\nOptionally also write `.scratch/conclusion.md`.\nRun `cargo xtask scope-check --mode explore --base {base}` before finishing.\n",
        index + 1,
        total,
        worktree.display(),
        run_dir.display(),
        impact_probe.display()
    )
}

fn adjudicator_prompt(
    task: &str,
    worktree: &Path,
    run_dir: &Path,
    base: &str,
    impact_probe: &Path,
) -> String {
    format!(
        "# Adjudicator — contract freeze and experimental shootout\n\nWorktree: `{}`\nArtifacts: `{}`\nRead-only impact probe: `{}`\n\nRole: `adjudicator` (business `.rs` is READ-ONLY). You may edit `software/contracts/**`,\n`**/tests.rs`, `governance/quotas.json`, `docs/software-architecture.md`. No real hardware.\n\n{TASK_CONTRACT}\n## Inputs\n\n- Exploration conclusions: `{}`\n- Impact probe: `{}`\n- Task: {task}\n- `software/contracts/`, `governance/quotas.json`, `docs/software-architecture.md`\n\n## Required work\n\n1. Synthesize the explorers' `torture_scenarios` and `oss_constraint_map`; run comparative\nhost / target-ASM experiments. Keep prototypes under `.scratch/` and delete them before finishing.\n2. Check the four Constitutional Red Lines: Tier-1 `bsp` freeze; 20 kHz spine / external CAN /\nroot `xtask` semantics; safety-vs-peak-performance trade-off; >2 failed rounds.\n3. Freeze the internal module contract and quotas, then commit them on this branch.\n4. Extract the locked red lines into `preset_red_lines` so every prod sandbox sees them.\n5. Write `.scratch/verdict.json`:\n`{{\"outcome\":\"PASS|ESCALATE|REJECT\",\"rationale\":\"experimental evidence\",\n\"escalation_reason\":\"...\",\"preset_red_lines\":[\"...\"],\"slices\":[{{\"id\":\"slice-1\",\n\"allow_paths\":[\"software/foc-fast-core/src/...\"],\"crate_audit\":\"foc-fast-core\",\n\"spec\":\"implementable clean-room specification\"}}]}}`\n\nFor PASS, `preset_red_lines` and every slice `allow_paths` must be non-empty, and every\nslice must be independently implementable without prototype code.\nRun `cargo xtask scope-check --mode adjudicator --base {base} --committed-only` before finishing.\n",
        worktree.display(),
        run_dir.display(),
        impact_probe.display(),
        run_dir.join("conclusions").display(),
        impact_probe.display()
    )
}

fn prod_prompt(
    task: &str,
    spec: &SliceSpec,
    round: u64,
    guidance: Option<&str>,
    base: &str,
    red_lines: &[String],
    impact_probe: Option<&Path>,
) -> String {
    let red_lines = if red_lines.is_empty() {
        "- (Fast Green Lane: no new contract lines were frozen for this slice)\n".to_string()
    } else {
        red_lines.iter().map(|line| format!("- {line}\n")).collect()
    };
    let probe = impact_probe
        .map(|p| format!("Impact probe (read-only context): `{}`\n\n", p.display()))
        .unwrap_or_default();
    let guidance = guidance
        .filter(|g| !g.trim().is_empty())
        .map(|g| format!("## Adjudicator guidance\n\n{g}\n\n"))
        .unwrap_or_default();
    let crate_arg = spec
        .crate_audit
        .as_ref()
        .map(|c| format!(" --crate {c}"))
        .unwrap_or_default();
    format!(
        "# Clean-room production sandbox — slice `{}` round {round}\n\nRole: `sandbox-prod`. Allowed paths only: {}\nTier-1 / Tier-2 / Oracle tests / hardware commands are mechanically forbidden.\n\n{TASK_CONTRACT}\n## Locked contract red lines\n\n{red_lines}\n{probe}## Spec\n\n{}\n\n## Task context\n\n{task}\n\n{guidance}## Second-order contradiction protocol\n\nIf implementing within `allow_paths` hits a second-order contradiction with frozen contracts,\nquotas, or another module, STOP. Do NOT breach `allow_paths`, do NOT edit contracts/tests/quotas.\nWrite `.scratch/contradiction.json` with non-empty fields `slice_id`, `boundary_hit`,\n`contradiction`, `oss_check`, `proposed_contract_change`, then halt cleanly with a non-zero exit.\n\n## Required work\n\nImplement the spec in the allowed paths, with unit-level math tests where\nappropriate. Do not edit `**/tests.rs`, contracts, quotas, bsp, or hardware. Commit, then run:\n`cargo xtask sandbox-check --allow <path>...{crate_arg} --base {base}`\n",
        spec.id,
        spec.allow_paths.join(", "),
        spec.spec
    )
}

fn triage_prompt(task: &str, bundle: &Path, slices: &str, contract_ref: &str) -> String {
    format!(
        "# Read-only Adjudicator triage\n\nRole: `adjudicator`. Business `.rs` is READ-ONLY. Inspect only;\nnever patch modules. Contract ref: `{contract_ref}`\n\nFailure bundle (exact logs + diffs): `{}`\n\nSlices:\n{slices}\n\nTask: {task}\n\n{TASK_CONTRACT}\n## Required output\n\nWrite `.scratch/triage.json` with exactly one action:\n- `{{\"action\":\"REDISPATCH_SLICE\",\"slice_id\":\"...\",\"guidance\":\"...\"}}`\nplus an OPTIONAL locked regression test committed on this branch (Oracle `tests.rs` only).\n- `{{\"action\":\"ESCALATE\",\"reason\":\"...\",\"details\":\"...\"}}`\n- `{{\"action\":\"CONTRACT_FLAW\",\"reason\":\"...\",\"details\":\"...\"}}`\n\nPrefer `REDISPATCH_SLICE` with concrete implementation guidance for a single-module gap.\nEscalate only for a contract flaw or a Constitutional Red Line.\nRun `cargo xtask scope-check --mode adjudicator --base {contract_ref} --committed-only` before finishing.\n",
        bundle.display()
    )
}

fn make_run_id() -> String {
    if let Some(run_id) = std::env::var("MIT_MOTOR_ORCHESTRATE_RUN_ID")
        .ok()
        .map(|raw| sanitize_component(raw.trim()))
        .filter(|s| !s.is_empty())
    {
        return run_id;
    }
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    format!("{}-{}", secs, std::process::id())
}

fn sanitize_component(raw: &str) -> String {
    raw.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.') {
                c
            } else {
                '-'
            }
        })
        .collect()
}

fn sanitized_path() -> Option<String> {
    std::env::var("PATH").ok().map(|path| path.replace('"', ""))
}

fn resolve_agent(cmd: &str) -> String {
    let path = Path::new(cmd);
    if path.is_absolute() || cmd.contains('/') || cmd.contains('\\') || path.extension().is_some() {
        return cmd.to_string();
    }
    if let Some(path) = sanitized_path() {
        let separators = if cfg!(windows) { ';' } else { ':' };
        for dir in path.split(separators).filter(|d| !d.trim().is_empty()) {
            for name in [cmd.to_string(), format!("{cmd}.exe")] {
                let candidate = Path::new(dir.trim()).join(&name);
                if candidate.is_file() {
                    return candidate.to_string_lossy().into_owned();
                }
            }
        }
    }
    if cfg!(windows) {
        if let Ok(local) = std::env::var("LOCALAPPDATA") {
            let candidate = Path::new(&local).join("omp").join("omp.exe");
            if candidate.is_file() {
                return candidate.to_string_lossy().into_owned();
            }
        }
    }
    cmd.to_string()
}

fn python_program() -> String {
    if Command::new("python")
        .arg("--version")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok()
    {
        "python".to_string()
    } else {
        "python3".to_string()
    }
}

fn usage_text() -> String {
    "usage: cargo xtask orchestrate <full|explore|probe|green> [options]\n\nprobe --task <text|@file> [--agent-cmd omp] [--adjudicator-model m] [--timeout-secs 900] [--mock-runner <exe|py>]\nfull --task <text|@file> [--explorers 3] [--max-triage-rounds 1..2] [--agent-cmd omp] [--explorer-models csv]\n\x20    [--adjudicator-model m] [--prod-model m] [--timeout-secs 900] [--with-bench] [--apply]\nexplore --task <text|@file> [--explorers 3] [--agent-cmd omp] [--explorer-models csv] [--adjudicator-model m]\ngreen (--slice \"<allow_csv>::<crate|none>::<spec>\" ... | --slices-file <json>) [--base HEAD]\n\x20    [--max-triage-rounds 1..2] [--agent-cmd omp] [--prod-model m] [--with-bench] [--apply]\n\nStage 0 is always a read-only probe (any mutation exits 42 before explorers launch).\nReports: .scratch/orchestrate/<run>/REPORT.md | ESCALATION.md | CONTRACT_FLAW.md | summary.json"
        .to_string()
}

#[cfg(test)]
mod tests {
    use super::{
        parse_options, parse_slice_cli, validate_conclusion, validate_impact_probe,
        validate_slices, Mode, SliceSpec, TriageAction, Verdict,
    };

    #[test]
    fn slice_cli_parses_allow_crate_and_rest_of_spec() {
        let slice =
            parse_slice_cli("a/b,c/d::foc-fast-core::spec with :: inside", 2).expect("slice");
        assert_eq!(
            (
                slice.id.as_str(),
                slice.crate_audit.as_deref(),
                slice.spec.as_str()
            ),
            ("slice-2", Some("foc-fast-core"), "spec with :: inside")
        );
        assert_eq!(slice.allow_paths, vec!["a/b", "c/d"]);
        assert!(parse_slice_cli("a/b::none::spec", 1)
            .expect("slice")
            .crate_audit
            .is_none());
        assert!(parse_slice_cli("::none::spec", 1).is_err());
        assert!(parse_slice_cli("a/b::none::", 1).is_err());
    }

    #[test]
    fn green_requires_slices_and_full_requires_task() {
        assert!(parse_options(Mode::Green, &[])
            .expect_err("green needs slices")
            .contains("--slice"));
        assert!(parse_options(Mode::Full, &[])
            .expect_err("full needs task")
            .contains("--task"));
        let opts = parse_options(
            Mode::Green,
            &["--slice".to_string(), "a/b::none::spec".to_string()],
        )
        .expect("green parses");
        assert_eq!((opts.slices.len(), opts.mode), (1, Mode::Green));
    }

    #[test]
    fn conclusion_and_verdict_schemas_reject_empty_evidence() {
        let good = r#"{
            "title":"t","summary":"s","math_and_state_spec":"f(x)=x",
            "physical_assumptions":"a","failure_boundaries":"b",
            "estimated_resources":"c","torture_scenarios":["NaN input"],
            "oss_constraint_map":[{"divergence":"d","ref_choice":"A","why_ref_chose":"w",
                "pain_point_exists_here":true,"mit_motor_decision":"m"}]
        }"#;
        assert!(validate_conclusion(good).is_ok());
        assert!(validate_conclusion(&good.replace(
            "\"torture_scenarios\":[\"NaN input\"]",
            "\"torture_scenarios\":[]"
        ))
        .is_err());
        assert!(
            validate_conclusion(&good.replace("\"oss_constraint_map\"", "\"ignored_map\""))
                .is_err()
        );

        let verdict = Verdict::parse(
            r#"{"outcome":"PASS","rationale":"r","preset_red_lines":["Tier-1 frozen"],
                "slices":[{"id":"slice-1","allow_paths":["a/b"],"crate_audit":"foc-fast-core","spec":"s"}]}"#,
        )
        .expect("verdict parses");
        assert_eq!(
            (verdict.outcome.as_str(), verdict.slices.len()),
            ("PASS", 1)
        );
        assert_eq!(verdict.preset_red_lines, vec!["Tier-1 frozen"]);
        assert!(Verdict::parse(r#"{"outcome":"MAYBE"}"#).is_err());
        assert!(Verdict::parse(r#"{"outcome":"PASS","rationale":"r","slices":[{"id":"slice-1","allow_paths":["a/b"],"spec":"s"}]}"#).is_err());

        assert!(matches!(
            TriageAction::parse(r#"{"action":"REDISPATCH_SLICE","slice_id":"slice-1","guidance":"g"}"#).expect("triage"),
            TriageAction::Redispatch { slice_id, .. } if slice_id == "slice-1"
        ));
        assert!(matches!(
            TriageAction::parse(r#"{"action":"ESCALATE","reason":"red line"}"#).expect("triage"),
            TriageAction::Escalate { .. }
        ));
        assert!(matches!(
            TriageAction::parse(r#"{"action":"CONTRACT_FLAW","reason":"contract","details":"d"}"#).expect("triage"),
            TriageAction::ContractFlaw { reason, .. } if reason == "contract"
        ));
    }

    #[test]
    fn impact_probe_schema_requires_oss_constraint_map() {
        let probe = r#"{
            "summary":"s","affected_files":["a"],"boundaries_and_red_lines":["t1"],
            "second_order_risks":["r"],"recommended_allow_paths":["a/b"],
            "oss_constraint_map":[{"divergence":"d","ref_choice":"A","why_ref_chose":"w",
                "pain_point_exists_here":"low-speed joint","mit_motor_decision":"m"}]
        }"#;
        assert_eq!(validate_impact_probe(probe).expect("valid probe"), "s");
        assert!(validate_impact_probe(&probe.replace(
            "\"oss_constraint_map\":[",
            "\"oss_constraint_map\":[],\"x\":["
        ))
        .is_err());
        assert!(validate_impact_probe(&probe.replace(
            "\"pain_point_exists_here\":\"low-speed joint\"",
            "\"pain_point_exists_here\":\"\""
        ))
        .is_err());
        assert!(
            validate_impact_probe(&probe.replace("\"summary\":\"s\"", "\"summary\":\"  \""))
                .is_err()
        );
    }

    #[test]
    fn probe_mode_requires_a_task_and_rejects_prod_flags() {
        assert_eq!(
            parse_options(Mode::Probe, &["--task".to_string(), "t".to_string()])
                .expect("probe parses")
                .mode,
            Mode::Probe
        );
        assert!(parse_options(Mode::Probe, &[]).is_err());
        assert!(parse_options(
            Mode::Probe,
            &[
                "--task".to_string(),
                "t".to_string(),
                "--with-bench".to_string()
            ]
        )
        .is_err());
    }

    #[test]
    fn invalid_slice_ids_cannot_escape_branch_namespace() {
        let slice = |id: &str, allow: &str| SliceSpec {
            id: id.to_string(),
            allow_paths: vec![allow.to_string()],
            crate_audit: None,
            spec: "s".to_string(),
        };
        assert!(validate_slices(&[slice("../escape", "a/b")]).is_err());
        assert!(validate_slices(&[slice("slice-1", "a/b"), slice("slice-1", "c/d")]).is_err());
    }
}

//! Thin CLI over `sim_replay::sim_to_real` for golden trace residual verdicts.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use contracts::motor::protocol_safety::RawTraceFrame;
use sim_replay::sim_to_real::{
    electrical_hz, evaluate_idle, evaluate_rotating, parse_capture_csv, parse_manifest, EvalMode,
    EvalReport, ManifestTrace, ResidualBudget, SimToRealModel, TraceStatus,
};
use sim_replay::DEFAULT_SIGMA_AMPS;

fn main() -> ExitCode {
    match run(env::args().skip(1)) {
        Ok(code) => code,
        Err(message) => {
            eprintln!("error: {message}");
            ExitCode::from(2)
        }
    }
}

fn run<I: Iterator<Item = String>>(mut args: I) -> Result<ExitCode, String> {
    let mut manifest = None;
    let mut mode = None;
    let mut csv = None;
    let mut rpm = 0.0;
    let mut iq = 0.0;
    let mut sigma_a = DEFAULT_SIGMA_AMPS;
    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--manifest" => manifest = Some(PathBuf::from(next_value(&mut args, "--manifest")?)),
            "--mode" => mode = Some(parse_mode(&next_value(&mut args, "--mode")?)?),
            "--csv" => csv = Some(PathBuf::from(next_value(&mut args, "--csv")?)),
            "--rpm" => rpm = parse_float(&next_value(&mut args, "--rpm")?, "--rpm")?,
            "--iq" => iq = parse_float(&next_value(&mut args, "--iq")?, "--iq")?,
            "--sigma-a" => {
                sigma_a = parse_float(&next_value(&mut args, "--sigma-a")?, "--sigma-a")?
            }
            "--help" | "-h" => {
                print_help();
                return Ok(ExitCode::SUCCESS);
            }
            other => return Err(format!("unknown argument `{other}`; try --help")),
        }
    }
    if sigma_a < 0.0 {
        return Err("--sigma-a must be non-negative".to_string());
    }
    match (manifest, csv) {
        (Some(_), Some(_)) => Err("use either --manifest or --mode/--csv, not both".to_string()),
        (Some(path), None) => run_manifest(&path),
        (None, Some(path)) => {
            let selected = mode.ok_or("--csv requires --mode idle|rotating")?;
            run_single(&path, selected, rpm, iq, sigma_a)
        }
        (None, None) => {
            print_help();
            Err("no input selected".to_string())
        }
    }
}

fn run_single(
    csv: &Path,
    mode: EvalMode,
    rpm: f64,
    iq: f64,
    sigma_a: f64,
) -> Result<ExitCode, String> {
    let frames = read_csv(csv)?;
    let budget = ResidualBudget::default();
    let report = evaluate_frames(&frames, mode, rpm, 0.0, iq, sigma_a, &budget)?;
    let label = csv.display().to_string();
    println!("{}", render_report(&label, &report));
    Ok(exit_code(&report))
}

fn run_manifest(path: &Path) -> Result<ExitCode, String> {
    let source =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let manifest = parse_manifest(&source).map_err(|e| format!("{}: {e}", path.display()))?;
    let verified: Vec<&ManifestTrace> = manifest
        .traces
        .iter()
        .filter(|trace| trace.status == TraceStatus::SiliconVerified)
        .collect();
    if verified.is_empty() {
        println!("PENDING_SILICON: 0 verified hardware traces registered; run bare-board idle capture first");
        if !manifest.traces.is_empty() {
            println!(
                "{} entries are PENDING_SILICON; mark a real capture SILICON_VERIFIED to evaluate it.",
                manifest.traces.len()
            );
        }
        return Ok(ExitCode::SUCCESS);
    }
    let base = path.parent().unwrap_or_else(|| Path::new("."));
    let mut failures = 0_u32;
    for trace in verified {
        match evaluate_entry(base, trace, DEFAULT_SIGMA_AMPS) {
            Ok(report) => {
                println!(
                    "{}",
                    render_report(&format!("{} ({})", trace.id, trace.file), &report)
                );
                if !report.is_model_sufficient() {
                    failures = failures.saturating_add(1);
                }
            }
            Err(message) => {
                eprintln!("{}: {message}", trace.id);
                failures = failures.saturating_add(1);
            }
        }
    }
    Ok(if failures == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    })
}

fn evaluate_entry(base: &Path, trace: &ManifestTrace, sigma_a: f64) -> Result<EvalReport, String> {
    let frames = read_csv(&base.join(&trace.file))?;
    let mode = trace.kind.eval_mode(trace.operating_point.mech_rpm);
    evaluate_frames(
        &frames,
        mode,
        trace.operating_point.mech_rpm,
        trace.operating_point.id_ref_a,
        trace.operating_point.iq_ref_a,
        sigma_a,
        &trace.residual_budget,
    )
}

fn evaluate_frames(
    frames: &[RawTraceFrame],
    mode: EvalMode,
    mech_rpm: f64,
    id_ref_a: f64,
    iq_ref_a: f64,
    sigma_a: f64,
    budget: &ResidualBudget,
) -> Result<EvalReport, String> {
    let ticks =
        u32::try_from(frames.len()).map_err(|_| "trace is too long for the SIL".to_string())?;
    let sim =
        SimToRealModel::nominal(mode, mech_rpm, id_ref_a, iq_ref_a, sigma_a).simulate(ticks)?;
    match mode {
        EvalMode::IdleNoise => evaluate_idle(frames, &sim, budget),
        EvalMode::RotatingFoc => evaluate_rotating(frames, &sim, electrical_hz(mech_rpm), budget),
    }
}

fn read_csv(path: &Path) -> Result<Vec<RawTraceFrame>, String> {
    let source =
        fs::read_to_string(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    parse_capture_csv(&source).map_err(|e| format!("{}: {e}", path.display()))
}

fn exit_code(report: &EvalReport) -> ExitCode {
    if report.is_model_sufficient() {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

fn render_report(label: &str, report: &EvalReport) -> String {
    let mut out = String::new();
    out.push_str(&format!("Sim-to-Real residual evaluation: {label}\n"));
    out.push_str(&format!("mode: {}\n", report.mode.label()));
    out.push_str(&format!(
        "frames: hw={} sim={}\n",
        report.hw.frames, report.sim.frames
    ));
    match report.mode {
        EvalMode::IdleNoise => render_idle_table(&mut out, report),
        EvalMode::RotatingFoc => render_rotating_table(&mut out, report),
    }
    out.push_str(&format!(
        "KCL residual: {:.6e} A (limit {:.6e} A)\n",
        report.kcl_residual_a, report.budget.max_current_rms_err_a
    ));
    out.push_str(&format!(
        "rail clips: hw={} sim={}\n",
        report.hw.rail_clip_frames, report.sim.rail_clip_frames
    ));
    out.push_str(&format!(
        "window3 ratio: hw={:.4} sim={:.4} diff={:.4} (limit {:.4})\n",
        report.hw.win3_ratio,
        report.sim.win3_ratio,
        (report.sim.win3_ratio - report.hw.win3_ratio).abs(),
        report.budget.max_window_ratio_err
    ));
    out.push_str(&format!("verdict: {}\n", report.verdict.label()));
    for gap in report.verdict.gaps() {
        out.push_str(&format!("  gap {}\n", gap.describe()));
    }
    out
}

fn render_idle_table(out: &mut String, report: &EvalReport) {
    let aps = sim_replay::amps_per_lsb();
    out.push_str("phase  mean_hw_lsb  mean_sim_lsb  sigma_hw_a  sigma_sim_a  sigma_rel_err\n");
    for (phase, (hw_phase, sim_phase)) in report
        .hw
        .phases
        .iter()
        .zip(report.sim.phases.iter())
        .enumerate()
    {
        let hw_sigma = hw_phase.sigma_lsb * aps;
        let sim_sigma = sim_phase.sigma_lsb * aps;
        let rel = if hw_sigma > 1.0e-12 {
            ((sim_sigma - hw_sigma) / hw_sigma).abs()
        } else {
            0.0
        };
        out.push_str(&format!(
            "{:<5} {:>12.3} {:>13.3} {:>11.6e} {:>12.6e} {:>13.3}\n",
            phase_label(phase),
            hw_phase.mean_lsb,
            sim_phase.mean_lsb,
            hw_sigma,
            sim_sigma,
            rel
        ));
    }
}

fn render_rotating_table(out: &mut String, report: &EvalReport) {
    out.push_str(
        "phase  rms_hw_a  rms_sim_a  fund_hw_a  fund_sim_a  h2_hw_a  h2_sim_a  h6_hw_a  h6_sim_a\n",
    );
    for (phase, (hw_phase, sim_phase)) in report
        .hw
        .phases
        .iter()
        .zip(report.sim.phases.iter())
        .enumerate()
    {
        out.push_str(&format!(
            "{:<5} {:>9.6} {:>10.6} {:>10.6} {:>11.6} {:>8.6} {:>9.6} {:>8.6} {:>9.6}\n",
            phase_label(phase),
            hw_phase.rms_a,
            sim_phase.rms_a,
            hw_phase.fundamental_a,
            sim_phase.fundamental_a,
            hw_phase.harmonic2_a,
            sim_phase.harmonic2_a,
            hw_phase.harmonic6_a,
            sim_phase.harmonic6_a
        ));
    }
}

fn phase_label(index: usize) -> &'static str {
    match index {
        0 => "A",
        1 => "B",
        2 => "C",
        _ => "?",
    }
}

fn parse_mode(raw: &str) -> Result<EvalMode, String> {
    match raw {
        "idle" => Ok(EvalMode::IdleNoise),
        "rotating" => Ok(EvalMode::RotatingFoc),
        other => Err(format!("unknown mode `{other}`; expected idle or rotating")),
    }
}

fn parse_float(raw: &str, flag: &str) -> Result<f64, String> {
    let value = raw
        .parse::<f64>()
        .map_err(|_| format!("invalid number for {flag}: {raw}"))?;
    if !value.is_finite() {
        return Err(format!("non-finite value for {flag}: {raw}"));
    }
    Ok(value)
}

fn next_value<I: Iterator<Item = String>>(args: &mut I, flag: &str) -> Result<String, String> {
    args.next()
        .ok_or_else(|| format!("missing value after {flag}"))
}

fn print_help() {
    println!("sim_to_real_eval --manifest <MANIFEST.json>");
    println!(
        "sim_to_real_eval --mode idle|rotating --csv <trace.csv> [--rpm F] [--iq F] [--sigma-a F]"
    );
    println!("  --rpm       mechanical speed (rotating mode), default 0");
    println!("  --iq        q-axis current amplitude in A (rotating mode), default 0");
    println!("  --sigma-a   simulator Gaussian noise std in A, default {DEFAULT_SIGMA_AMPS}");
}

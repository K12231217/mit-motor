//! 二维工况扫描：`(mech_rpm, iq_ref)` 网格 → 五段包线分类 + Markdown/CSV。
//!
//! 用法：`cargo run --release --example envelope_scan -- [out.csv]`。

use std::fmt::Write as _;
use std::process::ExitCode;

use sim_replay::{
    classify_operating_regime, run_closed_loop, ClosedLoopConfig, ClosedLoopReport, SpeedMode,
};

const MECH_RPM: [f64; 9] = [20.0, 50.0, 80.0, 120.0, 180.0, 240.0, 300.0, 360.0, 440.0];
const IQ_REF: [f64; 6] = [0.15, 0.30, 0.50, 0.90, 1.20, 1.50];
const TICKS: u32 = 8_000;

struct Row {
    rpm: f64,
    iq: f64,
    report: ClosedLoopReport,
    regime: &'static str,
}

fn main() -> ExitCode {
    let output_path = std::env::args().nth(1);
    let mut rows = Vec::with_capacity(MECH_RPM.len() * IQ_REF.len());
    for rpm in MECH_RPM {
        for iq in IQ_REF {
            let mut config = ClosedLoopConfig::nominal();
            config.record_frames = false;
            config.ticks = TICKS;
            config.speed = SpeedMode::FixedMechRpm(rpm);
            config.iq_ref_a = iq;
            match run_closed_loop(&config) {
                Ok(report) => {
                    let regime = classify_operating_regime(&report).label();
                    rows.push(Row {
                        rpm,
                        iq,
                        report,
                        regime,
                    });
                }
                Err(error) => {
                    eprintln!("({rpm} rpm, {iq} A) 仿真失败：{error}");
                    return ExitCode::FAILURE;
                }
            }
        }
    }

    println!("# WK4310H 闭环 SIL 工况包线");
    println!();
    println!("`S = [1.03, 0.975, 1.0]`，每点 {TICKS} 拍（0.4 s）。");
    println!();
    println!(
        "| rpm | iq (A) | regime | promos | maxErr ppm | finalErr ppm | h2 (mA) | h6 (mA) | 3-of-3 | sat | trips |"
    );
    println!("| ---: | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");
    for row in &rows {
        let report = &row.report;
        let fraction =
            100.0 * f64::from(report.three_of_three_ticks) / f64::from(report.ticks.max(1));
        println!(
            "| {} | {:.2} | {} | {} | {:.0} | {:.0} | {:.2} | {:.2} | {:.1}% | {} | {} |",
            row.rpm,
            row.iq,
            row.regime,
            report.promotions,
            report.max_gain_error_ppm,
            report.final_gain_error_ppm,
            1.0e3 * report.iq_h2_after_a,
            1.0e3 * report.iq_h6_after_a,
            fraction,
            report.saturated_ticks,
            report.trip_count
        );
    }

    let Some(path) = output_path else {
        return ExitCode::SUCCESS;
    };
    let mut csv = String::from(
        "mech_rpm,iq_ref_a,regime,promotions,max_gain_error_ppm,final_gain_error_ppm,\
         iq_h2_after_a,iq_h6_after_a,three_of_three_fraction,saturated_ticks,trip_count\n",
    );
    for row in &rows {
        let report = &row.report;
        let fraction = f64::from(report.three_of_three_ticks) / f64::from(report.ticks.max(1));
        let _ = writeln!(
            csv,
            "{},{},{},{},{},{},{},{},{},{},{}",
            row.rpm,
            row.iq,
            row.regime,
            report.promotions,
            report.max_gain_error_ppm,
            report.final_gain_error_ppm,
            report.iq_h2_after_a,
            report.iq_h6_after_a,
            fraction,
            report.saturated_ticks,
            report.trip_count
        );
    }
    match std::fs::write(&path, csv) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("写入 {path} 失败：{error}");
            ExitCode::FAILURE
        }
    }
}

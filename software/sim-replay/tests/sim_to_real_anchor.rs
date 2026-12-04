//! Golden manifest honesty and sim-to-real residual sensitivity tests.

use std::fs;
use std::path::PathBuf;

use contracts::motor::protocol_safety::{RawTraceFrame, FLAG_WINDOW_C};
use sim_replay::sim_to_real::{
    evaluate_idle, evaluate_rotating, parse_manifest, EvalMode, ResidualBudget, ResidualGap,
    SimToRealModel, SimToRealVerdict, TraceStatus,
};

const FIXTURE_ELEC_HZ: f64 = 28.0;
const FIXTURE_IQ_A: f64 = 0.7;
const FIXTURE_RPM: f64 = 120.0;
const FIXTURE_FRAMES: u32 = 4_096;
const IDLE_FRAMES: u32 = 2_048;
const FIXTURE_NOISE_A: f64 = 0.003;
const SHRUNK_NOISE_A: f64 = 0.000_01;

fn manifest_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../anchors/hardware_golden/MANIFEST.json")
}

fn is_lower_hex(text: &str, len: usize) -> bool {
    text.len() == len
        && text
            .bytes()
            .all(|byte| matches!(byte, b'0'..=b'9' | b'a'..=b'f'))
}

fn idle_fixture(sigma_a: f64) -> Vec<RawTraceFrame> {
    SimToRealModel::nominal(EvalMode::IdleNoise, 0.0, 0.0, 0.0, sigma_a)
        .simulate(IDLE_FRAMES)
        .expect("idle fixture must simulate")
}

fn rotating_fixture(gains: [f64; 3]) -> Vec<RawTraceFrame> {
    SimToRealModel::nominal(
        EvalMode::RotatingFoc,
        FIXTURE_RPM,
        0.0,
        FIXTURE_IQ_A,
        FIXTURE_NOISE_A,
    )
    .with_gains(gains)
    .simulate(FIXTURE_FRAMES)
    .expect("rotating fixture must simulate")
}

#[test]
fn manifest_json_is_well_formed_and_honest() {
    let path = manifest_path();
    let source = fs::read_to_string(&path)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", path.display()));
    let manifest =
        parse_manifest(&source).unwrap_or_else(|error| panic!("MANIFEST.json invalid: {error}"));
    assert_eq!(manifest.version, 1.0, "manifest version must be 1");
    assert!(
        !manifest.description.trim().is_empty(),
        "manifest description must not be empty"
    );
    let base = path.parent().expect("manifest path has a parent");
    for trace in &manifest.traces {
        assert!(
            is_lower_hex(&trace.sha256, 64),
            "trace {}: sha256 must be 64 lowercase hex characters",
            trace.id
        );
        assert!(
            base.join(&trace.file).is_file(),
            "trace {}: golden file is missing: anchors/hardware_golden/{}",
            trace.id,
            trace.file
        );
        assert!(
            !trace.board_rev.is_empty(),
            "trace {}: board_rev must not be empty",
            trace.id
        );
        if trace.status == TraceStatus::SiliconVerified {
            assert!(
                is_lower_hex(&trace.elf_sha256, 16),
                "trace {}: SILICON_VERIFIED requires a 16-char lowercase hex elf_sha256",
                trace.id
            );
        }
    }
}

#[test]
fn idle_noise_evaluator_catches_underestimated_sim_noise() {
    let budget = ResidualBudget::default();
    let test_fixture = idle_fixture(FIXTURE_NOISE_A);
    let matched_sim = idle_fixture(FIXTURE_NOISE_A);
    let matched =
        evaluate_idle(&test_fixture, &matched_sim, &budget).expect("matched idle evaluation");
    assert_eq!(matched.verdict, SimToRealVerdict::ModelSufficient);
    let measured_noise_a = matched.hw.phases[0].rms_a;
    assert!(
        (measured_noise_a - FIXTURE_NOISE_A).abs() < 0.000_6,
        "fixture must carry 3 mA noise, measured {measured_noise_a} A"
    );

    let broken_sim = idle_fixture(SHRUNK_NOISE_A);
    let broken =
        evaluate_idle(&test_fixture, &broken_sim, &budget).expect("broken idle evaluation");
    match broken.verdict {
        SimToRealVerdict::UpgradeModelRequired(gaps) => assert!(
            gaps.iter()
                .any(|gap| matches!(gap, ResidualGap::NoiseFloorMismatch { .. })),
            "expected NOISE_FLOOR_MISMATCH, got {gaps:?}"
        ),
        SimToRealVerdict::ModelSufficient => {
            panic!("444x-shrunk simulator noise must be rejected")
        }
    }
}

#[test]
fn rotating_evaluator_catches_missing_mismatch_and_window_drift() {
    let budget = ResidualBudget::default();
    let test_fixture = rotating_fixture([1.03, 0.975, 1.0]);
    let matched_sim = rotating_fixture([1.03, 0.975, 1.0]);
    let matched = evaluate_rotating(&test_fixture, &matched_sim, FIXTURE_ELEC_HZ, &budget)
        .expect("matched rotating evaluation");
    assert_eq!(matched.verdict, SimToRealVerdict::ModelSufficient);

    let gain_dropped_sim = rotating_fixture([1.0, 1.0, 1.0]);
    let gain_dropped =
        evaluate_rotating(&test_fixture, &gain_dropped_sim, FIXTURE_ELEC_HZ, &budget)
            .expect("gain-dropped evaluation");
    match gain_dropped.verdict {
        SimToRealVerdict::UpgradeModelRequired(gaps) => assert!(
            gaps.iter().any(|gap| matches!(
                gap,
                ResidualGap::RmsResidualExceeded { .. } | ResidualGap::HarmonicMismatch { .. }
            )),
            "expected RMS or harmonic mismatch, got {gaps:?}"
        ),
        SimToRealVerdict::ModelSufficient => {
            panic!("dropping the [1.03, 0.975, 1.0] gain mismatch must be rejected")
        }
    }

    let mut window_drift_sim = test_fixture.clone();
    for (index, frame) in window_drift_sim.iter_mut().enumerate() {
        if index % 3 == 0 {
            frame.flags &= !FLAG_WINDOW_C;
        }
    }
    let window_drift =
        evaluate_rotating(&test_fixture, &window_drift_sim, FIXTURE_ELEC_HZ, &budget)
            .expect("window-drift evaluation");
    match window_drift.verdict {
        SimToRealVerdict::UpgradeModelRequired(gaps) => assert!(
            gaps.iter()
                .any(|gap| matches!(gap, ResidualGap::WindowRatioMismatch { .. })),
            "expected WINDOW_RATIO_MISMATCH, got {gaps:?}"
        ),
        SimToRealVerdict::ModelSufficient => {
            panic!("3-of-3 window drift must be rejected")
        }
    }
}

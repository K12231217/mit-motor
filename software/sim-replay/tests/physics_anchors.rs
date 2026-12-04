//! 守恒锚：只验证与约定无关的物理事实，且每条上限都有对应的下限。
//!
//! 覆盖母线不升压、机电能量守恒、高阻与主动短路的可区分性、ADC 噪声标度、
//! RC 斜坡滞后分辨率，以及增益/死区非理想项的变异灵敏度。

use algorithms::motor::config_motor::{FLUX_WB, POLE_PAIRS};
use algorithms::motor::config_policy as policy;
use algorithms::WK4310H;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{ClampedModulation, DqTarget};
use foc_fast_core::motor::chain_fast::{FastInput, FastLoop};
use foc_fast_core::motor::chain_sense::SenseParams;
use sim_replay::{
    amps_per_lsb, assert_rc_resolution, deadtime_phase_volts, electromagnetic_torque_nm,
    inverter_voltage_dq, phase_currents, plant_derivative, quantize, rc_update, rc_update_checked,
    rk4_step, run_closed_loop, snap_coast, Amps, BridgeState, ClosedLoopConfig, Lcg, PlantState,
    Seconds, SpeedMode, DEADTIME_S, FRONTEND_TAU_S, MOTOR_PHASE_L_H, MOTOR_PHASE_R_OHM,
    SIL_SUBSTEPS, T_PWM_S, VBUS_V,
};

const RAD_PER_DEGREE: f64 = std::f64::consts::PI / 180.0;
const RAD_PER_SEC_PER_RPM: f64 = std::f64::consts::TAU / 60.0;

fn rpm_to_rad_s(rpm: f64) -> f64 {
    rpm * RAD_PER_SEC_PER_RPM
}

fn duty_ratio(modulation: ClampedModulation) -> f64 {
    (f64::from(modulation.get().to_ratio()) + 1.0) * 0.5
}

#[test]
fn no_boost_line_voltage_cannot_exceed_vbus() {
    let calibration = ActiveCalibration::new(1, [1.0; 3], [hw::ADC_MIDSCALE_CODE; 3]);
    let mut fast = match FastLoop::new(SenseParams::nominal(), WK4310H, policy::CURRENT_BW_RAD_S) {
        Some(fast) => fast,
        None => panic!("fast loop must construct"),
    };
    fast.set_calibration(&calibration);
    let code = [hw::ADC_MIDSCALE_CODE as u16; 3];
    let duty_limit = f64::from(hw::D_MAX) + 1.0e-4;
    let line_limit = VBUS_V + 1.0e-6;
    let mut peak = 0.0_f64;
    for degree in 0..360 {
        let theta = f64::from(degree) * RAD_PER_DEGREE;
        let input = FastInput {
            code,
            theta_e_rad: theta as f32,
            omega_e_rad_s: 0.0,
            target: DqTarget {
                d_amps: 0.0,
                q_amps: 100.0,
            },
            vbus_v: VBUS_V as f32,
            inv_vbus: (1.0 / VBUS_V) as f32,
            dt_s: T_PWM_S as f32,
        };
        let output = match fast.step(input) {
            Some(output) => output,
            None => panic!("saturated step {degree} must stay finite"),
        };
        let [duty_a, duty_b, duty_c] = output.duty.map(duty_ratio);
        peak = peak.max(duty_a).max(duty_b).max(duty_c);
        assert!(
            duty_a <= duty_limit && duty_b <= duty_limit && duty_c <= duty_limit,
            "angle {degree}: duty [{duty_a}, {duty_b}, {duty_c}] > D_MAX"
        );
        for (left, right) in [(duty_a, duty_b), (duty_b, duty_c), (duty_c, duty_a)] {
            let line_volts = (left - right).abs() * VBUS_V;
            assert!(
                line_volts <= line_limit,
                "angle {degree}: line voltage {line_volts} > VBUS"
            );
        }
    }
    assert!(
        peak > 0.5,
        "sweep never approached the voltage circle: {peak}"
    );
}

fn assert_power_identity(state: PlantState, bridge: BridgeState, deadtime: Seconds) {
    let mode = SpeedMode::FixedMechRpm(120.0);
    let (v_d, v_q) = inverter_voltage_dq(&bridge, state, deadtime);
    let deriv = plant_derivative(state, bridge, mode, deadtime);
    let electrical_in = 1.5 * (v_d.raw() * state.i_d + v_q.raw() * state.i_q);
    let copper = 1.5 * MOTOR_PHASE_R_OHM * (state.i_d * state.i_d + state.i_q * state.i_q);
    let magnetic =
        0.75 * MOTOR_PHASE_L_H * (2.0 * state.i_d * deriv.i_d + 2.0 * state.i_q * deriv.i_q);
    let mechanical = electromagnetic_torque_nm(Amps::new(state.i_q)) * state.omega_m;
    let plant_side = copper + magnetic + mechanical;
    let scale = electrical_in.abs().max(plant_side.abs()).max(1.0e-9);
    let relative = (electrical_in - plant_side).abs() / scale;
    assert!(
        relative < 1.0e-4,
        "power identity residual {relative}: in={electrical_in}, plant={plant_side}"
    );
}

struct Powers {
    electrical_in: f64,
    copper: f64,
    mechanical: f64,
}

fn powers_at(state: PlantState, bridge: BridgeState, deadtime: Seconds) -> Powers {
    let (v_d, v_q) = inverter_voltage_dq(&bridge, state, deadtime);
    Powers {
        electrical_in: 1.5 * (v_d.raw() * state.i_d + v_q.raw() * state.i_q),
        copper: 1.5 * MOTOR_PHASE_R_OHM * (state.i_d * state.i_d + state.i_q * state.i_q),
        mechanical: electromagnetic_torque_nm(Amps::new(state.i_q)) * state.omega_m,
    }
}

fn deadtime_dissipation(state: PlantState, deadtime: Seconds) -> f64 {
    let [drop_a, drop_b, drop_c] = deadtime_phase_volts(state, deadtime);
    let [current_a, current_b, current_c] = phase_currents(state);
    drop_a.raw() * current_a.raw() + drop_b.raw() * current_b.raw() + drop_c.raw() * current_c.raw()
}

struct EnergyLedger {
    electrical_in: f64,
    copper: f64,
    delta_magnetic: f64,
    mechanical: f64,
    deadtime_loss: f64,
}

fn run_energy_ledger(
    initial: PlantState,
    bridge: BridgeState,
    deadtime: Seconds,
    ticks: u32,
) -> EnergyLedger {
    let mode = SpeedMode::FixedMechRpm(120.0);
    let substeps = u32::from(SIL_SUBSTEPS);
    let dt = T_PWM_S / f64::from(SIL_SUBSTEPS);
    let mut state = initial;
    let mut ledger = EnergyLedger {
        electrical_in: 0.0,
        copper: 0.0,
        delta_magnetic: 0.0,
        mechanical: 0.0,
        deadtime_loss: 0.0,
    };
    let initial_mag = 0.75 * MOTOR_PHASE_L_H * (state.i_d * state.i_d + state.i_q * state.i_q);
    let mut before = powers_at(state, bridge, deadtime);
    for _ in 0..ticks * substeps {
        let dissipation = deadtime_dissipation(state, deadtime);
        assert!(
            dissipation >= -1.0e-12,
            "deadtime voltage must oppose current: {dissipation}"
        );
        ledger.deadtime_loss += dissipation * dt;
        let next = rk4_step(state, bridge, mode, deadtime, dt);
        let after = powers_at(next, bridge, deadtime);
        ledger.electrical_in += 0.5 * (before.electrical_in + after.electrical_in) * dt;
        ledger.copper += 0.5 * (before.copper + after.copper) * dt;
        ledger.mechanical += 0.5 * (before.mechanical + after.mechanical) * dt;
        before = after;
        state = next;
    }
    ledger.delta_magnetic =
        0.75 * MOTOR_PHASE_L_H * (state.i_d * state.i_d + state.i_q * state.i_q) - initial_mag;
    ledger
}

fn assert_energy_balance(ledger: &EnergyLedger) {
    let plant_side = ledger.copper + ledger.delta_magnetic + ledger.mechanical;
    let scale = ledger.electrical_in.abs().max(plant_side.abs());
    let relative = (ledger.electrical_in - plant_side).abs() / scale;
    assert!(
        relative < 5.0e-4,
        "energy balance residual {relative}: in={}, copper={}, dmag={}, mech={}",
        ledger.electrical_in,
        ledger.copper,
        ledger.delta_magnetic,
        ledger.mechanical
    );
}

#[test]
fn pmsm_energy_and_power_conservation() {
    let bridge = BridgeState::Drive([0.62, 0.50, 0.38]);
    let initial = PlantState {
        i_d: 0.2,
        i_q: 0.7,
        omega_m: rpm_to_rad_s(120.0),
        theta_e: 0.4,
    };
    let ideal = Seconds::new(0.0);
    let real = Seconds::new(DEADTIME_S);
    let probes = [
        initial,
        PlantState {
            i_d: -0.5,
            i_q: 1.2,
            omega_m: rpm_to_rad_s(-40.0),
            theta_e: 2.1,
        },
        PlantState {
            i_d: 0.9,
            i_q: -0.4,
            omega_m: rpm_to_rad_s(200.0),
            theta_e: 5.0,
        },
    ];
    for state in probes {
        assert_power_identity(state, bridge, ideal);
        assert_power_identity(state, bridge, real);
    }

    let ideal_ledger = run_energy_ledger(initial, bridge, ideal, 200);
    assert_energy_balance(&ideal_ledger);

    let real_ledger = run_energy_ledger(initial, bridge, real, 200);
    assert_energy_balance(&real_ledger);
    assert!(
        real_ledger.deadtime_loss > 0.0,
        "deadtime must remove energy: {}",
        real_ledger.deadtime_loss
    );
    assert!(
        ideal_ledger.deadtime_loss.abs() < 1.0e-15,
        "zero deadtime must not dissipate: {}",
        ideal_ledger.deadtime_loss
    );
}

fn simulate_bridge(initial: PlantState, bridge: BridgeState, ticks: u32) -> Vec<PlantState> {
    let mode = SpeedMode::FixedMechRpm(120.0);
    let dt = T_PWM_S / f64::from(SIL_SUBSTEPS);
    let deadtime = Seconds::new(0.0);
    let mut state = initial;
    let mut states = Vec::with_capacity(ticks as usize);
    for _ in 0..ticks {
        for _ in 0..SIL_SUBSTEPS {
            state = rk4_step(state, bridge, mode, deadtime, dt);
            if bridge == BridgeState::HiZCoast {
                state = snap_coast(state);
            }
        }
        states.push(state);
    }
    states
}

#[test]
fn hiz_coast_decays_monotonically_to_zero_unlike_active_brake() {
    let initial = PlantState {
        i_d: 0.0,
        i_q: 0.7,
        omega_m: rpm_to_rad_s(120.0),
        theta_e: 0.0,
    };
    let coast = simulate_bridge(initial, BridgeState::HiZCoast, 200);
    let mut previous = 0.7_f64;
    for (tick, state) in coast.iter().enumerate() {
        let magnitude = (state.i_d * state.i_d + state.i_q * state.i_q).sqrt();
        assert!(
            magnitude <= previous + 1.0e-15,
            "coast current rose at tick {tick}: {magnitude} > {previous}"
        );
        previous = magnitude;
    }
    let two_ms = (0.002 / T_PWM_S) as usize;
    let at_boundary = coast.get(two_ms).copied().unwrap_or_default();
    assert!(
        (at_boundary.i_d * at_boundary.i_d + at_boundary.i_q * at_boundary.i_q).sqrt() < 0.001,
        "coast current still alive at 2 ms"
    );
    for state in coast.iter().skip(two_ms) {
        assert_eq!(state.i_d, 0.0);
        assert_eq!(state.i_q, 0.0);
        assert!((state.omega_m - initial.omega_m).abs() < 1.0e-12);
    }
    let last = coast.last().copied().unwrap_or_default();
    assert!(
        last.theta_e > initial.theta_e,
        "rotor must keep spinning in coast"
    );

    let brake = simulate_bridge(initial, BridgeState::ActiveBrake, 800);
    let settled = brake.last().copied().unwrap_or_default();
    let omega_e = f64::from(POLE_PAIRS) * settled.omega_m;
    let flux = f64::from(FLUX_WB);
    let denominator = (MOTOR_PHASE_R_OHM * MOTOR_PHASE_R_OHM
        + (omega_e * MOTOR_PHASE_L_H) * (omega_e * MOTOR_PHASE_L_H))
        .sqrt();
    let expected = omega_e * flux / denominator;
    let actual = (settled.i_d * settled.i_d + settled.i_q * settled.i_q).sqrt();
    let relative = (actual - expected).abs() / expected;
    assert!(
        relative < 0.02,
        "active brake steady state {actual} vs analytic {expected}"
    );
    assert!(
        actual > 0.1,
        "active brake must sustain short-circuit current: {actual}"
    );
}

fn adc_code_std(sigma_amps: f64, ticks: usize, seed: u64) -> f64 {
    let mut prng = Lcg::new(seed);
    let base = hw::ADC_MIDSCALE_CODE as u16;
    let mut sum = 0.0_f64;
    let mut sum_sq = 0.0_f64;
    for _ in 0..ticks {
        let noise = prng.gaussian() * sigma_amps;
        let (code, _rail) = quantize(Amps::new(0.0), Amps::new(noise), base);
        let value = f64::from(code);
        sum += value;
        sum_sq += value * value;
    }
    let count = ticks as f64;
    let mean = sum / count;
    (sum_sq / count - mean * mean).sqrt()
}

#[test]
fn adc_noise_two_sided_std_and_10x_scaling_mutation() {
    let expected = 0.003 / amps_per_lsb();
    let low = adc_code_std(0.003, 8_000, 0x00A1_0001);
    assert!(
        low >= 0.90 * expected && low <= 1.10 * expected,
        "sigma 3 mA code std {low} outside two-sided band {expected}"
    );
    let high = adc_code_std(0.030, 8_000, 0x00A1_0001);
    let ratio = high / low;
    assert!(
        (9.0..=11.0).contains(&ratio),
        "10x sigma must scale code std by 10x: {ratio}"
    );
}

fn steady_ramp_lag(dt: Seconds, steps: u32) -> f64 {
    let tau = Seconds::new(FRONTEND_TAU_S);
    let slope = 1_000.0;
    let mut filtered = Amps::new(0.0);
    let mut previous = Amps::new(0.0);
    let mut input = 0.0_f64;
    for _ in 0..steps {
        input += slope * dt.raw();
        let next = Amps::new(input);
        filtered = rc_update(filtered, previous, next, dt, tau);
        previous = next;
    }
    previous.raw() - filtered.raw()
}

#[test]
fn rc_lag_two_sided_ramp_guard_across_dt_tau_regimes() {
    let tau = Seconds::new(FRONTEND_TAU_S);
    let expected = 1_000.0 * FRONTEND_TAU_S;
    let fast_substep = Seconds::new(T_PWM_S / f64::from(SIL_SUBSTEPS));
    let slow_substep = Seconds::new(26.0e-9);
    for dt in [fast_substep, slow_substep] {
        let lag = steady_ramp_lag(dt, 2_000);
        assert!(
            lag >= 0.95 * expected && lag <= 1.05 * expected,
            "RC lag {lag} outside two-sided band {expected} at dt/tau {}",
            dt / tau
        );
    }
    assert!(assert_rc_resolution(fast_substep, tau).is_err());
    assert!(assert_rc_resolution(slow_substep, tau).is_ok());
    let rejected = rc_update_checked(
        Amps::new(0.0),
        Amps::new(0.0),
        Amps::new(1.0),
        fast_substep,
        tau,
    );
    assert!(rejected.is_err());
}

fn closed_loop_run(config: &ClosedLoopConfig) -> sim_replay::ClosedLoopReport {
    match run_closed_loop(config) {
        Ok(report) => report,
        Err(error) => panic!("closed loop failed: {error}"),
    }
}

fn distortion_config(gains: [f64; 3], deadtime_s: f64) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.enable_tls = false;
    config.deadtime_comp = false;
    config.gains = gains;
    config.deadtime_s = deadtime_s;
    config
}

#[test]
fn nonideal_sensitivity_mutation_guards() {
    let mismatched = closed_loop_run(&distortion_config([1.03, 0.975, 1.0], 0.0));
    let matched = closed_loop_run(&distortion_config([1.0; 3], 0.0));
    assert!(
        mismatched.iq_h2_after_a > 0.005,
        "gain mismatch must leave a live 2nd harmonic: {}",
        mismatched.iq_h2_after_a
    );
    assert!(
        mismatched.iq_h2_after_a > 5.0 * matched.iq_h2_after_a,
        "removing mismatch must drop 2nd harmonic >5x: mismatch={} matched={}",
        mismatched.iq_h2_after_a,
        matched.iq_h2_after_a
    );

    let half = closed_loop_run(&distortion_config([1.0; 3], 0.5 * DEADTIME_S));
    let double = closed_loop_run(&distortion_config([1.0; 3], 2.0 * DEADTIME_S));
    assert!(
        half.iq_h6_after_a > 0.0,
        "deadtime must excite a 6th harmonic: {}",
        half.iq_h6_after_a
    );
    assert!(
        double.iq_h6_after_a > 1.5 * half.iq_h6_after_a,
        "doubling deadtime must grow 6th harmonic: half={} double={}",
        half.iq_h6_after_a,
        double.iq_h6_after_a
    );
}

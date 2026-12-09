//! 海泰机电 WK4310H 参数：铭牌相间值按星形、忽略互感除以 2；磁链 `ψ = Kt/(1.5p)`。

use super::chain_current::MotorParams;

pub const PHASE_TO_PHASE_R_OHM: f32 = 10.32;
pub const PHASE_TO_PHASE_L_H: f32 = 4.76e-3;
pub const R_OHM: f32 = PHASE_TO_PHASE_R_OHM / 2.0;
pub const L_H: f32 = PHASE_TO_PHASE_L_H / 2.0;
pub const POLE_PAIRS: u32 = 14;
pub const KT_NM_PER_A: f32 = 0.23;
pub const KV_RPM_PER_V: f32 = 43.0;
pub const FLUX_WB: f32 = KT_NM_PER_A / (1.5 * POLE_PAIRS as f32);
pub const NOMINAL_VOLTAGE_V: f32 = 24.0;
pub const NOMINAL_CURRENT_A: f32 = 0.9;
pub const NOMINAL_TORQUE_NM: f32 = 0.2;
pub const NOMINAL_SPEED_RPM: f32 = 504.0;
pub const MAX_SPEED_RPM: f32 = 1_028.0;
pub const STALL_TORQUE_NM: f32 = 0.49;
pub const STALL_CURRENT_A: f32 = 1.9;
pub const ROTOR_INERTIA_KG_M2: f32 = 161.0e-7;

pub const WK4310H: MotorParams = MotorParams {
    r_ohm: R_OHM,
    ld_h: L_H,
    lq_h: L_H,
    flux_wb: FLUX_WB,
};

#[cfg(test)]
mod tests {
    use super::*;
    fn close(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }
    #[test]
    fn wk4310h_phase_values_match_the_nameplate() {
        assert!(close(R_OHM, 5.16, 1e-6), "R = {R_OHM}");
        assert!(close(L_H, 2.38e-3, 1e-9), "L = {L_H}");
        assert!(close(FLUX_WB, 0.010_952_381, 1e-7), "psi = {FLUX_WB}");
        assert!(WK4310H.is_valid());
        assert_eq!(POLE_PAIRS, 14);
    }
    #[test]
    fn kt_and_kv_are_consistent_within_nameplate_rounding() {
        let kt_from_kv = 60.0 / (core::f32::consts::TAU * KV_RPM_PER_V);
        assert!(
            close(KT_NM_PER_A, kt_from_kv, 0.02),
            "Kt={KT_NM_PER_A}, 60/(2πKv)={kt_from_kv}"
        );
    }
}

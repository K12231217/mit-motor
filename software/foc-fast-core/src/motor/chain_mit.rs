//! SI 单位 MIT 阻抗控制律：`tau = kp * (theta_d - theta) + kd * (omega_d - omega) + tau_ff`。
//!
//! 全程使用国际单位制（rad、rad/s、N·m、A），不使用标幺（pu）。

/// MIT 阻抗命令，全部为 SI 单位。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitCommand {
    /// 目标关节角，单位 rad。
    pub theta_des_rad: f32,
    /// 目标关节角速度，单位 rad/s。
    pub omega_des_rad_s: f32,
    /// 位置刚度，单位 N·m/rad。
    pub kp_nm_per_rad: f32,
    /// 速度阻尼，单位 N·m·s/rad。
    pub kd_nm_s_per_rad: f32,
    /// 前馈力矩，单位 N·m。
    pub tau_ff_nm: f32,
}

/// MIT 阻抗反馈量，全部为 SI 单位。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitFeedback {
    /// 当前关节角，单位 rad。
    pub theta_rad: f32,
    /// 当前关节角速度，单位 rad/s。
    pub omega_rad_s: f32,
}

/// MIT 阻抗输出限幅与力矩—电流换算常数。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitLimits {
    /// 力矩绝对值上限，单位 N·m。
    pub max_torque_nm: f32,
    /// 力矩常数，单位 N·m/A，必须为正。
    pub kt_nm_per_a: f32,
    /// q 轴电流绝对值上限，单位 A。
    pub max_iq_amps: f32,
}

/// MIT 阻抗律输出。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitOutput {
    /// 限幅后的关节力矩，单位 N·m。
    pub tau_nm: f32,
    /// 换算并限幅后的 q 轴电流参考，单位 A。
    pub iq_ref_amps: f32,
}

/// 对称限幅，避免 `f32::clamp` 在目标码里引入 `do_panic`。
#[inline]
fn clamp_symmetric(value: f32, limit: f32) -> f32 {
    if value > limit {
        limit
    } else if value < -limit {
        -limit
    } else {
        value
    }
}

/// 纯 MIT 阻抗律：非有限输入、非法限幅或负刚度/阻尼返回 `None`。
///
/// 力矩先夹到 `[-max_torque_nm, +max_torque_nm]`，再按 `kt_nm_per_a` 换成 q 轴电流，
/// 最后夹到 `[-max_iq_amps, +max_iq_amps]`。两步都只做显式比较，不调用 `f32::clamp`。
pub fn mit_impedance(cmd: MitCommand, fb: MitFeedback, lim: MitLimits) -> Option<MitOutput> {
    if !cmd.theta_des_rad.is_finite()
        || !cmd.omega_des_rad_s.is_finite()
        || !cmd.kp_nm_per_rad.is_finite()
        || !cmd.kd_nm_s_per_rad.is_finite()
        || !cmd.tau_ff_nm.is_finite()
        || !fb.theta_rad.is_finite()
        || !fb.omega_rad_s.is_finite()
        || !lim.max_torque_nm.is_finite()
        || !lim.kt_nm_per_a.is_finite()
        || !lim.max_iq_amps.is_finite()
    {
        return None;
    }
    if lim.kt_nm_per_a <= 0.0
        || lim.max_torque_nm < 0.0
        || lim.max_iq_amps < 0.0
        || cmd.kp_nm_per_rad < 0.0
        || cmd.kd_nm_s_per_rad < 0.0
    {
        return None;
    }

    let tau_raw = cmd.kp_nm_per_rad * (cmd.theta_des_rad - fb.theta_rad)
        + cmd.kd_nm_s_per_rad * (cmd.omega_des_rad_s - fb.omega_rad_s)
        + cmd.tau_ff_nm;
    let tau_nm = clamp_symmetric(tau_raw, lim.max_torque_nm);
    let iq_ref_amps = clamp_symmetric(tau_nm / lim.kt_nm_per_a, lim.max_iq_amps);
    Some(MitOutput {
        tau_nm,
        iq_ref_amps,
    })
}

#[cfg(test)]
mod tests {
    use super::{mit_impedance, MitCommand, MitFeedback, MitLimits};

    fn command(theta: f32, omega: f32, kp: f32, kd: f32, tau_ff: f32) -> MitCommand {
        MitCommand {
            theta_des_rad: theta,
            omega_des_rad_s: omega,
            kp_nm_per_rad: kp,
            kd_nm_s_per_rad: kd,
            tau_ff_nm: tau_ff,
        }
    }

    fn feedback(theta: f32, omega: f32) -> MitFeedback {
        MitFeedback {
            theta_rad: theta,
            omega_rad_s: omega,
        }
    }

    fn limits(max_tau: f32, kt: f32, max_iq: f32) -> MitLimits {
        MitLimits {
            max_torque_nm: max_tau,
            kt_nm_per_a: kt,
            max_iq_amps: max_iq,
        }
    }

    const STD: MitLimits = MitLimits {
        max_torque_nm: 20.0,
        kt_nm_per_a: 0.5,
        max_iq_amps: 40.0,
    };

    #[test]
    fn unclamped_law_matches_f64_reference() {
        let cases = [
            (
                0.1_f32, 0.0_f32, 2.0_f32, 0.5_f32, 0.0_f32, 0.0_f32, 0.0_f32,
            ),
            (1.5, -0.3, 12.0, 1.25, -0.75, 0.5, 0.2),
            (-0.7, 4.0, 30.0, 2.0, 5.0, -0.1, -1.0),
            (0.0, 0.0, 0.0, 0.0, 4.0, 0.3, 0.4),
        ];
        for (theta_d, omega_d, kp, kd, tau_ff, theta, omega) in cases {
            let cmd = command(theta_d, omega_d, kp, kd, tau_ff);
            let fb = feedback(theta, omega);
            let Some(out) = mit_impedance(cmd, fb, STD) else {
                panic!("valid case rejected");
            };
            let expected = f64::from(kp) * (f64::from(theta_d) - f64::from(theta))
                + f64::from(kd) * (f64::from(omega_d) - f64::from(omega))
                + f64::from(tau_ff);
            let expected_iq = expected / 0.5_f64;
            assert!(
                (f64::from(out.tau_nm) - expected).abs() < 1e-4,
                "tau {} vs {expected}",
                out.tau_nm
            );
            assert!(
                (f64::from(out.iq_ref_amps) - expected_iq).abs() < 1e-3,
                "iq {} vs {expected_iq}",
                out.iq_ref_amps
            );
        }
    }

    #[test]
    fn torque_and_current_limits_saturate_symmetrically() {
        let positive = command(10.0, 0.0, 100.0, 0.0, 0.0);
        let negative = command(-10.0, 0.0, 100.0, 0.0, 0.0);
        let fb = feedback(0.0, 0.0);
        assert_eq!(
            mit_impedance(positive, fb, STD),
            Some(super::MitOutput {
                tau_nm: 20.0,
                iq_ref_amps: 40.0
            })
        );
        assert_eq!(
            mit_impedance(negative, fb, STD),
            Some(super::MitOutput {
                tau_nm: -20.0,
                iq_ref_amps: -40.0
            })
        );

        // 力矩未触顶但电流限幅更紧：先换算再夹电流。
        let tight_iq = limits(100.0, 0.5, 5.0);
        let Some(out) = mit_impedance(command(1.0, 0.0, 10.0, 0.0, 0.0), fb, tight_iq) else {
            panic!("valid case rejected");
        };
        assert_eq!(out.tau_nm, 10.0);
        assert_eq!(out.iq_ref_amps, 5.0);
    }

    #[test]
    fn zero_torque_limit_collapses_output_to_zero() {
        let zero = limits(0.0, 0.5, 10.0);
        let Some(out) = mit_impedance(command(3.0, 0.0, 5.0, 0.0, 1.0), feedback(0.0, 0.0), zero)
        else {
            panic!("zero limit must still be valid");
        };
        assert_eq!(out.tau_nm, 0.0);
        assert_eq!(out.iq_ref_amps, 0.0);
    }

    #[test]
    fn illegal_limits_and_negative_gains_are_rejected() {
        let fb = feedback(0.0, 0.0);
        let cmd = command(0.0, 0.0, 1.0, 0.1, 0.0);
        assert!(mit_impedance(cmd, fb, limits(1.0, 0.0, 1.0)).is_none());
        assert!(mit_impedance(cmd, fb, limits(1.0, -0.5, 1.0)).is_none());
        assert!(mit_impedance(cmd, fb, limits(-1.0, 0.5, 1.0)).is_none());
        assert!(mit_impedance(cmd, fb, limits(1.0, 0.5, -1.0)).is_none());
        assert!(mit_impedance(command(0.0, 0.0, -1.0, 0.1, 0.0), fb, STD).is_none());
        assert!(mit_impedance(command(0.0, 0.0, 1.0, -0.1, 0.0), fb, STD).is_none());
    }

    #[test]
    fn non_finite_inputs_are_rejected() {
        let fb = feedback(0.0, 0.0);
        let cmd = command(0.0, 0.0, 1.0, 0.1, 0.0);
        assert!(mit_impedance(command(f32::NAN, 0.0, 1.0, 0.1, 0.0), fb, STD).is_none());
        assert!(mit_impedance(command(0.0, f32::INFINITY, 1.0, 0.1, 0.0), fb, STD).is_none());
        assert!(mit_impedance(command(0.0, 0.0, f32::NAN, 0.1, 0.0), fb, STD).is_none());
        assert!(mit_impedance(cmd, feedback(f32::NEG_INFINITY, 0.0), STD).is_none());
        assert!(mit_impedance(cmd, fb, limits(f32::NAN, 0.5, 1.0)).is_none());
        assert!(mit_impedance(cmd, fb, limits(1.0, f32::INFINITY, 1.0)).is_none());
    }
}

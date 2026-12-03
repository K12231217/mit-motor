//! 控制面采样窗分类与 `G_ctl` 3-of-3 / 2-of-3 加权投影。
//!
//! 与标定面 `G_cal` 物理分离：任何 2-of-3 重构样本必须显式标记，禁止进入标定器。

use contracts::motor::protocol_types::PhaseCurrent;

/// 三相低边采样窗有效性位图，顺序 A/B/C。
///
/// `valid[k] == true` 表示第 k 相占空比不高于门限，低边导通窗口足以完成 ADC 采样。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WindowMask {
    /// 逐相窗口是否有效。
    pub valid: [bool; 3],
}

impl WindowMask {
    /// 按 `duty[k] <= d_gate` 判定每一相的低边窗口。
    ///
    /// `NaN` 与门限比较恒为假，因此脏占空比落入无效窗口，不会被误判为可采样。
    pub fn from_duty(duty: [f32; 3], d_gate: f32) -> Self {
        let [a, b, c] = duty;
        Self {
            valid: [a <= d_gate, b <= d_gate, c <= d_gate],
        }
    }

    /// 有效窗口数量，范围 0..=3。
    pub fn count(self) -> u8 {
        let [a, b, c] = self.valid;
        let mut n = 0_u8;
        if a {
            n += 1;
        }
        if b {
            n += 1;
        }
        if c {
            n += 1;
        }
        n
    }

    /// 由逐相有效性给出本拍采样类别。
    pub fn classify(self) -> SampleClass {
        let [a, b, c] = self.valid;
        match (a, b, c) {
            (true, true, true) => SampleClass::ThreeOfThree,
            (true, true, false) => SampleClass::TwoOfThree { missing_phase: 2 },
            (true, false, true) => SampleClass::TwoOfThree { missing_phase: 1 },
            (false, true, true) => SampleClass::TwoOfThree { missing_phase: 0 },
            _ => SampleClass::Invalid,
        }
    }
}

/// 本拍采样窗类别。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SampleClass {
    /// 三相窗口全部有效，样本可直接用于控制与标定。
    ThreeOfThree,
    /// 仅两相窗口有效；`missing_phase` 是缺失相索引（0=A，1=B，2=C）。
    TwoOfThree {
        /// 缺失相索引，0=A，1=B，2=C。
        missing_phase: u8,
    },
    /// 有效窗口不足两相，本拍不可用于控制。
    Invalid,
}

/// 已分类的本拍相电流。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SampledCurrent {
    /// 数值化的三相电流，单位 A。
    pub current: PhaseCurrent,
    /// 数值来源类别。
    pub class: SampleClass,
}

impl SampledCurrent {
    /// 只有三相全采样本才允许进入标定器。
    ///
    /// 2-of-3 是由 KCL 补齐的派生值，结构上永远返回 `false`，给 `G_cal` 一道类型级屏障。
    pub fn is_calibratable(&self) -> bool {
        matches!(self.class, SampleClass::ThreeOfThree)
    }
}

/// 按 `duty[k] <= d_gate` 分类三相低边采样窗。
pub fn classify_windows(duty: [f32; 3], d_gate: f32) -> SampleClass {
    WindowMask::from_duty(duty, d_gate).classify()
}

/// 控制面 `G_ctl` 重构。
///
/// `ThreeOfThree` 做零和 KCL 最小 L2 投影 `i_k' = i_k - (i_a + i_b + i_c) / 3`；
/// `TwoOfThree` 用 `i_m = -(i_other1 + i_other2)` 补齐缺失相；`Invalid` 返回 `None`。
pub fn reconstruct_ctl(measured: PhaseCurrent, class: SampleClass) -> Option<SampledCurrent> {
    let [ia, ib, ic] = [measured.a_amps, measured.b_amps, measured.c_amps];
    match class {
        SampleClass::ThreeOfThree => {
            let common = (ia + ib + ic) * (1.0 / 3.0);
            Some(SampledCurrent {
                current: PhaseCurrent {
                    a_amps: ia - common,
                    b_amps: ib - common,
                    c_amps: ic - common,
                },
                class,
            })
        }
        SampleClass::TwoOfThree { missing_phase } => {
            let current = match missing_phase {
                0 => PhaseCurrent {
                    a_amps: -(ib + ic),
                    b_amps: ib,
                    c_amps: ic,
                },
                1 => PhaseCurrent {
                    a_amps: ia,
                    b_amps: -(ia + ic),
                    c_amps: ic,
                },
                2 => PhaseCurrent {
                    a_amps: ia,
                    b_amps: ib,
                    c_amps: -(ia + ib),
                },
                _ => return None,
            };
            Some(SampledCurrent { current, class })
        }
        SampleClass::Invalid => None,
    }
}

#[cfg(test)]
mod tests {
    use super::{classify_windows, reconstruct_ctl, SampleClass, SampledCurrent, WindowMask};
    use contracts::motor::protocol_types::PhaseCurrent;

    const D_GATE: f32 = 0.80;

    fn phase(a: f32, b: f32, c: f32) -> PhaseCurrent {
        PhaseCurrent {
            a_amps: a,
            b_amps: b,
            c_amps: c,
        }
    }

    #[test]
    fn window_classification_counts_and_boundaries() {
        assert_eq!(
            classify_windows([0.1, 0.2, 0.3], D_GATE),
            SampleClass::ThreeOfThree
        );
        // 恰好等于门限仍算有效。
        assert_eq!(
            classify_windows([D_GATE, D_GATE, D_GATE], D_GATE),
            SampleClass::ThreeOfThree
        );
        assert_eq!(
            classify_windows([0.1, 0.2, 0.9], D_GATE),
            SampleClass::TwoOfThree { missing_phase: 2 }
        );
        assert_eq!(
            classify_windows([0.1, 0.9, 0.2], D_GATE),
            SampleClass::TwoOfThree { missing_phase: 1 }
        );
        assert_eq!(
            classify_windows([0.9, 0.1, 0.2], D_GATE),
            SampleClass::TwoOfThree { missing_phase: 0 }
        );
        assert_eq!(
            classify_windows([0.1, 0.9, 0.9], D_GATE),
            SampleClass::Invalid
        );
        assert_eq!(
            classify_windows([0.9, 0.9, 0.9], D_GATE),
            SampleClass::Invalid
        );
    }

    #[test]
    fn nan_duty_is_never_a_valid_window() {
        assert_eq!(
            classify_windows([f32::NAN, 0.1, 0.1], D_GATE),
            SampleClass::TwoOfThree { missing_phase: 0 }
        );
        assert_eq!(WindowMask::from_duty([f32::NAN; 3], D_GATE).count(), 0);
    }

    #[test]
    fn three_of_three_projects_onto_zero_sum_hyperplane_vs_f64() {
        let cases = [
            (1.0_f32, 2.0_f32, 3.0_f32),
            (-4.5, 0.25, 7.0),
            (12.0, -3.0, -2.0),
            (0.0, 0.0, 0.0),
        ];
        for (a, b, c) in cases {
            let Some(projected) = reconstruct_ctl(phase(a, b, c), SampleClass::ThreeOfThree) else {
                panic!("3-of-3 must reconstruct");
            };
            let common64 = (f64::from(a) + f64::from(b) + f64::from(c)) / 3.0_f64;
            let expected = [
                f64::from(a) - common64,
                f64::from(b) - common64,
                f64::from(c) - common64,
            ];
            let got = [
                f64::from(projected.current.a_amps),
                f64::from(projected.current.b_amps),
                f64::from(projected.current.c_amps),
            ];
            for (g, e) in got.into_iter().zip(expected) {
                assert!(
                    (g - e).abs() < 1e-5,
                    "case ({a},{b},{c}): {got:?} vs {expected:?}"
                );
            }
            let sum =
                projected.current.a_amps + projected.current.b_amps + projected.current.c_amps;
            assert!(sum.abs() < 1e-5, "case ({a},{b},{c}) residual sum={sum}");
        }
    }

    #[test]
    fn two_of_three_reconstruction_matches_kcl_vs_f64() {
        let measured = phase(3.0, -1.0, 0.5);
        let cases = [(0_u8, -1.0_f32, 0.5_f32), (1, 3.0, 0.5), (2, 3.0, -1.0)];
        for (missing, other1, other2) in cases {
            let Some(reconstructed) = reconstruct_ctl(
                measured,
                SampleClass::TwoOfThree {
                    missing_phase: missing,
                },
            ) else {
                panic!("2-of-3 must reconstruct");
            };
            let expected = -(f64::from(other1) + f64::from(other2));
            let got = match missing {
                0 => reconstructed.current.a_amps,
                1 => reconstructed.current.b_amps,
                _ => reconstructed.current.c_amps,
            };
            assert!(
                (f64::from(got) - expected).abs() < 1e-6,
                "missing {missing}: got {got} expected {expected}"
            );
            let total = reconstructed.current.a_amps
                + reconstructed.current.b_amps
                + reconstructed.current.c_amps;
            assert!(total.abs() < 1e-5, "missing {missing}: sum={total}");
        }
    }

    #[test]
    fn invalid_window_and_out_of_range_phase_are_rejected() {
        assert!(reconstruct_ctl(phase(1.0, 2.0, 3.0), SampleClass::Invalid).is_none());
        assert!(reconstruct_ctl(
            phase(1.0, 2.0, 3.0),
            SampleClass::TwoOfThree { missing_phase: 3 }
        )
        .is_none());
    }

    #[test]
    fn only_three_of_three_is_calibratable() {
        let sample =
            |class| reconstruct_ctl(phase(1.0, -0.5, -0.5), class).map(|s| s.is_calibratable());
        assert_eq!(sample(SampleClass::ThreeOfThree), Some(true));
        assert_eq!(
            sample(SampleClass::TwoOfThree { missing_phase: 0 }),
            Some(false)
        );
        assert_eq!(
            sample(SampleClass::TwoOfThree { missing_phase: 1 }),
            Some(false)
        );
        assert_eq!(
            sample(SampleClass::TwoOfThree { missing_phase: 2 }),
            Some(false)
        );
        assert_eq!(sample(SampleClass::Invalid), None);
        let direct = SampledCurrent {
            current: phase(0.0, 0.0, 0.0),
            class: SampleClass::TwoOfThree { missing_phase: 1 },
        };
        assert!(!direct.is_calibratable());
    }
}

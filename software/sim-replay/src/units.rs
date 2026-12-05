//! 量纲新类型与桥臂拓扑：把单位混用与拓扑混淆变成编译错误。
//!
//! - 标量新类型只在边界用 `new` / `raw` / `get` 进出，内部运算保持量纲。
//! - `Seconds / Seconds` 返回无量纲 `f64`，供一阶 RC 的 `dt / tau` 使用。
//! - `BridgeState` 三态互斥：驱动、高阻续流、三相低边短路制动。

macro_rules! scalar_unit {
    ($name:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Clone, Copy, Debug, Default, PartialEq, PartialOrd)]
        pub struct $name(f64);

        impl $name {
            /// 边界显式构造。
            pub const fn new(value: f64) -> Self {
                Self(value)
            }

            /// 边界取值（`get` 的同义入口）。
            pub const fn raw(self) -> f64 {
                self.0
            }

            /// 边界取值（`raw` 的同义入口）。
            pub const fn get(self) -> f64 {
                self.0
            }
        }

        impl std::ops::Neg for $name {
            type Output = Self;

            fn neg(self) -> Self {
                Self(-self.0)
            }
        }
    };
}

scalar_unit!(Amps, "相电流，安培。");
scalar_unit!(Volts, "电压，伏特。");
scalar_unit!(Lsb, "ADC 码差，最小有效位。");
scalar_unit!(Seconds, "时间，秒。");
scalar_unit!(Ohms, "电阻，欧姆。");
scalar_unit!(Henries, "电感，亨利。");
scalar_unit!(AmpsPerLsb, "电流标度，安培每码。");
scalar_unit!(RadPerSec, "角速度，弧度每秒。");

impl std::ops::Add for Amps {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl std::ops::Sub for Amps {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self(self.0 - rhs.0)
    }
}

impl std::ops::Mul<f64> for Amps {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self {
        Self(self.0 * rhs)
    }
}

impl std::ops::Div<AmpsPerLsb> for Amps {
    type Output = Lsb;

    fn div(self, rhs: AmpsPerLsb) -> Lsb {
        Lsb(self.0 / rhs.0)
    }
}

impl std::ops::Add for Lsb {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl std::ops::Sub for Lsb {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self(self.0 - rhs.0)
    }
}

impl std::ops::Mul<AmpsPerLsb> for Lsb {
    type Output = Amps;

    fn mul(self, rhs: AmpsPerLsb) -> Amps {
        Amps(self.0 * rhs.0)
    }
}

impl std::ops::Add for Volts {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self(self.0 + rhs.0)
    }
}

impl std::ops::Sub for Volts {
    type Output = Self;

    fn sub(self, rhs: Self) -> Self {
        Self(self.0 - rhs.0)
    }
}

impl std::ops::Mul<f64> for Volts {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self {
        Self(self.0 * rhs)
    }
}

impl std::ops::Div<Ohms> for Volts {
    type Output = Amps;

    fn div(self, rhs: Ohms) -> Amps {
        Amps(self.0 / rhs.0)
    }
}

impl std::ops::Mul<Ohms> for Amps {
    type Output = Volts;

    fn mul(self, rhs: Ohms) -> Volts {
        Volts(self.0 * rhs.0)
    }
}

impl std::ops::Div for Seconds {
    type Output = f64;

    fn div(self, rhs: Self) -> f64 {
        self.0 / rhs.0
    }
}

/// 逆变器与电机的功率级拓扑；三态互斥，不能同时驱动与短路。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BridgeState {
    /// 三相高边占空比，顺序 A/B/C，取值 `[0, 1]`。
    Drive([f64; 3]),
    /// 六路全关，相绕组经体二极管自由续流。
    HiZCoast,
    /// 三相低边同时导通，端子电压钳到 0 V。
    ActiveBrake,
}

/// 一阶离散化的无量纲分辨率护栏：`dt / tau`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirstOrderGuard {
    ratio: f64,
}

impl FirstOrderGuard {
    /// 由采样周期与时间常数构造；非有限或非正的比值返回 `None`。
    pub fn new(dt: Seconds, tau: Seconds) -> Option<Self> {
        let ratio = dt / tau;
        if ratio.is_finite() && ratio > 0.0 {
            Some(Self { ratio })
        } else {
            None
        }
    }

    /// 无量纲步长比 `dt / tau`。
    pub const fn ratio(self) -> f64 {
        self.ratio
    }

    /// 朴素零阶保持欧拉增益 `1 - exp(-dt/tau)`。
    pub fn zoh_gain(self) -> f64 {
        1.0 - (-self.ratio).exp()
    }

    /// 零阶保持增益是否仍能分辨（严格位于 `[0, 1)`）。
    pub fn zoh_resolvable(self) -> bool {
        (0.0..1.0).contains(&self.zoh_gain())
    }

    /// 拒绝退化零阶保持：`1 - exp(-dt/tau) == 1.0` 时无法区分一步衰减。
    pub fn assert_zoh_resolvable(self) -> Result<(), String> {
        if self.zoh_resolvable() {
            Ok(())
        } else {
            Err(format!(
                "零阶保持退化：dt/tau = {}，1 - exp(-dt/tau) == 1.0",
                self.ratio
            ))
        }
    }
}

/// 受检的 `dt / tau` 分辨率入口。
pub fn assert_rc_resolution(dt: Seconds, tau: Seconds) -> Result<FirstOrderGuard, String> {
    let guard = FirstOrderGuard::new(dt, tau)
        .ok_or_else(|| format!("非法 RC 步长比：dt = {dt:?}, tau = {tau:?}"))?;
    guard.assert_zoh_resolvable()?;
    Ok(guard)
}

#[cfg(test)]
mod tests {
    use super::{assert_rc_resolution, Amps, AmpsPerLsb, Lsb, Ohms, Seconds, Volts};

    #[test]
    fn dimensional_arithmetic_round_trips() {
        let current = Amps::new(1.5) + Amps::new(0.5) - Amps::new(0.25);
        assert_eq!(current, Amps::new(1.75));
        let scale = AmpsPerLsb::new(0.5);
        let codes: Lsb = current / scale;
        assert_eq!(codes, Lsb::new(3.5));
        assert_eq!(codes * scale, current);
        let voltage: Volts = current * Ohms::new(2.0);
        assert_eq!(voltage, Volts::new(3.5));
        assert_eq!(voltage / Ohms::new(2.0), current);
        let ratio = Seconds::new(1.0e-6) / Seconds::new(2.0e-6);
        assert!((ratio - 0.5).abs() < 1.0e-15);
    }

    #[test]
    fn zoh_guard_rejects_degenerate_high_ratio() {
        let bad = assert_rc_resolution(Seconds::new(12.5e-6), Seconds::new(260.0e-9));
        assert!(bad.is_err());
        let good = assert_rc_resolution(Seconds::new(26.0e-9), Seconds::new(260.0e-9));
        assert!(good.is_ok());
    }
}

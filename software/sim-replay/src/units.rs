//! 量纲新类型与桥臂拓扑：单位混用与拓扑混淆变成编译错误。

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

            /// 边界取值。
            pub const fn raw(self) -> f64 {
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

macro_rules! add_sub {
    ($name:ident) => {
        impl std::ops::Add for $name {
            type Output = Self;

            fn add(self, rhs: Self) -> Self {
                Self(self.0 + rhs.0)
            }
        }

        impl std::ops::Sub for $name {
            type Output = Self;

            fn sub(self, rhs: Self) -> Self {
                Self(self.0 - rhs.0)
            }
        }
    };
}

macro_rules! scale {
    ($name:ident) => {
        impl std::ops::Mul<f64> for $name {
            type Output = Self;

            fn mul(self, rhs: f64) -> Self {
                Self(self.0 * rhs)
            }
        }
    };
}

scalar_unit!(Amps, "相电流，安培。");
scalar_unit!(Volts, "电压，伏特。");
scalar_unit!(Lsb, "ADC 码差，最小有效位。");
scalar_unit!(Seconds, "时间，秒。");
scalar_unit!(Ohms, "电阻，欧姆。");
scalar_unit!(AmpsPerLsb, "电流标度，安培每码。");

add_sub!(Amps);
add_sub!(Lsb);
add_sub!(Volts);
scale!(Amps);
scale!(Volts);

impl std::ops::Div<AmpsPerLsb> for Amps {
    type Output = Lsb;

    fn div(self, rhs: AmpsPerLsb) -> Lsb {
        Lsb(self.0 / rhs.0)
    }
}

impl std::ops::Mul<AmpsPerLsb> for Lsb {
    type Output = Amps;

    fn mul(self, rhs: AmpsPerLsb) -> Amps {
        Amps(self.0 * rhs.0)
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

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BridgeState {
    Drive([f64; 3]),
    HiZCoast,
    ActiveBrake,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FirstOrderGuard {
    ratio: f64,
}

impl FirstOrderGuard {
    pub fn new(dt: Seconds, tau: Seconds) -> Option<Self> {
        let ratio = dt / tau;
        (ratio.is_finite() && ratio > 0.0).then_some(Self { ratio })
    }

    pub const fn ratio(self) -> f64 {
        self.ratio
    }

    pub fn zoh_gain(self) -> f64 {
        1.0 - (-self.ratio).exp()
    }

    pub fn zoh_resolvable(self) -> bool {
        (0.0..1.0).contains(&self.zoh_gain())
    }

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
        assert!(assert_rc_resolution(Seconds::new(12.5e-6), Seconds::new(260.0e-9)).is_err());
        assert!(assert_rc_resolution(Seconds::new(26.0e-9), Seconds::new(260.0e-9)).is_ok());
    }
}

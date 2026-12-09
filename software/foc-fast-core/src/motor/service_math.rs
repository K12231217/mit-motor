//! 无 libm 的确定性数值原语；host 与 G474 逐位一致。

pub const SQRT3: f32 = 1.732_050_8;
pub const INV_SQRT3: f32 = 0.577_350_26;

/// 无 panic 的对称夹紧（`f32::clamp` 会生成 `do_panic`）。
#[inline]
pub(crate) fn clamp_symmetric(x: f32, limit: f32) -> f32 {
    if x > limit {
        limit
    } else if x < -limit {
        -limit
    } else {
        x
    }
}

/// 逆平方根牛顿迭代 3 次；`x ≤ 0` 或 `NaN` 返回 0，`+inf` 原样返回。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn sqrt_f32(x: f32) -> f32 {
    if x <= 0.0 || x.is_nan() {
        return 0.0;
    }
    if x == f32::INFINITY {
        return x;
    }
    let half_x = 0.5 * x;
    let mut inv_sqrt = f32::from_bits(0x5f37_5a86 - (x.to_bits() >> 1));
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    inv_sqrt *= 1.5 - half_x * inv_sqrt * inv_sqrt;
    x * inv_sqrt
}

#[cfg(test)]
mod tests {
    use super::sqrt_f32;
    #[test]
    fn sqrt_matches_std_over_the_control_range() {
        let mut x = 1e-6f32;
        while x < 1e3 {
            let expected = x.sqrt();
            let actual = sqrt_f32(x);
            let relative = (actual - expected).abs() / expected;
            assert!(relative < 1e-5, "x={x} actual={actual} expected={expected}");
            x *= 1.7;
        }
    }
    #[test]
    fn sqrt_handles_zero_and_non_finite_inputs() {
        assert_eq!(sqrt_f32(0.0), 0.0);
        assert_eq!(sqrt_f32(-1.0), 0.0);
        assert_eq!(sqrt_f32(f32::NAN), 0.0);
        assert_eq!(sqrt_f32(f32::INFINITY), f32::INFINITY);
    }
}

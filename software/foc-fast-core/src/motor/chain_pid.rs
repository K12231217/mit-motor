/// 一拍 PI 结果；`proportional_v` 供外层反算积分器复用。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PiOutput {
    pub voltage_v: f32,
    pub proportional_v: f32,
}

/// `u = kp·e + ∫ki·e·dt`，输出限幅 `±limit_v`，条件积分抗饱和。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pi {
    kp_v_per_a: f32,
    ki_v_per_a_s: f32,
    integral_v: f32,
    limit_v: f32,
}

impl Pi {
    pub const fn new(kp_v_per_a: f32, ki_v_per_a_s: f32, limit_v: f32) -> Self {
        Self {
            kp_v_per_a,
            ki_v_per_a_s,
            integral_v: 0.0,
            limit_v,
        }
    }
    pub fn reset(&mut self) {
        self.integral_v = 0.0;
    }
    pub fn integral_v(&self) -> f32 {
        self.integral_v
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn preload_v(&mut self, integral_v: f32) {
        self.integral_v = if integral_v.is_finite() {
            integral_v
        } else {
            0.0
        };
    }
    pub fn back_calculate_integral(&mut self, output_v: f32, error_a: f32) {
        self.back_calculate_integral_from_p(output_v, self.kp_v_per_a * error_a);
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn back_calculate_integral_from_p(&mut self, output_v: f32, proportional_v: f32) {
        self.preload_v(output_v - proportional_v);
    }
    /// 饱和时单向钳位反算：大 P 不能让积分器反向越过 0 或比上一拍更反。
    /// 未饱和保留既有反算归一化，维持既有闭环回归逐位一致。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(always)]
    pub fn clamp_back_calc(
        &mut self,
        v_clamped: f32,
        v_unclamped: f32,
        u_pi: f32,
        p_v: f32,
        prev_i: f32,
    ) {
        let back = u_pi - p_v;
        let next = if v_clamped < v_unclamped {
            let floor = if prev_i < 0.0 { prev_i } else { 0.0 };
            if back > floor {
                back
            } else {
                floor
            }
        } else if v_clamped > v_unclamped {
            let ceil = if prev_i > 0.0 { prev_i } else { 0.0 };
            if back < ceil {
                back
            } else {
                ceil
            }
        } else {
            back
        };
        self.preload_v(next);
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn update(&mut self, setpoint_a: f32, measurement_a: f32, dt_s: f32) -> f32 {
        self.update_with_p(setpoint_a, measurement_a, dt_s)
            .voltage_v
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn update_with_p(&mut self, setpoint_a: f32, measurement_a: f32, dt_s: f32) -> PiOutput {
        let error_amps = setpoint_a - measurement_a;
        let p_v = self.kp_v_per_a * error_amps;
        let step_v = self.ki_v_per_a_s * error_amps * dt_s;
        let candidate_v = self.integral_v + step_v;
        let out_v = p_v + candidate_v;
        let voltage_v = if out_v > self.limit_v {
            if step_v <= 0.0 {
                self.integral_v = candidate_v;
            }
            self.limit_v
        } else if out_v < -self.limit_v {
            if step_v >= 0.0 {
                self.integral_v = candidate_v;
            }
            -self.limit_v
        } else {
            self.integral_v = candidate_v;
            out_v
        };
        PiOutput {
            voltage_v,
            proportional_v: p_v,
        }
    }
}

#[cfg(test)]
mod tests;

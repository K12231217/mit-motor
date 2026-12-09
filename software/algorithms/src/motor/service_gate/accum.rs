use core::ops::{Deref, DerefMut};

use super::math::DET_EPS;
use crate::motor::config_policy as policy;
use crate::motor::service_math::{sqrt_f32, SQRT3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Regressor {
    pub(crate) s: [f32; 4],
    pub(crate) b: [f32; 2],
    pub(crate) a0: f32,
    pub(crate) a1: f32,
    pub(crate) groups: u32,
    pub(crate) weight: f32,
    pub(crate) sse: f32,
    pub(crate) rsum: [f32; 2],
    pub(crate) ri2: f32,
    pub(crate) rn: u32,
}

impl Regressor {
    pub(crate) const fn empty() -> Self {
        Self {
            s: [0.0; 4],
            b: [0.0; 2],
            a0: 0.0,
            a1: 0.0,
            groups: 0,
            weight: 0.0,
            sse: 0.0,
            rsum: [0.0; 2],
            ri2: 0.0,
            rn: 0,
        }
    }
    pub(crate) fn push(
        &mut self,
        s_lsb: [f32; 3],
        weight: f32,
        theta: [f32; 2],
        lambda: f32,
        weight_cap: Option<f32>,
    ) {
        if !weight.is_finite() || weight <= 0.0 {
            return;
        }
        let [sa, sb, sc] = s_lsb;
        let [s00, s01, s10, s11] = self.s;
        self.s = [
            lambda * s00 + weight * sb * sb,
            lambda * s01 + weight * sb * sc,
            lambda * s10 + weight * sc * sb,
            lambda * s11 + weight * sc * sc,
        ];
        let y = -sa;
        let [b0, b1] = self.b;
        self.b = [lambda * b0 + weight * sb * y, lambda * b1 + weight * sc * y];
        let cap = weight_cap.unwrap_or(f32::INFINITY);
        let next_weight = lambda * self.weight + weight;
        self.weight = if next_weight >= cap { cap } else { next_weight };
        self.a0 += sa + sb + sc;
        self.a1 += sa * sa + sb * sb + sc * sc;
        self.groups = self.groups.saturating_add(1);
        let i_alpha = sa;
        let i_beta = (sa + 2.0 * sb) / SQRT3;
        let [r0, r1] = self.rsum;
        self.rsum = [r0 + i_alpha, r1 + i_beta];
        self.ri2 += i_alpha * i_alpha + i_beta * i_beta;
        self.rn = self.rn.saturating_add(1);
        let [t0, t1] = theta;
        let residual = y - (sb * t0 + sc * t1);
        self.sse = lambda * self.sse + residual * residual;
    }
    pub(crate) fn push_unit(&mut self, s_lsb: [f32; 3]) {
        self.push(s_lsb, 1.0, [1.0, 1.0], 1.0, None);
    }
    pub(crate) fn solve(&self) -> Option<(f32, f32)> {
        solve_2x2(self.s, self.b)
    }
    pub(crate) fn n_eq(&self) -> u32 {
        if !self.weight.is_finite() || self.weight <= 0.0 {
            return 0;
        }
        let n = (1.0 + policy::LAMBDA) * self.weight;
        if !n.is_finite() || n <= 0.0 {
            0
        } else {
            (n as u32).min(policy::N_EQ_MAX)
        }
    }
    pub(crate) fn direction_r2(&self) -> f32 {
        let [r0, r1] = self.rsum;
        let n = self.rn as f32;
        if n <= 0.0 || self.ri2 <= 0.0 || !self.ri2.is_finite() {
            return 0.0;
        }
        let r2 = (r0 * r0 + r1 * r1) / (n * self.ri2);
        if r2.is_finite() {
            r2
        } else {
            0.0
        }
    }
    pub(crate) fn bias_z2(&self) -> f32 {
        let g = self.groups as f32;
        if g <= 0.0 || self.a1 <= 0.0 || !self.a1.is_finite() {
            return 0.0;
        }
        let z2 = 3.0 * self.a0 * self.a0 / (g * self.a1);
        if z2.is_finite() {
            z2
        } else {
            0.0
        }
    }
    pub(crate) fn info_d(&self) -> f32 {
        let [s00, s01, s10, s11] = self.s;
        let det = s00 * s11 - s01 * s10;
        let tr = s00 + s11;
        if tr <= 0.0 || !tr.is_finite() || !det.is_finite() {
            return 0.0;
        }
        let d = det / (tr * tr);
        if d.is_finite() {
            d.max(0.0)
        } else {
            0.0
        }
    }
    pub(crate) fn sigma_res2_lsb2(&self) -> Option<f32> {
        let dof = self.weight - 2.0;
        if dof <= 0.0 || !dof.is_finite() || !self.sse.is_finite() {
            return None;
        }
        let v = self.sse / dof;
        if v > 0.0 && v.is_finite() {
            Some(v)
        } else {
            None
        }
    }
    pub(crate) fn sigma_ch_std_lsb(&self) -> Option<f32> {
        let dof = self.weight - 2.0;
        let denom = dof * 3.0;
        if dof <= 0.0 || denom <= 0.0 || !denom.is_finite() || !self.sse.is_finite() {
            return None;
        }
        Some(sqrt_f32(self.sse / denom))
    }
    pub(crate) fn s_rms_lsb(&self) -> Option<f32> {
        let g = self.groups as f32;
        if g <= 0.0 || !self.a1.is_finite() {
            return None;
        }
        let ms = self.a1 / (3.0 * g);
        if ms <= 0.0 || !ms.is_finite() {
            return None;
        }
        Some(sqrt_f32(ms))
    }
    pub(crate) fn pred_pp(&self, do2: f32) -> Option<f32> {
        let n_eq = self.n_eq();
        if n_eq == 0 {
            return None;
        }
        let sigma_ch_std_lsb = self.sigma_ch_std_lsb()?;
        let s_rms = self.s_rms_lsb()?;
        let n = n_eq as f32;
        let term1 = SQRT3 * sigma_ch_std_lsb / (s_rms * sqrt_f32(n));
        let term2 = (sigma_ch_std_lsb * sigma_ch_std_lsb + do2) / (s_rms * s_rms);
        let pred = 100.0 * (term1 + term2);
        if pred.is_finite() {
            Some(pred)
        } else {
            None
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GainAccum {
    pub(crate) reg: Regressor,
    pub(crate) do2: f32,
    pub(crate) theta: [f32; 2],
}

impl Deref for GainAccum {
    type Target = Regressor;
    fn deref(&self) -> &Self::Target {
        &self.reg
    }
}

impl DerefMut for GainAccum {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.reg
    }
}

impl GainAccum {
    pub const fn empty() -> Self {
        Self {
            reg: Regressor::empty(),
            do2: 0.0,
            theta: [1.0, 1.0],
        }
    }
    pub fn reset(&mut self) {
        let do2 = self.do2;
        *self = Self::empty();
        self.do2 = do2;
    }
    pub fn pred_pp(&self) -> Option<f32> {
        self.reg.pred_pp(self.do2)
    }
    pub(super) fn absorb_group(&mut self, group: &Regressor, decay: f32) {
        let decay = if decay.is_finite() && decay > 0.0 {
            decay
        } else {
            1.0
        };
        let [s00, s01, s10, s11] = self.reg.s;
        let [g00, g01, g10, g11] = group.s;
        self.reg.s = [
            decay * s00 + g00,
            decay * s01 + g01,
            decay * s10 + g10,
            decay * s11 + g11,
        ];
        let [b0, b1] = self.reg.b;
        let [gb0, gb1] = group.b;
        self.reg.b = [decay * b0 + gb0, decay * b1 + gb1];
        self.reg.sse = decay * self.reg.sse + group.sse;
        let cap = policy::WINDOW_SAMPLES as f32;
        let next_weight = decay * self.reg.weight + group.weight;
        self.reg.weight = if next_weight >= cap { cap } else { next_weight };
        self.reg.a0 = group.a0;
        self.reg.a1 = group.a1;
        self.reg.rsum = group.rsum;
        self.reg.ri2 = group.ri2;
        self.reg.rn = group.rn;
        self.reg.groups = group.groups;
    }
}

pub(super) type HalfWindow = Regressor;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct GroupWindow {
    pub(super) accum: Regressor,
    pub(super) half_a: HalfWindow,
    pub(super) half_b: HalfWindow,
    pub(super) change_sum: f32,
    pub(super) change_sse: f32,
    pub(super) last_change_sq: f32,
}

impl GroupWindow {
    pub(super) const fn empty() -> Self {
        Self {
            accum: Regressor::empty(),
            half_a: HalfWindow::empty(),
            half_b: HalfWindow::empty(),
            change_sum: 0.0,
            change_sse: 0.0,
            last_change_sq: 0.0,
        }
    }
    pub(super) fn push(&mut self, s_lsb: [f32; 3], theta: [f32; 2], group_samples: u32) -> f32 {
        let [sa, sb, sc] = s_lsb;
        let [t0, t1] = theta;
        self.accum.push(s_lsb, 1.0, theta, 1.0, None);
        let residual = -sa - (sb * t0 + sc * t1);
        let residual_sq = residual * residual;
        self.change_sum += residual;
        self.change_sse += residual_sq;
        self.last_change_sq = residual_sq;
        let n = self.accum.groups;
        let half = group_samples / 2;
        if n <= half {
            self.half_a.push_unit(s_lsb);
        } else {
            self.half_b.push_unit(s_lsb);
        }
        residual
    }
}

fn solve_2x2(s: [f32; 4], b: [f32; 2]) -> Option<(f32, f32)> {
    let [s00, s01, s10, s11] = s;
    let det = s00 * s11 - s01 * s10;
    if !det.is_finite() || det.abs() < DET_EPS {
        return None;
    }
    let [b0, b1] = b;
    let x0 = (s11 * b0 - s01 * b1) / det;
    let x1 = (s00 * b1 - s10 * b0) / det;
    if x0.is_finite() && x1.is_finite() {
        Some((x0, x1))
    } else {
        None
    }
}

pub(super) fn invert_2x2(s: [f32; 4]) -> Option<[f32; 4]> {
    let [s00, s01, s10, s11] = s;
    let det = s00 * s11 - s01 * s10;
    if !det.is_finite() || det.abs() < DET_EPS {
        return None;
    }
    let inverse = [s11 / det, -s01 / det, -s10 / det, s00 / det];
    if inverse.iter().all(|v| v.is_finite()) {
        Some(inverse)
    } else {
        None
    }
}

pub(super) fn chi2_estimates(
    t1: [f32; 2],
    inv1: [f32; 4],
    t2: [f32; 2],
    inv2: [f32; 4],
    sigma2: f32,
) -> Option<f32> {
    if sigma2 <= 0.0 || !sigma2.is_finite() {
        return None;
    }
    let [a00, a01, a10, a11] = inv1;
    let [b00, b01, b10, b11] = inv2;
    let m00 = a00 + b00;
    let m01 = a01 + b01;
    let m10 = a10 + b10;
    let m11 = a11 + b11;
    let det = m00 * m11 - m01 * m10;
    let scale = (m00 * m11).abs() + (m01 * m10).abs();
    if !det.is_finite() || scale <= 0.0 || !scale.is_finite() || det.abs() < 1e-12 * scale {
        return None;
    }
    let d0 = t1[0] - t2[0];
    let d1 = t1[1] - t2[1];
    let q0 = (m11 * d0 - m01 * d1) / det;
    let q1 = (m00 * d1 - m10 * d0) / det;
    let stat = (d0 * q0 + d1 * q1) / sigma2;
    if stat.is_finite() {
        Some(stat)
    } else {
        None
    }
}

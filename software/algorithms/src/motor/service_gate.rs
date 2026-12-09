mod accum;
mod math;
#[cfg(test)]
mod tests;
pub mod tls;

pub use self::tls::{TlsGainGate, TlsGateStatus, TlsSampleInput};

use self::accum::{chi2_estimates, invert_2x2, GainAccum, GroupWindow};
use self::math::{do2_from_half_width, powi_f32};
use crate::motor::config_policy as policy;
use crate::motor::service_math::sqrt_f32;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::RawSample3;
use contracts::Trust;

macro_rules! or_change {
    ($this:ident, $e:expr) => {{
        let Some(value) = $e else {
            return $this.reject(Trust::UntrustedChange);
        };
        value
    }};
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GateParams {
    pub r_max: f32,
    pub d_min: f32,
    pub z_max: f32,
    pub kappa: f32,
    pub target_pp: f32,
    pub chi2_max: f32,
    pub lambda: f32,
    pub group_samples: u32,
}

impl GateParams {
    pub const FROZEN: Self = Self {
        r_max: policy::R_MAX,
        d_min: policy::D_MIN,
        z_max: policy::Z_MAX,
        kappa: policy::KAPPA,
        target_pp: policy::TARGET_PP,
        chi2_max: policy::CHI2_MAX,
        lambda: policy::LAMBDA,
        group_samples: policy::GROUP_SAMPLES,
    };
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GateReport {
    pub d: f32,
    pub z: f32,
    pub pred_pp: Option<f32>,
    pub chi2: Option<f32>,
    pub n_eq: u32,
    pub sigma_e_lsb: Option<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GainGate {
    params: GateParams,
    accum: GainAccum,
    active_theta: [f32; 2],
    have_active: bool,
    group: GroupWindow,
    change_suspect: bool,
    trust: Trust,
    zero_lsb: [f32; 3],
    do_lsb_half_width: f32,
    zero_valid: bool,
    group_z2: f32,
    group_d: f32,
    chi2: f32,
    chi2_ok: bool,
    last_residual_lsb: f32,
    last_sample_valid: bool,
}

impl GainGate {
    pub const fn new(params: GateParams) -> Self {
        Self {
            params,
            accum: GainAccum {
                do2: do2_from_half_width(policy::DO_LSB_HALF_WIDTH),
                ..GainAccum::empty()
            },
            active_theta: [1.0, 1.0],
            have_active: false,
            group: GroupWindow::empty(),
            change_suspect: false,
            trust: Trust::UntrustedExcitation,
            zero_lsb: [hw::ADC_MIDSCALE_CODE; 3],
            do_lsb_half_width: policy::DO_LSB_HALF_WIDTH,
            zero_valid: false,
            group_z2: 0.0,
            group_d: 0.0,
            chi2: 0.0,
            chi2_ok: false,
            last_residual_lsb: 0.0,
            last_sample_valid: false,
        }
    }
    pub const fn trust(&self) -> Trust {
        self.trust
    }
    pub fn last_residual_lsb(&self) -> Option<f32> {
        if self.last_sample_valid {
            Some(self.last_residual_lsb)
        } else {
            None
        }
    }
    pub fn report(&self) -> GateReport {
        GateReport {
            d: self.group_d,
            z: sqrt_f32(self.group_z2),
            pred_pp: self.accum.pred_pp(),
            chi2: if self.chi2_ok { Some(self.chi2) } else { None },
            n_eq: self.accum.n_eq(),
            sigma_e_lsb: self.accum.sigma_ch_std_lsb(),
        }
    }
    #[must_use = "零位超出合理性窗口时必须按标定失败处理"]
    pub fn set_zero_lsb(&mut self, zero_lsb: [f32; 3]) -> bool {
        let midscale = hw::ADC_MIDSCALE_CODE;
        let tol = policy::ZERO_OFFSET_TOL_LSB;
        let plausible = zero_lsb
            .iter()
            .all(|offset| offset.is_finite() && (*offset - midscale).abs() <= tol);
        if !plausible {
            self.trust = Trust::UntrustedBias;
            return false;
        }
        self.zero_lsb = zero_lsb;
        self.zero_valid = true;
        true
    }
    pub fn set_zero_uncertainty_lsb(&mut self, half_width_lsb: f32) {
        let h = if half_width_lsb.is_finite() && half_width_lsb > 0.0 {
            half_width_lsb
        } else {
            0.0
        };
        self.do_lsb_half_width = h;
        self.accum.do2 = do2_from_half_width(h);
    }
    pub const fn zero_uncertainty_lsb(&self) -> f32 {
        self.do_lsb_half_width
    }
    pub fn step(&mut self, raw: RawSample3, valid: bool) -> Option<(f32, f32)> {
        if !self.zero_valid {
            self.trust = Trust::UntrustedExcitation;
            self.last_sample_valid = false;
            return None;
        }
        if !valid {
            self.last_sample_valid = false;
            return None;
        }
        let [ca, cb, cc] = raw.code;
        let [za, zb, zc] = self.zero_lsb;
        let s_lsb = [f32::from(ca) - za, f32::from(cb) - zb, f32::from(cc) - zc];
        self.last_residual_lsb =
            self.group
                .push(s_lsb, self.active_theta, self.params.group_samples);
        self.last_sample_valid = true;
        if self.have_active {
            if let Some(sigma2) = self.accum.sigma_res2_lsb2() {
                let k = policy::RESIDUAL_K_SIGMA;
                if self.group.last_change_sq > k * k * sigma2 {
                    self.change_suspect = true;
                }
                let n = self.group.accum.groups;
                if n >= policy::GROUP_SSE_MIN_SAMPLES {
                    let nf = n as f32;
                    let centered =
                        self.group.change_sse - self.group.change_sum * self.group.change_sum / nf;
                    let allowed = (nf + k * sqrt_f32(2.0 * nf)) * sigma2;
                    if centered > allowed {
                        self.change_suspect = true;
                    }
                }
            }
        }
        if self.params.group_samples == 0 || self.group.accum.groups < self.params.group_samples {
            return self.frozen_gain();
        }
        self.commit_group()
    }
    fn frozen_gain(&self) -> Option<(f32, f32)> {
        if self.trust.is_trusted() && self.have_active {
            let [g_b, g_c] = self.active_theta;
            Some((g_b, g_c))
        } else {
            None
        }
    }
    fn discard_group(&mut self) {
        self.group = GroupWindow::empty();
        self.change_suspect = false;
    }
    fn reject(&mut self, trust: Trust) -> Option<(f32, f32)> {
        self.reject_with_chi2(trust, 0.0)
    }
    fn reject_with_chi2(&mut self, trust: Trust, chi2: f32) -> Option<(f32, f32)> {
        self.trust = trust;
        self.chi2 = chi2;
        self.chi2_ok = false;
        self.discard_group();
        None
    }
    fn commit_group(&mut self) -> Option<(f32, f32)> {
        let group = self.group;
        let params = self.params;
        let r2 = group.accum.direction_r2();
        let z2 = group.accum.bias_z2();
        let d = group.accum.info_d();
        self.group_z2 = z2;
        self.group_d = d;
        let r_max2 = params.r_max * params.r_max;
        let z_max2 = params.z_max * params.z_max;
        if r2 > r_max2 || d < params.d_min {
            return self.reject(Trust::UntrustedExcitation);
        }
        if z2 > z_max2 {
            return self.reject(Trust::UntrustedBias);
        }
        let Some((t0, t1)) = group.accum.solve() else {
            return self.reject(Trust::UntrustedExcitation);
        };
        let decay = powi_f32(params.lambda, params.group_samples);
        let mut candidate = self.accum;
        candidate.absorb_group(&group.accum, decay);
        candidate.theta = [t0, t1];
        let pred_ok = match candidate.pred_pp() {
            Some(value) => value <= params.kappa * params.target_pp,
            None => false,
        };
        if self.change_suspect {
            return self.reject(Trust::UntrustedChange);
        }
        let sigma2 = match self.accum.sigma_res2_lsb2() {
            Some(value) => value,
            None => match group.accum.sigma_res2_lsb2() {
                Some(value) => value,
                None => return self.reject(Trust::UntrustedExcitation),
            },
        };
        let (half_a_b, half_a_c) = or_change!(self, group.half_a.solve());
        let (half_b_b, half_b_c) = or_change!(self, group.half_b.solve());
        let inv_a = or_change!(self, invert_2x2(group.half_a.s));
        let inv_b = or_change!(self, invert_2x2(group.half_b.s));
        let mut chi2 = or_change!(
            self,
            chi2_estimates(
                [half_a_b, half_a_c],
                inv_a,
                [half_b_b, half_b_c],
                inv_b,
                sigma2,
            )
        );
        if self.have_active {
            let (group_b, group_c) = or_change!(self, group.accum.solve());
            let inv_group = or_change!(self, invert_2x2(group.accum.s));
            let inv_active = or_change!(self, invert_2x2(self.accum.s));
            let cross = or_change!(
                self,
                chi2_estimates(
                    [group_b, group_c],
                    inv_group,
                    self.active_theta,
                    inv_active,
                    sigma2,
                )
            );
            if cross > chi2 {
                chi2 = cross;
            }
        }
        if chi2 > params.chi2_max {
            return self.reject_with_chi2(Trust::UntrustedChange, chi2);
        }
        self.chi2 = chi2;
        self.chi2_ok = true;
        let Some((active_b, active_c)) = candidate.solve() else {
            return self.reject(Trust::UntrustedExcitation);
        };
        candidate.theta = [active_b, active_c];
        self.accum = candidate;
        self.active_theta = [active_b, active_c];
        self.have_active = true;
        self.discard_group();
        if pred_ok {
            self.trust = Trust::Trusted;
            Some((active_b, active_c))
        } else {
            self.trust = Trust::UntrustedAmplitude;
            None
        }
    }
    pub fn pred_pp(&self) -> Option<f32> {
        self.accum.pred_pp()
    }
    pub fn reset(&mut self) {
        let half_width = self.do_lsb_half_width;
        self.accum.reset();
        self.set_zero_uncertainty_lsb(half_width);
        self.trust = Trust::UntrustedExcitation;
        self.zero_lsb = [hw::ADC_MIDSCALE_CODE; 3];
        self.zero_valid = false;
        self.active_theta = [1.0, 1.0];
        self.have_active = false;
        self.group = GroupWindow::empty();
        self.change_suspect = false;
        self.group_z2 = 0.0;
        self.group_d = 0.0;
        self.chi2 = 0.0;
        self.chi2_ok = false;
        self.last_residual_lsb = 0.0;
        self.last_sample_valid = false;
    }
}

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
use contracts::motor::protocol_calib::{CalibError, CalibRecord, CALIB_RECORD_BYTES};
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
/// A/B 槽身份；算法层不依赖 `bsp`。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibSlotId {
    A,
    B,
}

impl CalibSlotId {
    pub const fn other(self) -> Self {
        match self {
            Self::A => Self::B,
            Self::B => Self::A,
        }
    }
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::A => 0,
            Self::B => 1,
        }
    }
}

/// 启动槽被剔除的原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootSlotFault {
    Missing,
    Version,
    Crc,
    Uid,
    Offset,
    Gain,
}

impl BootSlotFault {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::Missing => 1,
            Self::Version => 2,
            Self::Crc => 3,
            Self::Uid => 4,
            Self::Offset => 5,
            Self::Gain => 6,
        }
    }
}

/// 通过全部启动校验的槽。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootRecord {
    pub slot: CalibSlotId,
    pub record: CalibRecord,
}

const GAIN_Q14_ONE_F: f32 = 16_384.0;

/// 由 `[gain_b, gain_c]` 重建 `gain_a = 3 − gain_b − gain_c`。
pub fn gains_from_q14(gain_q14: [u16; 2]) -> [f32; 3] {
    let [q_b, q_c] = gain_q14;
    let g_b = f32::from(q_b) / GAIN_Q14_ONE_F;
    let g_c = f32::from(q_c) / GAIN_Q14_ONE_F;
    [3.0 - g_b - g_c, g_b, g_c]
}

fn uid_words(uid96: &[u8; 12]) -> [u32; 3] {
    let mut words = [0u32; 3];
    for (word, bytes) in words.iter_mut().zip(uid96.as_chunks::<4>().0) {
        *word = u32::from_le_bytes(*bytes);
    }
    words
}

fn offset_in_envelope(lsb: [i16; 3]) -> bool {
    lsb.iter()
        .all(|value| f32::from(*value).abs() <= policy::ZERO_OFFSET_TOL_LSB)
}

fn gains_in_envelope(gain_q14: [u16; 2]) -> bool {
    gains_from_q14(gain_q14)
        .iter()
        .all(|gain| (policy::TLS_GAIN_MIN..=policy::TLS_GAIN_MAX).contains(gain))
}

/// 单槽启动校验：解码 → UID → 两态零偏包络 → 三相增益包络。
pub fn validate_boot_slot(
    raw: &[u8; CALIB_RECORD_BYTES],
    uid96: &[u8; 12],
) -> Result<CalibRecord, BootSlotFault> {
    let record = CalibRecord::decode(raw).map_err(|error| match error {
        CalibError::Magic => BootSlotFault::Missing,
        CalibError::Version => BootSlotFault::Version,
        CalibError::Crc => BootSlotFault::Crc,
    })?;
    if record.board_uid != uid_words(uid96) {
        return Err(BootSlotFault::Uid);
    }
    if !offset_in_envelope(record.offset_enable_lsb)
        || !offset_in_envelope(record.offset_safe_off_lsb)
    {
        return Err(BootSlotFault::Offset);
    }
    if !gains_in_envelope(record.gain_q14) {
        return Err(BootSlotFault::Gain);
    }
    Ok(record)
}

/// 两槽各自校验后取 `seq` 更高者；同 `seq` 固定选 A。
pub fn select_valid_boot_record(
    slot_a: &[u8; CALIB_RECORD_BYTES],
    slot_b: &[u8; CALIB_RECORD_BYTES],
    uid96: &[u8; 12],
) -> Option<BootRecord> {
    let a = validate_boot_slot(slot_a, uid96)
        .ok()
        .map(|record| BootRecord {
            slot: CalibSlotId::A,
            record,
        });
    let b = validate_boot_slot(slot_b, uid96)
        .ok()
        .map(|record| BootRecord {
            slot: CalibSlotId::B,
            record,
        });
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.record.seq > a.record.seq { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// 显式冻结后的待持久化载荷；`gain_q14` 只存 B/C 相，A 相由 3.0 重建。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FrozenCalib {
    pub offset_enable_lsb: [i16; 3],
    pub offset_safe_off_lsb: [i16; 3],
    pub gain_q14: [u16; 2],
    pub ovp_mv: u16,
}

/// 待写入的槽、新 `seq` 与完整 64 B 记录。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommitPlan {
    pub slot: CalibSlotId,
    pub seq: u32,
    pub raw: [u8; CALIB_RECORD_BYTES],
}

/// 请求提交的结果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommitAction {
    Write(CommitPlan),
    /// 载荷与当前活动槽相同，不擦写。
    Unchanged,
}

/// 提交失败原因；失败时活动槽保持不变。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommitError {
    BridgeOn,
    Busy,
    SeqExhausted,
    InvalidRecord,
    NoPending,
    Verify,
}

impl CommitError {
    pub const fn as_u8(self) -> u8 {
        match self {
            Self::BridgeOn => 1,
            Self::Busy => 2,
            Self::SeqExhausted => 3,
            Self::InvalidRecord => 4,
            Self::NoPending => 5,
            Self::Verify => 6,
        }
    }
}

/// A/B 槽持久化规划器：纯状态机，不触碰硬件。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CalibStore {
    active: Option<BootRecord>,
    pending: Option<CommitPlan>,
}

impl CalibStore {
    pub const fn new(active: Option<BootRecord>) -> Self {
        Self {
            active,
            pending: None,
        }
    }
    pub const fn active(&self) -> Option<BootRecord> {
        self.active
    }
    /// 仅接受显式冻结载荷：桥未断或已有在途提交即拒绝；同载荷幂等。
    pub fn request(
        &mut self,
        frozen: &FrozenCalib,
        uid96: &[u8; 12],
        bridge_enabled: bool,
    ) -> Result<CommitAction, CommitError> {
        if bridge_enabled {
            return Err(CommitError::BridgeOn);
        }
        if self.pending.is_some() {
            return Err(CommitError::Busy);
        }
        if !offset_in_envelope(frozen.offset_enable_lsb)
            || !offset_in_envelope(frozen.offset_safe_off_lsb)
            || !gains_in_envelope(frozen.gain_q14)
        {
            return Err(CommitError::InvalidRecord);
        }
        let board_uid = uid_words(uid96);
        if self.active.is_some_and(|active| {
            active.record.board_uid == board_uid
                && active.record.offset_enable_lsb == frozen.offset_enable_lsb
                && active.record.offset_safe_off_lsb == frozen.offset_safe_off_lsb
                && active.record.gain_q14 == frozen.gain_q14
                && active.record.ovp_mv == frozen.ovp_mv
        }) {
            return Ok(CommitAction::Unchanged);
        }
        let (slot, seq) = match self.active {
            Some(active) => (
                active.slot.other(),
                active
                    .record
                    .seq
                    .checked_add(1)
                    .ok_or(CommitError::SeqExhausted)?,
            ),
            None => (CalibSlotId::A, 1),
        };
        let record = CalibRecord {
            seq,
            board_uid,
            offset_enable_lsb: frozen.offset_enable_lsb,
            offset_safe_off_lsb: frozen.offset_safe_off_lsb,
            gain_q14: frozen.gain_q14,
            ovp_mv: frozen.ovp_mv,
        };
        let plan = CommitPlan {
            slot,
            seq,
            raw: record.encode(),
        };
        self.pending = Some(plan);
        Ok(CommitAction::Write(plan))
    }
    /// 读回字节与计划逐字节一致且可解码成同 `seq` 记录，才切换活动槽。
    pub fn confirm(
        &mut self,
        readback: &[u8; CALIB_RECORD_BYTES],
    ) -> Result<BootRecord, CommitError> {
        let Some(plan) = self.pending.take() else {
            return Err(CommitError::NoPending);
        };
        if readback != &plan.raw {
            return Err(CommitError::Verify);
        }
        let Ok(record) = CalibRecord::decode(readback) else {
            return Err(CommitError::Verify);
        };
        if record.seq != plan.seq {
            return Err(CommitError::Verify);
        }
        let boot = BootRecord {
            slot: plan.slot,
            record,
        };
        self.active = Some(boot);
        Ok(boot)
    }
    /// 写失败或读回失败：丢弃在途计划，活动槽保持原值。
    pub fn abort(&mut self) {
        self.pending = None;
    }
}

//! 三相相对增益的 `i64` TLS 标定与可信闸门。
//!
//! 观测模型：`d_k = code_k − o_k`，校正电流 `î_k = c_k·s0·d_k`；KCL 要求
//! `r(c) = cᵀd = 0`，零空间方向即 `c ∝ 1/S`，归一化 `Σc_k = 3`。
//! 逐拍在 `i64` 累加中心化散度，256 拍成窗后做对称特征分解。
//!
//! 采样准入：`window_all_three == false` / `reconstructed` 跳过该拍；贴轨、
//! 码瞬移、单拍 KCL 越限清零当前窗、5 窗环与候选。
//!
//! 跟踪边界：冷启动锁定锚点；运行期只接受相对锚点累计 ≤
//! [`policy::TLS_MAX_CUMULATIVE_DRIFT`] 且相对已跟踪值跳变 ≤
//! [`policy::TLS_MAX_JUMP_GAIN`] 的温漂，步长按窗口真实 elapsed 限幅。
//!
//! 目标码审计：无 `f64`、无 `i64 as f32`、无软浮点、无隐式 panic。

use contracts::motor::config_hw as hw;
use contracts::ShadowCandidate;

use crate::motor::config_policy as policy;
use crate::motor::service_math::sqrt_f32;

/// 单位阵，行主序，用于 Jacobi 特征向量累积。
const IDENTITY_3X3: [f32; 9] = [
    1.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, //
    0.0, 0.0, 1.0,
];

/// 单拍 TLS 标定输入：原始码与采样窗口的有效性标志。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TlsSampleInput {
    /// 三相 12 bit 原始码，顺序 A/B/C。
    pub code: [u16; 3],
    /// 本拍三相都处于低边采样窗口；`false` 即 2-of-3 重建，必须拒绝。
    pub window_all_three: bool,
    /// 本拍由 host 复放重建，不是实板原始帧。
    pub reconstructed: bool,
    /// 占空比贴轨，低边采样窗口不足。
    pub rail_clip: bool,
}

/// TLS 标定闸门的当前结论。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TlsGateStatus {
    /// 正在攒当前 256 拍窗口。
    Warmup,
    /// 有效样本不足或二阶主子空间不足，窗口作废。
    InsufficientPe,
    /// KCL 残差超限，窗口按故障分离丢弃。
    FaultSeparated,
    /// 越出物理箱、超过单窗跳变门或累计漂移预算，窗口不发布。
    RateLimited,
    /// holdout 或连续一致性检查拒绝候选。
    HoldoutRejected,
    /// 窗口一致但还没攒够 5 个连续窗口。
    ConsistentPending,
    /// 五层闸门全过，已产出候选。
    Ready,
}

/// 可信相对增益标定面。单写者：只由标定任务推进。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TlsGainGate {
    // 当前窗口的 `i64` 累加器。
    n: u32,
    // 当前窗口已推进的 ISR 拍数（含失窗拍），窗口完成时换算真实 elapsed。
    window_ticks: u32,
    sum: [i64; 3],
    sxx: [i64; 6],
    // 单拍准入用的上一有效码；只在连续有效样本间比较斜率。
    prev_code: [u16; 3],
    have_prev: bool,
    // 窗口级 KCL 故障统计。
    kcl_abs: i64,
    d_abs: i64,
    fault_seen: bool,
    // 最近 5 个有效窗口估计，最新在前。
    ring: [[f32; 3]; 5],
    ring_len: u8,
    // 连续“不适合标定”的单拍（2-of-3 重建/替身帧）计数。
    skip_run: u16,
    // 连续单拍共模冲激计数（>= 2 拍立刻按持续故障判 FaultSeparated）。
    impulse_run: u8,
    // 当前 256 拍窗口内已跳过的孤立冲激总数（超预算按异常噪声判 FaultSeparated）。
    window_impulses: u8,
    // 上一次已发布的加权增益，用于限速跟踪。
    tracked: Option<[f32; 3]>,
    // 首次冷启动 `Ready` 时锁定的锚点；跟踪更新绝不滑动它，只有 `reset()` 清空。
    anchor: Option<[f32; 3]>,
    // 权威 C0 上电零位；发布候选原样携带，绝不回退到 2048。
    boot_offset: [f32; 3],
    // 上电零位的整数码（四舍五入），逐拍中心化只用它；热路径里没有 `f32` 零位。
    boot_offset_code: [i64; 3],
    // 最近一次完整窗口的 TLS 估计，仅供遥测与测试。
    last_estimate: Option<[f32; 3]>,
    // 最近一次产出的候选；故障时清空，避免下游看到陈旧值。
    candidate: Option<ShadowCandidate>,
    status: TlsGateStatus,
}

impl TlsGainGate {
    /// 纯构造：累加器清零、无跟踪增益、状态为 [`TlsGateStatus::Warmup`]。
    ///
    /// 发布零位默认 [`hw::ADC_MIDSCALE_CODE`]。实板组合根必须用
    /// [`Self::new_with_offset`] 传入 C0 实测 `boot_offset`，否则发布候选会把
    /// 上电零位抹回中点。
    pub const fn new() -> Self {
        Self::new_with_offset([hw::ADC_MIDSCALE_CODE; 3])
    }

    /// 带上电零位构造；`boot_offset` 会原样进入每个 `ShadowCandidate.offset_lsb`。
    pub const fn new_with_offset(boot_offset: [f32; 3]) -> Self {
        Self {
            n: 0,
            window_ticks: 0,
            sum: [0; 3],
            sxx: [0; 6],
            prev_code: [0; 3],
            have_prev: false,
            kcl_abs: 0,
            d_abs: 0,
            fault_seen: false,
            ring: [[0.0; 3]; 5],
            ring_len: 0,
            skip_run: 0,
            impulse_run: 0,
            window_impulses: 0,
            tracked: None,
            anchor: None,
            boot_offset,
            boot_offset_code: [
                round_offset_code(boot_offset[0]),
                round_offset_code(boot_offset[1]),
                round_offset_code(boot_offset[2]),
            ],
            last_estimate: None,
            candidate: None,
            status: TlsGateStatus::Warmup,
        }
    }

    /// 更新权威上电零位（重新上电/重新 `rearm` 后）。
    pub fn set_boot_offset(&mut self, boot_offset: [f32; 3]) {
        self.boot_offset = boot_offset;
        self.boot_offset_code = [
            round_offset_code(boot_offset[0]),
            round_offset_code(boot_offset[1]),
            round_offset_code(boot_offset[2]),
        ];
    }

    /// 当前携带的上电零位。
    pub const fn boot_offset(&self) -> [f32; 3] {
        self.boot_offset
    }

    /// 最近一次闸门结论。
    pub fn status(&self) -> TlsGateStatus {
        self.status
    }

    /// 最近一次产出的候选；没有通过五层闸门的窗口时为 `None`。
    pub fn candidate(&self) -> Option<ShadowCandidate> {
        self.candidate
    }

    /// 首次冷启动 `Ready` 时锁定的累计漂移锚点；仅在 `reset()` 时清除。
    pub fn anchor(&self) -> Option<[f32; 3]> {
        self.anchor
    }

    /// 最近一次完整窗口的 TLS 估计，单位相对增益（`sum = 3`）。
    pub fn last_estimate(&self) -> Option<[f32; 3]> {
        self.last_estimate
    }

    /// 清空全部状态（换模式或显式重启标定）；保留权威上电零位。
    pub fn reset(&mut self) {
        let boot_offset = self.boot_offset;
        *self = Self::new_with_offset(boot_offset);
    }

    /// 推进一拍；窗口满 256 拍时执行 L2–L5 并返回结论。
    ///
    /// 非故障失窗（2-of-3 重建/替身帧）只跳过该拍；物理故障（贴轨、码瞬移、单拍
    /// KCL 越限）清当前窗、5 窗一致环与候选。上一份**已发布**标定不受影响：
    /// `CalibrationBank` 只有 `Ready` 才写。
    pub fn step(&mut self, sample: TlsSampleInput) -> TlsGateStatus {
        self.window_ticks = self.window_ticks.saturating_add(1);
        if sample.rail_clip {
            return self.fault_sample();
        }
        if !sample.window_all_three || sample.reconstructed {
            return self.skip_sample();
        }

        let [ca, cb, cc] = sample.code;
        let code = [ca, cb, cc];
        let rail_ok = code
            .iter()
            .all(|c| (policy::TLS_RAIL_LOW_CODE..=policy::TLS_RAIL_HIGH_CODE).contains(c));
        if !rail_ok {
            return self.fault_sample();
        }

        // 进 256 拍散度矩阵累加前的单拍共模 / KCL 离群点过滤：
        // 1) 首拍无前值时，拦截明显单拍 KCL 尖峰（|r| > 40 LSB 且占比 > 20%）；
        // 2) 有前值时，拦截三相同号共模齐跳（> ±6 LSB）或单拍 KCL 突跳（|Δr| > 24 LSB）。
        // 孤立 1 拍跳过并冻结 prev_code，不污染 sxx、不清 5 窗环；
        // 连续 >= 2 拍则按真实阶跃/故障放行给累加器与后续闸门（三相同号持续共模或单窗超 6 拍直接判 FaultSeparated）。
        let [o0, o1, o2] = self.boot_offset_code;
        let d0 = i64::from(ca) - o0;
        let d1 = i64::from(cb) - o1;
        let d2 = i64::from(cc) - o2;
        let r_abs = (d0 + d1 + d2).abs();
        let d_sum = d0.abs() + d1.abs() + d2.abs();
        if self.have_prev {
            let jumped = code.iter().zip(self.prev_code.iter()).any(|(cur, prev)| {
                let delta = i32::from(*cur) - i32::from(*prev);
                delta.unsigned_abs() > u32::from(policy::TLS_MAX_STEP_CODE)
            });
            if jumped {
                return self.fault_sample();
            }
            let da = i32::from(ca) - i32::from(self.prev_code[0]);
            let db = i32::from(cb) - i32::from(self.prev_code[1]);
            let dc = i32::from(cc) - i32::from(self.prev_code[2]);
            let dr = da + db + dc;
            let pos_hi = u8::from(da > 6) + u8::from(db > 6) + u8::from(dc > 6);
            let neg_hi = u8::from(da < -6) + u8::from(db < -6) + u8::from(dc < -6);
            let same_sign_cm = pos_hi == 3 || neg_hi == 3;
            let kcl_outlier = (dr > 24 && pos_hi >= 2 && da > -8 && db > -8 && dc > -8)
                || (dr < -24 && neg_hi >= 2 && da < 8 && db < 8 && dc < 8);
            if same_sign_cm || kcl_outlier {
                if let Some(status) = self.handle_outlier(same_sign_cm || kcl_outlier) {
                    return status;
                }
            }
        } else if r_abs > 40 && r_abs * 5 > d_sum {
            if let Some(status) = self.handle_outlier(false) {
                return status;
            }
        }
        self.prev_code = code;
        self.have_prev = true;
        self.skip_run = 0;
        self.impulse_run = 0;

        self.accumulate(code);
        if self.n < policy::TLS_WINDOW_SAMPLES {
            self.status = TlsGateStatus::Warmup;
            return self.status;
        }
        self.finish_window()
    }

    // 单拍不适合标定：跳过但不累加；连续跳过超限才丢当前累积窗（保留 5 窗环）。
    fn skip_sample(&mut self) -> TlsGateStatus {
        self.have_prev = false;
        self.skip_run = self.skip_run.saturating_add(1);
        if self.skip_run > policy::INVALID_SAMPLE_LIMIT {
            self.reset_window();
        }
        self.status = TlsGateStatus::InsufficientPe;
        self.status
    }

    // 单拍离群点处理：
    // - 孤立 1 拍且本窗累计 <= 6 拍：返回 Some(Warmup) 跳过当拍并保持 prev_code；
    // - 连续 >= 2 拍的三相同号共模或单窗超 6 拍：立刻清环报 FaultSeparated；
    // - 连续 >= 2 拍的非同号 KCL 跳变（如单相增益阶跃）：返回 None 放行进窗口，由窗口级
    //   KCL/限速闸门精确判别 FaultSeparated vs RateLimited。
    fn handle_outlier(&mut self, same_sign_cm: bool) -> Option<TlsGateStatus> {
        self.impulse_run = self.impulse_run.saturating_add(1);
        self.window_impulses = self.window_impulses.saturating_add(1);
        if self.window_impulses > 6 || (same_sign_cm && self.impulse_run >= 2) {
            return Some(self.fault_sample());
        }
        if self.impulse_run >= 2 {
            return None;
        }
        self.status = TlsGateStatus::Warmup;
        Some(self.status)
    }

    // 物理故障/异动：严格清零当前窗、5 窗一致环与候选。
    fn fault_sample(&mut self) -> TlsGateStatus {
        self.reset_window();
        self.have_prev = false;
        self.skip_run = 0;
        self.impulse_run = 0;
        self.ring_len = 0;
        self.candidate = None;
        self.status = TlsGateStatus::FaultSeparated;
        self.status
    }

    fn reset_window(&mut self) {
        self.n = 0;
        self.window_ticks = 0;
        self.sum = [0; 3];
        self.sxx = [0; 6];
        self.kcl_abs = 0;
        self.d_abs = 0;
        self.fault_seen = false;
        self.skip_run = 0;
        self.impulse_run = 0;
        self.window_impulses = 0;
    }

    fn accumulate(&mut self, code: [u16; 3]) {
        let [ca, cb, cc] = code;
        let [o0, o1, o2] = self.boot_offset_code;
        let d0 = i64::from(ca) - o0;
        let d1 = i64::from(cb) - o1;
        let d2 = i64::from(cc) - o2;

        let [s0, s1, s2] = self.sum;
        self.sum = [s0 + d0, s1 + d1, s2 + d2];

        let [m00, m01, m02, m11, m12, m22] = self.sxx;
        self.sxx = [
            m00 + d0 * d0,
            m01 + d0 * d1,
            m02 + d0 * d2,
            m11 + d1 * d1,
            m12 + d1 * d2,
            m22 + d2 * d2,
        ];

        let r = d0 + d1 + d2;
        self.kcl_abs += r.abs();
        self.d_abs += d0.abs() + d1.abs() + d2.abs();
        let residual_a = i64_to_f32(r) * hw::SOX_AMPS_PER_LSB;
        if residual_a.abs() > policy::TLS_RESIDUAL_FAULT_A {
            self.fault_seen = true;
        }

        self.n += 1;
    }

    fn finish_window(&mut self) -> TlsGateStatus {
        if self.fault_seen {
            return self.finish_reject(TlsGateStatus::FaultSeparated);
        }
        if !self.kcl_rho_ok() {
            return self.finish_reject(TlsGateStatus::FaultSeparated);
        }

        let n = self.n;
        let [s0, s1, s2] = self.sum;
        let [m00, m01, m02, m11, m12, m22] = self.sxx;
        let ni = i64::from(n);

        // 中心化散度 `C_ij = N·Σij − Σi·Σj`，仍在 `i64` 内，避免 f32 抵消误差。
        let c00 = ni * m00 - s0 * s0;
        let c01 = ni * m01 - s0 * s1;
        let c02 = ni * m02 - s0 * s2;
        let c11 = ni * m11 - s1 * s1;
        let c12 = ni * m12 - s1 * s2;
        let c22 = ni * m22 - s2 * s2;

        let inv_n = 1.0 / n as f32;
        let scale = hw::SOX_AMPS_PER_LSB * hw::SOX_AMPS_PER_LSB * inv_n * inv_n;
        let cov00 = i64_to_f32(c00) * scale;
        let cov01 = i64_to_f32(c01) * scale;
        let cov02 = i64_to_f32(c02) * scale;
        let cov11 = i64_to_f32(c11) * scale;
        let cov12 = i64_to_f32(c12) * scale;
        let cov22 = i64_to_f32(c22) * scale;
        let cov = [
            cov00, cov01, cov02, cov01, cov11, cov12, cov02, cov12, cov22,
        ];

        let (lam, vecs) = sym_eigen(cov);
        if !self.pass_pe(lam) {
            return self.finish_reject(TlsGateStatus::InsufficientPe);
        }

        let Some(null) = null_vector(cov, lam, vecs) else {
            return self.finish_reject(TlsGateStatus::InsufficientPe);
        };
        let Some(c) = correction_from_null(null) else {
            return self.finish_reject(TlsGateStatus::InsufficientPe);
        };

        let box_ok = c
            .iter()
            .all(|value| (policy::TLS_GAIN_MIN..=policy::TLS_GAIN_MAX).contains(value));
        if !box_ok {
            return self.finish_rate_limited();
        }
        self.last_estimate = Some(c);

        self.push_ring(c);
        if self.ring_len < policy::TLS_CONSISTENT_WINDOWS {
            return self.finish_keep(TlsGateStatus::ConsistentPending);
        }
        if !self.consistent() {
            self.ring_len = 0;
            return self.finish_keep(TlsGateStatus::HoldoutRejected);
        }

        let target = self.ring_mean();
        if !self.holdout_ok(cov, target) {
            return self.finish_keep(TlsGateStatus::HoldoutRejected);
        }
        let step = policy::TLS_MAX_RATE_PER_S * self.window_ticks as f32 * policy::TLS_TICK_DT_S;
        let step = if step > policy::TLS_MAX_JUMP_GAIN {
            policy::TLS_MAX_JUMP_GAIN
        } else {
            step
        };
        let Some(candidate_gain) = self.track(target, step) else {
            return self.finish_rate_limited();
        };

        self.tracked = Some(candidate_gain);
        if self.anchor.is_none() {
            self.anchor = Some(candidate_gain);
        }
        self.candidate = Some(ShadowCandidate {
            gain: candidate_gain,
            offset_lsb: self.boot_offset,
        });
        self.reset_window();
        self.status = TlsGateStatus::Ready;
        self.status
    }

    // L4：窗口级 KCL 残差占比。整数比较，绝不把 `i64` 直接转 f32。
    fn kcl_rho_ok(&self) -> bool {
        if self.d_abs <= 0 {
            return true;
        }
        let rho = i64_to_f32(self.kcl_abs) / i64_to_f32(self.d_abs);
        rho <= policy::TLS_RHO_FAULT_MAX
    }

    // holdout：`Q(c) ≤ Q(reference)`，冷启动再要求 `R²` 倍降幅。
    //
    // 冷启动基线 `[1,1,1]`：`Q(c)·TLS_HOLDOUT_REDUCTION_MIN² ≤ Q([1,1,1])`；
    // 已激活基线 `tracked`：`Q(c) ≤ Q(tracked)`。
    fn holdout_ok(&self, cov: [f32; 9], c: [f32; 3]) -> bool {
        let (reference, reduction) = match self.tracked {
            None => (
                [1.0; 3],
                policy::TLS_HOLDOUT_REDUCTION_MIN * policy::TLS_HOLDOUT_REDUCTION_MIN,
            ),
            Some(tracked) => (tracked, 1.0),
        };
        let q_ref = normalized_quadratic(cov, reference);
        let q_c = normalized_quadratic(cov, c);
        q_c >= 0.0
            && q_ref > 0.0
            && q_c.is_finite()
            && q_ref.is_finite()
            && q_c * reduction <= q_ref
    }

    // L2：二阶主子空间与噪声底。
    fn pass_pe(&self, lam: [f32; 3]) -> bool {
        let lam1 = lam[0];
        if !lam1.is_finite() || lam1 < policy::TLS_PE_LAM1_MIN_A2 {
            return false;
        }
        let ratio2 = lam[1] / lam1;
        if !ratio2.is_finite() || ratio2 < policy::TLS_PE_RATIO_MIN {
            return false;
        }
        let lam3 = if lam[2] > 0.0 { lam[2] } else { 0.0 };
        let ratio3 = lam3 / lam1;
        ratio3.is_finite() && ratio3 < policy::TLS_PE_LAM3_RATIO_MAX
    }

    // L3：突变拒收 + 限速步进 + 累计漂移预算。
    //
    // 与 `tracked` 偏差超过 `TLS_MAX_JUMP_GAIN` 整窗拒收；否则按真实 elapsed
    // 对应的 `step` 步进。相对冷启动锚点的累计漂移超过
    // `TLS_MAX_CUMULATIVE_DRIFT` 即冻结在 `RateLimited`。
    fn track(&self, target: [f32; 3], step: f32) -> Option<[f32; 3]> {
        let next = match self.tracked {
            None => target,
            Some(prev) => {
                let jump = target
                    .iter()
                    .zip(prev.iter())
                    .any(|(t, p)| (t - p).abs() > policy::TLS_MAX_JUMP_GAIN);
                if jump {
                    return None;
                }
                slew_toward(prev, target, step)
            }
        };
        let Some(anchor) = self.anchor else {
            return Some(next);
        };
        let over_budget = next
            .iter()
            .zip(anchor.iter())
            .any(|(n, a)| (n - a).abs() > policy::TLS_MAX_CUMULATIVE_DRIFT);
        if over_budget {
            return None;
        }
        Some(next)
    }

    fn finish_reject(&mut self, status: TlsGateStatus) -> TlsGateStatus {
        self.reset_window();
        self.ring_len = 0;
        if status == TlsGateStatus::FaultSeparated {
            self.candidate = None;
        }
        self.status = status;
        self.status
    }

    fn finish_keep(&mut self, status: TlsGateStatus) -> TlsGateStatus {
        self.reset_window();
        self.status = status;
        self.status
    }

    // 速率/漂移冻结：只清当前窗口，**保留 5 窗一致环与候选**。这样下一窗仍能
    // 立即重判并持续报 `RateLimited`，而不是在“攒 5 窗 → 再拒”之间反复跳成
    // `ConsistentPending`；`tracked` 不动，故障不会被继续吸收。
    fn finish_rate_limited(&mut self) -> TlsGateStatus {
        self.reset_window();
        self.status = TlsGateStatus::RateLimited;
        self.status
    }

    fn push_ring(&mut self, c: [f32; 3]) {
        let mut next = [[0.0f32; 3]; 5];
        next[0] = c;
        for (dst, src) in next.iter_mut().skip(1).zip(self.ring.iter()) {
            *dst = *src;
        }
        self.ring = next;
        if self.ring_len < policy::TLS_CONSISTENT_WINDOWS {
            self.ring_len += 1;
        }
    }

    fn consistent(&self) -> bool {
        let n = usize::from(self.ring_len);
        if n < 2 {
            return true;
        }
        for (i, a) in self.ring.iter().take(n).enumerate() {
            for b in self.ring.iter().skip(i + 1).take(n - i - 1) {
                for (x, y) in a.iter().zip(b.iter()) {
                    if (x - y).abs() >= policy::TLS_CONSISTENT_DIFF_MAX {
                        return false;
                    }
                }
            }
        }
        true
    }

    fn ring_mean(&self) -> [f32; 3] {
        let n = usize::from(self.ring_len);
        let mut acc = [0.0f32; 3];
        for a in self.ring.iter().take(n) {
            for (sum, value) in acc.iter_mut().zip(a.iter()) {
                *sum += *value;
            }
        }
        let inv = 1.0 / (n as u32) as f32;
        for sum in acc.iter_mut() {
            *sum *= inv;
        }
        acc
    }
}

impl Default for TlsGainGate {
    fn default() -> Self {
        Self::new()
    }
}

// 零位 `f32` → 整数码的四舍五入（远离 0）。先到 `i32` 走硬件 `vcvt.s32.f32`，
// 再符号扩展为 `i64`，避免 `__aeabi_f2lz`。
const fn round_offset_code(value: f32) -> i64 {
    let rounded = if value >= 0.0 {
        value + 0.5
    } else {
        value - 0.5
    };
    (rounded as i32) as i64
}

// `i64` 转 `f32`：拆成两个 `i32` 半字，只用硬件 `vcvt.f32.s32`，
// 不触发 `__aeabi_l2f`（目标码审计禁用）。
fn i64_to_f32(value: i64) -> f32 {
    let hi = (value >> 20) as i32;
    let lo = (value - (i64::from(hi) << 20)) as i32;
    (hi as f32) * 1_048_576.0 + (lo as f32)
}

fn norm_sq(v: [f32; 3]) -> f32 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

// 3×3 对称矩阵的 3 轮循环 Jacobi：同时给出特征值与特征向量列。
fn sym_eigen(cov: [f32; 9]) -> ([f32; 3], [[f32; 3]; 3]) {
    let mut a = cov;
    let mut v = IDENTITY_3X3;
    for _ in 0..3 {
        jacobi_rotate01(&mut a, &mut v);
        jacobi_rotate02(&mut a, &mut v);
        jacobi_rotate12(&mut a, &mut v);
    }

    let mut lam = [a[0], a[4], a[8]];
    let mut vecs = [[v[0], v[3], v[6]], [v[1], v[4], v[7]], [v[2], v[5], v[8]]];
    if lam[1] > lam[0] {
        lam.swap(0, 1);
        vecs.swap(0, 1);
    }
    if lam[2] > lam[1] {
        lam.swap(1, 2);
        vecs.swap(1, 2);
    }
    if lam[1] > lam[0] {
        lam.swap(0, 1);
        vecs.swap(0, 1);
    }
    (lam, vecs)
}

// 单次 Jacobi 旋转的公共部分：`t = sign(θ)/(|θ|+√(θ²+1))`。
fn jacobi_angle(app: f32, aqq: f32, apq: f32) -> Option<(f32, f32, f32)> {
    let scale = app.abs() + aqq.abs() + 1.0;
    if !apq.is_finite() || apq.abs() <= f32::EPSILON * scale {
        return None;
    }
    let theta = (aqq - app) / (2.0 * apq);
    let mag = theta.abs() + sqrt_f32(theta * theta + 1.0);
    let mut t = 1.0 / mag;
    if theta < 0.0 {
        t = -t;
    }
    let c = 1.0 / sqrt_f32(1.0 + t * t);
    Some((c, t * c, t))
}

fn jacobi_rotate01(a: &mut [f32; 9], v: &mut [f32; 9]) {
    let Some((c, s, t)) = jacobi_angle(a[0], a[4], a[1]) else {
        return;
    };
    let apq = a[1];
    let a20 = a[6];
    let a21 = a[7];
    a[6] = c * a20 - s * a21;
    a[2] = a[6];
    a[7] = s * a20 + c * a21;
    a[5] = a[7];
    a[0] -= t * apq;
    a[4] += t * apq;
    a[1] = 0.0;
    a[3] = 0.0;

    let v00 = v[0];
    let v01 = v[1];
    v[0] = c * v00 - s * v01;
    v[1] = s * v00 + c * v01;
    let v10 = v[3];
    let v11 = v[4];
    v[3] = c * v10 - s * v11;
    v[4] = s * v10 + c * v11;
    let v20 = v[6];
    let v21 = v[7];
    v[6] = c * v20 - s * v21;
    v[7] = s * v20 + c * v21;
}

fn jacobi_rotate02(a: &mut [f32; 9], v: &mut [f32; 9]) {
    let Some((c, s, t)) = jacobi_angle(a[0], a[8], a[2]) else {
        return;
    };
    let apq = a[2];
    let a10 = a[3];
    let a12 = a[5];
    a[3] = c * a10 - s * a12;
    a[1] = a[3];
    a[5] = s * a10 + c * a12;
    a[7] = a[5];
    a[0] -= t * apq;
    a[8] += t * apq;
    a[2] = 0.0;
    a[6] = 0.0;

    let v00 = v[0];
    let v02 = v[2];
    v[0] = c * v00 - s * v02;
    v[2] = s * v00 + c * v02;
    let v10 = v[3];
    let v12 = v[5];
    v[3] = c * v10 - s * v12;
    v[5] = s * v10 + c * v12;
    let v20 = v[6];
    let v22 = v[8];
    v[6] = c * v20 - s * v22;
    v[8] = s * v20 + c * v22;
}

fn jacobi_rotate12(a: &mut [f32; 9], v: &mut [f32; 9]) {
    let Some((c, s, t)) = jacobi_angle(a[4], a[8], a[5]) else {
        return;
    };
    let apq = a[5];
    let a01 = a[1];
    let a02 = a[2];
    a[1] = c * a01 - s * a02;
    a[3] = a[1];
    a[2] = s * a01 + c * a02;
    a[6] = a[2];
    a[4] -= t * apq;
    a[8] += t * apq;
    a[5] = 0.0;
    a[7] = 0.0;

    let v01 = v[1];
    let v02 = v[2];
    v[1] = c * v01 - s * v02;
    v[2] = s * v01 + c * v02;
    let v11 = v[4];
    let v12 = v[5];
    v[4] = c * v11 - s * v12;
    v[5] = s * v11 + c * v12;
    let v21 = v[7];
    let v22 = v[8];
    v[7] = c * v21 - s * v22;
    v[8] = s * v21 + c * v22;
}

// 用 `adj(C − λ3·I)` 的列向量取零空间；弱秩/小范数时回退到 Jacobi 的 λ3 特征向量。
fn null_vector(cov: [f32; 9], lam: [f32; 3], vecs: [[f32; 3]; 3]) -> Option<[f32; 3]> {
    let l3 = if lam[2] > 0.0 { lam[2] } else { 0.0 };
    let m00 = cov[0] - l3;
    let m01 = cov[1];
    let m02 = cov[2];
    let m11 = cov[4] - l3;
    let m12 = cov[5];
    let m22 = cov[8] - l3;

    let col0 = [
        m11 * m22 - m12 * m12,
        m02 * m12 - m01 * m22,
        m01 * m12 - m11 * m02,
    ];
    let col1 = [
        m02 * m12 - m01 * m22,
        m00 * m22 - m02 * m02,
        m01 * m02 - m00 * m12,
    ];
    let col2 = [
        m01 * m12 - m11 * m02,
        m01 * m02 - m00 * m12,
        m00 * m11 - m01 * m01,
    ];

    let n0 = norm_sq(col0);
    let n1 = norm_sq(col1);
    let n2 = norm_sq(col2);
    let (chosen, chosen_norm) = if n0 >= n1 && n0 >= n2 {
        (col0, n0)
    } else if n1 >= n2 {
        (col1, n1)
    } else {
        (col2, n2)
    };

    let (mut v, mut norm) = (chosen, chosen_norm);
    if !(norm > 1.0e-16 && norm.is_finite()) {
        v = vecs[2];
        norm = norm_sq(v);
        if !(norm > 0.0 && norm.is_finite()) {
            return None;
        }
    }
    let inv = 1.0 / sqrt_f32(norm);
    Some([v[0] * inv, v[1] * inv, v[2] * inv])
}

// 零空间向量 → 校正因子 `c ∝ 1/S`：符号归正后按 `Σ c = 3` 归一化。
//
// `C = G·C_i·G` 的零空间向量满足 `G·v ∝ [1,1,1]`，故 `v ∝ G⁻¹·[1,1,1] ∝ 1/S`；
// 发布值取 `v` 的方向，即乘在标称灵敏度上的校正因子。共模尺度不可观测，
// `Σ c = 3` 固定规范。
fn correction_from_null(v: [f32; 3]) -> Option<[f32; 3]> {
    let mut oriented = v;
    if v[0] + v[1] + v[2] < 0.0 {
        oriented = [-v[0], -v[1], -v[2]];
    }
    if !oriented.iter().all(|x| *x > 1.0e-6) {
        return None;
    }
    let sum = oriented[0] + oriented[1] + oriented[2];
    if !sum.is_finite() || sum <= 0.0 {
        return None;
    }
    let c = [
        3.0 * oriented[0] / sum,
        3.0 * oriented[1] / sum,
        3.0 * oriented[2] / sum,
    ];
    if c.iter().all(|x| x.is_finite()) {
        Some(c)
    } else {
        None
    }
}

// 逐相限幅步进后重新归一化到 `Σ c = 3`。
//
// 独立限幅可能破坏零和，最多引入约 128 ppm 的尺度偏差；重新归一化把它消掉，
// 且不改变“单窗最大移动 ≤ step”的安全语义。
fn slew_toward(prev: [f32; 3], target: [f32; 3], step: f32) -> [f32; 3] {
    let mut next = [0.0f32; 3];
    let mut sum = 0.0f32;
    for ((dst, p), t) in next.iter_mut().zip(prev.iter()).zip(target.iter()) {
        let delta = t - p;
        let bounded = if delta > step {
            step
        } else if delta < -step {
            -step
        } else {
            delta
        };
        *dst = p + bounded;
        sum += *dst;
    }
    if !(sum > 0.0 && sum.is_finite()) {
        return prev;
    }
    let scale = 3.0 / sum;
    [next[0] * scale, next[1] * scale, next[2] * scale]
}

// 按 `‖v‖₂² = 3` 归一化的 KCL 残差方差：`Q(v) = 3·vᵀCv / ‖v‖₂²`。
fn normalized_quadratic(cov: [f32; 9], v: [f32; 3]) -> f32 {
    let norm_sq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if norm_sq > 0.0 && norm_sq.is_finite() {
        3.0 * quadratic(cov, v) / norm_sq
    } else {
        0.0
    }
}

// 二次型 `vᵀ·cov·v`：KCL 残差在方向 `v` 上的方差。
fn quadratic(cov: [f32; 9], v: [f32; 3]) -> f32 {
    let r0 = v[0] * cov[0] + v[1] * cov[3] + v[2] * cov[6];
    let r1 = v[0] * cov[1] + v[1] * cov[4] + v[2] * cov[7];
    let r2 = v[0] * cov[2] + v[1] * cov[5] + v[2] * cov[8];
    v[0] * r0 + v[1] * r1 + v[2] * r2
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::chain_sense::{currents, SenseParams};

    const MID: f32 = hw::ADC_MIDSCALE_CODE;

    // 真实灵敏度 → 期望校正因子 `c ∝ 1/S`，`Σ c = 3`（与发布口径一致）。
    fn correction_truth(gains: [f32; 3]) -> [f32; 3] {
        let inv = [1.0 / gains[0], 1.0 / gains[1], 1.0 / gains[2]];
        let sum = inv[0] + inv[1] + inv[2];
        [3.0 * inv[0] / sum, 3.0 * inv[1] / sum, 3.0 * inv[2] / sum]
    }

    struct Lcg(u32);

    impl Lcg {
        fn next(&mut self) -> f32 {
            self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let unit = (self.0 >> 8) as f32 / 16_777_216.0;
            unit * 2.0 - 1.0
        }
    }

    struct Rig {
        theta: f32,
        step: f32,
        amps: f32,
        gain: [f32; 3],
        offset: [f32; 3],
        noise_rms: f32,
        lcg: Lcg,
    }

    impl Rig {
        fn new(gain: [f32; 3], offset: [f32; 3], amps: f32, noise_rms: f32) -> Self {
            let cycles = 2.0;
            Self {
                theta: 0.0,
                step: 2.0 * core::f32::consts::PI * cycles / policy::TLS_WINDOW_SAMPLES as f32,
                amps,
                gain,
                offset,
                noise_rms,
                // 固定种子把单窗偏差钉在约 254 ppm、5 窗均值约 59 ppm，
                // 测试的是统计契约而不是某一次随机抽样。
                lcg: Lcg(4),
            }
        }

        fn sample(&mut self) -> TlsSampleInput {
            let phase = [
                self.theta,
                self.theta - 2.0 * core::f32::consts::PI / 3.0,
                self.theta + 2.0 * core::f32::consts::PI / 3.0,
            ];
            let noise_amp = self.noise_rms * 3.0_f32.sqrt();
            let mut code = [0u16; 3];
            let channels = code
                .iter_mut()
                .zip(self.gain.iter())
                .zip(self.offset.iter())
                .zip(phase.iter());
            for (((dst, gain), offset), phase) in channels {
                let amps = self.amps * phase.cos() + self.lcg.next() * noise_amp;
                let value = MID + *offset + *gain * amps / hw::SOX_AMPS_PER_LSB;
                *dst = value as u16;
            }
            self.theta += self.step;
            TlsSampleInput {
                code,
                window_all_three: true,
                reconstructed: false,
                rail_clip: false,
            }
        }
    }

    fn status_after_window(gate: &mut TlsGainGate, rig: &mut Rig) -> TlsGateStatus {
        let mut status = TlsGateStatus::Warmup;
        for _ in 0..policy::TLS_WINDOW_SAMPLES {
            status = gate.step(rig.sample());
        }
        status
    }

    // 绕过窗口闸门，把 `samples` 拍累加进同一份 `i64` 散度，再用生产端的
    // `sym_eigen`/`null_vector`/`correction_from_null` 求解，得到高 N 原始 TLS 估计。
    fn pooled_raw_estimate(rig: &mut Rig, samples: u32) -> Option<[f32; 3]> {
        let mut n = 0u32;
        let mut sum = [0i64; 3];
        let mut sxx = [0i64; 6];
        for _ in 0..samples {
            let [ca, cb, cc] = rig.sample().code;
            let d0 = i64::from(ca) - 2_048;
            let d1 = i64::from(cb) - 2_048;
            let d2 = i64::from(cc) - 2_048;

            let [s0, s1, s2] = sum;
            sum = [s0 + d0, s1 + d1, s2 + d2];

            let [m00, m01, m02, m11, m12, m22] = sxx;
            sxx = [
                m00 + d0 * d0,
                m01 + d0 * d1,
                m02 + d0 * d2,
                m11 + d1 * d1,
                m12 + d1 * d2,
                m22 + d2 * d2,
            ];
            n += 1;
        }

        let ni = i64::from(n);
        let [s0, s1, s2] = sum;
        let [m00, m01, m02, m11, m12, m22] = sxx;
        let c00 = ni * m00 - s0 * s0;
        let c01 = ni * m01 - s0 * s1;
        let c02 = ni * m02 - s0 * s2;
        let c11 = ni * m11 - s1 * s1;
        let c12 = ni * m12 - s1 * s2;
        let c22 = ni * m22 - s2 * s2;

        let inv_n = 1.0 / n as f32;
        let scale = hw::SOX_AMPS_PER_LSB * hw::SOX_AMPS_PER_LSB * inv_n * inv_n;
        let c = [
            i64_to_f32(c00) * scale,
            i64_to_f32(c01) * scale,
            i64_to_f32(c02) * scale,
            i64_to_f32(c01) * scale,
            i64_to_f32(c11) * scale,
            i64_to_f32(c12) * scale,
            i64_to_f32(c02) * scale,
            i64_to_f32(c12) * scale,
            i64_to_f32(c22) * scale,
        ];

        let (lam, vecs) = sym_eigen(c);
        let null = null_vector(c, lam, vecs)?;
        correction_from_null(null)
    }

    #[test]
    fn tls_converges_and_promotes_after_five_consistent_windows() {
        let gains = [1.03, 0.975, 1.0];
        let expected = correction_truth(gains);

        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [6.0, -4.0, 9.0], 2.0, 0.003);
        let mut statuses = [TlsGateStatus::Warmup; 5];
        let mut estimates = [[0.0f32; 3]; 5];
        for (status, estimate) in statuses.iter_mut().zip(estimates.iter_mut()) {
            *status = status_after_window(&mut gate, &mut rig);
            *estimate = match gate.last_estimate() {
                Some(estimate) => estimate,
                None => panic!("window produced no TLS estimate"),
            };
        }

        assert_eq!(statuses[0], TlsGateStatus::ConsistentPending);
        assert_eq!(statuses[1], TlsGateStatus::ConsistentPending);

        // 单个 256 拍窗口（12.8 ms）在 3 mA 噪声下的 Cramér-Rao 1σ 约 136 ppm，
        // 254 ppm 的实测偏差属 ~2σ 正常散布；500 ppm 只挡真实偏置，不挡噪声。
        for (got, want) in estimates[4].iter().zip(expected.iter()) {
            assert!(
                (got - want).abs() < 5.0e-4,
                "single window got {got} want {want}"
            );
        }

        // 前两个窗口取平均（512 拍 = 25.6 ms）把单窗方差压到 1/2。
        let mean_two = [
            0.5 * (estimates[0][0] + estimates[1][0]),
            0.5 * (estimates[0][1] + estimates[1][1]),
            0.5 * (estimates[0][2] + estimates[1][2]),
        ];
        for (got, want) in mean_two.iter().zip(expected.iter()) {
            assert!(
                (got - want).abs() < 1.5e-4,
                "two-window mean got {got} want {want}"
            );
        }

        assert_eq!(statuses[4], TlsGateStatus::Ready);
        let Some(candidate) = gate.candidate() else {
            panic!("five consistent windows did not emit a candidate");
        };
        for (got, want) in candidate.gain.iter().zip(expected.iter()) {
            assert!(
                (got - want).abs() < 1.0e-4,
                "promoted gain got {got} want {want}"
            );
        }
    }

    #[test]
    fn low_snr_window_is_frozen_by_pe_gate() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([1.03, 0.975, 1.0], [0.0; 3], 0.05, 0.003);
        for _ in 0..6 {
            let status = status_after_window(&mut gate, &mut rig);
            assert_eq!(status, TlsGateStatus::InsufficientPe);
        }
        assert!(gate.candidate().is_none());
        assert!(gate.last_estimate().is_none());
    }

    #[test]
    fn low_snr_raw_tls_stays_unbiased_while_gate_freezes() {
        let gains = [1.03, 0.975, 1.0];
        let expected = correction_truth(gains);

        // 高 N（64 窗 = 16384 拍）原始 TLS：误差应远小于 0.3 %，不出现 OLS
        // 的 errors-in-variables 衰减偏置。
        let mut rig = Rig::new(gains, [0.0; 3], 0.05, 0.003);
        let Some(estimate) = pooled_raw_estimate(&mut rig, policy::TLS_WINDOW_SAMPLES * 64) else {
            panic!("raw TLS solver produced no estimate");
        };
        for (got, want) in estimate.iter().zip(expected.iter()) {
            assert!((got - want).abs() < 3.0e-3, "raw TLS got {got} want {want}");
        }

        // 同一 0.05 A / 3 mA 输入下，闸门必须因二阶主子空间不足而冻结。
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [0.0; 3], 0.05, 0.003);
        for _ in 0..6 {
            assert_eq!(
                status_after_window(&mut gate, &mut rig),
                TlsGateStatus::InsufficientPe
            );
        }
        assert!(gate.candidate().is_none());
        assert!(gate.last_estimate().is_none());
    }

    #[test]
    fn reconstructed_and_rail_clipped_samples_are_rejected() {
        let mut reconstructed = TlsGainGate::new();
        let mut rig = Rig::new([1.0; 3], [0.0; 3], 2.0, 0.0);
        for _ in 0..policy::TLS_WINDOW_SAMPLES {
            let mut sample = rig.sample();
            sample.reconstructed = true;
            assert_eq!(reconstructed.step(sample), TlsGateStatus::InsufficientPe);
        }
        assert!(reconstructed.candidate().is_none());

        let mut clipped = TlsGainGate::new();
        let mut rig = Rig::new([1.0; 3], [0.0; 3], 2.0, 0.0);
        for _ in 0..policy::TLS_WINDOW_SAMPLES {
            let mut sample = rig.sample();
            sample.code = [2_050, 2_050, 4_050];
            assert_eq!(clipped.step(sample), TlsGateStatus::FaultSeparated);
        }
        assert!(clipped.candidate().is_none());
    }

    #[test]
    fn stalled_current_never_promotes() {
        let mut gate = TlsGainGate::new();
        let code = [2_492u16, 1_826, 1_826];
        let mut status = TlsGateStatus::Warmup;
        for _ in 0..policy::TLS_WINDOW_SAMPLES {
            status = gate.step(TlsSampleInput {
                code,
                window_all_three: true,
                reconstructed: false,
                rail_clip: false,
            });
        }
        assert_eq!(status, TlsGateStatus::InsufficientPe);
        assert!(gate.candidate().is_none());
    }

    #[test]
    fn sudden_minus_25_percent_fault_is_separated() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([1.0; 3], [0.0; 3], 2.0, 0.0);
        let mut status = TlsGateStatus::Warmup;
        for index in 0..policy::TLS_WINDOW_SAMPLES {
            if index == policy::TLS_WINDOW_SAMPLES / 2 {
                rig.gain = [0.75, 1.0, 1.0];
            }
            status = gate.step(rig.sample());
        }
        assert_eq!(status, TlsGateStatus::FaultSeparated);
        assert!(gate.candidate().is_none());
    }

    fn phase_currents(theta: f32, amps: f32) -> [f32; 3] {
        [
            amps * theta.cos(),
            amps * (theta - 2.0 * core::f32::consts::PI / 3.0).cos(),
            amps * (theta + 2.0 * core::f32::consts::PI / 3.0).cos(),
        ]
    }

    // 3 mA 噪声下列仍持续发布，候选保持在校正因子真值附近。
    #[test]
    fn three_ma_noise_keeps_publishing() {
        let gains = [1.05, 0.96, 0.99];
        let truth = correction_truth(gains);
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [3.0, -2.0, 5.0], 2.0, 0.003);

        let mut ready = 0_u32;
        let mut last = None;
        let mut statuses = [TlsGateStatus::Warmup; 26];
        for status in statuses.iter_mut() {
            *status = status_after_window(&mut gate, &mut rig);
            if *status == TlsGateStatus::Ready {
                ready += 1;
                last = gate.candidate();
            }
        }
        // 前 4 窗攒一致性环；holdout 只拒“不改善”的窗口，因此不会永久自锁。
        assert!(ready >= 10, "only {ready}/26 Ready: {statuses:?}");
        let Some(candidate) = last else {
            panic!("no candidate after stable noise run");
        };
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!((got - want).abs() < 1.0e-3, "got {got} want {want}");
        }
        assert_eq!(candidate.offset_lsb, [hw::ADC_MIDSCALE_CODE; 3]);
    }

    // 5 % 随机失窗只跳过该拍，不抹掉 5 窗环。
    #[test]
    fn random_dropout_still_promotes() {
        let gains = [1.05, 0.96, 0.99];
        let truth = correction_truth(gains);
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [0.0; 3], 2.0, 0.003);
        let mut roll = Lcg(17);

        let mut ticks = 0_u32;
        let mut ready_tick = None;
        while ticks < 3_000 && ready_tick.is_none() {
            let mut sample = rig.sample();
            let unit = (roll.next() + 1.0) * 0.5;
            if unit < 0.05 {
                sample.window_all_three = false;
            }
            if gate.step(sample) == TlsGateStatus::Ready {
                ready_tick = Some(ticks);
            }
            ticks += 1;
        }
        let Some(tick) = ready_tick else {
            panic!(
                "5 % dropout starved promotion for 3000 ticks (status {:?})",
                gate.status()
            );
        };
        // 5 个 256 有效拍窗口 + 5 % 丢弃 ≈ 1.35 k 拍；给 2× 余量。
        assert!(tick < 2_700, "promotion took {tick} ticks");
        let Some(candidate) = gate.candidate() else {
            panic!("Ready without candidate");
        };
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!((got - want).abs() < 1.0e-3, "got {got} want {want}");
        }
    }

    // −9.5 % 灵敏度阶跃超过单窗突变门，必须整窗拒收。
    #[test]
    fn nine_and_a_half_percent_step_is_rejected() {
        let gains = [1.05, 0.96, 0.99];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [0.0; 3], 2.0, 0.0);
        for _ in 0..6 {
            let _ = status_after_window(&mut gate, &mut rig);
        }
        let before = match gate.candidate() {
            Some(candidate) => candidate.gain,
            None => panic!("baseline did not promote"),
        };

        rig.gain = [gains[0] * 0.905, gains[1], gains[2]];
        let mut rate_limited = 0_u32;
        for _ in 0..25 {
            if status_after_window(&mut gate, &mut rig) == TlsGateStatus::RateLimited {
                rate_limited += 1;
            }
        }
        // 5 窗一致性环需要重建，每次凑满 5 窗后再被突变门拒收。
        assert!(rate_limited >= 3, "burst never hit the jump gate");
        let after = match gate.candidate() {
            Some(candidate) => candidate.gain,
            None => panic!("rate-limited window must keep the last candidate"),
        };
        for (old, new) in before.iter().zip(after.iter()) {
            assert!(
                (new - old).abs() < 5.0e-4,
                "fault was absorbed: {old} -> {new}"
            );
        }
    }

    // 1 %/s 缓漂（每窗 128 ppm）在限速步长上持续跟踪。
    #[test]
    fn one_percent_per_second_drift_is_tracked() {
        let gains = [1.02, 0.98, 1.0];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [0.0; 3], 2.0, 0.003);
        for _ in 0..6 {
            let _ = status_after_window(&mut gate, &mut rig);
        }

        let per_window = policy::TLS_MAX_RATE_PER_S * policy::TLS_WINDOW_DT_S;
        let mut ready = 0_u32;
        for _ in 0..30 {
            rig.gain[0] *= 1.0 + per_window;
            let st = status_after_window(&mut gate, &mut rig);
            if st == TlsGateStatus::Ready {
                ready += 1;
            }
        }
        // 稳态噪声窗口约半数不改善，被 `Q(c) ≤ Q(tracked)` 拒收；跟踪不停止。
        assert!(ready >= 20, "1 %/s drift stalled: {ready}/30 Ready");
        let truth = correction_truth(rig.gain);
        let Some(candidate) = gate.candidate() else {
            panic!("drift run lost the candidate");
        };
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!((got - want).abs() < 2.0e-3, "got {got} want {want}");
        }
    }

    // 对称板卡只有噪声，冷启动 holdout 的 9× 方差降幅无法满足：不锁锚点、不发布。
    #[test]
    fn cold_start_rejects_symmetric_board() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([1.0; 3], [0.0; 3], 2.0, 0.003);
        for _ in 0..30 {
            let _ = status_after_window(&mut gate, &mut rig);
        }
        assert!(gate.candidate().is_none(), "symmetric board promoted");
        assert!(gate.anchor().is_none(), "symmetric board locked an anchor");
    }

    // 归一化二次型比较：比基线更差的方向在冷启动与已激活态都必须拒收。
    #[test]
    fn holdout_rejects_worse_normalized_variance() {
        // `Q([1,1,1]) = 102`，`Q([0,0,1]) = 300`，`Q([1,0,0]) = 3`。
        let cov = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 100.0];
        let worse = [0.0, 0.0, 1.0];

        let mut gate = TlsGainGate::new();
        assert!(
            !gate.holdout_ok(cov, worse),
            "cold start accepted worse direction"
        );

        gate.tracked = Some([1.0, 0.0, 0.0]);
        assert!(
            !gate.holdout_ok(cov, worse),
            "tracked baseline accepted worse direction"
        );

        gate.tracked = Some([0.0, 0.0, 1.0]);
        assert!(
            gate.holdout_ok(cov, [1.0, 1.0, 1.0]),
            "normalized scale rejected a genuine improvement"
        );
    }

    // 每 `keep_every` 拍采一个有效样本，窗口真实跨度为 `keep_every · 256` 拍。
    fn window_with_stride(gate: &mut TlsGainGate, rig: &mut Rig, keep_every: u32) -> TlsGateStatus {
        let mut valid = 0_u32;
        let mut tick = 0_u32;
        let mut status = TlsGateStatus::Warmup;
        while valid < policy::TLS_WINDOW_SAMPLES {
            let mut sample = rig.sample();
            if tick.is_multiple_of(keep_every) {
                valid += 1;
            } else {
                sample.window_all_three = false;
            }
            status = gate.step(sample);
            tick += 1;
        }
        status
    }

    // 4× 拉窗（51.2 ms）叠加 0.5 %/s 漂移：步长必须按真实 elapsed 缩放，
    // 才能以物理速率跟踪且不触及 2 % 锚点预算。
    #[test]
    fn stretched_window_tracks_physical_drift_rate() {
        let gains = [1.02, 0.98, 1.0];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [0.0; 3], 2.0, 0.003);
        for _ in 0..6 {
            let _ = window_with_stride(&mut gate, &mut rig, 4);
        }
        assert!(gate.anchor().is_some(), "cold mismatch did not promote");

        let elapsed_s = policy::TLS_WINDOW_SAMPLES as f32 * 4.0 * policy::TLS_TICK_DT_S;
        let mut ready = 0_u32;
        for _ in 0..60 {
            rig.gain[0] *= 1.0 + 0.005 * elapsed_s;
            if window_with_stride(&mut gate, &mut rig, 4) == TlsGateStatus::Ready {
                ready += 1;
            }
        }
        assert!(ready >= 50, "stretched window stalled: {ready}/60 Ready");
        let truth = correction_truth(rig.gain);
        let Some(candidate) = gate.candidate() else {
            panic!("stretched drift run lost the candidate");
        };
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!((got - want).abs() < 2.0e-3, "got {got} want {want}");
        }
    }

    // 端到端：真实灵敏度失配 → TLS 候选 → `SenseParams::currents()`。
    // 校正后 KCL 残差必须落到噪声底，而不是被 1/gain 反向放大。
    #[test]
    fn correction_factor_reduces_end_to_end_kcl_residual() {
        let gains = [1.05, 0.96, 0.99];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(gains, [3.0, -2.0, 5.0], 2.0, 0.003);
        for _ in 0..6 {
            let _ = status_after_window(&mut gate, &mut rig);
        }
        let candidate = match gate.candidate() {
            Some(candidate) => candidate,
            None => panic!("nominal 2 A trace did not promote"),
        };

        let offset = [
            MID + rig.offset[0],
            MID + rig.offset[1],
            MID + rig.offset[2],
        ];
        let amps = rig.amps;
        let nominal = SenseParams {
            offset_code: offset,
            amps_per_count: hw::SOX_AMPS_PER_LSB,
            gain: [1.0; 3],
        };
        let corrected = SenseParams {
            offset_code: offset,
            amps_per_count: hw::SOX_AMPS_PER_LSB,
            gain: candidate.gain,
        };

        let mut samples = [([0u16; 3], [0.0f32; 3]); 1_024];
        for slot in samples.iter_mut() {
            let theta = rig.theta;
            *slot = (rig.sample().code, phase_currents(theta, amps));
        }

        let mut sum_sq_nominal = 0.0_f32;
        let mut sum_sq_corrected = 0.0_f32;
        let mut cross = 0.0_f32;
        let mut truth_sq = 0.0_f32;
        for (code, truth) in samples.iter() {
            let phase_nominal = currents(&nominal, *code);
            let phase_corrected = currents(&corrected, *code);
            let sum_nominal = phase_nominal.a_amps + phase_nominal.b_amps + phase_nominal.c_amps;
            let sum_corrected =
                phase_corrected.a_amps + phase_corrected.b_amps + phase_corrected.c_amps;
            sum_sq_nominal += sum_nominal * sum_nominal;
            sum_sq_corrected += sum_corrected * sum_corrected;
            for (value, target) in [
                phase_corrected.a_amps,
                phase_corrected.b_amps,
                phase_corrected.c_amps,
            ]
            .iter()
            .zip(truth.iter())
            {
                cross += *value * *target;
                truth_sq += *target * *target;
            }
        }

        // 共模尺度不可观测，用最小二乘比例 k 后比较真值残差。
        let scale = if truth_sq > 0.0 {
            cross / truth_sq
        } else {
            0.0
        };
        let mut error_sq = 0.0_f32;
        for (code, truth) in samples.iter() {
            let phase = currents(&corrected, *code);
            for (value, target) in [phase.a_amps, phase.b_amps, phase.c_amps]
                .iter()
                .zip(truth.iter())
            {
                let error = *value - scale * *target;
                error_sq += error * error;
            }
        }

        let inv = 1.0 / samples.len() as f32;
        let corrected_rms = sqrt_f32(sum_sq_corrected * inv);
        let nominal_rms = sqrt_f32(sum_sq_nominal * inv);
        let error_rms = sqrt_f32(error_sq * inv);
        assert!(
            corrected_rms < nominal_rms * 0.2,
            "corrected KCL rms {corrected_rms} not below 20 % of nominal {nominal_rms}"
        );
        assert!(error_rms < 0.01, "end-to-end error rms {error_rms} A");
    }

    // 实测零位偏离中点 62 LSB（三相和 +186 LSB ≈ 0.418 A）；中心化扣
    // `boot_offset` 后，健康板卡不得被 KCL 故障门分离。
    #[test]
    fn boot_offset_center_does_not_trip_kcl_fault() {
        let boot = [2_110.0_f32; 3];
        let mut gate = TlsGainGate::new_with_offset(boot);
        // Rig 以 ADC 中点为 0；offset = 62 让码中心正好落在实测零位 2110。
        let mut rig = Rig::new([1.03, 0.97, 1.0], [62.0; 3], 2.0, 0.003);

        let mut status = TlsGateStatus::Warmup;
        for _ in 0..6 {
            status = status_after_window(&mut gate, &mut rig);
        }
        assert_eq!(
            status,
            TlsGateStatus::Ready,
            "boot offset wrongly separated"
        );
        let Some(candidate) = gate.candidate() else {
            panic!("healthy board with boot_offset 2110 produced no candidate");
        };
        assert_eq!(candidate.offset_lsb, boot);
        let truth = correction_truth([1.03, 0.97, 1.0]);
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!((got - want).abs() < 2.0e-3, "gain {got} want {want}");
        }
    }

    // 冷态失配发布后，物理失配平滑回落到近对称；holdout 必须允许跟踪退回 [1,1,1]。
    // 冷热两端相距 1.6–1.7 %，落在 2 % 相对锚点的累计预算内。
    #[test]
    fn holdout_releases_stale_cold_gain() {
        let cold = [1.018, 0.982, 1.0];
        let warm = [1.002, 0.999, 0.999];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(cold, [0.0; 3], 2.0, 0.003);
        for _ in 0..6 {
            let _ = status_after_window(&mut gate, &mut rig);
        }
        let Some(cold_candidate) = gate.candidate() else {
            panic!("cold mismatch did not promote");
        };
        let cold_truth = correction_truth(cold);
        for (got, want) in cold_candidate.gain.iter().zip(cold_truth.iter()) {
            assert!((got - want).abs() < 2.0e-3, "cold got {got} want {want}");
        }

        // 400 窗线性回落：增益每窗变化 < 5e-5，低于 128 ppm 限速步长。
        let steps = 400_u32;
        for step in 1..=steps {
            let t = step as f32 / steps as f32;
            for ((dst, cold), warm) in rig.gain.iter_mut().zip(cold.iter()).zip(warm.iter()) {
                *dst = cold + (warm - cold) * t;
            }
            let _ = status_after_window(&mut gate, &mut rig);
        }
        // 让 holdout 松弛到“相对当前值已无显著改善”的噪声底。
        for _ in 0..80 {
            let _ = status_after_window(&mut gate, &mut rig);
        }

        let truth = correction_truth(warm);
        let Some(candidate) = gate.candidate() else {
            panic!("tracked candidate disappeared");
        };
        for (got, want) in candidate.gain.iter().zip(truth.iter()) {
            assert!(
                (got - want).abs() < 2.0e-3,
                "did not return to unity: got {got} want {want}"
            );
        }
        assert!(gate.anchor().is_some(), "anchor must stay locked");
    }

    // 0.5 %/s 单向缓漂在 2 % 累计预算内持续跟踪，越界后冻结并保持 RateLimited。
    #[test]
    fn cumulative_drift_freezes_at_anchor_budget() {
        let base = [1.03, 0.97, 1.0];
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new(base, [0.0; 3], 2.0, 0.003);
        for _ in 0..6 {
            let _ = status_after_window(&mut gate, &mut rig);
        }
        let Some(anchor) = gate.anchor() else {
            panic!("first Ready must lock the anchor");
        };

        // 0.5 %/s 单向漂移 = 每窗 6.4e-5 的物理增益增量（12.8 ms 窗）。
        let per_window = 0.005 * policy::TLS_WINDOW_DT_S;
        let mut early_ready = 0_u32;
        let mut last_status = TlsGateStatus::Warmup;
        let mut rate_limited_run = 0_u32;
        let mut longest_rate_limited_run = 0_u32;
        for window in 0..800_u32 {
            rig.gain[0] *= 1.0 + per_window;
            last_status = status_after_window(&mut gate, &mut rig);
            if window < 100 && last_status == TlsGateStatus::Ready {
                early_ready += 1;
            }
            if last_status == TlsGateStatus::RateLimited {
                rate_limited_run += 1;
                longest_rate_limited_run = longest_rate_limited_run.max(rate_limited_run);
            } else {
                rate_limited_run = 0;
            }
        }
        let Some(candidate) = gate.candidate() else {
            panic!("cumulative budget must keep the last candidate");
        };
        assert!(
            early_ready >= 60,
            "0.5 %/s drift should track inside the 2 % budget: {early_ready}/100 Ready"
        );
        assert!(
            longest_rate_limited_run >= 50,
            "drift beyond 2 % must freeze indefinitely, longest run {longest_rate_limited_run}"
        );
        assert_eq!(last_status, TlsGateStatus::RateLimited);
        for (value, a) in candidate.gain.iter().zip(anchor.iter()) {
            assert!(
                (value - a).abs() <= policy::TLS_MAX_CUMULATIVE_DRIFT + 1.0e-4,
                "candidate {value} escaped anchor {a} budget"
            );
        }
    }

    // 孤立单拍三相共模冲激（模拟 MP6540HA 异步电荷泵耦合）应被跳过而不阻断晋升。
    #[test]
    fn isolated_common_mode_impulses_do_not_block_promotion() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([0.99, 0.97, 1.04], [0.0; 3], 1.2, 0.002);
        let mut ready_count = 0_u32;
        for tick in 0..(policy::TLS_WINDOW_SAMPLES * 8) {
            let mut s = rig.sample();
            if tick > 10 && tick % 100 == 0 {
                s.code[0] = s.code[0].saturating_add(60);
                s.code[1] = s.code[1].saturating_add(70);
                s.code[2] = s.code[2].saturating_add(85);
            }
            if gate.step(s) == TlsGateStatus::Ready {
                ready_count += 1;
            }
        }
        assert!(
            ready_count >= 1,
            "isolated 1-tick impulses must not block Ready"
        );
        let Some(cand) = gate.candidate() else {
            panic!("candidate must be published despite isolated 1-tick impulses");
        };
        let expected = [1.0 / 0.99, 1.0 / 0.97, 1.0 / 1.04];
        let norm = 3.0 / (expected[0] + expected[1] + expected[2]);
        for (got, exp) in cand.gain.iter().zip(expected.iter()) {
            assert!(
                (got - exp * norm).abs() < 0.005,
                "gain bias too large: got={got}, exp={}",
                exp * norm
            );
        }
    }

    // 连续两拍共模跳变必须按持续故障立刻隔离，绝不误当孤立冲激放过。
    #[test]
    fn consecutive_common_mode_fault_is_still_separated() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([0.99, 0.97, 1.04], [0.0; 3], 1.2, 0.002);
        for _ in 0..20 {
            let _ = gate.step(rig.sample());
        }
        let mut s1 = rig.sample();
        s1.code = [s1.code[0] + 60, s1.code[1] + 70, s1.code[2] + 85];
        assert_eq!(gate.step(s1), TlsGateStatus::Warmup);
        let mut s2 = rig.sample();
        s2.code = [s2.code[0] + 60, s2.code[1] + 70, s2.code[2] + 85];
        assert_eq!(gate.step(s2), TlsGateStatus::FaultSeparated);
        assert!(gate.candidate().is_none());
    }

    // 首拍 KCL 尖峰与非对称单拍 KCL 离群点应被剔除且不偏置增益；单窗超过 6 拍则按噪声风暴判 FaultSeparated。
    #[test]
    fn tick0_and_asymmetric_kcl_outliers_filtered_but_storm_rejected() {
        let mut gate = TlsGainGate::new();
        let mut rig = Rig::new([0.99, 0.97, 1.04], [0.0; 3], 1.2, 0.002);
        let mut ready = 0_u32;
        for tick in 0..(policy::TLS_WINDOW_SAMPLES * 8) {
            let mut s = rig.sample();
            if tick == 0 || tick % 120 == 50 {
                // 模拟非对称共模冲激（B/C 强正跳、A 弱跟随，非严格三相同号 >6，但 |Δr|>24）+ 首拍尖峰。
                s.code[0] = s.code[0].saturating_add(4);
                s.code[1] = s.code[1].saturating_add(25);
                s.code[2] = s.code[2].saturating_add(45);
            }
            if gate.step(s) == TlsGateStatus::Ready {
                ready += 1;
            }
        }
        assert!(
            ready >= 1,
            "isolated tick-0 / asymmetric KCL outliers must not block Ready"
        );

        // 单窗注入 7 拍孤立冲激（超过单窗 6 拍上限）必须触发 FaultSeparated。
        let mut storm = TlsGainGate::new();
        let mut storm_rig = Rig::new([0.99, 0.97, 1.04], [0.0; 3], 1.2, 0.002);
        let mut hit_fault = false;
        for tick in 0..80 {
            let mut s = storm_rig.sample();
            if tick > 2 && tick % 10 == 0 {
                s.code[0] = s.code[0].saturating_add(4);
                s.code[1] = s.code[1].saturating_add(25);
                s.code[2] = s.code[2].saturating_add(45);
            }
            if storm.step(s) == TlsGateStatus::FaultSeparated {
                hit_fault = true;
                break;
            }
        }
        assert!(
            hit_fault,
            ">6 impulses per window must fail closed with FaultSeparated"
        );
    }
}

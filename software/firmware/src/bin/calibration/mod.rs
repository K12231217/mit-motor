//! Bank 2 标定持久化：启动装载、A/B 选新与受控写盘。
//!
//! 触摸 Flash 前必须先断桥；`hil-calib-rww` 只读硬件 `MOE` 回读。

use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering};

use algorithms::motor::config_policy as policy;
use algorithms::motor::service_gate::{
    gains_from_q14, select_valid_boot_record, validate_boot_slot, BootRecord, CalibSlotId,
    CalibStore, CommitAction, FrozenCalib,
};
use bsp::motor::bus_adc::Adc;
use bsp::motor::bus_pwm::Pwm;
use bsp::motor::service_calib;
use contracts::joint::protocol_icd::GAIN_Q14_ONE;
use contracts::joint::protocol_wire::gain_to_q14;
use contracts::motor::config_hw;
use contracts::motor::protocol_calib::{OFFSET_MAX_BAND_LSB, OFFSET_MID_CODE};
use contracts::motor::protocol_safety::ActiveCalibration;
use embassy_stm32::pac::TIM1 as TIM1_REGS;

use crate::ipc;

static CALIB_FAULT: AtomicU32 = AtomicU32::new(0);
static ACTIVE_OFF_MILLI: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static SAFE_OFF_LSB: [AtomicI32; 3] = [const { AtomicI32::new(0) }; 3];
static SAFE_OFF_VALID: AtomicU8 = AtomicU8::new(0);
static PERSIST_REQUEST: AtomicU32 = AtomicU32::new(0);
static FLASH_WRITE_BUSY: AtomicU32 = AtomicU32::new(0);

/// ISR 也对零偏做毫单位发布；`#[inline(always)]` 保证不额外建帧。
#[inline(always)]
pub(crate) fn store_active_offset(off: [f32; 3]) {
    for (i, v) in off.iter().enumerate() {
        ACTIVE_OFF_MILLI[i].store(milli(*v) as u32, Ordering::Relaxed);
    }
}

#[inline(always)]
pub(crate) fn active_offset_milli() -> [i32; 3] {
    [
        ACTIVE_OFF_MILLI[0].load(Ordering::Relaxed) as i32,
        ACTIVE_OFF_MILLI[1].load(Ordering::Relaxed) as i32,
        ACTIVE_OFF_MILLI[2].load(Ordering::Relaxed) as i32,
    ]
}

/// 零偏发布与诊断差值都做四舍五入到毫单位。
#[inline]
pub(crate) fn milli(x: f32) -> i32 {
    let scaled = x * 1_000.0;
    if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    }
}

/// `init` 唯一一次 sleep 态零偏快照；发布后 `persist_calib` 才可写盘。
#[inline(always)]
pub(crate) fn record_safe_off(lsb: [i16; 3]) {
    for (slot, v) in SAFE_OFF_LSB.iter().zip(lsb) {
        slot.store(i32::from(v), Ordering::Relaxed);
    }
    SAFE_OFF_VALID.store(1, Ordering::Release);
}

/// 写者：`init`；`monitor @1` 写盘前置检查读它，非零即拒绝写盘。
#[inline(always)]
pub(crate) fn record_calib_fault(code: u8) {
    CALIB_FAULT.store(u32::from(code), Ordering::Relaxed);
}

/// 32 拍排序后 `vals[30] - vals[1]` 的截尾极差（≈p94-p3）；比 128 拍 `p95-p5` 的
/// `OFFSET_MAX_BAND_LSB = 4` 略宽，覆盖 32 拍抽样波动。
const BOOT_SPREAD_MAX: u16 = 6;
const _: () = assert!(BOOT_SPREAD_MAX >= OFFSET_MAX_BAND_LSB);

/// 32 拍原地插入排序；抗单拍电荷泵共模尖峰，零堆分配。插入遍历时顺带累计
/// `==2048` 拍数（避免对定长数组二次扫描被展开成数百字节），排序后从有序数组取
/// 截尾极差 `vals[30]-vals[1]`。仅启动期调用，禁止内联以避免调用点复制排序体挤占
/// 64 KiB Flash。
#[inline(never)]
fn median_u16_32(vals: &mut [u16; 32]) -> (f32, u8, u16) {
    let mid = OFFSET_MID_CODE as u16;
    let mut p2048 = u8::from(vals[0] == mid);
    let mut i = 1;
    while i < vals.len() {
        let x = vals[i];
        if x == mid {
            p2048 += 1;
        }
        let mut j = i;
        while j > 0 && vals[j - 1] > x {
            vals[j] = vals[j - 1];
            j -= 1;
        }
        vals[j] = x;
        i += 1;
    }
    let median = 0.5 * (f32::from(vals[15]) + f32::from(vals[16]));
    let spread = vals[30].saturating_sub(vals[1]);
    (median, p2048, spread)
}

/// 启动自愈最多重试次数（检出 `p2048>0` 或健康门失败时软复位 ADC 重采）。
const BOOT_ADC_MAX_RETRIES: u8 = 8;

/// 启动 32 拍统计：中位数、算术和与 `2048` 堆码健康指标（仅 `count == 32` 时有意义）。
struct OffsetSamples {
    count: u32,
    median: [f32; 3],
    sum: [u32; 3],
    p2048: [u8; 3],
    spread: [u16; 3],
}

/// 启动零偏健康门：必须采满 32 拍、截尾极差 `<= 6`，且 `p2048` 必须全 0。
///
/// 自愈 8 次后残留任一 `2048` 堆码都判不健康，绝不放行开桥（fail-closed）。
#[inline(never)]
fn boot_offset_healthy(samples: &OffsetSamples) -> bool {
    samples.count == 32
        && (samples.p2048[0] | samples.p2048[1] | samples.p2048[2]) == 0
        && samples.spread[0] <= BOOT_SPREAD_MAX
        && samples.spread[1] <= BOOT_SPREAD_MAX
        && samples.spread[2] <= BOOT_SPREAD_MAX
}

/// 启动期 32 拍三采样：返回有效拍数、32 拍中位数、算术和与有序数组健康统计。
#[inline(never)]
fn sample_offset_median_32(adc: &mut Adc) -> OffsetSamples {
    let mut vals = [[0u16; 32]; 3];
    let mut sum = [0u32; 3];
    let mut count = 0u32;
    for _ in 0..32 {
        if let Ok(s) = adc.take_sample_init() {
            let idx = count as usize;
            if idx < vals[0].len() {
                vals[0][idx] = s.raw.code[0];
                vals[1][idx] = s.raw.code[1];
                vals[2][idx] = s.raw.code[2];
            }
            sum[0] += u32::from(s.raw.code[0]);
            sum[1] += u32::from(s.raw.code[1]);
            sum[2] += u32::from(s.raw.code[2]);
            count += 1;
        }
    }
    let (median, p2048, spread) = if count == 32 {
        let (m0, p0, s0) = median_u16_32(&mut vals[0]);
        let (m1, p1, s1) = median_u16_32(&mut vals[1]);
        let (m2, p2, s2) = median_u16_32(&mut vals[2]);
        ([m0, m1, m2], [p0, p1, p2], [s0, s1, s2])
    } else {
        ([0.0; 3], [0u8; 3], [0u16; 3])
    };
    OffsetSamples {
        count,
        median,
        sum,
        p2048,
        spread,
    }
}

/// 启动 32 拍采样与有界自愈：检出 `p2048>0` 或健康门失败时软复位 ADC 重采，最多 8 次。
/// 返回最终样本、实际重试次数与首次 `p2048`（供日志诚实呈现）。
#[inline(never)]
fn sample_boot_offset_with_retry(adc: &mut Adc) -> (OffsetSamples, u8, [u8; 3]) {
    let mut samples = sample_offset_median_32(adc);
    let init_p2048 = samples.p2048;
    let mut retries = 0u8;
    // 健康门已含 `p2048 == 0`：等价于“!健康 || 任一 p2048>0”，8 次后残留即 fail-closed。
    while !boot_offset_healthy(&samples) && retries < BOOT_ADC_MAX_RETRIES {
        retries += 1;
        if !adc.reinit_adc_phase(retries) {
            break;
        }
        samples = sample_offset_median_32(adc);
    }
    (samples, retries, init_p2048)
}

/// 启动 sleep（安全关断）态零偏采样：记录 safe-off 快照并输出 `sleep_offset` 日志。
pub(crate) fn sample_sleep_offset(adc: &mut Adc) {
    let sleep = sample_offset_median_32(adc);
    let sleep_count = sleep.count;
    let sleep_offset_lsb: Option<[i16; 3]> = if sleep_count == 32 {
        Some(sleep.median.map(|v| (v + 0.5) as i16 - OFFSET_MID_CODE))
    } else if sleep_count > 0 {
        let half = sleep_count / 2;
        Some(
            sleep
                .sum
                .map(|s| ((s + half) / sleep_count) as i16 - OFFSET_MID_CODE),
        )
    } else {
        None
    };
    if let Some(sleep) = sleep_offset_lsb {
        record_safe_off(sleep);
        defmt::info!(
            "sleep_offset n={=u32} a={=i16} b={=i16} c={=i16}",
            sleep_count,
            sleep[0],
            sleep[1],
            sleep[2]
        );
    }
}

/// `init` 启动态（wake 后）零偏结果：只暴露控制面所需的绝对零偏与健康门。
pub(crate) struct BootOffsetResult {
    pub(crate) boot_offset: [f32; 3],
    pub(crate) healthy: bool,
}

/// 启动 wake 态零偏采样、有界自愈与健康日志；返回零偏与 fail-closed 判定。
pub(crate) fn sample_boot_offset(adc: &mut Adc, wake_ok: bool, vbus_boot: u16) -> BootOffsetResult {
    let (wake, retries, init_p2048) = if wake_ok {
        sample_boot_offset_with_retry(adc)
    } else {
        (
            OffsetSamples {
                count: 0,
                median: [0.0; 3],
                sum: [0; 3],
                p2048: [0; 3],
                spread: [0; 3],
            },
            0,
            [0; 3],
        )
    };
    let count = wake.count;
    let boot_offset = if count == 32 {
        wake.median
    } else if count > 0 {
        let inv = 1.0 / (count as f32);
        wake.sum.map(|s| (s as f32) * inv)
    } else {
        [config_hw::ADC_MIDSCALE_CODE; 3]
    };
    defmt::info!(
        "adc0 n={=u32} a={} b={} c={} vbus={=u16} wake={}",
        count,
        boot_offset[0],
        boot_offset[1],
        boot_offset[2],
        vbus_boot,
        wake_ok
    );
    let healthy = boot_offset_healthy(&wake);
    defmt::info!(
        "adc0_health p2048={=u8},{=u8},{=u8} spread={=u16},{=u16},{=u16} retries={=u8} init_p2048={=u8},{=u8},{=u8} ok={}",
        wake.p2048[0],
        wake.p2048[1],
        wake.p2048[2],
        wake.spread[0],
        wake.spread[1],
        wake.spread[2],
        retries,
        init_p2048[0],
        init_p2048[1],
        init_p2048[2],
        healthy
    );
    BootOffsetResult {
        boot_offset,
        healthy,
    }
}

pub(crate) struct BootLoad {
    pub(crate) selection: Option<BootRecord>,
    pub(crate) calib: Option<ActiveCalibration>,
    pub(crate) rejected: bool,
}

pub(crate) fn load_boot(
    zero_offset: &mut [f32; 3],
    pwm: &mut Pwm,
    bridge_enabled: &mut bool,
) -> BootLoad {
    let (selection, slot_a_fault, slot_b_fault) = match service_calib::read_pair() {
        Ok((slot_a, slot_b)) => {
            let uid = service_calib::uid96();
            (
                select_valid_boot_record(&slot_a, &slot_b, &uid),
                validate_boot_slot(&slot_a, &uid).err(),
                validate_boot_slot(&slot_b, &uid).err(),
            )
        }
        Err(_) => (None, None, None),
    };
    let mut calib: Option<ActiveCalibration> = None;
    let mut rejected = false;
    let (mut slot, mut seq) = (0u8, 0u32);
    if let Some(selected) = selection {
        let record = selected.record;
        let record_offset = record.offset_enable_code();
        let consistent = record_offset
            .iter()
            .zip(zero_offset.iter())
            .all(|(saved, measured)| (*saved - *measured).abs() <= policy::BOOT_OFFSET_MATCH_LSB);
        if consistent {
            *zero_offset = record_offset;
            calib = Some(ActiveCalibration::new(
                1,
                gains_from_q14(record.gain_q14),
                record_offset,
            ));
            slot = selected.slot.as_u8();
            seq = record.seq;
        } else {
            rejected = true;
            defmt::warn!(
                "boot_calib conflict slot={=u8} seq={=u32} saved={},{},{} measured={},{},{}",
                selected.slot.as_u8(),
                record.seq,
                record_offset[0],
                record_offset[1],
                record_offset[2],
                zero_offset[0],
                zero_offset[1],
                zero_offset[2]
            );
            pwm.coast();
            *bridge_enabled = false;
        }
    }
    let bank_synced = calib.is_some_and(ipc::publish_calibration);
    defmt::info!(
        "boot_calib loaded={} slot={=u8} seq={=u32} bank_sync={} a_fault={=u8} b_fault={=u8} off={},{},{}",
        calib.is_some(),
        slot,
        seq,
        bank_synced,
        slot_a_fault.map_or(0, |fault| fault.as_u8()),
        slot_b_fault.map_or(0, |fault| fault.as_u8()),
        zero_offset[0],
        zero_offset[1],
        zero_offset[2]
    );
    BootLoad {
        selection,
        calib,
        rejected,
    }
}

#[cfg(feature = "hil-calib-rww")]
pub(crate) fn request_persist() {
    PERSIST_REQUEST.store(1, Ordering::Release);
}

pub(crate) struct PersistOutcome {
    pub(crate) wrote: bool,
    pub(crate) fault: u8,
    pub(crate) slot: u8,
    pub(crate) seq: u32,
}

pub(crate) fn service_persist_request(store: &mut CalibStore) -> Option<PersistOutcome> {
    if PERSIST_REQUEST.swap(0, Ordering::AcqRel) == 0 {
        return None;
    }
    Some(persist_calib(store))
}

fn bsp_slot(slot: CalibSlotId) -> service_calib::CalibSlot {
    match slot {
        CalibSlotId::A => service_calib::CalibSlot::A,
        CalibSlotId::B => service_calib::CalibSlot::B,
    }
}

fn code_to_lsb(code: f32) -> i16 {
    (code - f32::from(OFFSET_MID_CODE)) as i16
}

/// sleep（安全关断）态零偏只来自启动期实测；`persist_calib` 已保证
/// `SAFE_OFF_VALID != 0`，这里没有任何用 enable 零偏顶替的路径。
fn safe_off_lsb() -> [i16; 3] {
    let mut out = [0i16; 3];
    for (slot, stored) in out.iter_mut().zip(SAFE_OFF_LSB.iter()) {
        *slot = stored.load(Ordering::Relaxed) as i16;
    }
    out
}

fn frozen_from(cal: ActiveCalibration) -> FrozenCalib {
    let [_, gain_b, gain_c] = cal.gain;
    let enable = cal.offset_lsb.map(code_to_lsb);
    FrozenCalib {
        offset_enable_lsb: enable,
        offset_safe_off_lsb: safe_off_lsb(),
        gain_q14: [gain_to_q14(gain_b), gain_to_q14(gain_c)],
        ovp_mv: policy::VBUS_OVP_MV as u16,
    }
}

fn frozen_candidate() -> FrozenCalib {
    if let Some(cal) = ipc::calibration_snapshot() {
        if cal.is_valid() && cal.generation > 0 {
            return frozen_from(cal);
        }
    }
    let mut offsets = [0i16; 3];
    for (slot, milli) in offsets.iter_mut().zip(ACTIVE_OFF_MILLI.iter()) {
        *slot =
            ((milli.load(Ordering::Relaxed) / 1_000) as i32 - i32::from(OFFSET_MID_CODE)) as i16;
    }
    FrozenCalib {
        offset_enable_lsb: offsets,
        offset_safe_off_lsb: safe_off_lsb(),
        gain_q14: [GAIN_Q14_ONE; 2],
        ovp_mv: policy::VBUS_OVP_MV as u16,
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
/// 写盘时的桥臂状态：软件标志与 `MOE` 硬件回读的并集。
///
/// `hil-calib-rww` 编译期排除 `BRIDGE_ON` 与全部运行期开桥路径，只留硬件回读。
fn bridge_armed() -> bool {
    ipc::bridge_on() || TIM1_REGS.bdtr().read().moe()
}
#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
))]
fn bridge_armed() -> bool {
    TIM1_REGS.bdtr().read().moe()
}

/// 受控写盘：先 `emergency_moe_off` 再擦写。
///
/// 安全前提：`hil-calib-rww` 编译期排除全部 Run/运行期开桥路径，事务期间 ISR 不会重
/// 新置 `MOE`；默认构型 `PERSIST_REQUEST` 无置位源。未来若开放默认构型运行期写盘，
/// 必须先实现跨 ISR 断桥握手（`FLASH_WRITE_BUSY` 读端 + 禁止重开），不能只读一次 MOE。
fn persist_calib(store: &mut CalibStore) -> PersistOutcome {
    let mut outcome = PersistOutcome {
        wrote: false,
        fault: 0,
        slot: 0,
        seq: 0,
    };
    if CALIB_FAULT.load(Ordering::Acquire) != 0 || ipc::interlock_latched() {
        outcome.fault = 12;
        return outcome;
    }
    if SAFE_OFF_VALID.load(Ordering::Acquire) == 0 {
        outcome.fault = 13;
        return outcome;
    }
    bsp::motor::bus_pwm::emergency_moe_off();
    let bridge_on = bridge_armed();
    if bridge_on {
        outcome.fault = 7;
        return outcome;
    }
    if FLASH_WRITE_BUSY.swap(1, Ordering::AcqRel) != 0 {
        outcome.fault = 8;
        return outcome;
    }
    let frozen = frozen_candidate();
    let uid = service_calib::uid96();
    match store.request(&frozen, &uid, bridge_on) {
        Ok(CommitAction::Unchanged) => {
            if let Some(active) = store.active() {
                outcome.slot = active.slot.as_u8();
                outcome.seq = active.record.seq;
            }
        }
        Ok(CommitAction::Write(plan)) => match service_calib::write(bsp_slot(plan.slot), &plan.raw)
        {
            Ok(()) => match service_calib::read(bsp_slot(plan.slot)) {
                Ok(readback) => match store.confirm(&readback) {
                    Ok(committed) => {
                        outcome.wrote = true;
                        outcome.slot = committed.slot.as_u8();
                        outcome.seq = committed.record.seq;
                    }
                    Err(error) => {
                        store.abort();
                        outcome.fault = error.as_u8();
                    }
                },
                Err(_) => {
                    store.abort();
                    outcome.fault = 9;
                }
            },
            Err(_) => {
                store.abort();
                outcome.fault = 10;
            }
        },
        Err(error) => outcome.fault = error.as_u8(),
    }
    FLASH_WRITE_BUSY.store(0, Ordering::Release);
    outcome
}

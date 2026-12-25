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

#[inline(always)]
pub(crate) fn store_active_offset(off: [f32; 3]) {
    for (slot, v) in ACTIVE_OFF_MILLI.iter().zip(off) {
        slot.store(milli(v) as u32, Ordering::Relaxed);
    }
}

#[inline(always)]
pub(crate) fn active_offset_milli() -> [i32; 3] {
    ACTIVE_OFF_MILLI
        .each_ref()
        .map(|s| s.load(Ordering::Relaxed) as i32)
}

#[inline]
pub(crate) fn milli(x: f32) -> i32 {
    let s = x * 1_000.0;
    (if s >= 0.0 { s + 0.5 } else { s - 0.5 }) as i32
}

#[inline(always)]
pub(crate) fn record_safe_off(lsb: [i16; 3]) {
    for (slot, v) in SAFE_OFF_LSB.iter().zip(lsb) {
        slot.store(i32::from(v), Ordering::Relaxed);
    }
    SAFE_OFF_VALID.store(1, Ordering::Release);
}

#[inline(always)]
pub(crate) fn record_calib_fault(code: u8) {
    CALIB_FAULT.store(u32::from(code), Ordering::Relaxed);
}

const BOOT_SPREAD_MAX: u16 = 6;
const BOOT_ADC_MAX_RETRIES: u8 = 8;
const _: () = assert!(BOOT_SPREAD_MAX >= OFFSET_MAX_BAND_LSB);

/// 32 拍原地插入排序；顺带统计 `==2048` 拍数与截尾极差 `vals[30]-vals[1]`。
#[inline(never)]
fn median_u16_32(vals: &mut [u16; 32]) -> (f32, u8, u16) {
    let mid = OFFSET_MID_CODE as u16;
    let mut p2048 = u8::from(vals[0] == mid);
    for i in 1..vals.len() {
        let x = vals[i];
        p2048 += u8::from(x == mid);
        let mut j = i;
        while j > 0 && vals[j - 1] > x {
            vals[j] = vals[j - 1];
            j -= 1;
        }
        vals[j] = x;
    }
    let median = 0.5 * (f32::from(vals[15]) + f32::from(vals[16]));
    (median, p2048, vals[30].saturating_sub(vals[1]))
}

#[derive(Default)]
struct OffsetSamples {
    count: u32,
    median: [f32; 3],
    sum: [u32; 3],
    p2048: [u8; 3],
    spread: [u16; 3],
}

#[inline(never)]
fn boot_offset_healthy(s: &OffsetSamples) -> bool {
    s.count == 32
        && (s.p2048[0] | s.p2048[1] | s.p2048[2]) == 0
        && s.spread.iter().all(|&sp| sp <= BOOT_SPREAD_MAX)
}

#[inline(never)]
fn sample_offset_median_32(adc: &mut Adc) -> OffsetSamples {
    let mut vals = [[0u16; 32]; 3];
    let mut sum = [0u32; 3];
    let mut count = 0u32;
    for _ in 0..32 {
        if let Ok(s) = adc.take_sample_init() {
            for ph in 0..3 {
                if let Some(cell) = vals[ph].get_mut(count as usize) {
                    *cell = s.raw.code[ph];
                }
                sum[ph] += u32::from(s.raw.code[ph]);
            }
            count += 1;
        }
    }
    let mut out = OffsetSamples {
        count,
        sum,
        ..OffsetSamples::default()
    };
    if count == 32 {
        for (ph, phase_vals) in vals.iter_mut().enumerate() {
            (out.median[ph], out.p2048[ph], out.spread[ph]) = median_u16_32(phase_vals);
        }
    }
    out
}

#[inline(never)]
fn sample_boot_offset_with_retry(adc: &mut Adc) -> (OffsetSamples, u8, [u8; 3]) {
    let mut samples = sample_offset_median_32(adc);
    let init_p2048 = samples.p2048;
    let mut retries = 0u8;
    while !boot_offset_healthy(&samples) && retries < BOOT_ADC_MAX_RETRIES {
        retries += 1;
        if !adc.reinit_adc_phase(retries) {
            break;
        }
        samples = sample_offset_median_32(adc);
    }
    (samples, retries, init_p2048)
}

pub(crate) fn sample_sleep_offset(adc: &mut Adc) {
    let sleep = sample_offset_median_32(adc);
    let n = sleep.count;
    let lsb = if n == 32 {
        Some(sleep.median.map(|v| (v + 0.5) as i16 - OFFSET_MID_CODE))
    } else if n > 0 {
        Some(
            sleep
                .sum
                .map(|s| ((s + n / 2) / n) as i16 - OFFSET_MID_CODE),
        )
    } else {
        None
    };
    if let Some(off) = lsb {
        record_safe_off(off);
        defmt::info!(
            "sleep_offset n={=u32} a={=i16} b={=i16} c={=i16}",
            n,
            off[0],
            off[1],
            off[2]
        );
    }
}

pub(crate) struct BootOffsetResult {
    pub(crate) boot_offset: [f32; 3],
    pub(crate) healthy: bool,
}

pub(crate) fn sample_boot_offset(adc: &mut Adc, wake_ok: bool, vbus_boot: u16) -> BootOffsetResult {
    let (wake, retries, init_p2048) = if wake_ok {
        sample_boot_offset_with_retry(adc)
    } else {
        (OffsetSamples::default(), 0, [0; 3])
    };
    let n = wake.count;
    let boot_offset = if n == 32 {
        wake.median
    } else if n > 0 {
        wake.sum.map(|s| (s as f32) / (n as f32))
    } else {
        [config_hw::ADC_MIDSCALE_CODE; 3]
    };
    let healthy = boot_offset_healthy(&wake);
    defmt::info!(
        "adc0 n={=u32} a={} b={} c={} vbus={=u16} wake={}",
        n,
        boot_offset[0],
        boot_offset[1],
        boot_offset[2],
        vbus_boot,
        wake_ok
    );
    defmt::info!(
        "adc0_health p2048={=u8},{=u8},{=u8} spread={=u16},{=u16},{=u16} retries={=u8} init_p2048={=u8},{=u8},{=u8} ok={}",
        wake.p2048[0], wake.p2048[1], wake.p2048[2],
        wake.spread[0], wake.spread[1], wake.spread[2],
        retries, init_p2048[0], init_p2048[1], init_p2048[2], healthy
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
    let (selection, a_fault, b_fault) = match service_calib::read_pair() {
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
    let (mut calib, mut rejected, mut slot, mut seq) = (None, false, 0u8, 0u32);
    if let Some(sel) = selection {
        let off = sel.record.offset_enable_code();
        let ok = off
            .iter()
            .zip(zero_offset.iter())
            .all(|(s, m)| (*s - *m).abs() <= policy::BOOT_OFFSET_MATCH_LSB);
        if ok {
            *zero_offset = off;
            calib = Some(ActiveCalibration::new(
                1,
                gains_from_q14(sel.record.gain_q14),
                off,
            ));
            slot = sel.slot.as_u8();
            seq = sel.record.seq;
        } else {
            rejected = true;
            defmt::warn!(
                "boot_calib conflict slot={=u8} seq={=u32} saved={},{},{} measured={},{},{}",
                sel.slot.as_u8(),
                sel.record.seq,
                off[0],
                off[1],
                off[2],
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
        calib.is_some(), slot, seq, bank_synced,
        a_fault.map_or(0, |f| f.as_u8()), b_fault.map_or(0, |f| f.as_u8()),
        zero_offset[0], zero_offset[1], zero_offset[2]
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

#[derive(Default)]
pub(crate) struct PersistOutcome {
    pub(crate) wrote: bool,
    pub(crate) fault: u8,
    pub(crate) slot: u8,
    pub(crate) seq: u32,
}

pub(crate) fn service_persist_request(store: &mut CalibStore) -> Option<PersistOutcome> {
    (PERSIST_REQUEST.swap(0, Ordering::AcqRel) != 0).then(|| persist_calib(store))
}

fn safe_off_lsb() -> [i16; 3] {
    SAFE_OFF_LSB
        .each_ref()
        .map(|s| s.load(Ordering::Relaxed) as i16)
}

fn frozen_candidate() -> FrozenCalib {
    if let Some(cal) = ipc::calibration_snapshot().filter(|c| c.is_valid() && c.generation > 0) {
        return FrozenCalib {
            offset_enable_lsb: cal
                .offset_lsb
                .map(|c| (c - f32::from(OFFSET_MID_CODE)) as i16),
            offset_safe_off_lsb: safe_off_lsb(),
            gain_q14: [gain_to_q14(cal.gain[1]), gain_to_q14(cal.gain[2])],
            ovp_mv: policy::VBUS_OVP_MV as u16,
        };
    }
    let offsets = ACTIVE_OFF_MILLI
        .each_ref()
        .map(|m| ((m.load(Ordering::Relaxed) / 1_000) as i32 - i32::from(OFFSET_MID_CODE)) as i16);
    FrozenCalib {
        offset_enable_lsb: offsets,
        offset_safe_off_lsb: safe_off_lsb(),
        gain_q14: [GAIN_Q14_ONE; 2],
        ovp_mv: policy::VBUS_OVP_MV as u16,
    }
}

fn bridge_armed() -> bool {
    let moe = TIM1_REGS.bdtr().read().moe();
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    return ipc::bridge_on() || moe;
    #[cfg(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    ))]
    moe
}

fn write_and_confirm(
    store: &mut CalibStore,
    slot: CalibSlotId,
    raw: &[u8; 64],
) -> Result<BootRecord, u8> {
    let target = match slot {
        CalibSlotId::A => service_calib::CalibSlot::A,
        CalibSlotId::B => service_calib::CalibSlot::B,
    };
    service_calib::write(target, raw).map_err(|_| 10u8)?;
    let readback = service_calib::read(target).map_err(|_| 9u8)?;
    store.confirm(&readback).map_err(|e| e.as_u8())
}

fn persist_calib(store: &mut CalibStore) -> PersistOutcome {
    let mut out = PersistOutcome::default();
    if CALIB_FAULT.load(Ordering::Acquire) != 0 || ipc::interlock_latched() {
        return PersistOutcome { fault: 12, ..out };
    }
    if SAFE_OFF_VALID.load(Ordering::Acquire) == 0 {
        return PersistOutcome { fault: 13, ..out };
    }
    bsp::motor::bus_pwm::emergency_moe_off();
    if bridge_armed() {
        return PersistOutcome { fault: 7, ..out };
    }
    if FLASH_WRITE_BUSY.swap(1, Ordering::AcqRel) != 0 {
        return PersistOutcome { fault: 8, ..out };
    }
    let frozen = frozen_candidate();
    let uid = service_calib::uid96();
    match store.request(&frozen, &uid, false) {
        Ok(CommitAction::Unchanged) => {
            if let Some(active) = store.active() {
                out.slot = active.slot.as_u8();
                out.seq = active.record.seq;
            }
        }
        Ok(CommitAction::Write(plan)) => match write_and_confirm(store, plan.slot, &plan.raw) {
            Ok(committed) => {
                out.wrote = true;
                out.slot = committed.slot.as_u8();
                out.seq = committed.record.seq;
            }
            Err(fault) => {
                store.abort();
                out.fault = fault;
            }
        },
        Err(error) => out.fault = error.as_u8(),
    }
    FLASH_WRITE_BUSY.store(0, Ordering::Release);
    out
}

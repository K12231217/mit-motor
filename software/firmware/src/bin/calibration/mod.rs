//! Bank 2 标定持久化：启动装载、A/B 选新与受控写盘。
//!
//! 触摸 Flash 前必须先断桥；`hil-calib-rww` 只读硬件 `MOE` 回读。

use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering};

use algorithms::motor::config_policy as policy;
use algorithms::motor::service_gate::{
    gains_from_q14, select_valid_boot_record, validate_boot_slot, BootRecord, CalibSlotId,
    CalibStore, CommitAction, FrozenCalib,
};
use bsp::motor::bus_pwm::Pwm;
use bsp::motor::service_calib;
use contracts::joint::protocol_icd::GAIN_Q14_ONE;
use contracts::joint::protocol_wire::gain_to_q14;
use contracts::motor::protocol_calib::OFFSET_MID_CODE;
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
            .all(|(saved, measured)| (*saved - *measured).abs() <= policy::ZERO_OFFSET_TOL_LSB);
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

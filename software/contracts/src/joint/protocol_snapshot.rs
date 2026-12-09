//! 跨优先级唯一通道：seqlock 快照（PRE-04）。

use core::marker::PhantomData;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::joint::config_budget;

pub const FAST_WORDS: usize = 16;
pub const CMD_WORDS: usize = 6;
pub const GAIN_WORDS: usize = 8;

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct FastView {
    pub t_us: u64,
    pub i_abc_amps: [f32; 3],
    pub i_dq_amps: [f32; 2],
    pub duty_norm: [f32; 3],
    pub theta_e_rad: f32,
    pub vbus_v: f32,
    pub isr_cycles: u32,
    pub state: u32,
    pub margin_permille: u16,
    pub dropped: u16,
    pub seq_hint: u32,
}

impl FastView {
    pub fn encode(&self) -> [u32; FAST_WORDS] {
        let [ia, ib, ic] = self.i_abc_amps;
        let [id, iq] = self.i_dq_amps;
        let [da, db, dc] = self.duty_norm;
        [
            self.t_us as u32,
            (self.t_us >> 32) as u32,
            ia.to_bits(),
            ib.to_bits(),
            ic.to_bits(),
            id.to_bits(),
            iq.to_bits(),
            da.to_bits(),
            db.to_bits(),
            dc.to_bits(),
            self.theta_e_rad.to_bits(),
            self.vbus_v.to_bits(),
            self.isr_cycles,
            self.state,
            u32::from(self.margin_permille) | (u32::from(self.dropped) << 16),
            self.seq_hint,
        ]
    }

    pub fn decode(words: &[u32; FAST_WORDS]) -> Self {
        let [t_lo, t_hi, ia, ib, ic, id, iq, da, db, dc, theta, vbus, isr_cycles, state, margin_dropped, seq_hint] =
            *words;
        Self {
            t_us: (u64::from(t_hi) << 32) | u64::from(t_lo),
            i_abc_amps: [f32::from_bits(ia), f32::from_bits(ib), f32::from_bits(ic)],
            i_dq_amps: [f32::from_bits(id), f32::from_bits(iq)],
            duty_norm: [f32::from_bits(da), f32::from_bits(db), f32::from_bits(dc)],
            theta_e_rad: f32::from_bits(theta),
            vbus_v: f32::from_bits(vbus),
            isr_cycles,
            state,
            margin_permille: margin_dropped as u16,
            dropped: (margin_dropped >> 16) as u16,
            seq_hint,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct CmdView {
    pub t_us: u64,
    pub i_dq_amps: [f32; 2],
    pub mode: u8,
    pub seq: u8,
    pub flags: u8,
    pub rsvd0: u8,
    pub ttl_ms: u16,
    pub bench_phase: u8,
    pub bench_amps_10ma: i8,
}

impl CmdView {
    pub fn encode(&self) -> [u32; CMD_WORDS] {
        let [id, iq] = self.i_dq_amps;
        [
            self.t_us as u32,
            (self.t_us >> 32) as u32,
            id.to_bits(),
            iq.to_bits(),
            u32::from(self.mode)
                | (u32::from(self.seq) << 8)
                | (u32::from(self.flags) << 16)
                | (u32::from(self.rsvd0) << 24),
            u32::from(self.ttl_ms)
                | (u32::from(self.bench_phase) << 16)
                | (u32::from(self.bench_amps_10ma as u8) << 24),
        ]
    }

    pub fn decode(words: &[u32; CMD_WORDS]) -> Self {
        let [t_lo, t_hi, id, iq, mode_seq_flags_rsvd, ttl_bench] = *words;
        Self {
            t_us: (u64::from(t_hi) << 32) | u64::from(t_lo),
            i_dq_amps: [f32::from_bits(id), f32::from_bits(iq)],
            mode: mode_seq_flags_rsvd as u8,
            seq: (mode_seq_flags_rsvd >> 8) as u8,
            flags: (mode_seq_flags_rsvd >> 16) as u8,
            rsvd0: (mode_seq_flags_rsvd >> 24) as u8,
            ttl_ms: ttl_bench as u16,
            bench_phase: (ttl_bench >> 16) as u8,
            bench_amps_10ma: (ttl_bench >> 24) as u8 as i8,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct GainView {
    pub t_us: u32,
    pub gain_bc: [f32; 2],
    pub zero_amps: [f32; 3],
    pub n_eq: u16,
    pub trust: u8,
    pub step: u8,
    pub chi2: f32,
}

impl GainView {
    pub fn encode(&self) -> [u32; GAIN_WORDS] {
        let [gb, gc] = self.gain_bc;
        let [za, zb, zc] = self.zero_amps;
        [
            self.t_us,
            gb.to_bits(),
            gc.to_bits(),
            za.to_bits(),
            zb.to_bits(),
            zc.to_bits(),
            u32::from(self.n_eq) | (u32::from(self.trust) << 16) | (u32::from(self.step) << 24),
            self.chi2.to_bits(),
        ]
    }

    pub fn decode(words: &[u32; GAIN_WORDS]) -> Self {
        let [t_us, gb, gc, za, zb, zc, n_trust_step, chi2] = *words;
        Self {
            t_us,
            gain_bc: [f32::from_bits(gb), f32::from_bits(gc)],
            zero_amps: [f32::from_bits(za), f32::from_bits(zb), f32::from_bits(zc)],
            n_eq: n_trust_step as u16,
            trust: (n_trust_step >> 16) as u8,
            step: (n_trust_step >> 24) as u8,
            chi2: f32::from_bits(chi2),
        }
    }

    pub fn trust_state(&self) -> Option<crate::Trust> {
        crate::Trust::from_u8(self.trust)
    }
}

fn read_words<const N: usize>(
    seq: &AtomicU32,
    w: &[AtomicU32; N],
    max_attempts: u8,
) -> (Option<[u32; N]>, u8) {
    let mut attempts = 0u8;
    while attempts < max_attempts {
        attempts += 1;
        let s0 = seq.load(Ordering::Acquire);
        if s0 & 1 != 0 {
            continue;
        }
        let mut words = [0u32; N];
        for (dst, src) in words.iter_mut().zip(w.iter()) {
            *dst = src.load(Ordering::Relaxed);
        }
        if s0 == seq.load(Ordering::Acquire) {
            return (Some(words), attempts);
        }
    }
    (None, attempts)
}

trait ViewWords<const N: usize>: Copy {
    fn to_words(&self) -> [u32; N];
    fn from_words(words: &[u32; N]) -> Self;
}

#[derive(Debug)]
struct Snapshot<V, const N: usize> {
    seq: AtomicU32,
    w: [AtomicU32; N],
    _view: PhantomData<fn() -> V>,
}

impl<V: ViewWords<N>, const N: usize> Snapshot<V, N> {
    const fn empty() -> Self {
        Self {
            seq: AtomicU32::new(0),
            w: [const { AtomicU32::new(0) }; N],
            _view: PhantomData,
        }
    }

    fn write(&self, v: &V) {
        let seq = self.seq.load(Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(1), Ordering::Release);
        for (dst, src) in self.w.iter().zip(v.to_words().iter()) {
            dst.store(*src, Ordering::Relaxed);
        }
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
    }

    fn read_once(&self) -> Option<V> {
        read_words(&self.seq, &self.w, 1)
            .0
            .map(|w| V::from_words(&w))
    }

    fn read_retry(&self) -> Option<V> {
        read_words(&self.seq, &self.w, config_budget::SNAPSHOT_RETRY_MAX)
            .0
            .map(|w| V::from_words(&w))
    }
}

macro_rules! view_words {
    ($view:ty, $words:ident) => {
        impl ViewWords<$words> for $view {
            fn to_words(&self) -> [u32; $words] {
                self.encode()
            }

            fn from_words(words: &[u32; $words]) -> Self {
                Self::decode(words)
            }
        }
    };
}

view_words!(FastView, FAST_WORDS);
view_words!(CmdView, CMD_WORDS);
view_words!(GainView, GAIN_WORDS);

macro_rules! snapshot {
    ($name:ident, $view:ty, $words:ident, $read_retry:tt) => {
        #[derive(Debug)]
        pub struct $name(Snapshot<$view, $words>);

        impl $name {
            pub const fn empty() -> Self {
                Self(Snapshot::empty())
            }

            pub fn write(&self, v: &$view) {
                self.0.write(v);
            }

            pub fn read_once(&self) -> Option<$view> {
                self.0.read_once()
            }

            snapshot!(@retry $read_retry, $view);
        }
    };
    (@retry retry, $view:ty) => {
        pub fn read_retry(&self) -> Option<$view> {
            self.0.read_retry()
        }
    };
    (@retry none, $view:ty) => {};
}

snapshot!(FastSnapshot, FastView, FAST_WORDS, retry);
snapshot!(CmdSnapshot, CmdView, CMD_WORDS, none);
snapshot!(GainSnapshot, GainView, GAIN_WORDS, retry);

const _: () = assert!(core::mem::size_of::<FastView>() == 64);
const _: () = assert!(core::mem::offset_of!(FastView, t_us) == 0);
const _: () = assert!(core::mem::offset_of!(FastView, i_abc_amps) == 8);
const _: () = assert!(core::mem::offset_of!(FastView, i_dq_amps) == 20);
const _: () = assert!(core::mem::offset_of!(FastView, duty_norm) == 28);
const _: () = assert!(core::mem::offset_of!(FastView, theta_e_rad) == 40);
const _: () = assert!(core::mem::offset_of!(FastView, vbus_v) == 44);
const _: () = assert!(core::mem::offset_of!(FastView, isr_cycles) == 48);
const _: () = assert!(core::mem::offset_of!(FastView, state) == 52);
const _: () = assert!(core::mem::offset_of!(FastView, margin_permille) == 56);
const _: () = assert!(core::mem::offset_of!(FastView, dropped) == 58);
const _: () = assert!(core::mem::offset_of!(FastView, seq_hint) == 60);
const _: () = assert!(core::mem::size_of::<CmdView>() == 24);
const _: () = assert!(core::mem::offset_of!(CmdView, t_us) == 0);
const _: () = assert!(core::mem::offset_of!(CmdView, i_dq_amps) == 8);
const _: () = assert!(core::mem::offset_of!(CmdView, mode) == 16);
const _: () = assert!(core::mem::offset_of!(CmdView, seq) == 17);
const _: () = assert!(core::mem::offset_of!(CmdView, flags) == 18);
const _: () = assert!(core::mem::offset_of!(CmdView, rsvd0) == 19);
const _: () = assert!(core::mem::offset_of!(CmdView, ttl_ms) == 20);
const _: () = assert!(core::mem::offset_of!(CmdView, bench_phase) == 22);
const _: () = assert!(core::mem::offset_of!(CmdView, bench_amps_10ma) == 23);
const _: () = assert!(core::mem::size_of::<GainView>() == 32);
const _: () = assert!(core::mem::offset_of!(GainView, t_us) == 0);
const _: () = assert!(core::mem::offset_of!(GainView, gain_bc) == 4);
const _: () = assert!(core::mem::offset_of!(GainView, zero_amps) == 12);
const _: () = assert!(core::mem::offset_of!(GainView, n_eq) == 24);
const _: () = assert!(core::mem::offset_of!(GainView, trust) == 26);
const _: () = assert!(core::mem::offset_of!(GainView, step) == 27);
const _: () = assert!(core::mem::offset_of!(GainView, chi2) == 28);
const _: () = assert!(core::mem::size_of::<FastSnapshot>() == 4 + 4 * FAST_WORDS);
const _: () = assert!(core::mem::size_of::<CmdSnapshot>() == 4 + 4 * CMD_WORDS);
const _: () = assert!(core::mem::size_of::<GainSnapshot>() == 4 + 4 * GAIN_WORDS);
const _: () = assert!(config_budget::SNAPSHOT_RETRY_MAX == 4);

#[cfg(test)]
mod tests {
    use super::*;
    use core::sync::atomic::Ordering;

    fn sample_fast() -> FastView {
        FastView {
            t_us: 0x1122_3344_5566_7788,
            i_abc_amps: [1.25, -0.0, -0.75],
            i_dq_amps: [0.125, -2.75],
            duty_norm: [-0.599_975, 0.0, 0.599_975],
            theta_e_rad: 1.5,
            vbus_v: 24.0,
            isr_cycles: 4_200,
            state: 0x0A00_1234,
            margin_permille: 250,
            dropped: 3,
            seq_hint: 0xDEAD_BEEF,
        }
    }

    fn sample_cmd() -> CmdView {
        CmdView {
            t_us: 0x0011_2233_4455_6677,
            i_dq_amps: [0.0, -0.5],
            mode: 3,
            seq: 0xA5,
            flags: 0x11,
            rsvd0: 0,
            ttl_ms: 20,
            bench_phase: 0xFF,
            bench_amps_10ma: -12,
        }
    }

    fn sample_gain() -> GainView {
        GainView {
            t_us: 0xDEAD_BEEF,
            gain_bc: [1.002, 0.998],
            zero_amps: [0.001, -0.002, 0.000_5],
            n_eq: 3_999,
            trust: crate::Trust::Trusted as u8,
            step: 6,
            chi2: 9.21,
        }
    }

    #[test]
    fn seqlock_reads_back_encoded_values() {
        let fast = FastSnapshot::empty();
        let want = sample_fast();
        fast.write(&want);
        assert_eq!(fast.read_retry().map(|v| v.encode()), Some(want.encode()));
        assert_eq!(FastView::decode(&want.encode()).encode(), want.encode());
        let cmd = CmdSnapshot::empty();
        let want = sample_cmd();
        cmd.write(&want);
        assert_eq!(cmd.read_once().map(|v| v.encode()), Some(want.encode()));
        assert_eq!(CmdView::decode(&want.encode()).encode(), want.encode());
        let gain = GainSnapshot::empty();
        let want = sample_gain();
        gain.write(&want);
        assert_eq!(gain.read_retry().map(|v| v.encode()), Some(want.encode()));
        assert_eq!(GainView::decode(&want.encode()).encode(), want.encode());
    }

    #[test]
    fn golden_words_pin_each_view_field() {
        assert_eq!(
            sample_fast().encode(),
            [
                0x5566_7788,
                0x1122_3344,
                0x3FA0_0000,
                0x8000_0000,
                0xBF40_0000,
                0x3E00_0000,
                0xC030_0000,
                0xBF19_97F6,
                0x0000_0000,
                0x3F19_97F6,
                0x3FC0_0000,
                0x41C0_0000,
                0x0000_1068,
                0x0A00_1234,
                0x0003_00FA,
                0xDEAD_BEEF,
            ]
        );
        assert_eq!(
            sample_cmd().encode(),
            [
                0x4455_6677,
                0x0011_2233,
                0x0000_0000,
                0xBF00_0000,
                0x0011_A503,
                0xF4FF_0014,
            ]
        );
        assert_eq!(
            sample_gain().encode(),
            [
                0xDEAD_BEEF,
                0x3F80_4189,
                0x3F7F_7CEE,
                0x3A83_126F,
                0xBB03_126F,
                0x3A03_126F,
                0x0601_0F9F,
                0x4113_5C29,
            ]
        );
    }

    #[test]
    fn empty_gain_snapshot_is_not_trusted() {
        let view = match GainSnapshot::empty().read_once() {
            Some(v) => v,
            None => panic!("空快照的 seq 为偶，必须可读"),
        };
        assert_eq!(view.trust, crate::Trust::Unknown as u8);
        assert_eq!(view.trust_state(), Some(crate::Trust::Unknown));
        assert!(!view.trust_state().is_some_and(crate::Trust::is_trusted));
    }

    #[test]
    fn seqlock_odd_seq_returns_none() {
        let fast = FastSnapshot::empty();
        fast.write(&sample_fast());
        fast.0.seq.store(3, Ordering::Relaxed);
        assert_eq!(fast.read_once(), None);
        assert_eq!(fast.read_retry(), None);
        let cmd = CmdSnapshot::empty();
        cmd.write(&sample_cmd());
        cmd.0.seq.store(1, Ordering::Relaxed);
        assert_eq!(cmd.read_once(), None);
        let gain = GainSnapshot::empty();
        gain.write(&sample_gain());
        gain.0.seq.store(9, Ordering::Relaxed);
        assert_eq!(gain.read_once(), None);
    }

    #[test]
    fn seqlock_retry_gives_up_after_n() {
        const N: u8 = 3;
        let snap = FastSnapshot::empty();
        snap.0.write(&sample_fast());
        let frozen = snap.0.seq.load(Ordering::Relaxed) + 1;
        snap.0.seq.store(frozen, Ordering::Relaxed);
        let (out, attempts) = read_words(&snap.0.seq, &snap.0.w, N);
        assert!(out.is_none());
        assert_eq!(attempts, N);
        assert!(attempts <= N);
        assert_eq!(snap.0.seq.load(Ordering::Relaxed), frozen);
        assert_eq!(snap.read_retry(), None);
        assert_eq!(snap.read_once(), None);
        let (out, attempts) = read_words(&snap.0.seq, &snap.0.w, config_budget::SNAPSHOT_RETRY_MAX);
        assert!(out.is_none());
        assert!(attempts <= config_budget::SNAPSHOT_RETRY_MAX);
    }

    #[test]
    fn seqlock_does_not_tear_on_host() {
        let snap = FastSnapshot::empty();
        let v = sample_fast();
        snap.0.write(&v);
        assert_eq!(snap.0.seq.load(Ordering::Relaxed) % 2, 0);
        assert_eq!(snap.read_retry().map(|got| got.encode()), Some(v.encode()));
        let mut v2 = v;
        v2.t_us += 1;
        v2.i_abc_amps = [2.0, 2.0, 2.0];
        snap.0.write(&v2);
        let Some(got) = snap.read_once() else {
            panic!("无并发时 read_once 必须成功")
        };
        assert!(got.encode() == v.encode() || got.encode() == v2.encode());
    }
}

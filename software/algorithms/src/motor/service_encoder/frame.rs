use contracts::motor::config_hw as hw;

pub(super) const COUNTS_PER_REV: u32 = hw::ENC_COUNTS_PER_REV as u32;

const CRC_MASK: u32 = (1 << hw::ENC_CRC_BITS) - 1;

const RAD_PER_COUNT: f32 = core::f32::consts::TAU / COUNTS_PER_REV as f32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    pub angle_raw: u16,
    pub mag: u8,
    pub crc: u8,
}

impl Frame {
    pub const fn field_code(self) -> u8 {
        self.mag & 0b11
    }
    pub const fn is_locked(self) -> bool {
        self.mag & 0b1000 != 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameError {
    Crc,
}

pub fn angle_rad(angle_raw: u16) -> f32 {
    f32::from(angle_raw) * RAD_PER_COUNT
}

const CRC6_STATE: [u8; 64] = [
    0, 3, 6, 5, 12, 15, 10, 9, 24, 27, 30, 29, 20, 23, 18, 17, 48, 51, 54, 53, 60, 63, 58, 57, 40,
    43, 46, 45, 36, 39, 34, 33, 35, 32, 37, 38, 47, 44, 41, 42, 59, 56, 61, 62, 55, 52, 49, 50, 19,
    16, 21, 22, 31, 28, 25, 26, 11, 8, 13, 14, 7, 4, 1, 2,
];

fn crc6_step(crc: u8, chunk: u8) -> u8 {
    CRC6_STATE.get(usize::from(crc)).copied().unwrap_or(0) ^ (chunk & 0x3F)
}

fn crc6_word(word: u32) -> u8 {
    let mut crc = 0u8;
    crc = crc6_step(crc, ((word >> 18) & 0x3F) as u8);
    crc = crc6_step(crc, ((word >> 12) & 0x3F) as u8);
    crc = crc6_step(crc, ((word >> 6) & 0x3F) as u8);
    crc6_step(crc, (word & 0x3F) as u8)
}

#[cfg(test)]
pub(super) const fn crc6(payload: u32) -> u8 {
    const POLY: u32 = hw::ENC_CRC_POLY as u32;
    const SHIFT: u32 = hw::ENC_CRC_BITS as u32;
    const BITS: u32 = hw::ENC_FRAME_BITS as u32;
    let mut reg = payload << SHIFT;
    let mut i = BITS;
    while i > SHIFT {
        i -= 1;
        if (reg >> i) & 1 != 0 {
            reg ^= POLY << (i - SHIFT);
        }
    }
    (reg & CRC_MASK) as u8
}

pub fn parse(raw: [u8; 3]) -> Result<Frame, FrameError> {
    let [hi, mid, lo] = raw;
    let word = (u32::from(hi) << 16) | (u32::from(mid) << 8) | u32::from(lo);
    let crc = (word & CRC_MASK) as u8;
    if crc6_word(word) != 0 {
        return Err(FrameError::Crc);
    }
    Ok(Frame {
        angle_raw: (word >> (hw::ENC_MAG_BITS + hw::ENC_CRC_BITS)) as u16,
        mag: ((word >> hw::ENC_CRC_BITS) & 0x0F) as u8,
        crc,
    })
}

const _: () = assert!(COUNTS_PER_REV == 1 << hw::ENC_ANGLE_BITS);

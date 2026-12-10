pub(super) const DET_EPS: f32 = 1e-12;

pub(super) const fn do2_from_half_width(half_width_lsb: f32) -> f32 {
    let full_width = 2.0 * half_width_lsb;
    full_width * full_width / 12.0
}

pub(super) fn powi_f32(base: f32, mut exp: u32) -> f32 {
    let mut acc = 1.0;
    let mut b = base;
    while exp > 0 {
        if exp & 1 == 1 {
            acc *= b;
        }
        b *= b;
        exp >>= 1;
    }
    acc
}

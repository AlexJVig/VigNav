//! Binary angles: a turn is 2^32, so adding and subtracting angles wraps
//! exactly as headings should, and nothing needs a floating-point or
//! platform sine.
//!
//! Sines come from a table of a quarter wave, built when the crate is
//! compiled in integer fixed point, with linear interpolation between its
//! entries. The inverse, [`Angle::of`], searches the same table, so the two
//! always agree (Volder's CORDIC, "The CORDIC
//! Trigonometric Computing Technique", IRE Transactions on Electronic
//! Computers, 1959, is the classic integer answer; a table with interpolation
//! is simpler and faster on a machine with a fast multiplier).

use std::ops::{Add, Neg, Sub};

/// A direction: 2^32 to a full turn, 0 along +x, counter-clockwise.
///
/// Arithmetic wraps, so `a + b` is the direction `b` further round from `a`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Angle(pub u32);

/// Steps in the table of a quarter wave.
const STEPS: usize = 1024;

/// Bits of an angle left over once the table step is taken off: the table
/// has `STEPS` steps in a quarter turn of 2^30.
const FRACTION_BITS: u32 = 20;

/// π at a scale of 2^62, rounded to the nearest integer.
const PI_AT_62: i128 = 14_488_038_916_154_245_685;

/// 2π in units of 10^-18, rounded to the nearest integer.
const TWO_PI_E18: i128 = 6_283_185_307_179_586_477;

/// Table of `sin(i · π / 2048) · 2^30`, rounded, for `i` from 0 to 1024.
///
/// Built in `i128` fixed point at a scale of 2^62 with a Taylor series.
/// Every term is at most about 2^63 and every product at most about 2^126, so
/// nothing overflows, and 16 terms leave the sum far closer to the true value
/// than the rounding to 2^30 needs.
const TABLE: [i32; STEPS + 1] = {
    let mut table = [0_i32; STEPS + 1];
    let mut i = 0;
    while i <= STEPS {
        // x = i · π / 2048, at 2^62, rounded.
        let x = (PI_AT_62 * i as i128 + 1024) / 2048;
        let x_squared = (x * x) >> 62;
        let (mut term, mut sum) = (x, x);
        let mut k = 1;
        while k <= 16 {
            // term(k) = -term(k - 1) · x² / ((2k)(2k + 1))
            term = -((term * x_squared) >> 62) / ((2 * k) * (2 * k + 1));
            sum += term;
            k += 1;
        }
        table[i] = ((sum + (1_i128 << 31)) >> 32) as i32;
        i += 1;
    }
    table
};

// The two ends of the wave are exact.
const _: () = assert!(TABLE[0] == 0 && TABLE[STEPS] == 1 << 30);

/// `sin` of an angle in the first quarter turn, `0..=2^30`, scaled by 2^30.
fn quarter_sine(offset: u32) -> i64 {
    let index = (offset >> FRACTION_BITS) as usize;
    if index >= STEPS {
        return i64::from(TABLE[STEPS]);
    }
    let fraction = i64::from(offset & ((1 << FRACTION_BITS) - 1));
    let (low, high) = (i64::from(TABLE[index]), i64::from(TABLE[index + 1]));
    // The table rises through the whole quarter, so the step is positive.
    low + (((high - low) * fraction + (1 << (FRACTION_BITS - 1))) >> FRACTION_BITS)
}

impl Angle {
    /// Along +x.
    pub const ZERO: Self = Self(0);
    /// A quarter turn: along +y.
    pub const QUARTER: Self = Self(1 << 30);
    /// A half turn: along -x.
    pub const HALF: Self = Self(1 << 31);
    /// The length of the vector [`unit`](Angle::unit) returns.
    pub const UNIT: i64 = 1 << 30;

    /// The direction as a vector of length [`UNIT`](Angle::UNIT): its cosine
    /// and its sine, each scaled by 2^30.
    ///
    /// Within 400 of the true value in 2^30 (about 4 parts in 10^7). The
    /// cosine reads the sine table backwards, so the two agree exactly on
    /// the diagonals, and a reflection of the angle is an exact reflection of
    /// the vector.
    pub fn unit(self) -> (i32, i32) {
        let offset = self.0 & (Self::QUARTER.0 - 1);
        let rise = quarter_sine(offset) as i32;
        let run = quarter_sine(Self::QUARTER.0 - offset) as i32;
        match self.0 >> 30 {
            0 => (run, rise),
            1 => (-rise, run),
            2 => (-run, -rise),
            _ => (rise, -run),
        }
    }

    /// The direction of the vector `(dx, dy)`, or `None` for `(0, 0)`: an
    /// integer `atan2`.
    ///
    /// The answer is the largest angle whose [`unit`](Angle::unit) does not
    /// point past the vector, so `Angle::of` undoes `unit` to within a few
    /// parts in 2^32, and is exact along the axes and the diagonals. Any
    /// `i64` inputs are fine; the cross products are taken in `i128`.
    pub fn of(dx: i64, dy: i64) -> Option<Self> {
        if dx == 0 && dy == 0 {
            return None;
        }
        // Fold the plane onto the first octant, where 0 <= b <= a.
        let (ax, ay) = (i128::from(dx.unsigned_abs()), i128::from(dy.unsigned_abs()));
        let swapped = ay > ax;
        let (a, b) = if swapped { (ay, ax) } else { (ax, ay) };

        // The largest angle in the octant, `0..=2^29`, that is not past the
        // vector: cos · b - sin · a >= 0. An angle of 0 always passes. The
        // test is monotone, since the cosine only falls and the sine only
        // rises there. Look first for the table step it is in.
        let sides = |step: usize| i128::from(TABLE[STEPS - step]) * b - i128::from(TABLE[step]) * a;
        let (mut low, mut high) = (0_usize, STEPS / 2);
        while low < high {
            let mid = (low + high).div_ceil(2);
            if sides(mid) >= 0 {
                low = mid;
            } else {
                high = mid - 1;
            }
        }
        let start = (low as u32) << FRACTION_BITS;
        let angle = if low == STEPS / 2 {
            start
        } else {
            // Between two steps both functions are straight lines, so the
            // zero of the difference is a division away. It may be a unit or
            // two out, from the rounding of the interpolation, so check it
            // against the real test and move it.
            let (before, after) = (sides(low), sides(low + 1));
            // before >= 0 > after, and both are below 2^94.
            let width = 1_i128 << FRACTION_BITS;
            let guess = (before * width / (before - after)).clamp(0, width - 1) as u32;
            let passes = |fraction: u32| {
                let angle = start + fraction;
                let cos = i128::from(quarter_sine(Self::QUARTER.0 - angle));
                cos * b >= i128::from(quarter_sine(angle)) * a
            };
            let mut fraction = guess;
            while fraction + 1 < 1 << FRACTION_BITS && passes(fraction + 1) {
                fraction += 1;
            }
            while fraction > 0 && !passes(fraction) {
                fraction -= 1;
            }
            start + fraction
        };

        // Unfold: across the diagonal, then across the y axis, then across
        // the x axis. Each is an exact reflection of `unit`.
        let first = if swapped {
            Self::QUARTER.0 - angle
        } else {
            angle
        };
        let second = if dx < 0 {
            Self::HALF.0.wrapping_sub(first)
        } else {
            first
        };
        Some(Self(if dy < 0 {
            second.wrapping_neg()
        } else {
            second
        }))
    }

    /// The angle of a number of milliradians, rounded to the nearest unit
    /// (halves round up). Negative values turn clockwise, and a whole number
    /// of turns is dropped.
    pub fn from_milliradians(mrad: i64) -> Self {
        // mrad · 2^32 / (2π · 1000) = mrad · 2^32 · 10^15 / 2π·10^18.
        // Doubled, so that adding half the divisor rounds. The product
        // would overflow, so split it: whole multiples of the divisor first.
        const SCALE: i128 = 1_000_000_000_000_000;
        let twice = i128::from(mrad) << 33;
        let divisor = 2 * TWO_PI_E18;
        let (whole, rest) = (twice.div_euclid(divisor), twice.rem_euclid(divisor));
        // rest < 2^64 and SCALE < 2^50, so this stays below 2^114.
        let part = (rest * SCALE + TWO_PI_E18) / divisor;
        Self(whole.wrapping_mul(SCALE).wrapping_add(part) as u32)
    }

    /// The most an angle can turn in one tick, from a rate in milliradians
    /// a second and a number of ticks a second, rounded to the nearest unit
    /// and no more than a half turn.
    pub(crate) fn per_tick(mrad_per_second: u32, ticks_per_second: u32) -> Self {
        const SCALE: u128 = 1_000_000_000_000_000;
        // mrad · 2^32 · 10^15 < 2^114, and the divisor is below 2^95.
        let numerator = (u128::from(mrad_per_second) * SCALE) << 32;
        let divisor = TWO_PI_E18 as u128 * u128::from(ticks_per_second.max(1));
        let turn = (2 * numerator + divisor) / (2 * divisor);
        Self(turn.min(u128::from(Self::HALF.0)) as u32)
    }

    /// The signed turn from `self` to `other` the short way, in angle units:
    /// from -2^31 up to, but not including, 2^31. Positive is
    /// counter-clockwise.
    ///
    /// Exactly opposite angles are a half turn apart either way; this call
    /// says clockwise, so `a.between(a + Angle::HALF)` is -2^31.
    pub fn between(self, other: Self) -> i64 {
        i64::from(other.0.wrapping_sub(self.0) as i32)
    }

    /// Turns from `self` toward `target` the short way, by at most `most`.
    /// A `most` of a half turn or more turns all the way.
    ///
    /// Exactly opposite angles turn clockwise, as for
    /// [`between`](Angle::between).
    pub fn turn_toward(self, target: Self, most: Self) -> Self {
        let turn = self.between(target);
        if most >= Self::HALF || turn.unsigned_abs() <= u64::from(most.0) {
            return target;
        }
        if turn > 0 { self + most } else { self - most }
    }
}

impl Add for Angle {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Self(self.0.wrapping_add(other.0))
    }
}

impl Sub for Angle {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        Self(self.0.wrapping_sub(other.0))
    }
}

impl Neg for Angle {
    type Output = Self;

    fn neg(self) -> Self {
        Self(self.0.wrapping_neg())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TURN: f64 = 4_294_967_296.0;

    fn radians(angle: Angle) -> f64 {
        f64::from(angle.0) / TURN * std::f64::consts::TAU
    }

    #[test]
    fn the_table_matches_the_sine_to_within_one() {
        for (i, &entry) in TABLE.iter().enumerate() {
            let exact = (i as f64 * std::f64::consts::PI / 2048.0).sin() * (1_u64 << 30) as f64;
            assert!(
                (f64::from(entry) - exact).abs() <= 1.0,
                "entry {i} is {entry}, the sine is {exact}"
            );
        }
        assert_eq!(TABLE[0], 0);
        assert_eq!(TABLE[1024], 1 << 30);
        assert!(TABLE.windows(2).all(|pair| pair[0] < pair[1]));
    }

    #[test]
    fn unit_is_close_to_the_cosine_and_sine() {
        let mut worst = 0.0_f64;
        for k in 0..20_000_u64 {
            // Spread across the circle, off the table's grid.
            let angle = Angle((k * 214_749 + 12_345) as u32);
            let (cos, sin) = angle.unit();
            let (c, s) = (radians(angle).cos(), radians(angle).sin());
            let scale = (1_u64 << 30) as f64;
            worst = worst.max((f64::from(cos) - c * scale).abs());
            worst = worst.max((f64::from(sin) - s * scale).abs());
        }
        assert!(worst <= 400.0, "worst error {worst}");
    }

    #[test]
    fn the_axes_and_diagonals_are_exact() {
        let one = 1 << 30;
        assert_eq!(Angle::ZERO.unit(), (one, 0));
        assert_eq!(Angle::QUARTER.unit(), (0, one));
        assert_eq!(Angle::HALF.unit(), (-one, 0));
        assert_eq!((-Angle::QUARTER).unit(), (0, -one));
        for k in [1_u32, 3, 5, 7] {
            let (cos, sin) = Angle(k << 29).unit();
            assert_eq!(cos.abs(), sin.abs(), "diagonal {k}");
        }
    }

    #[test]
    fn reflecting_an_angle_reflects_the_vector_exactly() {
        for k in 0..5_000_u32 {
            let angle = Angle(k.wrapping_mul(858_993));
            let (cos, sin) = angle.unit();
            assert_eq!((-angle).unit(), (cos, -sin));
            assert_eq!((Angle::HALF - angle).unit(), (-cos, sin));
            assert_eq!((Angle::QUARTER - angle).unit(), (sin, cos));
        }
    }

    #[test]
    fn of_is_exact_on_the_axes_and_the_diagonals() {
        assert_eq!(Angle::of(0, 0), None);
        assert_eq!(Angle::of(5, 0), Some(Angle::ZERO));
        assert_eq!(Angle::of(0, 7), Some(Angle::QUARTER));
        assert_eq!(Angle::of(-3, 0), Some(Angle::HALF));
        assert_eq!(Angle::of(0, -9), Some(-Angle::QUARTER));
        assert_eq!(Angle::of(4, 4), Some(Angle(1 << 29)));
        assert_eq!(Angle::of(-4, 4), Some(Angle(3 << 29)));
        assert_eq!(Angle::of(-4, -4), Some(Angle(5 << 29)));
        assert_eq!(Angle::of(4, -4), Some(Angle(7 << 29)));
        let big = 1_i64 << 41;
        assert_eq!(Angle::of(big, big), Some(Angle(1 << 29)));
        assert_eq!(Angle::of(-big, 0), Some(Angle::HALF));
        assert_eq!(Angle::of(i64::MIN, i64::MIN), Some(Angle(5 << 29)));
    }

    /// `Angle::of` by plain bisection over every angle of the octant, which
    /// is what the search over table steps must come to.
    fn of_by_bisection(dx: i64, dy: i64) -> Option<Angle> {
        if dx == 0 && dy == 0 {
            return None;
        }
        let (ax, ay) = (i128::from(dx.unsigned_abs()), i128::from(dy.unsigned_abs()));
        let swapped = ay > ax;
        let (a, b) = if swapped { (ay, ax) } else { (ax, ay) };
        let (mut low, mut high) = (0_u32, 1_u32 << 29);
        while low < high {
            let mid = low + (high - low).div_ceil(2);
            let cos = i128::from(quarter_sine(Angle::QUARTER.0 - mid));
            let sin = i128::from(quarter_sine(mid));
            if cos * b >= sin * a {
                low = mid;
            } else {
                high = mid - 1;
            }
        }
        let first = if swapped { Angle::QUARTER.0 - low } else { low };
        let second = if dx < 0 {
            Angle::HALF.0.wrapping_sub(first)
        } else {
            first
        };
        Some(Angle(if dy < 0 {
            second.wrapping_neg()
        } else {
            second
        }))
    }

    #[test]
    fn of_is_the_bisection_over_every_angle() {
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = move || {
            state ^= state >> 12;
            state ^= state << 25;
            state ^= state >> 27;
            state.wrapping_mul(0x2545_F491_4F6C_DD1D)
        };
        for k in 0..60_000_u32 {
            // Vectors of every size, from a few units to the whole of `i64`.
            let shift = |n: u64| (n >> 1) as i64 >> (n % 61);
            let (dx, dy) = (
                shift(next()) * [1, -1][(next() & 1) as usize],
                shift(next()),
            );
            let dy = if k % 7 == 0 { dx / 3 } else { dy };
            assert_eq!(Angle::of(dx, dy), of_by_bisection(dx, dy), "({dx}, {dy})");
        }
        // Along the axes and the diagonals, and just either side of them.
        for base in [1_i64, 3, 1000, 1 << 20, 1 << 40] {
            for (dx, dy) in [
                (1, 0),
                (0, 1),
                (1, 1),
                (-1, 1),
                (1, -1),
                (-1, -1),
                (1000, 1),
                (1000, 999),
                (999, 1000),
            ] {
                for (dx, dy) in [
                    (dx * base, dy * base),
                    (dx * base + 1, dy * base),
                    (dx * base, dy * base - 1),
                ] {
                    assert_eq!(Angle::of(dx, dy), of_by_bisection(dx, dy), "({dx}, {dy})");
                }
            }
        }
    }

    #[test]
    fn of_undoes_unit() {
        for k in 0..30_000_u32 {
            let angle = Angle(k.wrapping_mul(143_165));
            let (cos, sin) = angle.unit();
            let found = Angle::of(i64::from(cos), i64::from(sin)).unwrap();
            assert!(
                angle.between(found).abs() <= 8,
                "{angle:?} came back as {found:?}"
            );
        }
    }

    #[test]
    fn of_is_close_to_atan2_in_every_octant() {
        let mut worst = 0.0_f64;
        for dx in -40..=40_i64 {
            for dy in -40..=40_i64 {
                let Some(angle) = Angle::of(dx * 7_919, dy * 7_907) else {
                    continue;
                };
                let exact = ((dy * 7_907) as f64).atan2((dx * 7_919) as f64);
                let exact = exact.rem_euclid(std::f64::consts::TAU) / std::f64::consts::TAU * TURN;
                let off = (f64::from(angle.0) - exact + TURN * 1.5).rem_euclid(TURN) - TURN / 2.0;
                worst = worst.max(off.abs());
            }
        }
        // The table's own error, about 200 units, and a little over.
        assert!(worst <= 400.0, "worst error {worst}");
    }

    #[test]
    fn milliradians_are_rounded_to_the_nearest_unit() {
        assert_eq!(Angle::from_milliradians(0), Angle::ZERO);
        for mrad in [
            1_i64,
            100,
            1_571,
            3_142,
            6_283,
            6_284,
            12_566,
            -1,
            -1_571,
            -6_283,
            123_456_789,
            -987_654_321,
        ] {
            let turns = mrad as f64 / 1000.0 / std::f64::consts::TAU;
            let exact = (turns.rem_euclid(1.0) * TURN).round();
            let got = f64::from(Angle::from_milliradians(mrad).0);
            let off = (got - exact + TURN * 1.5).rem_euclid(TURN) - TURN / 2.0;
            assert!(off.abs() <= 1.0, "{mrad} mrad: {got} against {exact}");
        }
        // Whole turns drop out, however many, and the extremes do not overflow.
        let (a, b) = (
            Angle::from_milliradians(1_000_000),
            Angle::from_milliradians(2_000_000),
        );
        let sum = Angle::from_milliradians(3_000_000);
        assert!(sum.between(a + b).abs() <= 1);
        for mrad in [i64::MAX, i64::MIN] {
            let _ = Angle::from_milliradians(mrad);
        }
    }

    #[test]
    fn turns_per_tick_round_to_the_nearest_unit() {
        // 6 rad/s at 20 ticks a second.
        let exact = 6.0 / 20.0 / std::f64::consts::TAU * TURN;
        let got = f64::from(Angle::per_tick(6_000, 20).0);
        assert!((got - exact).abs() <= 1.0, "{got} against {exact}");
        // Enormous rates stop at a half turn.
        assert_eq!(Angle::per_tick(u32::MAX, 1), Angle::HALF);
        assert_eq!(Angle::per_tick(0, 20), Angle::ZERO);
    }

    #[test]
    fn between_takes_the_short_way() {
        let a = Angle(100);
        assert_eq!(a.between(Angle(250)), 150);
        assert_eq!(Angle(250).between(a), -150);
        // Across the wrap.
        assert_eq!(Angle(10).between(Angle(u32::MAX - 9)), -20);
        assert_eq!(Angle(u32::MAX - 9).between(Angle(10)), 20);
        // Exactly opposite is clockwise, from either side.
        assert_eq!(a.between(a + Angle::HALF), -(1_i64 << 31));
        assert_eq!((a + Angle::HALF).between(a), -(1_i64 << 31));
        // Just short of opposite goes the way it is nearer.
        assert_eq!(Angle::ZERO.between(Angle(u32::MAX >> 1)), (1_i64 << 31) - 1);
    }

    #[test]
    fn turn_toward_stops_at_the_limit_or_the_target() {
        let most = Angle(1000);
        assert_eq!(Angle(0).turn_toward(Angle(400), most), Angle(400));
        assert_eq!(Angle(0).turn_toward(Angle(5000), most), Angle(1000));
        assert_eq!(
            Angle(0).turn_toward(Angle(u32::MAX - 4999), most),
            Angle(u32::MAX - 999)
        );
        assert_eq!(Angle(0).turn_toward(Angle(1000), most), Angle(1000));
        // Opposite: clockwise, by the limit.
        assert_eq!(
            Angle(0).turn_toward(Angle::HALF, most),
            Angle(u32::MAX - 999)
        );
        // A half turn or more lets it turn all the way.
        assert_eq!(
            Angle(7).turn_toward(Angle(7) + Angle::HALF, Angle::HALF),
            Angle(7) + Angle::HALF
        );
        assert_eq!(Angle(0).turn_toward(Angle::QUARTER, Angle::ZERO), Angle(0));
    }

    #[test]
    fn arithmetic_wraps() {
        assert_eq!(Angle(u32::MAX) + Angle(2), Angle(1));
        assert_eq!(Angle(1) - Angle(2), Angle(u32::MAX));
        assert_eq!(-Angle(1), Angle(u32::MAX));
        assert_eq!(-Angle::ZERO, Angle::ZERO);
        assert_eq!(-Angle::HALF, Angle::HALF);
    }
}

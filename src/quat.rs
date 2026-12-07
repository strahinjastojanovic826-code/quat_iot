use crate::error::QuatError;
use core::ops::{BitAnd, BitOr, BitXor, Not};

/// A single 2-bit quaternary digit representing values 0, 1, 2, or 3
/// (binary `00`, `01`, `10`, `11`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum Quat {
    #[default]
    Zero = 0b00,
    One = 0b01,
    Two = 0b10,
    Three = 0b11,
}

impl Quat {
    /// Converts a `u8` (`0..=3`) into a `Quat`.
    pub const fn from_u8(value: u8) -> Result<Self, QuatError> {
        match value {
            0 => Ok(Self::Zero),
            1 => Ok(Self::One),
            2 => Ok(Self::Two),
            3 => Ok(Self::Three),
            _ => Err(QuatError::InvalidValue(value)),
        }
    }

    /// Converts a 2-bit pair (`high_bit`, `low_bit`, each `0` or `1`) into a `Quat`.
    pub const fn from_bits(high_bit: u8, low_bit: u8) -> Result<Self, QuatError> {
        if high_bit > 1 {
            return Err(QuatError::InvalidValue(high_bit));
        }
        if low_bit > 1 {
            return Err(QuatError::InvalidValue(low_bit));
        }
        Self::from_u8((high_bit << 1) | low_bit)
    }

    /// Returns the numeric value (`0..=3`).
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    /// Returns the 2-bit representation as `(high_bit, low_bit)`.
    pub const fn as_bits(self) -> (u8, u8) {
        let v = self as u8;
        ((v >> 1) & 0b01, v & 0b01)
    }

    /// Bitwise AND across the 2-bit quaternary value.
    pub const fn bit_and(self, rhs: Self) -> Self {
        match Self::from_u8(self.as_u8() & rhs.as_u8()) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }

    /// Bitwise OR across the 2-bit quaternary value.
    pub const fn bit_or(self, rhs: Self) -> Self {
        match Self::from_u8(self.as_u8() | rhs.as_u8()) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }

    /// Bitwise XOR across the 2-bit quaternary value.
    pub const fn bit_xor(self, rhs: Self) -> Self {
        match Self::from_u8(self.as_u8() ^ rhs.as_u8()) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }

    /// Bitwise NOT masked to the 2-bit quaternary range (`0b11`).
    pub const fn bit_not(self) -> Self {
        match Self::from_u8((!self.as_u8()) & 0b11) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }
}

impl TryFrom<u8> for Quat {
    type Error = QuatError;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        Self::from_u8(value)
    }
}

impl From<Quat> for u8 {
    fn from(quat: Quat) -> Self {
        quat.as_u8()
    }
}

impl BitAnd for Quat {
    type Output = Self;

    #[inline]
    fn bitand(self, rhs: Self) -> Self::Output {
        self.bit_and(rhs)
    }
}

impl BitOr for Quat {
    type Output = Self;

    #[inline]
    fn bitor(self, rhs: Self) -> Self::Output {
        self.bit_or(rhs)
    }
}

impl BitXor for Quat {
    type Output = Self;

    #[inline]
    fn bitxor(self, rhs: Self) -> Self::Output {
        self.bit_xor(rhs)
    }
}

impl Not for Quat {
    type Output = Self;

    #[inline]
    fn not(self) -> Self::Output {
        self.bit_not()
    }
}

impl Quat {
    /// Quaternary multiplexer: selects `a` when `sel` is `Zero` or `One`, and `b` when `Two` or `Three`.
    #[inline]
    pub const fn mux2(sel: Self, a: Self, b: Self) -> Self {
        match sel.as_u8() {
            0 | 1 => a,
            _ => b,
        }
    }

    /// Quaternary 4-way multiplexer selecting one of four inputs by `sel` (`0..=3`).
    #[inline]
    pub const fn mux4(sel: Self, q0: Self, q1: Self, q2: Self, q3: Self) -> Self {
        match sel.as_u8() {
            0 => q0,
            1 => q1,
            2 => q2,
            _ => q3,
        }
    }

    /// Saturating quaternary addition clamped to `Quat::Three` (`3`).
    #[inline]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        let sum = self.as_u8() + rhs.as_u8();
        if sum >= 3 {
            Self::Three
        } else {
            match Self::from_u8(sum) {
                Ok(q) => q,
                Err(_) => Self::Three,
            }
        }
    }

    /// Quaternary MIN (`min` of two quaternary values `0..=3`).
    #[inline]
    pub const fn min_quat(self, rhs: Self) -> Self {
        if self.as_u8() <= rhs.as_u8() {
            self
        } else {
            rhs
        }
    }

    /// Quaternary MAX (`max` of two quaternary values `0..=3`).
    #[inline]
    pub const fn max_quat(self, rhs: Self) -> Self {
        if self.as_u8() >= rhs.as_u8() {
            self
        } else {
            rhs
        }
    }

    /// Quaternary consensus operator (`x` when `self == rhs`, otherwise `Quat::Zero`).
    #[inline]
    pub const fn consensus(self, rhs: Self) -> Self {
        if self.as_u8() == rhs.as_u8() {
            self
        } else {
            Self::Zero
        }
    }

    /// Quaternary equality comparator returning `Quat::Three` if equal, `Quat::Zero` otherwise.
    #[inline]
    pub const fn cmp_eq_quat(self, rhs: Self) -> Self {
        if self.as_u8() == rhs.as_u8() {
            Self::Three
        } else {
            Self::Zero
        }
    }

    /// Quaternary greater-than comparator returning `Quat::Three` if `self > rhs`, `Quat::Zero` otherwise.
    #[inline]
    pub const fn cmp_gt_quat(self, rhs: Self) -> Self {
        if self.as_u8() > rhs.as_u8() {
            Self::Three
        } else {
            Self::Zero
        }
    }

    /// Modular quaternary addition `(self + rhs) mod 4`.
    #[inline]
    pub const fn wrapping_add_quat(self, rhs: Self) -> Self {
        let sum = (self.as_u8() + rhs.as_u8()) & 0b11;
        match Self::from_u8(sum) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }

    /// Modular quaternary subtraction `(self - rhs) mod 4`.
    #[inline]
    pub const fn wrapping_sub_quat(self, rhs: Self) -> Self {
        let diff = self.as_u8().wrapping_sub(rhs.as_u8()) & 0b11;
        match Self::from_u8(diff) {
            Ok(q) => q,
            Err(_) => Self::Zero,
        }
    }

    /// Arithmetic logic unit step over two `Quat` operands and a 2-bit opcode (`0..=3`):
    /// - `0`: `a + b` (saturating)
    /// - `1`: `(a - b) mod 4`
    /// - `2`: `min(a, b)`
    /// - `3`: `max(a, b)`
    #[inline]
    pub const fn alu_op(opcode: u8, a: Self, b: Self) -> Self {
        match opcode & 0b11 {
            0 => a.saturating_add(b),
            1 => a.wrapping_sub_quat(b),
            2 => a.min_quat(b),
            _ => a.max_quat(b),
        }
    }
}
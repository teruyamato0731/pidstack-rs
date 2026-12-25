use core::ops::{Add, Div, Mul, Neg, Sub};

mod sealed {
    pub trait Sealed {}
    impl Sealed for f32 {}
    impl Sealed for f64 {}
}

/// Floating-point scalar supported by the control algorithms.
///
/// The trait is sealed to IEEE binary32 and binary64. It is not an
/// extension point for arbitrary numeric representations.
pub trait Real:
    sealed::Sealed
    + Copy
    + PartialOrd
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    /// Zero.
    const ZERO: Self;
    /// One.
    const ONE: Self;
    /// Positive infinity.
    const INFINITY: Self;
    /// Whether the scalar is neither infinite nor NaN.
    fn is_finite(self) -> bool;
    /// Absolute value.
    fn abs(self) -> Self;
    /// Square root.
    fn sqrt(self) -> Self;
    /// Magnitude of self with the sign of the second operand.
    fn copysign(self, sign: Self) -> Self;
    /// Fused multiply-add with a single rounding.
    fn mul_add(self, multiplier: Self, addend: Self) -> Self;
}

macro_rules! impl_real {
    ($t:ty, $fma:path, $sqrt:path) => {
        impl Real for $t {
            const ZERO: Self = 0.0;
            const ONE: Self = 1.0;
            const INFINITY: Self = Self::INFINITY;

            fn is_finite(self) -> bool {
                <$t>::is_finite(self)
            }

            fn abs(self) -> Self {
                <$t>::abs(self)
            }

            fn sqrt(self) -> Self {
                $sqrt(self)
            }

            fn copysign(self, sign: Self) -> Self {
                <$t>::copysign(self, sign)
            }

            fn mul_add(self, multiplier: Self, addend: Self) -> Self {
                $fma(self, multiplier, addend)
            }
        }
    };
}
impl_real!(f32, libm::fmaf, libm::sqrtf);
impl_real!(f64, libm::fma, libm::sqrt);

//! Drivers for the I2C chips of Xteink readers on top of `embedded-hal` 1.0: the GT911 touch
//! controller, the BQ27220 and CW2017 fuel gauges and the BM8563 and DS3231 real-time clocks.
//!
//! Each driver owns an [`embedded_hal::i2c::I2c`] bus and sends the same register sequences as
//! the firmware it was ported from. None of them needs `std` or an allocator.

#![cfg_attr(not(test), no_std)]

pub mod bq27220;
pub mod cw2017;
pub mod gt911;
pub mod rtc;

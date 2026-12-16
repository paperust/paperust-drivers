//! Calendar time and the real-time clocks on I2C that keep UTC while a reader sleeps: the
//! BM8563 (PCF8563 compatible) of Xteink X4 Pro and the DS3231 of Xteink X3.
//!
//! Ported from `RtcBackend.cpp` (the BM8563 and DS3231 branches) and `ClockPolicy.h` of the C++
//! firmware, with their tests.

use embedded_hal::i2c::I2c;

/// I2C address of the BM8563.
pub const BM8563_ADDRESS: u8 = 0x51;
/// I2C address of the DS3231.
pub const DS3231_ADDRESS: u8 = 0x68;

/// A UTC calendar time. `weekday` counts from Sunday = 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DateTime {
    pub year: u16,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub weekday: u8,
}

pub const fn is_leap_year(year: u16) -> bool {
    year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400))
}

pub const fn days_in_month(year: u16, month: u8) -> u8 {
    const DAYS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    match month {
        2 if is_leap_year(year) => 29,
        1..=12 => DAYS[month as usize - 1],
        _ => 0,
    }
}

impl DateTime {
    /// `clock_policy::isValid`.
    pub const fn is_valid(&self) -> bool {
        self.year >= 1970
            && self.year <= 2099
            && self.month >= 1
            && self.month <= 12
            && self.day >= 1
            && self.day <= days_in_month(self.year, self.month)
            && self.hour < 24
            && self.minute < 60
            && self.second < 60
            && self.weekday < 7
    }

    /// `clock_policy::toUnixSeconds`; `None` for an invalid time.
    pub const fn to_unix_seconds(&self) -> Option<i64> {
        if !self.is_valid() {
            return None;
        }
        let month = self.month as u32;
        let year = self.year as i64 - (month <= 2) as i64;
        let era = year / 400;
        let year_of_era = (year - era * 400) as u32;
        let day_of_year = (153 * (if month > 2 { month - 3 } else { month + 9 }) + 2) / 5 + self.day as u32 - 1;
        let day_of_era = year_of_era * 365 + year_of_era / 4 - year_of_era / 100 + day_of_year;
        let days = era * 146_097 + day_of_era as i64 - 719_468;
        Some(days * 86_400 + self.hour as i64 * 3600 + self.minute as i64 * 60 + self.second as i64)
    }

    /// The calendar time of `seconds` since 1970 (`gmtime_r`); `None` outside years 0 to 65535.
    pub fn from_unix_seconds(seconds: i64) -> Option<Self> {
        let days = seconds.div_euclid(86_400);
        let time = seconds.rem_euclid(86_400);
        // Days to civil date (H. Hinnant's algorithm).
        let z = days.checked_add(719_468)?;
        let era = z.div_euclid(146_097);
        let day_of_era = z.rem_euclid(146_097);
        let year_of_era = (day_of_era - day_of_era / 1460 + day_of_era / 36_524 - day_of_era / 146_096) / 365;
        let day_of_year = day_of_era - (365 * year_of_era + year_of_era / 4 - year_of_era / 100);
        let mp = (5 * day_of_year + 2) / 153;
        let day = day_of_year - (153 * mp + 2) / 5 + 1;
        let month = if mp < 10 { mp + 3 } else { mp - 9 };
        let year = year_of_era.checked_add(era.checked_mul(400)?)? + i64::from(month <= 2);
        Some(Self {
            year: u16::try_from(year).ok()?,
            month: month as u8,
            day: day as u8,
            hour: (time / 3600) as u8,
            minute: (time / 60 % 60) as u8,
            second: (time % 60) as u8,
            // 1970-01-01 was a Thursday.
            weekday: (days + 4).rem_euclid(7) as u8,
        })
    }
}

pub const fn bcd_to_decimal(value: u8) -> u8 {
    (value >> 4) * 10 + (value & 0x0F)
}

pub const fn decimal_to_bcd(value: u8) -> u8 {
    ((value / 10) << 4) | (value % 10)
}

/// What went wrong with a clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The bus failed.
    Bus(E),
    /// [`Rtc::begin`] did not find the clock; nothing was sent.
    NotStarted,
    /// The clock lost its time since it was last set: the BM8563 saw its supply drop (the VL
    /// bit), or the DS3231 oscillator stopped.
    TimeLost,
    /// A write longer than the seven time registers; nothing was sent. The drivers never make
    /// one.
    TooLong,
}

impl<E> From<E> for Error<E> {
    fn from(error: E) -> Self {
        Self::Bus(error)
    }
}

/// A clock that keeps UTC: [`Bm8563`] and [`Ds3231`].
pub trait Rtc {
    type Error;

    /// Finds the clock and sets it up to run. Until it succeeds, `read` and `write` give
    /// [`Error::NotStarted`] without touching the bus.
    fn begin(&mut self) -> Result<(), Self::Error>;

    /// The stored time. It is not checked: see [`DateTime::is_valid`].
    fn read(&mut self) -> Result<DateTime, Self::Error>;

    /// Stores `value` and clears the flag of a lost time.
    fn write(&mut self, value: &DateTime) -> Result<(), Self::Error>;

    /// The UTC seconds of a stored valid time (`Clock::init` reading).
    fn read_unix_seconds(&mut self) -> Option<i64> {
        self.read().ok()?.to_unix_seconds()
    }
}

/// One clock chip at its address: 8-bit register numbers, consecutive registers in one transfer.
struct Registers<I2C> {
    i2c: I2C,
    address: u8,
    /// [`Rtc::begin`] found the chip.
    available: bool,
}

impl<I2C: I2c> Registers<I2C> {
    const fn new(i2c: I2C, address: u8) -> Self {
        Self { i2c, address, available: false }
    }

    /// `RtcBackend::begin`: the chip is there if `probe` reads; then `control` is written to
    /// `control_register`. As in C++, a failed write of the control register still counts as
    /// found.
    fn begin(&mut self, probe: u8, control_register: u8, control: u8) -> Result<(), Error<I2C::Error>> {
        let mut status = [0];
        let found = self.read(probe, &mut status);
        self.available = found.is_ok();
        found?;
        let _ = self.write(control_register, &[control]);
        Ok(())
    }

    fn started(&self) -> Result<(), Error<I2C::Error>> {
        if self.available { Ok(()) } else { Err(Error::NotStarted) }
    }

    fn read(&mut self, register: u8, out: &mut [u8]) -> Result<(), I2C::Error> {
        self.i2c.write_read(self.address, &[register], out)
    }

    /// Writes up to seven registers from `register` on, with the register number, in one write.
    fn write(&mut self, register: u8, data: &[u8]) -> Result<(), Error<I2C::Error>> {
        let mut frame = [0u8; 8];
        let body = frame.get_mut(1..=data.len()).ok_or(Error::TooLong)?;
        body.copy_from_slice(data);
        frame[0] = register;
        Ok(self.i2c.write(self.address, &frame[..=data.len()])?)
    }
}

/// BM8563 (PCF8563 compatible) at [`BM8563_ADDRESS`].
pub struct Bm8563<I2C> {
    registers: Registers<I2C>,
}

impl<I2C: I2c> Bm8563<I2C> {
    pub fn new(i2c: I2C) -> Self {
        Self { registers: Registers::new(i2c, BM8563_ADDRESS) }
    }

    /// The bus back.
    pub fn release(self) -> I2C {
        self.registers.i2c
    }
}

impl<I2C: I2c> Rtc for Bm8563<I2C> {
    type Error = Error<I2C::Error>;

    /// `RtcBackend::begin`: the clock answers at its first control register; clears its second
    /// control register (the clock runs, no test mode).
    fn begin(&mut self) -> Result<(), Self::Error> {
        self.registers.begin(0x00, 0x0D, 0x00)
    }

    /// `RtcBackend::read`; [`Error::TimeLost`] after the clock lost power (the VL bit).
    fn read(&mut self) -> Result<DateTime, Self::Error> {
        self.registers.started()?;
        let mut raw = [0u8; 7];
        self.registers.read(0x02, &mut raw)?;
        if raw[0] & 0x80 != 0 {
            return Err(Error::TimeLost);
        }
        Ok(DateTime {
            second: bcd_to_decimal(raw[0] & 0x7F),
            minute: bcd_to_decimal(raw[1] & 0x7F),
            hour: bcd_to_decimal(raw[2] & 0x3F),
            day: bcd_to_decimal(raw[3] & 0x3F),
            weekday: raw[4] & 0x07,
            month: bcd_to_decimal(raw[5] & 0x1F),
            year: 2000 + u16::from(bcd_to_decimal(raw[6])),
        })
    }

    /// `RtcBackend::write`; clears the VL bit.
    fn write(&mut self, value: &DateTime) -> Result<(), Self::Error> {
        self.registers.started()?;
        let data = [
            decimal_to_bcd(value.second),
            decimal_to_bcd(value.minute),
            decimal_to_bcd(value.hour),
            decimal_to_bcd(value.day),
            decimal_to_bcd(value.weekday),
            decimal_to_bcd(value.month),
            decimal_to_bcd((value.year % 100) as u8),
        ];
        self.registers.write(0x02, &data)
    }
}

/// DS3231 control register: `begin` writes [`DS3231_CONTROL`] to it.
const DS3231_CONTROL_REGISTER: u8 = 0x0E;
/// The oscillator runs on the backup battery, no square wave, the alarm interrupt pin in use
/// (INTCN set), as `RtcBackend::begin` sets it.
const DS3231_CONTROL: u8 = 0x04;
const DS3231_STATUS_REGISTER: u8 = 0x0F;
/// Status bit: the oscillator stopped (power lost) since the time was last set.
const DS3231_OSCILLATOR_STOPPED: u8 = 0x80;

/// DS3231 at [`DS3231_ADDRESS`]. Weekdays are 1 to 7 in the chip, Sunday = 7.
pub struct Ds3231<I2C> {
    registers: Registers<I2C>,
}

impl<I2C: I2c> Ds3231<I2C> {
    pub fn new(i2c: I2C) -> Self {
        Self { registers: Registers::new(i2c, DS3231_ADDRESS) }
    }

    /// The bus back.
    pub fn release(self) -> I2C {
        self.registers.i2c
    }
}

impl<I2C: I2c> Rtc for Ds3231<I2C> {
    type Error = Error<I2C::Error>;

    /// `RtcBackend::begin`: the status register reads; sets the control register.
    fn begin(&mut self) -> Result<(), Self::Error> {
        self.registers.begin(DS3231_STATUS_REGISTER, DS3231_CONTROL_REGISTER, DS3231_CONTROL)
    }

    /// `RtcBackend::read`; [`Error::TimeLost`] while the oscillator-stop flag is set.
    fn read(&mut self) -> Result<DateTime, Self::Error> {
        self.registers.started()?;
        let mut raw = [0u8; 7];
        let mut status = [0u8];
        self.registers.read(0x00, &mut raw)?;
        self.registers.read(DS3231_STATUS_REGISTER, &mut status)?;
        if status[0] & DS3231_OSCILLATOR_STOPPED != 0 {
            return Err(Error::TimeLost);
        }
        Ok(DateTime {
            second: bcd_to_decimal(raw[0] & 0x7F),
            minute: bcd_to_decimal(raw[1] & 0x7F),
            hour: bcd_to_decimal(raw[2] & 0x3F),
            weekday: bcd_to_decimal(raw[3] & 0x07) % 7,
            day: bcd_to_decimal(raw[4] & 0x3F),
            month: bcd_to_decimal(raw[5] & 0x1F),
            year: 2000 + u16::from(bcd_to_decimal(raw[6])),
        })
    }

    /// `RtcBackend::write`; clears the oscillator-stop flag after the time took, keeping the
    /// other status bits.
    fn write(&mut self, value: &DateTime) -> Result<(), Self::Error> {
        self.registers.started()?;
        let data = [
            decimal_to_bcd(value.second),
            decimal_to_bcd(value.minute),
            decimal_to_bcd(value.hour),
            decimal_to_bcd(if value.weekday == 0 { 7 } else { value.weekday }),
            decimal_to_bcd(value.day),
            decimal_to_bcd(value.month),
            decimal_to_bcd((value.year % 100) as u8),
        ];
        self.registers.write(0x00, &data)?;
        let mut status = [0u8];
        self.registers.read(DS3231_STATUS_REGISTER, &mut status)?;
        self.registers.write(DS3231_STATUS_REGISTER, &[status[0] & !DS3231_OSCILLATOR_STOPPED])
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal::i2c::{ErrorKind, Operation};
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    fn at(year: u16, month: u8, day: u8, hour: u8, minute: u8, second: u8, weekday: u8) -> DateTime {
        DateTime { year, month, day, hour, minute, second, weekday }
    }

    #[test]
    fn clock_policy_as_in_cpp() {
        assert!(at(2024, 2, 29, 23, 59, 59, 4).is_valid(), "a valid leap day");
        assert!(!at(2023, 2, 29, 0, 0, 0, 3).is_valid(), "an invalid leap day");
        assert!(!at(2024, 1, 1, 24, 0, 0, 1).is_valid(), "an invalid hour");
        assert_eq!(at(1970, 1, 1, 0, 0, 0, 4).to_unix_seconds(), Some(0));
        assert_eq!(at(2000, 2, 29, 0, 0, 0, 2).to_unix_seconds(), Some(951_782_400));
        assert_eq!(at(2100, 1, 1, 0, 0, 0, 5).to_unix_seconds(), None);
    }

    #[test]
    fn calendar_round_trips() {
        assert_eq!(DateTime::from_unix_seconds(1_772_892_309), Some(at(2026, 3, 7, 14, 5, 9, 6)));
        assert_eq!(DateTime::from_unix_seconds(4_102_444_799), Some(at(2099, 12, 31, 23, 59, 59, 4)));
        assert_eq!(DateTime::from_unix_seconds(-1), Some(at(1969, 12, 31, 23, 59, 59, 3)));
        assert_eq!(DateTime::from_unix_seconds(i64::MAX), None);
        assert_eq!(DateTime::from_unix_seconds(i64::MIN), None);
        for seconds in (0..4_102_444_800).step_by(86_400 * 7 + 3_607) {
            let time = DateTime::from_unix_seconds(seconds).unwrap();
            assert_eq!(time.to_unix_seconds(), Some(seconds), "{time:?}");
        }
    }

    #[test]
    fn bcd_as_in_cpp() {
        for value in 0..100 {
            assert_eq!(bcd_to_decimal(decimal_to_bcd(value)), value);
        }
        assert_eq!(bcd_to_decimal(0x23), 23);
        assert_eq!(decimal_to_bcd(59), 0x59);
    }

    /// A register file behind an I2C address, like the fake `Wire` of the C++ tests: a write
    /// sets the register pointer and stores what follows, a read goes on from the pointer.
    struct FakeChip {
        address: u8,
        registers: [u8; 16],
        present: bool,
    }

    impl FakeChip {
        fn new(address: u8, present: bool) -> Self {
            Self { address, registers: [0; 16], present }
        }
    }

    impl embedded_hal::i2c::ErrorType for FakeChip {
        type Error = ErrorKind;
    }

    impl I2c for FakeChip {
        fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
            if !self.present || address != self.address {
                return Err(ErrorKind::Other);
            }
            let mut pointer = None;
            for operation in operations {
                match operation {
                    Operation::Write(bytes) => {
                        let (register, data) = bytes.split_first().ok_or(ErrorKind::Other)?;
                        let start = usize::from(*register);
                        let target = self.registers.get_mut(start..start + data.len()).ok_or(ErrorKind::Other)?;
                        target.copy_from_slice(data);
                        pointer = Some(start);
                    }
                    Operation::Read(out) => {
                        let start = pointer.ok_or(ErrorKind::Other)?;
                        let source = self.registers.get(start..start + out.len()).ok_or(ErrorKind::Other)?;
                        out.copy_from_slice(source);
                    }
                }
            }
            Ok(())
        }
    }

    #[test]
    fn bm8563_as_in_cpp() {
        let mut absent = Bm8563::new(FakeChip::new(BM8563_ADDRESS, false));
        assert_eq!(absent.begin(), Err(Error::Bus(ErrorKind::Other)));
        assert_eq!(absent.read(), Err(Error::NotStarted));

        let mut rtc = Bm8563::new(FakeChip::new(BM8563_ADDRESS, true));
        rtc.registers.i2c.registers[0x0D] = 0x80;
        assert_eq!(rtc.begin(), Ok(()));
        assert_eq!(rtc.registers.i2c.registers[0x0D], 0, "begin clears the control register");
        rtc.registers.i2c.registers[0x02] = 0x80;
        assert_eq!(rtc.read(), Err(Error::TimeLost), "voltage loss invalidates saved time");
        let value = at(2026, 10, 25, 12, 34, 56, 0);
        assert_eq!(rtc.write(&value), Ok(()), "new time repairs the invalid-time flag");
        assert_eq!(rtc.read(), Ok(value), "Sunday and the day round-trip");
        assert_eq!(rtc.registers.i2c.registers[0x02..0x09], [0x56, 0x34, 0x12, 0x25, 0x00, 0x10, 0x26]);
        assert_eq!(rtc.read_unix_seconds(), value.to_unix_seconds());
        rtc.registers.i2c.registers[0x07] = 0x13;
        assert_eq!(rtc.read_unix_seconds(), None, "month 13 is not a time");
    }

    #[test]
    fn ds3231_as_in_cpp() {
        let mut absent = Ds3231::new(FakeChip::new(DS3231_ADDRESS, false));
        assert!(absent.begin().is_err());
        assert_eq!(absent.read(), Err(Error::NotStarted));
        assert_eq!(absent.write(&at(2026, 1, 1, 0, 0, 0, 4)), Err(Error::NotStarted));

        let mut rtc = Ds3231::new(FakeChip::new(DS3231_ADDRESS, true));
        assert_eq!(rtc.begin(), Ok(()));
        assert_eq!(rtc.registers.i2c.registers[0x0E], 0x04, "begin sets the control register");
        rtc.registers.i2c.registers[0x0F] = 0x88;
        assert_eq!(rtc.read(), Err(Error::TimeLost), "a stopped oscillator invalidates saved time");
        let sunday = at(2026, 10, 25, 12, 34, 56, 0);
        assert_eq!(rtc.write(&sunday), Ok(()), "new time clears the oscillator-stop flag");
        assert_eq!(rtc.registers.i2c.registers[0x0F], 0x08, "other status bits stay");
        assert_eq!(rtc.registers.i2c.registers[0x00..0x07], [0x56, 0x34, 0x12, 0x07, 0x25, 0x10, 0x26]);
        assert_eq!(rtc.read(), Ok(sunday), "Sunday is 7 in the chip and 0 here");
        let saturday = at(2099, 12, 31, 23, 59, 59, 6);
        assert_eq!(rtc.write(&saturday), Ok(()));
        assert_eq!(rtc.read_unix_seconds(), saturday.to_unix_seconds());
        // Century and 12-hour bits are masked off as in C++.
        rtc.registers.i2c.registers[0x05] = 0x81;
        assert_eq!(rtc.read().map(|time| time.month), Ok(1));
        rtc.registers.i2c.registers[0x05] = 0x13;
        assert_eq!(rtc.read_unix_seconds(), None, "month 13 is not a time");
    }

    #[test]
    fn a_write_longer_than_the_time_registers_sends_nothing() {
        let mut registers = Registers::new(Mock::new(&[]), BM8563_ADDRESS);
        assert_eq!(registers.write(0x00, &[0; 8]), Err(Error::TooLong));
        registers.i2c.done();
    }

    #[test]
    fn bm8563_transactions() {
        let expectations = [
            // begin: the first control register reads, the second is cleared.
            Transaction::write_read(BM8563_ADDRESS, vec![0x00], vec![0x00]),
            Transaction::write(BM8563_ADDRESS, vec![0x0D, 0x00]),
            // read: seven time registers from 0x02 on.
            Transaction::write_read(BM8563_ADDRESS, vec![0x02], vec![0x56, 0x34, 0x12, 0x25, 0x00, 0x10, 0x26]),
            // write: the register number and seven bytes in one write.
            Transaction::write(BM8563_ADDRESS, vec![0x02, 0x09, 0x08, 0x07, 0x01, 0x04, 0x01, 0x26]),
            // A failed read is a bus error.
            Transaction::write_read(BM8563_ADDRESS, vec![0x02], vec![0; 7]).with_error(ErrorKind::Other),
        ];
        let mut rtc = Bm8563::new(Mock::new(&expectations));
        assert_eq!(rtc.begin(), Ok(()));
        assert_eq!(rtc.read(), Ok(at(2026, 10, 25, 12, 34, 56, 0)));
        assert_eq!(rtc.write(&at(2026, 1, 1, 7, 8, 9, 4)), Ok(()));
        assert_eq!(rtc.read(), Err(Error::Bus(ErrorKind::Other)));
        rtc.release().done();

        // A failed write of the control register still finds the clock, as in C++.
        let expectations = [
            Transaction::write_read(BM8563_ADDRESS, vec![0x00], vec![0x00]),
            Transaction::write(BM8563_ADDRESS, vec![0x0D, 0x00]).with_error(ErrorKind::Other),
        ];
        let mut rtc = Bm8563::new(Mock::new(&expectations));
        assert_eq!(rtc.begin(), Ok(()));
        rtc.release().done();
    }

    #[test]
    fn ds3231_transactions() {
        let expectations = [
            // begin: the status register reads, the control register is set.
            Transaction::write_read(DS3231_ADDRESS, vec![0x0F], vec![0x88]),
            Transaction::write(DS3231_ADDRESS, vec![0x0E, 0x04]),
            // read: the time registers, then the status.
            Transaction::write_read(DS3231_ADDRESS, vec![0x00], vec![0x56, 0x34, 0x12, 0x07, 0x25, 0x10, 0x26]),
            Transaction::write_read(DS3231_ADDRESS, vec![0x0F], vec![0x08]),
            // write: the time, then the status with the oscillator-stop flag cleared.
            Transaction::write(DS3231_ADDRESS, vec![0x00, 0x09, 0x08, 0x07, 0x04, 0x01, 0x01, 0x26]),
            Transaction::write_read(DS3231_ADDRESS, vec![0x0F], vec![0x88]),
            Transaction::write(DS3231_ADDRESS, vec![0x0F, 0x08]),
            // A failed time write stops before the status.
            Transaction::write(DS3231_ADDRESS, vec![0x00, 0x09, 0x08, 0x07, 0x04, 0x01, 0x01, 0x26])
                .with_error(ErrorKind::Other),
        ];
        let mut rtc = Ds3231::new(Mock::new(&expectations));
        assert_eq!(rtc.begin(), Ok(()));
        assert_eq!(rtc.read(), Ok(at(2026, 10, 25, 12, 34, 56, 0)));
        let value = at(2026, 1, 1, 7, 8, 9, 4);
        assert_eq!(rtc.write(&value), Ok(()));
        assert_eq!(rtc.write(&value), Err(Error::Bus(ErrorKind::Other)));
        rtc.release().done();

        // A clock that does not answer is never written.
        let expectations = [Transaction::write_read(DS3231_ADDRESS, vec![0x0F], vec![0]).with_error(ErrorKind::Other)];
        let mut rtc = Ds3231::new(Mock::new(&expectations));
        assert_eq!(rtc.begin(), Err(Error::Bus(ErrorKind::Other)));
        assert_eq!(rtc.write(&value), Err(Error::NotStarted));
        rtc.release().done();
    }
}

//! CW2017 fuel gauge of Xteink X4 Pro: its charge and voltage registers, the battery profile in
//! its memory, and the health checks that restart a gauge that stopped.
//!
//! Ported from `Cw2017Backend.cpp` and `Cw2017Policy.h` of the C++ firmware, with its tests. The
//! gauge keeps a battery profile in its own memory; writing it (and restarting the gauge) is
//! allowed only with [`Config::allow_configuration`].

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

/// I2C address of the CW2017.
pub const ADDRESS: u8 = 0x63;

/// A battery profile: the 80 bytes of the gauge's battery information registers.
pub type Profile = [u8; 80];

const VERSION: u8 = 0x00;
const VCELL: u8 = 0x02;
const SOC: u8 = 0x04;
const MODE: u8 = 0x08;
const SOC_ALERT: u8 = 0x0B;
const BAT_INFO: u8 = 0x10;
const UPDATE_FLAG: u8 = 0x80;

/// Unhealthy polls after which an initialized gauge is set up again.
const UNHEALTHY_POLL_LIMIT: u8 = 3;
/// Failed recovery attempts wait from 1 s to 32 s before the next one.
const MAX_RECOVERY_BACKOFF_SHIFT: u8 = 5;

/// True when the version register says the gauge is running.
pub const fn version_is_running(version: u8) -> bool {
    version & 0xFD == 0x0D
}

/// Millivolts from the 14-bit VCELL register, by the maker's formula.
pub const fn millivolts(raw: u16) -> u16 {
    let raw14 = (raw & 0x3FFF) as u32;
    ((raw14 * 5 + 8) >> 4) as u16
}

/// What the gauge must hold and what the driver may change.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    /// The profile the gauge must hold; `None` keeps the factory calibration (X4 Classic).
    pub profile: Option<&'static Profile>,
    /// The profile may be written and the gauge restarted.
    pub allow_configuration: bool,
}

/// The CW2017 gauge and the policy that keeps its readings sane: the first poll sets the gauge
/// up (checks the profile, writes it and restarts the gauge when allowed), and a gauge that
/// stays unhealthy for three charge polls is set up again, failed attempts backing off from 1 s
/// to 32 s.
///
/// Each `state_of_charge` or `voltage` call is one poll; the board decides how often it polls
/// (once a second in the C++ firmware) and what it shows between polls. A failed transfer is no
/// error: it is a poll without a value, and the gauge is tried again at the next one.
pub struct Cw2017<I2C, D> {
    i2c: I2C,
    delay: D,
    config: Config,
    initialized: bool,
    last_init_attempt_ms: u32,
    ever_initialized: bool,
    unhealthy_polls: u8,
    recovery_failures: u8,
    restart_pending: bool,
}

impl<I2C: I2c, D: DelayNs> Cw2017<I2C, D> {
    pub fn new(i2c: I2C, delay: D, config: Config) -> Self {
        Self {
            i2c,
            delay,
            config,
            initialized: false,
            last_init_attempt_ms: 0,
            ever_initialized: false,
            unhealthy_polls: 0,
            recovery_failures: 0,
            restart_pending: false,
        }
    }

    pub fn i2c_mut(&mut self) -> &mut I2C {
        &mut self.i2c
    }

    pub fn delay_mut(&mut self) -> &mut D {
        &mut self.delay
    }

    /// The bus and the delay back.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Reads one register; `None` on a bus error.
    fn read(&mut self, register: u8) -> Option<u8> {
        let mut value = [0u8];
        self.i2c.write_read(ADDRESS, &[register], &mut value).ok()?;
        Some(value[0])
    }

    /// Writes one register; false on a bus error.
    fn write(&mut self, register: u8, value: u8) -> bool {
        self.i2c.write(ADDRESS, &[register, value]).is_ok()
    }

    fn ensure_profile(&mut self, now: u32) -> bool {
        if self.initialized {
            return true;
        }
        let shift = self.recovery_failures.min(MAX_RECOVERY_BACKOFF_SHIFT);
        if self.last_init_attempt_ms != 0 && now.wrapping_sub(self.last_init_attempt_ms) < (1000u32 << shift) {
            return false;
        }
        self.last_init_attempt_ms = now;
        if self.ever_initialized && self.recovery_failures < MAX_RECOVERY_BACKOFF_SHIFT {
            self.recovery_failures += 1;
        }
        if !self.attempt_init() {
            return false;
        }
        self.ever_initialized = true;
        self.initialized = true;
        true
    }

    fn attempt_init(&mut self) -> bool {
        // One failed read ends the attempt, as the C++ `||` chain does.
        let Some(mode) = self.read(MODE) else { return false };
        let Some(version) = self.read(VERSION) else { return false };
        let Some(alert) = self.read(SOC_ALERT) else { return false };
        let running = version_is_running(version);
        let Some(profile) = self.config.profile else {
            // The factory calibration stays: no profile write, no restart.
            return mode == 0 && alert & UPDATE_FLAG != 0 && running;
        };
        let mut profile_matches = alert & UPDATE_FLAG != 0;
        if profile_matches {
            for (offset, &expected) in (0u8..).zip(profile.iter()) {
                let Some(stored) = self.read(BAT_INFO + offset) else { return false };
                if stored != expected {
                    profile_matches = false;
                    break;
                }
            }
        }
        if !self.config.allow_configuration {
            return profile_matches && mode == 0 && running;
        }
        if !profile_matches {
            for (offset, &value) in (0u8..).zip(profile.iter()) {
                if !self.write(BAT_INFO + offset, value) {
                    return false;
                }
            }
            if !self.write(SOC_ALERT, UPDATE_FLAG) {
                return false;
            }
        }
        if profile_matches && mode == 0 && running && !self.restart_pending {
            return true;
        }
        for (value, wait) in [(0xF0, true), (0x30, true), (0x00, false)] {
            if !self.write(MODE, value) {
                return false;
            }
            if wait {
                self.delay.delay_ms(20);
            }
        }
        self.restart_pending = false;
        if !self.ever_initialized {
            self.ever_initialized = true;
            self.recovery_failures = 1;
        }
        self.delay.delay_ms(20);
        self.wait_version()
    }

    fn wait_version(&mut self) -> bool {
        for _ in 0..50 {
            if self.read(VERSION).is_some_and(version_is_running) {
                return true;
            }
            self.delay.delay_ms(20);
        }
        false
    }

    /// One poll of the charge at `now_ms`, a millisecond clock that may wrap: the percentage
    /// (0 to 100) of a healthy gauge, or `None`. The first poll sets the gauge up; an unhealthy
    /// gauge counts towards a new setup, which may restart it and block up to about 1.1 s.
    pub fn state_of_charge(&mut self, now_ms: u32) -> Option<u8> {
        let was_initialized = self.initialized;
        if !self.ever_initialized {
            self.ensure_profile(now_ms);
        }
        if !self.ever_initialized {
            return None;
        }
        // Health is read before a recovery attempt can restart the gauge.
        let (mode, version, soc) = self.read(MODE).and_then(|mode| {
            let version = self.read(VERSION)?;
            Some((mode, version, self.read(SOC)?))
        })?;
        let healthy = mode == 0 && version_is_running(version);
        if healthy && soc <= 100 {
            self.unhealthy_polls = 0;
            self.recovery_failures = 0;
            self.restart_pending = false;
            self.initialized = true;
            return Some(soc);
        }
        if was_initialized && (!healthy || self.config.profile.is_some()) {
            self.unhealthy_polls += 1;
            if self.unhealthy_polls >= UNHEALTHY_POLL_LIMIT {
                self.unhealthy_polls = 0;
                self.restart_pending = healthy;
                self.initialized = false;
            }
        }
        if !self.initialized
            && self.ensure_profile(now_ms)
            && let Some(recovered) = self.read(SOC).filter(|soc| *soc <= 100)
        {
            self.recovery_failures = 0;
            return Some(recovered);
        }
        None
    }

    /// One poll of the battery voltage at `now_ms`, in millivolts, or `None`. Before the first
    /// setup it tries one; after it only the charge poll starts a recovery, and an
    /// uninitialized gauge is not read.
    pub fn voltage(&mut self, now_ms: u32) -> Option<u16> {
        let ready = if self.ever_initialized { self.initialized } else { self.ensure_profile(now_ms) };
        if !ready {
            return None;
        }
        let high = self.read(VCELL)?;
        let low = self.read(VCELL + 1)?;
        Some(millivolts(u16::from(high) << 8 | u16::from(low)))
    }
}

#[cfg(test)]
mod tests {
    use embedded_hal::i2c::{ErrorKind, ErrorType, Operation};
    use embedded_hal_mock::eh1::delay::{CheckedDelay, Transaction as Wait};
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    /// The battery profile of X4 Pro (`kCw2017BatteryProfile`), as the tests' stored profile.
    const PROFILE: Profile = [
        0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xaa, 0xbf, 0xb5, 0xb4, 0xa4, 0x9c, 0xeb, 0xe2, //
        0xdf, 0xe5, 0xca, 0xa0, 0x8a, 0x62, 0x53, 0x48, 0x40, 0x3a, 0x32, 0xb1, 0xae, 0xda, 0xb5, 0xff, //
        0xff, 0xff, 0xe8, 0xdb, 0xd9, 0xd6, 0xd4, 0xd2, 0xd0, 0xcb, 0xc3, 0xbc, 0x9e, 0x87, 0x7b, 0x71, //
        0x72, 0x7c, 0x8c, 0xa3, 0xb7, 0xc8, 0xa5, 0x4f, 0x00, 0x00, 0xab, 0x02, 0x00, 0x00, 0x00, 0x00, //
        0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x23,
    ];

    const PRO: Config = Config { profile: Some(&PROFILE), allow_configuration: true };
    const CLASSIC: Config = Config { profile: None, allow_configuration: true };

    fn read(register: u8, value: u8) -> Transaction {
        Transaction::write_read(ADDRESS, vec![register], vec![value])
    }

    fn write(register: u8, value: u8) -> Transaction {
        Transaction::write(ADDRESS, vec![register, value])
    }

    /// Mode, version and alert of a running gauge that holds its profile.
    fn running() -> Vec<Transaction> {
        vec![read(MODE, 0), read(VERSION, 0x0D), read(SOC_ALERT, UPDATE_FLAG)]
    }

    #[test]
    fn policy_helpers() {
        assert!(version_is_running(0x0D));
        assert!(version_is_running(0x0F));
        assert!(!version_is_running(0xA0));
        assert_eq!(millivolts(0x3333), 4096, "VCELL conversion uses the OEM formula");
    }

    #[test]
    fn a_matching_profile_is_only_read() {
        let mut expectations = running();
        expectations.extend((0u8..).zip(PROFILE).map(|(offset, byte)| read(BAT_INFO + offset, byte)));
        expectations.extend([read(MODE, 0), read(VERSION, 0x0D), read(SOC, 75)]);
        expectations.extend([read(VCELL, 0x33), read(VCELL + 1, 0x33)]);
        let mut gauge = Cw2017::new(Mock::new(&expectations), CheckedDelay::new(&[]), PRO);
        assert_eq!(gauge.state_of_charge(100), Some(75));
        assert_eq!(gauge.voltage(100), Some(4096));
        let (mut i2c, mut delay) = gauge.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn a_missing_profile_is_written_and_the_gauge_restarted() {
        let mut expectations = vec![read(MODE, 0), read(VERSION, 0x0D), read(SOC_ALERT, 0)];
        expectations.extend((0u8..).zip(PROFILE).map(|(offset, byte)| write(BAT_INFO + offset, byte)));
        expectations.extend([write(SOC_ALERT, UPDATE_FLAG), write(MODE, 0xF0), write(MODE, 0x30), write(MODE, 0x00)]);
        expectations.extend([read(VERSION, 0x0D), read(MODE, 0), read(VERSION, 0x0D), read(SOC, 50)]);
        let waits = [Wait::delay_ms(20), Wait::delay_ms(20), Wait::delay_ms(20)];
        let mut gauge = Cw2017::new(Mock::new(&expectations), CheckedDelay::new(&waits), PRO);
        assert_eq!(gauge.state_of_charge(100), Some(50));
        let (mut i2c, mut delay) = gauge.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn a_restart_waits_for_the_version_at_most_a_second() {
        let mut expectations = vec![read(MODE, 1), read(VERSION, 0x0D), read(SOC_ALERT, UPDATE_FLAG)];
        expectations.extend((0u8..).zip(PROFILE).map(|(offset, byte)| read(BAT_INFO + offset, byte)));
        expectations.extend([write(MODE, 0xF0), write(MODE, 0x30), write(MODE, 0x00)]);
        expectations.extend((0..50).map(|_| read(VERSION, 0xA0)));
        // The failed setup still reads the health; the next attempt waits out its backoff.
        expectations.extend([read(MODE, 0), read(VERSION, 0xA0), read(SOC, 255)]);
        let waits: Vec<Wait> = (0..53).map(|_| Wait::delay_ms(20)).collect();
        let mut gauge = Cw2017::new(Mock::new(&expectations), CheckedDelay::new(&waits), PRO);
        assert_eq!(gauge.state_of_charge(100), None);
        let (mut i2c, mut delay) = gauge.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn a_read_only_gauge_with_another_profile_is_not_written() {
        let expectations = [read(MODE, 0), read(VERSION, 0x0D), read(SOC_ALERT, UPDATE_FLAG), read(BAT_INFO, 0x12)];
        let config = Config { allow_configuration: false, ..PRO };
        let mut gauge = Cw2017::new(Mock::new(&expectations), CheckedDelay::new(&[]), config);
        assert_eq!(gauge.state_of_charge(100), None);
        assert_eq!(gauge.voltage(100), None, "the next setup waits a second");
        let (mut i2c, mut delay) = gauge.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn a_failed_transfer_is_a_poll_without_a_value() {
        let mut expectations = running();
        expectations.extend([read(MODE, 0).with_error(ErrorKind::Other), read(VCELL, 0).with_error(ErrorKind::Other)]);
        let mut gauge = Cw2017::new(Mock::new(&expectations), CheckedDelay::new(&[]), CLASSIC);
        assert_eq!(gauge.state_of_charge(100), None);
        assert_eq!(gauge.voltage(100), None);
        let (mut i2c, mut delay) = gauge.release();
        i2c.done();
        delay.done();
    }

    // The tests of the C++ backend, on a fake gauge read as the board reads it.

    /// How the fake gauge answers beyond its registers.
    #[derive(Clone, Copy, PartialEq)]
    enum Behaviour {
        Plain,
        /// SOC reads 255 until `settle_ms` after the last restart, then 67.
        SlowSoc {
            settle_ms: u32,
        },
        /// VERSION is not running for 1.5 s after a restart; SOC is 67 after one, 255 before.
        SlowVersion,
    }

    struct FakeGauge {
        now: u32,
        present: bool,
        registers: [u8; 256],
        writes: [usize; 256],
        faults: Vec<(u8, usize)>,
        behaviour: Behaviour,
        resets: u32,
        reset_at: u32,
    }

    impl FakeGauge {
        fn new() -> Self {
            Self {
                now: 100,
                present: true,
                registers: [0; 256],
                writes: [0; 256],
                faults: Vec::new(),
                behaviour: Behaviour::Plain,
                resets: 0,
                reset_at: 0,
            }
        }

        /// `primeHealthyGauge`: running, profile stored, 4096 mV, the given charge.
        fn healthy(soc: u8) -> Self {
            let mut gauge = Self::new();
            gauge.registers[VERSION as usize] = 0x0D;
            gauge.registers[SOC_ALERT as usize] = 0x80;
            gauge.registers[0x10..0x60].copy_from_slice(&PROFILE);
            gauge.registers[VCELL as usize] = 0x33;
            gauge.registers[VCELL as usize + 1] = 0x33;
            gauge.registers[SOC as usize] = soc;
            gauge
        }

        fn set(&mut self, register: u8, value: u8) {
            self.registers[register as usize] = value;
        }

        fn fail_reads(&mut self, register: u8, count: usize) {
            self.faults.push((register, count));
        }

        fn writes(&self, register: u8) -> usize {
            self.writes[register as usize]
        }

        fn untouched(&self) -> bool {
            self.writes[..0x60].iter().all(|count| *count == 0)
        }

        fn load(&mut self, register: u8) -> Option<u8> {
            if !self.present {
                return None;
            }
            if let Some(fault) = self.faults.iter_mut().find(|(reg, count)| *reg == register && *count > 0) {
                fault.1 -= 1;
                return None;
            }
            let since_reset = self.now.wrapping_sub(self.reset_at);
            Some(match (self.behaviour, register) {
                (Behaviour::SlowSoc { settle_ms }, SOC) => {
                    if since_reset >= settle_ms {
                        67
                    } else {
                        255
                    }
                }
                (Behaviour::SlowVersion, VERSION) => {
                    if self.resets > 0 && since_reset < 1500 {
                        0xA0
                    } else {
                        0x0D
                    }
                }
                (Behaviour::SlowVersion, SOC) => {
                    if self.resets > 0 {
                        67
                    } else {
                        255
                    }
                }
                _ => self.registers[register as usize],
            })
        }

        fn store(&mut self, register: u8, value: u8) -> bool {
            if !self.present {
                return false;
            }
            self.registers[register as usize] = value;
            self.writes[register as usize] += 1;
            if register == MODE && value == 0 {
                self.reset_at = self.now;
                self.resets += 1;
            }
            true
        }
    }

    impl ErrorType for FakeGauge {
        type Error = ErrorKind;
    }

    impl I2c for FakeGauge {
        fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
            assert_eq!(address, ADDRESS);
            match operations {
                [Operation::Write(register), Operation::Read(value)] if register.len() == 1 && value.len() == 1 => {
                    value[0] = self.load(register[0]).ok_or(ErrorKind::Other)?;
                    Ok(())
                }
                [Operation::Write(data)] if data.len() == 2 => {
                    self.store(data[0], data[1]).then_some(()).ok_or(ErrorKind::Other)
                }
                _ => panic!("the CW2017 has only one-byte register reads and writes"),
            }
        }
    }

    /// Counts the milliseconds waited.
    #[derive(Default)]
    struct Waits(u32);

    impl DelayNs for Waits {
        fn delay_ns(&mut self, nanoseconds: u32) {
            self.0 += nanoseconds / 1_000_000;
        }

        fn delay_ms(&mut self, milliseconds: u32) {
            self.0 += milliseconds;
        }
    }

    /// What a board shows: each value polled at most once a second, the last good one kept.
    #[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
    struct Status {
        percentage: Option<u16>,
        millivolts: Option<u16>,
    }

    #[derive(Default)]
    struct Polled {
        at: Option<u32>,
        value: Option<u16>,
    }

    impl Polled {
        fn get(&mut self, now: u32, poll: impl FnOnce() -> Option<u16>) -> Option<u16> {
            if self.at.is_none_or(|at| now.wrapping_sub(at) >= 1000) {
                self.at = Some(now);
                if let Some(value) = poll() {
                    self.value = Some(value);
                }
            }
            self.value
        }
    }

    /// The gauge read as the board reads it (`Cw2017Monitor` of paperust-platform).
    struct Reader {
        gauge: Cw2017<FakeGauge, Waits>,
        soc: Polled,
        mv: Polled,
    }

    impl Reader {
        fn new(fake: FakeGauge, config: Config) -> Self {
            Self { gauge: Cw2017::new(fake, Waits::default(), config), soc: Polled::default(), mv: Polled::default() }
        }

        fn bus_mut(&mut self) -> &mut FakeGauge {
            self.gauge.i2c_mut()
        }

        fn waited_ms(&mut self) -> &mut u32 {
            &mut self.gauge.delay_mut().0
        }

        fn read_status(&mut self, now: u32) -> Status {
            let gauge = &mut self.gauge;
            let percentage = self.soc.get(now, || gauge.state_of_charge(now).map(u16::from));
            let millivolts = self.mv.get(now, || gauge.voltage(now));
            Status { percentage, millivolts }
        }
    }

    fn at(gauge: &mut Reader, now: u32) -> Status {
        gauge.bus_mut().now = now;
        gauge.read_status(now)
    }

    fn percentage_at(gauge: &mut Reader, now: u32) -> Option<u16> {
        at(gauge, now).percentage
    }

    #[test]
    fn a_failed_profile_read_writes_nothing_and_recovers() {
        let mut fake = FakeGauge::healthy(75);
        fake.fail_reads(0x10, 1);
        let mut gauge = Reader::new(fake, PRO);
        assert_eq!(at(&mut gauge, 100), Status::default());
        assert_eq!(at(&mut gauge, 1200), Status { percentage: Some(75), millivolts: Some(4096) });
        let bus = gauge.bus_mut();
        assert_eq!((bus.writes(MODE), bus.writes(SOC_ALERT), bus.writes(0x10)), (0, 0, 0));
    }

    #[test]
    fn a_confirmed_mismatch_repairs_and_restarts() {
        let mut fake = FakeGauge::healthy(75);
        fake.set(0x10, 0x12);
        let mut gauge = Reader::new(fake, PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        let bus = gauge.bus_mut();
        assert_eq!(bus.registers[0x10], 0x50);
        assert_eq!((bus.writes(MODE), bus.writes(SOC_ALERT), bus.writes(0x10)), (3, 1, 1));
    }

    #[test]
    fn classic_reads_only_a_running_factory_gauge() {
        for ready in [true, false] {
            let mut fake = FakeGauge::new();
            fake.set(VERSION, if ready { 0x0D } else { 0xA0 });
            fake.set(SOC_ALERT, if ready { 0x80 } else { 0 });
            fake.set(0x10, 0x12);
            fake.set(SOC, 61);
            let mut gauge = Reader::new(fake, CLASSIC);
            assert_eq!(percentage_at(&mut gauge, 100), ready.then_some(61));
            assert!(gauge.bus_mut().untouched(), "Classic never writes gauge calibration");
        }
    }

    #[test]
    fn read_only_accepts_only_a_valid_profile_and_never_writes() {
        for healthy in [true, false] {
            let mut fake = FakeGauge::healthy(61);
            if !healthy {
                fake.set(0x10, 0x12);
            }
            let mut gauge = Reader::new(fake, Config { allow_configuration: false, ..PRO });
            assert_eq!(percentage_at(&mut gauge, 100), healthy.then_some(61));
            for now in (1100..20_000).step_by(1000) {
                gauge.bus_mut().set(MODE, 1);
                at(&mut gauge, now);
            }
            assert!(gauge.bus_mut().untouched(), "a read-only gauge is never programmed or restarted");
        }
    }

    #[test]
    fn a_sleeping_gauge_is_restarted_after_three_polls() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        gauge.bus_mut().set(MODE, 1);
        gauge.bus_mut().set(SOC, 72);
        assert_eq!(percentage_at(&mut gauge, 1100), Some(75));
        assert_eq!(percentage_at(&mut gauge, 2100), Some(75));
        assert_eq!(percentage_at(&mut gauge, 3100), Some(72), "sustained unhealthy MODE restarts the gauge");
        let bus = gauge.bus_mut();
        assert_eq!((bus.writes(MODE), bus.writes(0x10), bus.writes(SOC_ALERT)), (3, 0, 0));
    }

    #[test]
    fn a_stalled_version_gets_one_bounded_restart() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        gauge.bus_mut().set(VERSION, 0xA0);
        gauge.bus_mut().set(SOC, 68);
        at(&mut gauge, 1100);
        at(&mut gauge, 2100);
        assert_eq!(percentage_at(&mut gauge, 3100), Some(75));
        assert_eq!(gauge.bus_mut().writes(MODE), 3);
        gauge.bus_mut().set(VERSION, 0x0D);
        assert_eq!(percentage_at(&mut gauge, 4200), Some(68), "sampling resumes during the backoff");
        assert_eq!(percentage_at(&mut gauge, 5300), Some(68));
        assert_eq!(gauge.bus_mut().writes(MODE), 3, "a running version needs no further restart");
    }

    #[test]
    fn a_stuck_soc_resets_the_gauge_once() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        gauge.bus_mut().set(SOC, 255);
        at(&mut gauge, 1100);
        at(&mut gauge, 2100);
        assert_eq!(percentage_at(&mut gauge, 3100), Some(75));
        assert_eq!((gauge.bus_mut().writes(MODE), gauge.bus_mut().writes(0x10)), (3, 0));
        gauge.bus_mut().set(SOC, 62);
        assert_eq!(percentage_at(&mut gauge, 6200), Some(62));
        assert_eq!(gauge.bus_mut().writes(MODE), 3, "a completed reset is not repeated");
    }

    #[test]
    fn isolated_read_faults_write_nothing() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        gauge.bus_mut().fail_reads(MODE, 1);
        gauge.bus_mut().set(SOC, 58);
        assert_eq!(percentage_at(&mut gauge, 1100), Some(75));
        assert_eq!(percentage_at(&mut gauge, 2100), Some(58));
        assert!(gauge.bus_mut().untouched());

        let mut fake = FakeGauge::healthy(70);
        fake.fail_reads(SOC, 1);
        let mut gauge = Reader::new(fake, PRO);
        assert_eq!(percentage_at(&mut gauge, 100), None, "a failed SOC read at start is unknown");
        assert!(gauge.bus_mut().untouched());
        assert_eq!(percentage_at(&mut gauge, 1100), Some(70));
    }

    fn slow(behaviour: Behaviour) -> Reader {
        let mut fake = FakeGauge::healthy(255);
        fake.set(MODE, 1);
        fake.behaviour = behaviour;
        Reader::new(fake, PRO)
    }

    #[test]
    fn a_slow_first_soc_needs_no_second_reset() {
        let mut gauge = slow(Behaviour::SlowSoc { settle_ms: 2500 });
        for now in [100, 1100, 2100] {
            assert_eq!(percentage_at(&mut gauge, now), None, "unknown while the gauge settles");
        }
        assert_eq!(percentage_at(&mut gauge, 3100), Some(67));
        assert_eq!(gauge.bus_mut().resets, 1);

        let mut gauge = slow(Behaviour::SlowSoc { settle_ms: 4000 });
        for now in (100..=12_100).step_by(1000) {
            at(&mut gauge, now);
        }
        assert_eq!(percentage_at(&mut gauge, 12_100), Some(67), "sampling continues during the backoff");
        let resets = gauge.bus_mut().resets;
        assert_eq!(percentage_at(&mut gauge, 45_100), Some(67));
        assert_eq!(gauge.bus_mut().resets, resets, "a settled SOC cancels the pending restart");

        let mut gauge = slow(Behaviour::SlowSoc { settle_ms: 400_000 });
        for now in (100..=20_100).step_by(1000) {
            at(&mut gauge, now);
        }
        assert_eq!(percentage_at(&mut gauge, 20_100), None);
        let resets = gauge.bus_mut().resets;
        assert!(resets > 1 && resets < 6, "a persistent fault is retried with backoff: {resets}");
    }

    #[test]
    fn a_late_version_completes_recovery_without_a_second_reset() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        let bus = gauge.bus_mut();
        bus.behaviour = Behaviour::SlowVersion;
        bus.reset_at = 100;
        bus.set(SOC, 255);
        at(&mut gauge, 1100);
        assert_eq!(percentage_at(&mut gauge, 2100), Some(75));
        assert_eq!(percentage_at(&mut gauge, 3100), Some(75));
        assert_eq!(gauge.bus_mut().resets, 1);
        assert_eq!(percentage_at(&mut gauge, 4100), Some(75));
        assert_eq!(percentage_at(&mut gauge, 5100), Some(67));
        assert_eq!(gauge.bus_mut().resets, 1);

        let mut gauge = slow(Behaviour::SlowVersion);
        assert_eq!(percentage_at(&mut gauge, 100), None);
        assert_eq!(percentage_at(&mut gauge, 1100), None);
        assert_eq!(percentage_at(&mut gauge, 2100), Some(67));
        assert_eq!(gauge.bus_mut().resets, 1);
    }

    #[test]
    fn failed_recoveries_back_off() {
        let mut gauge = Reader::new(FakeGauge::healthy(75), PRO);
        assert_eq!(percentage_at(&mut gauge, 100), Some(75));
        gauge.bus_mut().set(VERSION, 0xA0);
        gauge.bus_mut().set(SOC, 255);
        at(&mut gauge, 1100);
        at(&mut gauge, 2100);
        *gauge.waited_ms() = 0;
        assert_eq!(percentage_at(&mut gauge, 3100), Some(75));
        assert!(*gauge.waited_ms() <= 1100, "a failed pass blocks at most 1.1 s");
        assert_eq!(gauge.bus_mut().writes(MODE), 3);
        assert_eq!(percentage_at(&mut gauge, 4200), Some(75));
        assert_eq!(gauge.bus_mut().writes(MODE), 3, "a throttled retry adds no reset");
        assert_eq!(percentage_at(&mut gauge, 5300), Some(75));
        assert_eq!(gauge.bus_mut().writes(MODE), 6);
        assert_eq!(percentage_at(&mut gauge, 8600), Some(75));
        assert_eq!(gauge.bus_mut().writes(MODE), 6, "a longer backoff blocks the retry");
        assert_eq!(percentage_at(&mut gauge, 9600), Some(75));
        assert_eq!(gauge.bus_mut().writes(MODE), 9);
    }

    #[test]
    fn timing_survives_the_clock_wrapping() {
        let start = u32::MAX - 1500;
        let mut gauge = Reader::new(FakeGauge::healthy(70), PRO);
        assert_eq!(percentage_at(&mut gauge, start), Some(70));
        gauge.bus_mut().set(MODE, 1);
        gauge.bus_mut().set(SOC, 66);
        assert_eq!(percentage_at(&mut gauge, u32::MAX - 500), Some(70));
        assert_eq!(percentage_at(&mut gauge, 500), Some(70));
        assert_eq!(percentage_at(&mut gauge, 1500), Some(66));
        assert_eq!((gauge.bus_mut().writes(MODE), gauge.bus_mut().writes(0x10)), (3, 0));
    }

    #[test]
    fn classic_recovers_without_writing() {
        let mut gauge = Reader::new(FakeGauge::healthy(61), CLASSIC);
        assert_eq!(percentage_at(&mut gauge, 100), Some(61));
        gauge.bus_mut().set(MODE, 1);
        gauge.bus_mut().set(SOC, 55);
        assert_eq!(percentage_at(&mut gauge, 1100), Some(61));
        assert_eq!(percentage_at(&mut gauge, 2100), Some(61));
        assert_eq!(percentage_at(&mut gauge, 3100), Some(61));
        assert!(gauge.bus_mut().untouched());
        gauge.bus_mut().set(MODE, 0);
        assert_eq!(percentage_at(&mut gauge, 4200), Some(55));
        assert_eq!(percentage_at(&mut gauge, 5300), Some(55));
        assert!(gauge.bus_mut().untouched());

        let mut absent = FakeGauge::new();
        absent.present = false;
        assert_eq!(percentage_at(&mut Reader::new(absent, CLASSIC), 100), None);
    }
}

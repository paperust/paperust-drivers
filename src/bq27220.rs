//! BQ27220 fuel gauge: its charge, voltage and current registers, and the load of a design
//! capacity into its Data Memory.
//!
//! Ported from the BQ27220 branch of `BatteryMonitor.cpp` of the C++ firmware (the register
//! reads and the design-capacity load), with the tests of `test/unit/battery`.

use embedded_hal::delay::DelayNs;
use embedded_hal::i2c::I2c;

/// I2C address of the BQ27220.
pub const ADDRESS: u8 = 0x55;
/// State of charge, in percent.
pub const STATE_OF_CHARGE: u8 = 0x2C;
/// Battery voltage, in millivolts.
pub const VOLTAGE: u8 = 0x08;
/// Current, signed, in mA: positive while charging.
pub const CURRENT: u8 = 0x0C;

/// A millisecond clock for the timing of the design-capacity load: the clock of the `now_ms`
/// given to [`Bq27220::service_design_capacity`]. It may wrap.
pub trait Clock {
    fn now_ms(&mut self) -> u32;
}

/// TI's default capacity, which the load replaces.
pub const DEFAULT_CAPACITY_MAH: u16 = 3000;
/// Registers and Data Memory addresses of the load (TRM SLUUBD4A 6.1).
const CONTROL: u8 = 0x00;
const FULL_CHARGE_CAPACITY: u8 = 0x12;
/// CFGUPDATE in bit 10, SEC[1:0] in bits 2:1.
const OPERATION_STATUS: u8 = 0x3A;
const DESIGN_CAPACITY: u8 = 0x3C;
const MAC_CONTROL: u8 = 0x3E;
const MAC_DATA: u8 = 0x40;
/// `MACDataSum()`, with `MACDataLen()` in the high byte.
const MAC_DATA_SUM: u8 = 0x60;
pub const DM_LEARNED_FCC: u16 = 0x929D;
pub const DM_DESIGN_CAPACITY: u16 = 0x929F;
/// Unseal (two keys), full access (two keys), `ENTER_CFG_UPDATE`.
pub const UNLOCK: [u16; 5] = [0x0414, 0x3672, 0xFFFF, 0xFFFF, 0x0090];
/// `EXIT_CFG_UPDATE_REINIT`, after a block was written.
pub const EXIT_REINIT: u16 = 0x0091;
/// `EXIT_CFG_UPDATE`, when nothing was written.
pub const EXIT: u16 = 0x0092;
/// `SEAL`.
pub const SEAL: u16 = 0x0030;
const CFG_UPDATE: u16 = 0x0400;

fn sealed(status: u16) -> bool {
    (status >> 1) & 3 == 3
}

fn in_config_update(status: u16) -> bool {
    status & CFG_UPDATE != 0
}

/// A Learned Full Charge Capacity too high for a cell of `mah` (`bq27220TooHigh`): a learning
/// cycle moves it at most 256 mAh down (TRM 1.1.3), so one learned against TI's 3000 mAh
/// default stays far above a small cell.
pub fn too_high(learned: u16, mah: u16) -> bool {
    u32::from(learned) > u32::from(mah) + u32::from(mah) / 4
}

/// `MACDataSum()` after the big-endian word `old` (as `MACData()` reads it) of the block becomes
/// `mah`: the checksum adjusted by the bytes that change, the length byte kept.
pub fn checksum(sum: u16, old: u16, mah: u16) -> u16 {
    let low = (sum as u8)
        .wrapping_add((old & 0xFF) as u8)
        .wrapping_add((old >> 8) as u8)
        .wrapping_sub((mah & 0xFF) as u8)
        .wrapping_sub((mah >> 8) as u8);
    (sum & 0xFF00) | u16::from(low)
}

/// The design-capacity load of the BQ27220 (`Bq27220Load` and `bq27220LoadStep_`), stepped from
/// the main loop: unseal, full access, CONFIG UPDATE, Learned Full Charge Capacity and Design
/// Capacity written as checksummed Data Memory blocks, exit (with a reinit if something was
/// written), seal. The X3 gauge ignores keys sent back to back and drops a second key sent more
/// than 4 s after the first, so the keys go 1.5 s apart.
///
/// Nothing is kept across starts: each start decides from the gauge. Design Capacity reading
/// 3000 (TI's default), or reading the cell's capacity with a Full Charge Capacity too high,
/// starts the load; a capacity it does not know is left alone, and a value already right is
/// never written again. A failed step closes the load (exit, then seal, verified), retrying
/// with a growing gap until the gauge reads sealed and out of CONFIG UPDATE.
#[derive(Debug, Clone)]
struct DesignCapacityLoad {
    mah: u16,
    /// 0 check, 1-5 unlock keys, 6 learned FCC, 7 design capacity, 8 exit wait, 9 done.
    step: u8,
    cfg: bool,
    wrote: bool,
    /// The exit was accepted, CFGUPDATE clear not yet observed.
    exit_sent: bool,
    /// Key-pair windows lost to blocking loop work.
    restarts: u8,
    /// Failed exits or seals; grows the retry gap.
    exit_retries: u8,
    at: u32,
    since: u32,
}

impl DesignCapacityLoad {
    fn new(mah: u16) -> Self {
        Self { mah, step: 0, cfg: false, wrote: false, exit_sent: false, restarts: 0, exit_retries: 0, at: 0, since: 0 }
    }

    /// One short step at `now_ms` (`serviceDesignCapacity`); true while the load still runs.
    fn service(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>, now_ms: u32) -> bool {
        if self.mah == 0 {
            return false;
        }
        self.step_at(bus, now_ms)
    }

    fn next(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>, step: u8, gap: u32) -> bool {
        self.step = step;
        // Scheduled from completion, not from loop entry.
        self.at = bus.now_ms().wrapping_add(gap);
        true
    }

    /// Stays pending and retries the close-out later, with a growing gap.
    fn back_off(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>) -> bool {
        if self.exit_retries < 8 {
            self.exit_retries += 1;
        }
        self.since = bus.now_ms();
        self.next(bus, 8, 500 << self.exit_retries.min(4))
    }

    /// Leaves CONFIG UPDATE (with a reinit once a block was written), then seals.
    fn close(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>) -> bool {
        if self.cfg {
            let exit = if self.wrote { EXIT_REINIT } else { EXIT };
            if bus.write_word(CONTROL, exit) {
                self.cfg = false;
                self.exit_sent = true;
                self.since = bus.now_ms();
                return self.next(bus, 8, 500);
            }
            // A failed exit must never count as done: the gauge would stay in CONFIG UPDATE.
            return self.back_off(bus);
        }
        if self.exit_sent {
            // Done needs a read that sees CFGUPDATE clear.
            return self.back_off(bus);
        }
        let verified = bus.write_word(CONTROL, SEAL)
            && bus.read_word(OPERATION_STATUS).is_some_and(|status| sealed(status) && !in_config_update(status));
        if !verified {
            return self.back_off(bus);
        }
        self.step = 9;
        false
    }

    /// `bq27220WriteParam_`: replaces TI's default Design Capacity, or a Learned Full Charge
    /// Capacity that is too high, in one big-endian word, adjusting the block checksum.
    fn write_param(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>, address: u16) -> bool {
        let mah = self.mah;
        if !bus.write_word(MAC_CONTROL, address) {
            return false;
        }
        bus.delay_ms(10);
        let Some(old) = bus.read_word(MAC_DATA) else { return false };
        let Some(sum) = bus.read_word(MAC_DATA_SUM) else { return false };
        let value = old.swap_bytes();
        let needed = if address == DM_LEARNED_FCC { too_high(value, mah) } else { value == DEFAULT_CAPACITY_MAH };
        if !needed {
            return true;
        }
        self.wrote = true;
        let sum = checksum(sum, old, mah);
        // Reading MACDataSum() moves the X3 gauge to the next block: select this one again.
        if !bus.write_word(MAC_CONTROL, address) {
            return false;
        }
        bus.delay_ms(10);
        bus.write_word(MAC_DATA, mah.swap_bytes()) && bus.write_word(MAC_DATA_SUM, sum)
    }

    fn step_at(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>, now: u32) -> bool {
        let mah = self.mah;
        // Not yet due: a negative distance to the scheduled time, as `(long)(now - at) < 0`.
        if self.step == 9 || (now.wrapping_sub(self.at) as i32) < 0 {
            return self.step != 9;
        }
        if self.step == 0 {
            self.step = 9;
            let Some(design) = bus.read_word(DESIGN_CAPACITY) else { return false };
            let Some(status) = bus.read_word(OPERATION_STATUS) else { return false };
            self.cfg = in_config_update(status);
            let security = (status >> 1) & 3;
            if design == mah && (self.cfg || security != 3) {
                // An earlier load was cut short.
                self.wrote = true;
                return self.close(bus);
            }
            let start = if design == mah {
                bus.read_word(FULL_CHARGE_CAPACITY).is_some_and(|fcc| too_high(fcc, mah))
            } else {
                design == DEFAULT_CAPACITY_MAH
            };
            if !start {
                return false;
            }
            self.step = match security {
                3 => 1,
                1 => 5,
                _ => 3,
            };
            // No key was sent in this sequence yet.
            self.since = now;
        }
        if self.step <= 5 {
            // The gauge drops a second key sent more than 4 s after the first. Blocking loop
            // work can outlive that window, so the pair starts over once; a second lost window
            // gives up for this start.
            if (self.step == 2 || self.step == 4) && now.wrapping_sub(self.since) >= 4000 {
                self.restarts = self.restarts.saturating_add(1);
                if self.restarts > 1 {
                    return self.close(bus);
                }
                self.step = 1;
            }
            self.cfg |= self.step == 5;
            if !bus.write_word(CONTROL, UNLOCK[usize::from(self.step - 1)]) {
                return self.close(bus);
            }
            // The gauge times the pair from the receipt of a key.
            self.since = bus.now_ms();
            let gap = if self.step == 5 { 500 } else { 1500 };
            return self.next(bus, self.step + 1, gap);
        }
        if self.step == 6 || self.step == 8 {
            let entering = self.step == 6;
            let reached = bus.read_word(OPERATION_STATUS).is_some_and(|status| in_config_update(status) == entering);
            if !reached && now.wrapping_sub(self.since) < 5000 {
                return self.next(bus, self.step, 500);
            }
            // Learned FCC first, Design Capacity half a second later: the X3 gauge can miss a
            // block select sent right after a block write. If anything fails, the gauge still
            // reads 3000 or a Full Charge Capacity too high, and the next start retries.
            if entering && reached && self.write_param(bus, DM_LEARNED_FCC) {
                return self.next(bus, 7, 500);
            }
            if !entering && reached {
                self.exit_sent = false;
            }
        } else {
            self.write_param(bus, DM_DESIGN_CAPACITY);
        }
        self.close(bus)
    }

    /// Before sleep (`finishDesignCapacity`): from the gauge's own state, leaves CONFIG UPDATE
    /// (an entry sent just before lands within 2 s, the exit's reinit within 5 s), then seals
    /// and verifies. True once the gauge reads sealed and out of CONFIG UPDATE; a failure
    /// stays pending, so the next call retries.
    fn finish(&mut self, bus: &mut Bus<impl I2c, impl DelayNs + Clock>) -> bool {
        if self.mah == 0 {
            return true;
        }
        let Some(mut status) = bus.read_word(OPERATION_STATUS) else { return false };
        if self.step == 9 && !in_config_update(status) && sealed(status) {
            return true;
        }
        if self.cfg && !in_config_update(status) {
            for _ in 0..20 {
                bus.delay_ms(100);
                if let Some(read) = bus.read_word(OPERATION_STATUS) {
                    status = read;
                    if in_config_update(read) {
                        break;
                    }
                }
            }
        }
        let mut ok = true;
        if in_config_update(status) {
            let exit = if self.wrote { EXIT_REINIT } else { EXIT };
            ok = bus.write_word(CONTROL, exit);
            let mut cleared = false;
            for _ in 0..50 {
                bus.delay_ms(100);
                if bus.read_word(OPERATION_STATUS).is_some_and(|poll| !in_config_update(poll)) {
                    cleared = true;
                    break;
                }
            }
            ok = ok && cleared;
        }
        if ok {
            ok = bus.write_word(CONTROL, SEAL)
                && bus.read_word(OPERATION_STATUS).is_some_and(|status| sealed(status) && !in_config_update(status));
        }
        if ok {
            self.step = 9;
        }
        ok
    }
}

/// The gauge's registers: 16-bit little-endian words, a register number before each.
struct Bus<I2C, T> {
    i2c: I2C,
    timer: T,
}

impl<I2C: I2c, T: DelayNs + Clock> Bus<I2C, T> {
    fn read(&mut self, register: u8) -> Result<u16, I2C::Error> {
        let mut word = [0u8; 2];
        self.i2c.write_read(ADDRESS, &[register], &mut word)?;
        Ok(u16::from_le_bytes(word))
    }

    /// Reads one register; `None` on a bus error.
    fn read_word(&mut self, register: u8) -> Option<u16> {
        self.read(register).ok()
    }

    /// Writes one register in one I2C write (the X3 gauge ignores a subcommand split in two);
    /// false on a bus error.
    fn write_word(&mut self, register: u8, value: u16) -> bool {
        let [low, high] = value.to_le_bytes();
        self.i2c.write(ADDRESS, &[register, low, high]).is_ok()
    }

    fn delay_ms(&mut self, milliseconds: u32) {
        self.timer.delay_ms(milliseconds);
    }

    fn now_ms(&mut self) -> u32 {
        self.timer.now_ms()
    }
}

/// The BQ27220 at [`ADDRESS`], with a delay and the clock of the design-capacity load.
pub struct Bq27220<I2C, T> {
    bus: Bus<I2C, T>,
    /// `None`: read only (`allowConfiguration` false, as on a timer wake).
    load: Option<DesignCapacityLoad>,
}

impl<I2C: I2c, T: DelayNs + Clock> Bq27220<I2C, T> {
    /// The gauge, read only: its Data Memory is never written.
    pub fn new(i2c: I2C, timer: T) -> Self {
        Self { bus: Bus { i2c, timer }, load: None }
    }

    /// The gauge with the load of the design capacity `mah` (`allowConfiguration`); 0 disables
    /// the load.
    pub fn with_design_capacity(i2c: I2C, timer: T, mah: u16) -> Self {
        Self { load: Some(DesignCapacityLoad::new(mah)), ..Self::new(i2c, timer) }
    }

    /// One short step of the design-capacity load at `now_ms` (`serviceDesignCapacity`), from
    /// the main loop; true while it still runs.
    pub fn service_design_capacity(&mut self, now_ms: u32) -> bool {
        self.load.as_mut().is_some_and(|load| load.service(&mut self.bus, now_ms))
    }

    /// Closes the design-capacity load before sleep (`finishDesignCapacity`); true if the
    /// gauge is left sealed and out of CONFIG UPDATE, or no load runs.
    pub fn finish_design_capacity(&mut self) -> bool {
        self.load.as_mut().is_none_or(|load| load.finish(&mut self.bus))
    }

    /// The state of charge, in percent, as the register reads (not checked).
    pub fn state_of_charge(&mut self) -> Result<u16, I2C::Error> {
        self.bus.read(STATE_OF_CHARGE)
    }

    /// The battery voltage in millivolts, as the register reads (not checked).
    pub fn voltage(&mut self) -> Result<u16, I2C::Error> {
        self.bus.read(VOLTAGE)
    }

    /// The current in mA, positive while charging.
    pub fn current(&mut self) -> Result<i16, I2C::Error> {
        // The register holds a two's-complement current.
        self.bus.read(CURRENT).map(|raw| raw as i16)
    }

    pub fn i2c_mut(&mut self) -> &mut I2C {
        &mut self.bus.i2c
    }

    pub fn timer_mut(&mut self) -> &mut T {
        &mut self.bus.timer
    }

    /// The bus and the timer back.
    pub fn release(self) -> (I2C, T) {
        (self.bus.i2c, self.bus.timer)
    }
}

#[cfg(test)]
mod tests {
    use std::cell::{RefCell, RefMut};
    use std::rc::Rc;

    use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation};
    use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

    use super::*;

    /// Model of the X3 BQ27220 from `BatteryMonitorCapacityTest.cpp` (itself from the FreeInk
    /// SDK): keys sent back to back are ignored, a second key sent more than 4 s after the first
    /// is dropped, `MACData()` moves to the next block when `MACDataSum()` is read, a block
    /// select right after a block write can be missed, and Full Charge Capacity copies Learned
    /// Full Charge Capacity at each reinit. Its clock advances with transactions and waits.
    #[derive(Clone)]
    struct ModelGauge {
        now: u32,
        /// SEC[1:0]: 3 sealed, 2 unsealed, 1 full access.
        sec: u8,
        cfg: bool,
        /// Index of the transaction the bus refuses.
        refuse: Option<usize>,
        refuse_seal: bool,
        cfg_clear_delay: u32,
        reinits: u32,
        fcc: u16,
        log: Vec<String>,
        dm: [u8; 0x100],
        mac: u16,
        staged: u16,
        last_key: u16,
        last_key_at: u32,
        committed_at: u32,
        cfg_clear_at: u32,
        exit_pending: bool,
        entry_pending: bool,
        refuse_exit_once: bool,
        refuse_exits_left: u32,
        refuse_status_reads_left: u32,
        cfg_set_delay: u32,
        cfg_set_at: u32,
        first_key_latency: u32,
        write_latency: u32,
        read_latency: u32,
    }

    /// The design capacity of the X3 cell.
    const TARGET: u16 = 650;
    const DM_BASE: u16 = 0x9280;

    impl ModelGauge {
        fn new() -> Self {
            let mut dm = [0u8; 0x100];
            for (index, byte) in dm.iter_mut().enumerate() {
                *byte = (index * 37 + 11) as u8;
            }
            let mut gauge = Self {
                now: 1000,
                sec: 3,
                cfg: false,
                refuse: None,
                refuse_seal: false,
                cfg_clear_delay: 0,
                reinits: 0,
                fcc: 3000,
                log: Vec::new(),
                dm,
                mac: 0,
                staged: 0,
                last_key: 0,
                last_key_at: 0,
                committed_at: 0,
                cfg_clear_at: u32::MAX,
                exit_pending: false,
                entry_pending: false,
                refuse_exit_once: false,
                refuse_exits_left: 0,
                refuse_status_reads_left: 0,
                cfg_set_delay: 0,
                cfg_set_at: 0,
                first_key_latency: 0,
                write_latency: 0,
                read_latency: 0,
            };
            gauge.set(DM_LEARNED_FCC, 3000);
            gauge.set(DM_DESIGN_CAPACITY, 3000);
            gauge
        }

        fn set(&mut self, address: u16, value: u16) {
            let at = usize::from(address - DM_BASE);
            self.dm[at] = (value >> 8) as u8;
            self.dm[at + 1] = value as u8;
        }

        fn get(&self, address: u16) -> u16 {
            let at = usize::from(address - DM_BASE);
            u16::from(self.dm[at]) << 8 | u16::from(self.dm[at + 1])
        }

        /// `MACDataSum()` over the address and the block, first two bytes replaced.
        fn sum(&self, first: u8, second: u8) -> u8 {
            let base = usize::from(self.mac - DM_BASE);
            let mut total =
                u32::from(self.mac & 0xFF) + u32::from(self.mac >> 8) + u32::from(first) + u32::from(second);
            for index in 2..32 {
                total += u32::from(self.dm[base + index]);
            }
            255u32.wrapping_sub(total) as u8
        }

        fn key_follows(&self, first: u16, second: u16, word: u16) -> bool {
            let gap = self.now.wrapping_sub(self.last_key_at);
            word == second && self.last_key == first && (1500..4000).contains(&gap)
        }

        fn record(&mut self, entry: String) -> bool {
            let ok = Some(self.log.len()) != self.refuse;
            self.log.push(if ok { entry } else { entry + "!" });
            ok
        }

        fn writes(&self) -> usize {
            self.log.iter().filter(|entry| entry.starts_with('W')).count()
        }

        fn count_write(&self, entry: &str) -> usize {
            self.log.iter().filter(|logged| *logged == entry).count()
        }

        fn saw_write(&self, entry: &str) -> bool {
            self.count_write(entry) > 0
        }
    }

    /// The gauge's side of a transaction.
    impl ModelGauge {
        fn write_word(&mut self, register: u8, word: u16) -> bool {
            self.now += if register == 0x00 && word == 0x0414 { self.first_key_latency } else { self.write_latency };
            if !self.record(format!("W{register:02X}={word:04X}")) {
                return false;
            }
            if register == 0x00 {
                if self.refuse_seal && word == 0x0030 {
                    return false;
                }
                if self.refuse_exit_once && word == 0x0091 {
                    self.refuse_exit_once = false;
                    return false;
                }
                if self.refuse_exits_left > 0 && word == 0x0091 {
                    self.refuse_exits_left -= 1;
                    return false;
                }
                if self.sec == 3 && self.key_follows(0x0414, 0x3672, word) {
                    self.sec = 2;
                }
                if self.sec == 2 && self.key_follows(0xFFFF, 0xFFFF, word) {
                    self.sec = 1;
                }
                if word == 0x0090 && self.sec == 1 {
                    self.entry_pending = true;
                    self.cfg_set_at = self.now + self.cfg_set_delay;
                    if self.cfg_set_delay == 0 {
                        self.cfg = true;
                        self.entry_pending = false;
                    }
                    self.exit_pending = false;
                }
                if word == 0x0091 {
                    self.reinits += 1;
                    self.fcc = self.get(DM_LEARNED_FCC);
                }
                if word == 0x0091 || word == 0x0092 {
                    self.exit_pending = true;
                    self.cfg_clear_at = self.now + self.cfg_clear_delay;
                    if self.cfg_clear_delay == 0 {
                        self.cfg = false;
                        self.exit_pending = false;
                    }
                }
                if word == 0x0030 {
                    self.sec = 3;
                }
                self.last_key = word;
                self.last_key_at = self.now;
            }
            if register == 0x3E && self.now.wrapping_sub(self.committed_at) >= 100 {
                self.mac = word;
            }
            if register == 0x40 {
                self.staged = word;
            }
            if register == 0x60
                && self.cfg
                && self.sec == 1
                && word == 0x2400 | u16::from(self.sum(self.staged as u8, (self.staged >> 8) as u8))
            {
                let at = usize::from(self.mac - DM_BASE);
                self.dm[at] = self.staged as u8;
                self.dm[at + 1] = (self.staged >> 8) as u8;
                self.committed_at = self.now;
            }
            true
        }

        fn read_word(&mut self, register: u8) -> Option<u16> {
            self.now += self.read_latency;
            if !self.record(format!("R{register:02X}")) {
                return None;
            }
            if register == 0x3A && self.refuse_status_reads_left > 0 {
                self.refuse_status_reads_left -= 1;
                return None;
            }
            if self.entry_pending && self.now >= self.cfg_set_at {
                self.cfg = true;
                self.entry_pending = false;
            }
            if self.cfg && self.exit_pending && self.now >= self.cfg_clear_at {
                self.cfg = false;
                self.exit_pending = false;
            }
            let at = usize::from(self.mac.wrapping_sub(DM_BASE));
            Some(match register {
                0x3A => (if self.cfg { 0x0400 } else { 0 }) | u16::from(self.sec) << 1,
                0x3C => self.get(DM_DESIGN_CAPACITY),
                0x12 => self.fcc,
                0x40 => u16::from(self.dm[at]) | u16::from(self.dm[at + 1]) << 8,
                0x60 => {
                    let word = 0x2400 | u16::from(self.sum(self.dm[at], self.dm[at + 1]));
                    self.mac += 32;
                    word
                }
                _ => 0,
            })
        }
    }

    /// The model on the bus and as the timer: its clock advances with transactions and waits.
    #[derive(Clone)]
    struct Shared(Rc<RefCell<ModelGauge>>);

    impl ErrorType for Shared {
        type Error = ErrorKind;
    }

    impl I2c for Shared {
        fn transaction(&mut self, address: u8, operations: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
            assert_eq!(address, ADDRESS);
            let mut model = self.0.borrow_mut();
            match operations {
                [Operation::Write([register, low, high])] => {
                    model.write_word(*register, u16::from_le_bytes([*low, *high])).then_some(()).ok_or(ErrorKind::Other)
                }
                [Operation::Write([register]), Operation::Read(word)] => {
                    let value = model.read_word(*register).ok_or(ErrorKind::Other)?;
                    word.copy_from_slice(&value.to_le_bytes());
                    Ok(())
                }
                _ => panic!("not a BQ27220 transaction: {operations:?}"),
            }
        }
    }

    impl DelayNs for Shared {
        fn delay_ns(&mut self, nanoseconds: u32) {
            self.0.borrow_mut().now += nanoseconds / 1_000_000;
        }

        fn delay_ms(&mut self, milliseconds: u32) {
            self.0.borrow_mut().now += milliseconds;
        }
    }

    impl Clock for Shared {
        fn now_ms(&mut self) -> u32 {
            self.0.borrow().now
        }
    }

    type Gauge = Bq27220<Shared, Shared>;

    fn loading(model: ModelGauge, mah: u16) -> Gauge {
        let shared = Shared(Rc::new(RefCell::new(model)));
        Bq27220::with_design_capacity(shared.clone(), shared, mah)
    }

    fn without_load(model: ModelGauge) -> Gauge {
        let shared = Shared(Rc::new(RefCell::new(model)));
        Bq27220::new(shared.clone(), shared)
    }

    fn state(gauge: &Gauge) -> RefMut<'_, ModelGauge> {
        gauge.bus.timer.0.borrow_mut()
    }

    /// The main loop: one step every `gap` ms of the model's clock, while the load runs, with
    /// `stall` adding time before a step.
    fn drive(gauge: &mut Gauge, gap: u32, steps: usize, mut stall: impl FnMut(&ModelGauge) -> u32) -> bool {
        let mut tick = state(gauge).now;
        for _ in 0..steps {
            tick += gap;
            tick = tick.max(state(gauge).now);
            tick += stall(&state(gauge));
            state(gauge).now = tick;
            if !gauge.service_design_capacity(tick) {
                return false;
            }
        }
        true
    }

    /// Runs the load on `model` to its end; the gauge model afterwards.
    fn run(model: ModelGauge, gap: u32) -> ModelGauge {
        let mut gauge = loading(model, TARGET);
        assert!(!drive(&mut gauge, gap, 4000, |_| 0), "load terminates");
        state(&gauge).clone()
    }

    /// The writes of the C++ load on the same model, recorded once from the C++ code and frozen:
    /// scenarios "fresh" (and "fcc_too_high_dc_3000"),
    /// "fcc_too_high_dc_650" and "aged_fcc".
    const ORACLE_FRESH: &str = "W00=0414 W00=3672 W00=FFFF W00=FFFF W00=0090 W3E=929D W3E=929D W40=8A02 W60=241F \
                                W3E=929F W3E=929F W40=8A02 W60=2403 W00=0091 W00=0030";
    const ORACLE_FCC_TOO_HIGH_DC_650: &str = "W00=0414 W00=3672 W00=FFFF W00=FFFF W00=0090 W3E=929D W3E=929D W40=8A02 W60=2456 W3E=929F W00=0091 \
         W00=0030";
    const ORACLE_AGED_FCC: &str = "W00=0414 W00=3672 W00=FFFF W00=FFFF W00=0090 W3E=929D W3E=929F W3E=929F W40=8A02 \
                                   W60=2403 W00=0091 W00=0030";

    /// The writes in the oracle's format.
    fn writes(model: &ModelGauge) -> String {
        model.log.iter().filter(|entry| entry.starts_with('W')).map(String::as_str).collect::<Vec<_>>().join(" ")
    }

    fn loaded_and_sealed(model: &ModelGauge, what: &str) {
        assert_eq!(model.get(DM_DESIGN_CAPACITY), TARGET, "{what}: design capacity");
        assert_eq!(model.get(DM_LEARNED_FCC), TARGET, "{what}: learned FCC");
        assert!(!model.cfg, "{what}: out of CONFIG UPDATE");
        assert_eq!(model.sec, 3, "{what}: sealed");
    }

    #[test]
    fn checksum_as_in_cpp() {
        let mut model = ModelGauge::new();
        model.mac = DM_DESIGN_CAPACITY;
        let old = model.read_word(0x40).unwrap();
        model.mac = DM_DESIGN_CAPACITY;
        let sum = model.read_word(0x60).unwrap();
        model.mac = DM_DESIGN_CAPACITY;
        let expected = 0x2400 | u16::from(model.sum((TARGET >> 8) as u8, TARGET as u8));
        assert_eq!(checksum(sum, old, TARGET), expected);
        assert_eq!(old.swap_bytes(), 3000);
        assert_eq!(checksum(0x24FF, 0x0000, 0x0001), 0x24FE, "wraps in the low byte");
        assert!(too_high(2744, 650) && !too_high(812, 650) && too_high(813, 650));
        assert!(!too_high(u16::MAX, u16::MAX));
    }

    #[test]
    fn design_capacity_loads_once_and_seals() {
        let model = run(ModelGauge::new(), 10);
        loaded_and_sealed(&model, "fresh gauge");
        assert_eq!(model.reinits, 1, "one reinit");
        let mut rest = model.clone();
        rest.set(DM_LEARNED_FCC, 3000);
        rest.set(DM_DESIGN_CAPACITY, 3000);
        assert_eq!(rest.dm, ModelGauge::new().dm, "rest of the block unchanged");
        // The keys and the blocks as C++ sent them (the frozen scenario "fresh").
        assert_eq!(writes(&model), ORACLE_FRESH);

        // The next start reads the right values and writes nothing.
        let mut again = model.clone();
        again.log.clear();
        let again = run(again, 10);
        assert_eq!(again.writes(), 0, "a loaded gauge is never written again");
    }

    #[test]
    fn unknown_or_disabled_capacity_is_left_alone() {
        let mut other = ModelGauge::new();
        other.set(DM_DESIGN_CAPACITY, 1200);
        let other = run(other, 10);
        assert_eq!(other.writes(), 0);
        assert_eq!(other.get(DM_DESIGN_CAPACITY), 1200);

        let mut idle = loading(ModelGauge::new(), 0);
        assert!(!idle.service_design_capacity(100), "mah 0 disables the load");
        assert!(idle.finish_design_capacity());
        let mut read_only = without_load(ModelGauge::new());
        assert!(!read_only.service_design_capacity(100), "a timer wake does not load");
        assert!(read_only.finish_design_capacity());
        assert!(state(&idle).log.is_empty() && state(&read_only).log.is_empty(), "no bus traffic");
    }

    #[test]
    fn too_high_learned_capacity_is_replaced() {
        for design in [3000, TARGET] {
            let mut model = ModelGauge::new();
            model.set(DM_DESIGN_CAPACITY, design);
            model.set(DM_LEARNED_FCC, 2744);
            model.fcc = 2744;
            let model = run(model, 10);
            loaded_and_sealed(&model, "too-high FCC");
            assert_eq!(model.reinits, 1);
            let oracle = if design == TARGET { ORACLE_FCC_TOO_HIGH_DC_650 } else { ORACLE_FRESH };
            assert_eq!(writes(&model), oracle, "design capacity {design}");
        }
        let mut aged = ModelGauge::new();
        aged.set(DM_LEARNED_FCC, 560);
        let aged = run(aged, 10);
        assert_eq!(aged.get(DM_LEARNED_FCC), 560, "learned-on-cell FCC kept");
        assert_eq!(aged.get(DM_DESIGN_CAPACITY), TARGET);
        assert_eq!(writes(&aged), ORACLE_AGED_FCC);
    }

    #[test]
    fn key_windows_and_timing() {
        // Sparse polling breaks the key pair: nothing written, sealed, out of CONFIG UPDATE.
        let sparse = run(ModelGauge::new(), 5000);
        assert_eq!(sparse.get(DM_DESIGN_CAPACITY), 3000);
        assert_eq!(sparse.reinits, 0);
        assert!(!sparse.cfg && sparse.sec == 3);

        // One blocking stall longer than the key window: the pair starts over and completes.
        let mut gauge = loading(ModelGauge::new(), TARGET);
        let mut blocked = false;
        drive(&mut gauge, 10, 4000, |model| {
            if !blocked && model.saw_write("W00=0414") {
                blocked = true;
                return 5000;
            }
            0
        });
        loaded_and_sealed(&state(&gauge), "blocked key window");
        assert_eq!(state(&gauge).reinits, 1);

        // Uneven transaction times: the pair is timed from the receipt of a key.
        let mut uneven = ModelGauge::new();
        uneven.first_key_latency = 200;
        uneven.write_latency = 10;
        uneven.read_latency = 5;
        loaded_and_sealed(&run(uneven, 10), "uneven transactions");

        // Stalls before keys that start no pair cost nothing.
        let mut gauge = loading(ModelGauge::new(), TARGET);
        let (mut before_full_access, mut before_entry) = (false, false);
        drive(&mut gauge, 10, 4000, |model| {
            if !before_full_access && model.count_write("W00=3672") >= 1 {
                before_full_access = true;
                return 5000;
            }
            if !before_entry && model.count_write("W00=FFFF") >= 2 {
                before_entry = true;
                return 5000;
            }
            0
        });
        loaded_and_sealed(&state(&gauge), "stalls at free keys");
    }

    #[test]
    fn resumes_an_unsealed_gauge() {
        let mut half = ModelGauge::new();
        half.sec = 2;
        half.now = 60_000;
        let mut gauge = loading(half, TARGET);
        let mut stalled = false;
        drive(&mut gauge, 10, 4000, |model| {
            if !stalled && model.saw_write("W00=FFFF") {
                stalled = true;
                return 5000;
            }
            0
        });
        assert_eq!(state(&gauge).get(DM_DESIGN_CAPACITY), TARGET);
        assert_eq!(state(&gauge).sec, 3);

        let mut open = ModelGauge::new();
        open.sec = 1;
        open.now = 60_000;
        let open = run(open, 10);
        assert_eq!(open.get(DM_DESIGN_CAPACITY), TARGET);
        assert_eq!(open.sec, 3);
    }

    #[test]
    fn finish_closes_a_load_cut_by_sleep() {
        // ENTER_CFG_UPDATE lands late; sleep right after it still ends sealed.
        let mut model = ModelGauge::new();
        model.cfg_set_delay = 800;
        let mut gauge = loading(model, TARGET);
        let mut steps = 0;
        while !state(&gauge).saw_write("W00=0090") && steps < 4000 {
            drive(&mut gauge, 10, 1, |_| 0);
            steps += 1;
        }
        assert!(state(&gauge).saw_write("W00=0090"), "entry was sent");
        assert!(gauge.finish_design_capacity());
        assert!(!state(&gauge).cfg && !state(&gauge).entry_pending && state(&gauge).sec == 3);

        // Sleep during a slow exit: finish polls CFGUPDATE, then seals.
        let mut model = ModelGauge::new();
        model.cfg_clear_delay = 1200;
        let mut gauge = loading(model, TARGET);
        let mut steps = 0;
        while !state(&gauge).saw_write("W00=0091") && steps < 4000 {
            drive(&mut gauge, 10, 1, |_| 0);
            steps += 1;
        }
        assert!(state(&gauge).cfg, "still in CONFIG UPDATE when sleep comes");
        assert!(gauge.finish_design_capacity());
        assert!(!state(&gauge).cfg && state(&gauge).sec == 3);

        // A refused seal reports failure; the next call seals.
        let mut model = ModelGauge::new();
        model.refuse_seal = true;
        let mut gauge = loading(model, TARGET);
        drive(&mut gauge, 10, 4000, |_| 0);
        assert!(!gauge.finish_design_capacity());
        assert_eq!(state(&gauge).sec, 1, "honestly unsealed");
        state(&gauge).refuse_seal = false;
        assert!(gauge.finish_design_capacity());
        assert_eq!(state(&gauge).sec, 3);
    }

    #[test]
    fn failures_stay_pending_until_sealed() {
        // One refused exit is retried.
        let mut model = ModelGauge::new();
        model.refuse_exit_once = true;
        loaded_and_sealed(&run(model, 10), "refused exit");

        // Exits refused beyond any budget: pending, never done in CONFIG UPDATE; then recovers.
        let mut model = ModelGauge::new();
        model.refuse_exits_left = 12;
        let mut gauge = loading(model, TARGET);
        assert!(drive(&mut gauge, 10, 6000, |_| 0), "exhausted exit retries stay pending");
        assert!(state(&gauge).cfg);
        assert_eq!(state(&gauge).get(DM_DESIGN_CAPACITY), TARGET);
        state(&gauge).refuse_exits_left = 0;
        assert!(!drive(&mut gauge, 10, 6000, |_| 0), "finishes after the bus recovers");
        loaded_and_sealed(&state(&gauge), "after refused exits");

        // A clear slower than the 5 s wait is still observed before done.
        let mut model = ModelGauge::new();
        model.cfg_clear_delay = 20_000;
        let model = run(model, 10);
        loaded_and_sealed(&model, "slow clear");
        assert_eq!(model.reinits, 1);

        // Status reads failing after the exit keep the load pending.
        let mut gauge = loading(ModelGauge::new(), TARGET);
        let mut outage = false;
        let mut pending = true;
        for _ in 0..1200 {
            if !outage && state(&gauge).saw_write("W00=0091") {
                outage = true;
                state(&gauge).refuse_status_reads_left = 300;
            }
            pending = drive(&mut gauge, 10, 1, |_| 0);
            if !pending {
                break;
            }
        }
        assert!(pending, "a read outage keeps the load pending");
        state(&gauge).refuse_status_reads_left = 0;
        assert!(!drive(&mut gauge, 10, 8000, |_| 0));
        assert_eq!(state(&gauge).get(DM_DESIGN_CAPACITY), TARGET);
        assert!(!state(&gauge).cfg && state(&gauge).sec == 3);

        // A refused seal in the service path stays pending, honestly unsealed, then seals.
        let mut model = ModelGauge::new();
        model.refuse_seal = true;
        let mut gauge = loading(model, TARGET);
        assert!(drive(&mut gauge, 10, 1200, |_| 0));
        assert_eq!(state(&gauge).sec, 1);
        state(&gauge).refuse_seal = false;
        assert!(!drive(&mut gauge, 10, 8000, |_| 0));
        assert!(!state(&gauge).cfg && state(&gauge).sec == 3);
    }

    /// Every refused transaction ends out of CONFIG UPDATE unless the exit itself was lost, and
    /// the next start finishes the job.
    #[test]
    fn every_refused_transaction_recovers_next_start() {
        for design in [3000, TARGET] {
            let mut start = ModelGauge::new();
            start.set(DM_DESIGN_CAPACITY, design);
            if design == TARGET {
                start.set(DM_LEARNED_FCC, 2744);
                start.fcc = 2744;
            }
            let clean = run(start.clone(), 10);
            for (index, refused) in clean.log.iter().enumerate() {
                let mut model = start.clone();
                model.refuse = Some(index);
                let mut model = run(model, 10);
                if refused != "W00=0091" && refused != "W00=0092" {
                    assert!(!model.cfg, "refused {refused} at {index}: out of CONFIG UPDATE");
                }
                model.refuse = None;
                model.log.clear();
                loaded_and_sealed(&run(model, 10), &format!("retry after refused {refused} at {index}"));
            }
        }
    }

    /// A clock for the mock bus that advances only with waits.
    #[derive(Default)]
    struct Ticks(u32);

    impl DelayNs for Ticks {
        fn delay_ns(&mut self, nanoseconds: u32) {
            self.0 += nanoseconds / 1_000_000;
        }
    }

    impl Clock for Ticks {
        fn now_ms(&mut self) -> u32 {
            self.0
        }
    }

    fn read(register: u8, value: u16) -> Transaction {
        Transaction::write_read(ADDRESS, vec![register], value.to_le_bytes().to_vec())
    }

    fn write(register: u8, value: u16) -> Transaction {
        let [low, high] = value.to_le_bytes();
        Transaction::write(ADDRESS, vec![register, low, high])
    }

    #[test]
    fn registers_read_as_little_endian_words() {
        let expectations = [
            read(0x2C, 80),
            read(0x08, 3900),
            read(0x0C, (-120i16) as u16),
            read(0x0C, 150),
            read(0x2C, 0).with_error(ErrorKind::Other),
        ];
        let mut gauge = Bq27220::new(Mock::new(&expectations), Ticks::default());
        assert_eq!(gauge.state_of_charge(), Ok(80));
        assert_eq!(gauge.voltage(), Ok(3900));
        assert_eq!(gauge.current(), Ok(-120));
        assert_eq!(gauge.current(), Ok(150));
        assert_eq!(gauge.state_of_charge(), Err(ErrorKind::Other));
        // A gauge without the load never touches its Data Memory.
        assert!(!gauge.service_design_capacity(0));
        assert!(gauge.finish_design_capacity());
        gauge.release().0.done();
    }

    /// Each register converts on its own: the charge and the voltage as unsigned words, the
    /// current as a two's-complement one over its whole range. A refused read is that read's
    /// error only, and the next read goes out as usual.
    #[test]
    fn register_reads_convert_and_fail_one_at_a_time() {
        let expectations = [
            read(STATE_OF_CHARGE, 0),
            read(STATE_OF_CHARGE, 100),
            read(VOLTAGE, 0xFFFF),
            read(CURRENT, 0x7FFF),
            read(CURRENT, 0x8000),
            read(CURRENT, 0xFFFF),
            read(CURRENT, 0),
            read(VOLTAGE, 0).with_error(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)),
            read(CURRENT, 0).with_error(ErrorKind::ArbitrationLoss),
            read(VOLTAGE, 4012),
        ];
        let mut gauge = Bq27220::new(Mock::new(&expectations), Ticks::default());
        assert_eq!(gauge.state_of_charge(), Ok(0));
        assert_eq!(gauge.state_of_charge(), Ok(100));
        assert_eq!(gauge.voltage(), Ok(u16::MAX), "the driver does not judge the value");
        assert_eq!(gauge.current(), Ok(i16::MAX));
        assert_eq!(gauge.current(), Ok(i16::MIN));
        assert_eq!(gauge.current(), Ok(-1));
        assert_eq!(gauge.current(), Ok(0));
        assert_eq!(gauge.voltage(), Err(ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)));
        assert_eq!(gauge.current(), Err(ErrorKind::ArbitrationLoss));
        assert_eq!(gauge.voltage(), Ok(4012));
        // Reads never wait.
        assert_eq!(gauge.timer_mut().0, 0);
        gauge.release().0.done();
    }

    #[test]
    fn an_unknown_capacity_is_only_read() {
        let expectations = [
            // The check at start: Design Capacity, then the operation status (sealed).
            read(0x3C, 1200),
            read(0x3A, 0x0006),
            // Before sleep: sealed and out of CONFIG UPDATE, nothing to close.
            read(0x3A, 0x0006),
        ];
        let mut gauge = Bq27220::with_design_capacity(Mock::new(&expectations), Ticks::default(), TARGET);
        assert!(!gauge.service_design_capacity(0));
        assert!(!gauge.service_design_capacity(10), "done: no more traffic");
        assert!(gauge.finish_design_capacity());
        gauge.release().0.done();
    }

    #[test]
    fn the_load_starts_with_the_first_key_and_seals_before_sleep() {
        let expectations = [
            // TI's default capacity on a sealed gauge starts the load with the first unseal key,
            // the subcommand in one write.
            read(0x3C, 3000),
            read(0x3A, 0x0006),
            write(0x00, 0x0414),
            // Sleep before the second key: not in CONFIG UPDATE, so seal and verify.
            read(0x3A, 0x0006),
            write(0x00, 0x0030),
            read(0x3A, 0x0006),
        ];
        let mut gauge = Bq27220::with_design_capacity(Mock::new(&expectations), Ticks::default(), TARGET);
        assert!(gauge.service_design_capacity(0));
        assert!(gauge.service_design_capacity(1000), "the second key waits 1.5 s");
        assert!(gauge.finish_design_capacity());
        gauge.release().0.done();
    }

    #[test]
    fn a_failed_seal_before_sleep_is_reported() {
        let expectations = [
            read(0x3C, 3000),
            read(0x3A, 0x0006),
            write(0x00, 0x0414),
            read(0x3A, 0x0006),
            write(0x00, 0x0030).with_error(ErrorKind::Other),
        ];
        let mut gauge = Bq27220::with_design_capacity(Mock::new(&expectations), Ticks::default(), TARGET);
        assert!(gauge.service_design_capacity(0));
        assert!(!gauge.finish_design_capacity());
        gauge.release().0.done();
    }
}

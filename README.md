# paperust-drivers

Drivers for the I2C chips of Xteink readers: GT911 touch, BQ27220 and CW2017 fuel gauges, BM8563 and DS3231 real-time clocks.

The chip layer of [Paperust](https://github.com/paperust/paperust), the firmware for Xteink
e-paper readers. Each driver owns an [`embedded-hal`](https://crates.io/crates/embedded-hal) 1.0
`I2c` bus and sends the register sequences of the firmware it was ported from, so the same
code runs on the device and against a mock bus on a PC. The ESP-IDF firmware
(`firmware/paperust-fw` in the paperust repository) gives them the shared I2C bus of the board;
what a board makes of the readings (touch gestures, the battery shown, the wall clock) is in
`paperust-platform` there. The panel drivers are in
[paperust-epd](https://github.com/paperust/paperust-epd).

## Features

- `gt911::Gt911` (X4 Pro touch screen) at one of `gt911::ADDRESSES` (0x5D or 0x14, chosen by
  the board at reset): `product_id` (four ASCII bytes, "911\0"), and `poll`, which gives a
  `gt911::Touch`: whether a new frame came, the number of contacts, the coordinates of the first
  one in the controller's axes, and the touch key below the screen. A frame is handed back to
  the controller only after it was read completely, so a failed poll leaves it for the next one;
  without a new frame the last contacts and key repeat. `gt911::decode` decodes a status byte
  and a point record.
- `bq27220::Bq27220` (X3 fuel gauge) at `bq27220::ADDRESS` (0x55), with a delay and a
  millisecond `bq27220::Clock`:
  - `state_of_charge` (percent), `voltage` (mV) and `current` (mA, positive while charging), as
    the registers read;
  - the load of a design capacity into Data Memory (`with_design_capacity`), stepped from the
    main loop by `service_design_capacity(now_ms)`: unseal, full access, CONFIG UPDATE, Learned
    Full Charge Capacity and Design Capacity written as checksummed blocks, exit (with a reinit
    if something was written), seal. It starts only on TI's default of 3000 mAh, or on the
    target capacity with a Full Charge Capacity too high (`too_high`); any other capacity is
    left alone, and a right value is never written again. The keys go 1.5 s apart, and a key
    pair cut by more than 4 s starts over once. `finish_design_capacity` closes the load before
    sleep, leaving the gauge sealed and out of CONFIG UPDATE; a gauge made with `new` is read
    only.
- `cw2017::Cw2017` (X4 Pro fuel gauge) at `cw2017::ADDRESS` (0x63), with a delay and a
  `cw2017::Config`: the battery profile the gauge must hold (80 bytes, `None` for the factory
  calibration) and whether the driver may write it and restart the gauge
  (`allow_configuration`). `state_of_charge(now_ms)` (percent) and `voltage(now_ms)` (mV) are
  one poll each, `None` without a valid value. The first poll sets the gauge up: it checks the
  mode, the version and the stored profile, and, when allowed, writes a different profile and
  restarts the gauge (MODE 0xF0, 0x30, 0x00, 20 ms apart), then waits for the version to read
  running. Three unhealthy charge polls without a good one between (the gauge asleep or
  stopped, or a charge above 100 % with a profile) set it up again, failed attempts backing off
  from 1 s to 32 s. The count of unhealthy polls assumes polls about 1 s apart, as the C++
  firmware makes them: the caller gates the polls, and decides what to show between them.
  `version_is_running` and `millivolts` decode the registers.
- `rtc::Bm8563` (X4 Pro) and `rtc::Ds3231` (X3), both behind the `rtc::Rtc` trait: `begin`
  (finds the clock and sets it running), `read` and `write` of a UTC `rtc::DateTime`, and
  `read_unix_seconds`. `rtc::Error` tells a bus error from a clock that `begin` did not find and
  from a clock that lost its time (the BM8563 VL bit, the DS3231 oscillator-stop flag, which
  `write` clears); `TooLong` guards the register writes. `DateTime` converts to and from Unix
  seconds (`is_valid` for 1970 to 2099, `to_unix_seconds`, `from_unix_seconds`);
  `bcd_to_decimal` and `decimal_to_bcd`.

## Limits and security

- Every transfer is one `write` or one `write_read` of a few bytes: a register number (16-bit
  big-endian on the GT911), then at most seven data bytes written or eight read (the GT911 point
  record). Nothing allocates.
- The drivers neither retry a transfer nor time out on their own: the bus decides how long a
  transfer may take. The BQ27220 load waits only through the delay it is given (10 ms after a
  block select, up to 2 s and 5 s while `finish_design_capacity` polls CONFIG UPDATE). A CW2017
  restart waits through its delay too: 60 ms, then up to 50 version reads 20 ms apart, about
  1.1 s in all.
- The CW2017 driver writes the gauge's profile and restarts it only with
  `allow_configuration`, and only after a read showed the stored profile differs; a failed read
  writes nothing. A failed transfer is a poll without a value, never an error.
- A Data Memory write of the BQ27220 only replaces a value the load recognises, with a checksum
  adjusted for the two bytes that change. A failed step closes the load (exit, then seal,
  verified) and retries the close with a growing gap; the load never counts as done while the
  gauge reads unsealed or in CONFIG UPDATE.
- `no_std`, no allocator. No `unsafe` code (`unsafe_code = "forbid"` in
  `[workspace.lints.rust]`).

## Usage

```rust,ignore
use paperust_drivers::bq27220::{self, Bq27220};
use paperust_drivers::cw2017::{self, Cw2017};
use paperust_drivers::gt911::{self, Gt911};
use paperust_drivers::rtc::{Ds3231, Rtc};

// `i2c` implements `embedded_hal::i2c::I2c`; a shared bus hands out one handle per chip.
let mut touch = Gt911::new(touch_bus, gt911::ADDRESSES[0]);
if touch.product_id().is_ok() {
    let frame = touch.poll()?;
    if frame.fresh && frame.contacts == 1 {
        println!("finger at {}, {}", frame.x, frame.y);
    }
}

// `timer` implements `embedded_hal::delay::DelayNs` and `bq27220::Clock`.
let mut gauge = Bq27220::with_design_capacity(gauge_bus, timer, 650);
let percent = gauge.state_of_charge()?;
while gauge.service_design_capacity(now_ms()) {
    // ... the main loop's own work ...
}
gauge.finish_design_capacity(); // before sleep

// The X4 Pro gauge, polled once a second; `PROFILE` is the battery's 80-byte profile.
let config = cw2017::Config { profile: Some(&PROFILE), allow_configuration: true };
let mut x4pro_gauge = Cw2017::new(x4pro_gauge_bus, delay, config);
let percent = x4pro_gauge.state_of_charge(now_ms()); // None: show the last good value

let mut clock = Ds3231::new(clock_bus);
clock.begin()?;
let utc = clock.read_unix_seconds(); // None if the clock lost its time
```

## Building and testing

All tools come from the Nix dev shell (`flake.nix`).

```sh
nix develop -c just check   # cargo fmt --check, clippy -D warnings, tests
nix develop -c just test    # tests only
```

The crate depends on no other Paperust repository and builds on its own, without the sibling
checkouts. If the shared Cargo configuration is installed as `.cargo/config.toml` in the parent
directory, Cargo loads its patches, so the other library checkouts must then be present; see
[Development setup](https://github.com/paperust/paperust#development-setup) and
[Library repositories](https://paperust-site.paperust.workers.dev/developers/building/#library-repositories).
The tests read no data from other repositories.

CI (`.github/workflows/check.yaml`) runs `nix develop -c just check` on a checkout of this
repository alone, without sibling checkouts.

## Test data

The tests are unit tests in `src/`. Each driver has transaction tests on
[`embedded-hal-mock`](https://crates.io/crates/embedded-hal-mock), which check the bytes of every
transfer and the reaction to a failed one; many follow the C++ unit tests of
[PapyriX](https://github.com/bigbag/papyrix-reader) for the same code (the GT911 frames, the RTC
clock policy and chips, the BQ27220 reads and design-capacity load, the CW2017 setup and
recovery). The CW2017 tests of the C++ backend run on a fake gauge polled as the board polls it,
once a second with the last good value kept.

The design-capacity load also runs on a model of the X3 gauge from `BatteryMonitorCapacityTest.cpp`
(keys sent back to back are ignored, a second key more than 4 s after the first is dropped,
reading the block checksum moves to the next block), with a refused transaction at every step in
turn. Its `ORACLE_*` constants are the register writes of the C++ load of PapyriX on that model,
recorded once and frozen: the recording program is in the history of the former
`paperust-platform` repository, and no generator stays in the tree (architecture review, D2).

## Paperust dependencies

None: the crate depends only on `embedded-hal`.

Used by `paperust-platform` of [paperust](https://github.com/paperust/paperust), which reads the
touch frames, the gauges and the clocks for the boards, and by its firmware
(`firmware/paperust-fw`), which gives the drivers the I2C bus.

## Documentation

- [Architecture: repositories](https://paperust-site.paperust.workers.dev/developers/architecture/#repositories)
- [Clock: where the time comes from](https://paperust-site.paperust.workers.dev/guides/clock/#where-the-time-comes-from)
- [Verification: snapshots](https://paperust-site.paperust.workers.dev/developers/verification/#snapshots)

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option. It contains code derived from PapyriX
(https://github.com/bigbag/papyrix-reader, MIT, Copyright (c) 2026 Pavel Liashkov); see
[NOTICE](NOTICE).

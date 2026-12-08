# Changelog

## 0.1.0 - 2026-12-08

First release. A `no_std` driver for the Sensirion SCD40, SCD41 and SCD43
CO<sub>2</sub> sensors, written against datasheet version 1.7 (April 2025) and
sharing its command and CRC plumbing with `sensirion-sht3x` and
`sensirion-sgp4x` through `sensirion-core` 0.2.0.

Unlike the other two drivers in the family this one starts at 0.1.0 rather
than lining up with core's version: it has no unpublished history to avoid
colliding with, and `sensirion-core` is a dependency rather than something
this crate's version has to track.

- Blocking and `embedded-hal-async` drivers over the same command set, the
  async half behind the `embedded-hal-async` feature. The whole of the
  datasheet's command table is implemented, including the parts that are easy
  to leave out: the low power periodic mode, forced recalibration, every ASC
  parameter, the sensor variant identifier, `reinit` and the power
  down / wake up pair.
- The sensor's operating mode is tracked in the type system as `Idle`,
  `Periodic`, `LowPowerPeriodic` or `Sleep`. The datasheet permits only five
  commands while a periodic measurement is running and requires idle for
  every configuration command, so starting or stopping a measurement consumes
  the driver and returns one exposing the commands that mode allows. A failed
  transition hands the driver back unchanged inside a `ModeChangeError`.
- The sensor variant is tracked in the type system too, as `Scd40`, `Scd41`
  (the default) or `Scd43`. The single shot measurement mode of datasheet
  section 3.11 — both single shot commands, `power_down`, `wake_up` and the
  ASC initial and standard period parameters — exists only on an SCD41 or
  SCD43 driver, because an SCD40 does not implement it. `sensor_variant`
  reads the identifier from the sensor and `into_variant` converts the driver
  for a board that may be populated with more than one of them.
- `recover` walks a sensor in an unknown state back to idle: `wake_up` on a
  variant that can sleep, then `stop_periodic_measurement` and its 500 ms,
  then `reinit`. A driver is created in `Idle` because that is where a sensor
  is after power-up, but only the sensor's supply decides that — after a
  watchdog reset or a debugger attach it may still be measuring or asleep, and
  the typestate otherwise offers no way back from either, since the stop lives
  on a measuring driver and the wake on a sleeping one. Only the `reinit` is
  reported; the two before it are expected to go unanswered by a sensor that
  was already idle. Sensirion's own integrations (ESPHome, Zephyr) open the
  same way.
- `wake_up` returns the driver rather than a `Result`, because there is no
  outcome to report: the datasheet states that the SCD4x does not acknowledge
  that one command. The previous behaviour — tolerate a NACK, report anything
  else — assumed HALs agree on what a missing acknowledgement looks like, and
  they do not. `embedded-hal` asks for `ErrorKind::NoAcknowledge`, but a NACK
  arrives as `EREMOTEIO` on Linux, which `linux-embedded-hal` maps to
  `ErrorKind::Other`; the old code would have reported a spurious failure on
  every wake-up on a Raspberry Pi. Confirm the sensor woke the way the
  datasheet suggests, by reading its serial number.
- `measure_singleshot` sends the measurement command and then the separate
  read-out command the datasheet's sequence calls for, waiting the full 5 s in
  between, so a single shot is one call rather than three.
- The same measurement is also available split in two, for the
  battery-powered application the single shot mode exists for, where holding
  an MCU awake for 5 s costs more than the measurement does.
  `singleshot_measurement_start` returns as soon as the command is on the bus
  and moves the driver into the new `SingleShot` mode (or `SingleShotRhtOnly`,
  which finishes in 50 ms), where `measurement_duration` gives the wait and
  only the fetch, the data ready status and the ambient pressure are
  reachable. `singleshot_measurement_fetch` takes `&mut self`, so a fetch that
  came too early can be retried, and `singleshot_measurement_finish` returns
  to `Idle` without touching the bus.
- The two settings the datasheet gives a range for are checked against it.
  `SensorAltitude::from_metres` rejects anything above 3'000 m and the
  `AmbientPressure` constructors anything outside 700 to 1200 hPa, both with
  the new `OutOfRange` error. The sensor accepts an out-of-range value without
  complaint and then compensates against it, so nothing downstream would have
  reported the mistake. Reading either setting back off the sensor is not
  checked, because what the sensor reports is what it is using.
- A forced recalibration returns the correction it applied as
  `Option<i16>` ppm, decoding the datasheet's `word - 0x8000` bias. The
  `0xffff` the sensor returns when it had not been measuring beforehand is
  reported as `None` rather than decoded, which would have made it a
  plausible-looking +32'767 ppm correction.
- `SensorVariant` keeps the raw identifier word and returns `None` from
  `variant()` for an identifier this crate does not know. Only bits 15 to 12
  identify the sensor; the datasheet leaves the rest unspecified and warns
  that they differ between parts, so they are neither decoded nor discarded.
  `Variant::Scd42` is reported for the identifier Sensirion's reference driver
  defines without a public datasheet, so that a sensor answering with it is
  named rather than called unknown. There is deliberately no `Scd42` marker
  type: with no datasheet there is no way to know which commands it
  implements.
- `SelfTest` likewise keeps its raw status word. The datasheet defines a
  verdict and no bit meanings, so a nonzero value is reportable rather than
  flattened to "failed".
- Measurements are available both as physical units (`Measurement`, built on
  the `measurements` crate) and as the sensor's own words (`RawMeasurement`,
  with `co2_ppm`, `temperature_milli_celsius` and `humidity_milli_percent`
  accessors that use Sensirion's integer approximations). The float path sits
  behind the default-on `measurements` feature, so a target without an FPU can
  drop `measurements` and the `libm` it pulls in. `TemperatureOffset` and
  `AmbientPressure` have the same split.
- CO<sub>2</sub> is carried as `u16` ppm throughout, which is what the sensor
  reports and what the datasheet specifies accuracy in; there is no
  conversion to get wrong.
- The temperature offset is encoded and decoded with the same divisor, 2¹⁶,
  matching Sensirion's integer arithmetic, so the two are inverses up to the
  tick resolution. One tick is 175 °C / 2¹⁶ ≈ 2.67 m°C, which is the limit on
  how exactly any offset round-trips through the sensor's representation; a
  test pins it.
- `new` takes the bus and a delay, `new_with_address` a raw 7-bit address for
  translated buses, and `release` hands the bus and delay back. The drivers
  implement `Debug` without requiring it of the bus or the delay provider,
  and `Scd40Driver`/`Scd41Driver`/`Scd43Driver` aliases let `new` infer the
  variant without a type annotation.
- Command codes and execution times are tested against the datasheet's own
  tables, and the conversions against its worked examples: the 500 ppm /
  25 °C / 37 %RH measurement, the 5.4 °C and 6.2 °C temperature offsets, the
  98'700 Pa ambient pressure, the −50 ppm FRC correction and all three sensor
  variant identifiers. Expected values are copied from the datasheet rather
  than derived from the code, so a mistake in the table cannot agree with
  itself.
- Tests check the driver's delays as well as its bus traffic, including that
  a failed write does not wait out the command that failed.
- `Variant` is `#[non_exhaustive]` and `DeviceVariant` and `Mode` are sealed,
  so another sensor of the family or another mode can be added later without
  a breaking change.
- `examples/blocking.rs` and `examples/asynchronous.rs` are the same sequence
  as runnable programs against a mocked bus, differing only by `.await`. They
  assert the exact bus traffic they expect and CI runs them, so a command code
  or argument order drifting breaks the build.
- The `blocking` and `asynchronous` modules each carry a worked example in
  their documentation, so both halves of the driver are shown rather than only
  the blocking one in the README. Both are doctested.
- Release scaffolding: crates.io metadata, a Nix dev shell, a pinned stable
  toolchain, a `cargo-deny` policy in `deny.toml`, a release checklist in
  `RELEASING.md`, and CI that enforces formatting, clippy over all three
  feature configurations, docs, bare-metal `no_std` builds, the declared MSRV,
  semver and the supply chain.

# sensirion-scd4x

This is a platform agnostic driver for the Sensirion SCD4x series of CO<sub>2</sub> sensors using traits from [`embedded-hal`](https://docs.rs/embedded-hal/latest/embedded_hal/) and [`embedded-hal-async`](https://docs.rs/embedded-hal-async/latest/embedded_hal_async/) to allow generalized use on any [`no_std`](https://docs.rust-embedded.org/book/intro/no-std.html) platform. It provides both a blocking interface by default and
an asynchronous interface by enabling the `embedded-hal-async` feature.

## Device

The SCD4x is Sensirion's second generation of small-form-factor optical CO<sub>2</sub> sensors, built on the photoacoustic NDIR sensing principle and their PASens® and CMOSens® technology. An SHT4x humidity and temperature sensor on the same chip provides on-chip signal compensation, so every measurement carries CO<sub>2</sub>, temperature and relative humidity. All three variants share one command set apart from the single shot measurement mode, which the SCD40 does not have.

| Model | Accuracy | Specified range | Single shot | Notable for |
|---|---|---|---|---|
| **SCD40** | ±(50 ppm + 5% of reading) | 400 – 2'000 ppm | — | WELL Building Standard™ |
| **SCD41** | ±(50 ppm + 2.5% of reading) at 400–1'000 ppm | 400 – 5'000 ppm | ✅ | California Title 24, RESET® |
| **SCD43** | ±(30 ppm + 3% of reading) | 400 – 5'000 ppm | ✅ | ASHRAE Standard 62.1 |

The CO<sub>2</sub> output range is 0 – 40'000 ppm across all three; the table gives the range each is *specified* over.

> [!IMPORTANT]
> The temperature offset is the setting that most affects RH/T accuracy, and its 4 °C default is almost certainly wrong for your enclosure. The sensor self-heats, and so does everything near it. Determine the offset after integration, in thermal equilibrium, in the operating mode you actually use — the datasheet's equation is in the [`TemperatureOffset`] documentation — and then `persist_settings` it.

> [!NOTE]
> Configuration lives in RAM until `persist_settings` writes it to the EEPROM, which is only guaranteed for 2'000 write cycles. Persist after a deliberate change, not on every boot. The ambient pressure is the exception in the other direction: it is never persisted, so set it again after each power cycle.

### Start-up

- Allow the sensor up to 30 ms after power-up (`POWER_UP_TIME`) before the first command. Datasheet revisions before 1.5 gave 1000 ms here; this crate is written against 1.7.
- A driver is created in `Idle`, the state the sensor reaches on power-up — but only the sensor's own supply decides that. If the MCU can restart without it, from a watchdog reset or a debugger attach, the sensor may still be measuring or asleep and will answer none of the configuration commands. Call `recover()` once at start-up and the question goes away: it wakes the sensor, stops any measurement, reinitialises it and reports whether it is answering. It is not called for you, because it costs a little over 500 ms and most devices power up alongside their sensor.
- Field calibration needs time to work. Automatic self calibration (ASC) is on by default and assumes the sensor sees fresh air at its 400 ppm target at least once per period of operation; `forced_recalibration` is the way to correct the output immediately, and its procedure is strict.

> [!IMPORTANT]
> **Discard the first single shot measurement after power-up.** The sensor needs one single shot to stabilise, so Sensirion's [low power application note](https://sensirion.com/media/documents/077BC86F/62BF01B9/CD_AN_SCD4x_Low_Power_Operation_D1.pdf) says to always throw away the CO<sub>2</sub> figure of the first one after a power cycle — `wake_up` included, which is exactly the power-cycled single shot operation the mode exists for. The driver cannot do this for you: it has no way to know when the supply came up. RH/T is unaffected.

- [SCD4x datasheet](https://sensirion.com/resource/datasheet/scd4x)

## Capabilities

| Command | Mode | Blocking | Async |
| --- | --- | --- | --- |
| Start / stop periodic measurement | Idle / Periodic | ✅ | ✅ |
| Start low power periodic measurement | Idle | ✅ | ✅ |
| Read measurement | Periodic | ✅ | ✅ |
| Read measurement, raw (no floating point) | Periodic | ✅ | ✅ |
| Get data ready status | any awake | ✅ | ✅ |
| Get / set temperature offset | Idle | ✅ | ✅ |
| Get / set sensor altitude | Idle | ✅ | ✅ |
| Get / set ambient pressure | any awake | ✅ | ✅ |
| Perform forced recalibration (FRC) | Idle | ✅ | ✅ |
| Get / set ASC enabled | Idle | ✅ | ✅ |
| Get / set ASC target | Idle | ✅ | ✅ |
| Get / set ASC initial & standard period | Idle, SCD41/43 | ✅ | ✅ |
| Measure single shot (blocking, one call) | Idle, SCD41/43 | ✅ | ✅ |
| Measure single shot, RH/T only | Idle, SCD41/43 | ✅ | ✅ |
| Start / fetch / finish single shot (split) | Idle / SingleShot, SCD41/43 | ✅ | ✅ |
| Power down / wake up | Idle / Sleep, SCD41/43 | ✅ | ✅ |
| Persist settings | Idle | ✅ | ✅ |
| Perform self test | Idle | ✅ | ✅ |
| Perform factory reset | Idle | ✅ | ✅ |
| Reinit | Idle | ✅ | ✅ |
| Get sensor variant | Idle | ✅ | ✅ |
| Get serial number | Idle | ✅ | ✅ |
| Recover from an unknown state (`recover`) | Idle | ✅ | ✅ |

## Feature flags

| Feature | Default | Effect |
| --- | --- | --- |
| `measurements` | yes | `Measurement` and the floating-point entry points on the configuration types, built on the [`measurements`](https://crates.io/crates/measurements) crate. Turn it off to drop `measurements` and the `libm` it pulls in; the raw and integer paths (`RawMeasurement`, `TemperatureOffset::from_milli_celsius`, `AmbientPressure::from_pascals`, …) stay available, so a target without an FPU need not pay for one. |
| `embedded-hal-async` | no | The `asynchronous` module, mirroring `blocking` over `embedded-hal-async`. |
| `log` | no | Bus tracing from `sensirion-core`. This crate logs nothing of its own. The commands it puts on the bus directly are not traced: `wake_up`, the wake and stop that open `recover`, and the two single shot starts, none of which fit core's "send, then wait the execution time" shape. |

## Modes and variants

The driver carries two type parameters, because the datasheet treats both as compile-time facts rather than things to check at runtime.

**Mode** is the sensor's operating state: `Idle`, `Periodic`, `LowPowerPeriodic`, `SingleShot`, `SingleShotRhtOnly` or `Sleep`. The datasheet permits only five commands while a periodic measurement is running — read measurement, data ready status, stop, and getting or setting the ambient pressure — and requires idle for every configuration command. Starting or stopping a measurement consumes the driver and hands back one in the new mode, so a call that the sensor would reject is a compile error instead of a confusing bus error:

```rust,compile_fail
use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
use sensirion_scd4x::{blocking::Scd41Driver, TemperatureOffset};

let sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
let mut periodic = sensor
    .periodic_measurement_start()
    .map_err(|e| e.error)
    .unwrap();

// Configuration is idle-only, so this does not compile:
periodic.set_temperature_offset(TemperatureOffset::DEFAULT);
```

A failed transition returns the driver unchanged inside a `ModeChangeError`, so nothing is lost if the bus hiccups.

The same applies to the values those commands carry. The datasheet specifies 0 to 3'000 m for the sensor altitude and 700 to 1200 hPa for the ambient pressure, and the sensor accepts anything else without complaint and then compensates against it — a mistake nothing downstream would report. `SensorAltitude::from_metres` and the `AmbientPressure` constructors check the range and return `OutOfRange` instead. Reading either back off the sensor does not go through them, because what the sensor reports is what it is using, in range or not.

**Variant** is which sensor it is: `Scd41` (the default), `Scd40` or `Scd43`, for which `Scd41Driver`, `Scd40Driver` and `Scd43Driver` are aliases. The SCD40 has no single shot measurement mode, so the commands in that part of the datasheet — the two single shot measurements, `power_down`, `wake_up` and the ASC period parameters — exist only on an SCD41 or SCD43 driver. `sensor_variant` asks the sensor what it is, and `into_variant` converts the driver if a board can be populated with more than one of them.

## Usage

Both halves of the driver are documented and runnable: the `blocking` and
`asynchronous` module docs each carry a worked example, and
the `examples/` directory has the same sequence as two programs you can run
against a mocked bus —

```text
cargo run --example blocking
cargo run --example asynchronous --features embedded-hal-async
```

### Blocking

```rust,no_run
use embedded_hal::delay::DelayNs;
use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
use sensirion_scd4x::{
    blocking::Scd41Driver, AmbientPressure, Periodic, PeriodicMode, TemperatureOffset,
};

fn main() {
    // Create the I2C device from the chosen embedded-hal implementation,
    // in this case embedded_hal_mock
    let i2c = i2c::Mock::new(&[]);

    // Create the sensor (or `Scd40Driver::new(..)` for an SCD40, or
    // `Scd41Driver::new_with_address(i2c, 0x62, delay)` for a translated bus).
    // It starts idle, which is where the configuration commands live.
    let mut sensor = Scd41Driver::new(i2c, NoopDelay::new());

    // Only needed if the MCU can restart without the sensor; see Start-up.
    // Walks the sensor back to idle from a measurement or from sleep.
    sensor.recover().expect("Sensor is not answering");

    println!("serial number: {:#014x}", sensor.serial_number().unwrap());

    // Compensate for the heat of your own enclosure. Measure this in place:
    // the 4 °C default is a starting point, not an answer.
    sensor
        .set_temperature_offset(TemperatureOffset::from_milli_celsius(6_200))
        .expect("Unable to set the temperature offset");

    // Pressure compensation, if you have a barometer. `set_sensor_altitude`
    // is the set-once alternative when you do not.
    // Checked against the datasheet's 70'000 – 120'000 Pa, so a barometer
    // reading in the wrong unit is caught here rather than silently skewing
    // every CO2 figure from now on.
    let pressure = AmbientPressure::from_pascals(98_700).expect("Pressure out of range");
    sensor
        .set_ambient_pressure(pressure)
        .expect("Unable to set the ambient pressure");

    // Settings live in RAM until this writes them to the EEPROM
    sensor.persist_settings().expect("Unable to persist settings");

    // Starting a measurement consumes the idle driver and returns one that
    // exposes only what the datasheet allows while measuring
    let mut sensor = sensor
        .periodic_measurement_start()
        .expect("Unable to start measuring");

    let mut timer = NoopDelay::new();
    for _ in 0..10 {
        // A fetch with nothing new to return is NACKed, so keep to the
        // sensor's own interval: 5 s here, ~30 s in low power mode.
        timer.delay_ms(Periodic::SIGNAL_UPDATE_INTERVAL.as_millis() as u32);

        let measurement = sensor
            .periodic_measurement_fetch()
            .expect("Unable to get measurement");
        println!(
            "CO2: {} ppm, {:.1} °C, {:.1} %RH",
            measurement.co2,
            measurement.temperature.as_celsius(),
            measurement.relative_humidity.as_percent(),
        );
    }

    // Stop measuring to get back an idle driver, then hand the bus back
    let sensor = sensor
        .periodic_measurement_stop()
        .expect("Unable to stop measuring");
    let (_i2c, _delay) = sensor.release();
}
```

Without the `measurements` feature, `periodic_measurement_fetch_raw` returns
the sensor's own words, with `co2_ppm`, `temperature_milli_celsius` and
`humidity_milli_percent` accessors that use Sensirion's integer
approximations and no floating point.

### Single shot

On an SCD41 or SCD43, a measurement on demand needs no periodic mode at all:

```rust,no_run
use embedded_hal::delay::DelayNs;
use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
use sensirion_scd4x::blocking::Scd41Driver;

fn main() {
    let mut sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());

    // Blocks for the 5 s the measurement takes, then reads the result.
    // Discard the CO2 figure of the first one after power-up.
    let measurement = sensor.measure_singleshot().expect("Unable to measure");
    println!("CO2: {} ppm", measurement.co2);

    // RH and T only: 50 ms instead of 5 s, and far less current, because the
    // photoacoustic CO2 measurement is what costs both
    let rht = sensor
        .measure_singleshot_rht_only()
        .expect("Unable to measure");
    println!("{:.1} °C", rht.temperature.as_celsius());

    // For power-cycled operation, sleep between measurements. ASC does not
    // work across a power down.
    let sensor = sensor.power_down().expect("Unable to power down");
    let mut sensor = sensor.wake_up();

    // The sensor does not acknowledge `wake_up`, so there is nothing for it
    // to return. This is how the datasheet suggests confirming it woke up.
    sensor.serial_number().expect("Sensor did not wake up");
}
```

Those 5 seconds are a long time to hold an MCU awake, and on a battery they
are the reason the single shot mode exists. The split form hands them back:
`singleshot_measurement_start` returns as soon as the command is on the bus,
moving the driver into `SingleShot` mode, and only `data_ready`, the fetch and
the ambient pressure are reachable until it is finished.

```rust,no_run
use embedded_hal::delay::DelayNs;
use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
use sensirion_scd4x::blocking::Scd41Driver;

fn main() {
    let sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());

    // Returns immediately; the measurement runs in the sensor
    let mut pending = sensor
        .singleshot_measurement_start()
        .expect("Unable to start measuring");

    // Yours to spend: sleep the MCU, service something else, or poll
    // `pending.data_ready()`
    let mut timer = NoopDelay::new();
    timer.delay_ms(pending.measurement_duration().as_millis() as u32);

    let measurement = pending
        .singleshot_measurement_fetch()
        .expect("Unable to get measurement");
    println!("CO2: {} ppm", measurement.co2);

    // Back to idle, where the configuration commands live. Sends nothing.
    let _sensor = pending.singleshot_measurement_finish();
}
```

### Async

Enable the `embedded-hal-async` feature and the API is the same, awaited:
`sensirion_scd4x::asynchronous::Scd41Driver` in place of the blocking one. The
[module's documentation](https://docs.rs/sensirion-scd4x/latest/sensirion_scd4x/asynchronous/)
carries a full worked example, and `examples/asynchronous.rs` is the blocking
example with `.await` added — diffing the two shows the entire difference.

## Alternatives

Other SCD4x crates on crates.io, as of December 2026: [`scd4x`](https://crates.io/crates/scd4x), [`libscd`](https://crates.io/crates/libscd) (which also covers the SCD30), [`scd4x-rs`](https://crates.io/crates/scd4x-rs), [`scd41-embedded`](https://crates.io/crates/scd41-embedded) and [`percepter-scd41`](https://crates.io/crates/percepter-scd41). Several of them are complete drivers with async support; pick whichever fits your project.

What is different here is the typestate. Which commands a method set exposes follows from the sensor's mode and variant, so the datasheet's rules about what may be sent when are enforced by the compiler rather than left to the reader — including SCD43 support and the single shot commands an SCD40 does not have. The others that restrict anything do it at runtime, with a flag and a `NotAllowed` error. The crate also shares its command and CRC plumbing with [`sensirion-sht3x`](https://crates.io/crates/sensirion-sht3x) and [`sensirion-sgp4x`](https://crates.io/crates/sensirion-sgp4x) through [`sensirion-core`](https://crates.io/crates/sensirion-core), which is worth something if you are driving more than one Sensirion part.

[`TemperatureOffset`]: https://docs.rs/sensirion-scd4x/latest/sensirion_scd4x/struct.TemperatureOffset.html

// Enabled only on docs.rs (see `[package.metadata.docs.rs]`), where rustdoc
// runs on nightly; `doc_cfg` is what renders the "Available on crate feature"
// badges on feature-gated items.
#![cfg_attr(docsrs, feature(doc_cfg))]
#![doc = include_str!("../README.md")]
#![deny(unsafe_code, missing_docs)]
#![cfg_attr(not(test), no_std)]

use core::fmt;
use core::time::Duration;

pub mod blocking;

#[cfg(feature = "embedded-hal-async")]
#[cfg_attr(docsrs, doc(cfg(feature = "embedded-hal-async")))]
pub mod asynchronous;

mod command;

use embedded_hal::i2c::SevenBitAddress;
#[cfg(feature = "measurements")]
use measurements::{Humidity, Pressure, Temperature};

/// Errors returned by the driver.
pub use sensirion_core::Error;

/// The sensor's I2C address. The SCD4x has no address pin, so this is the only
/// address the sensor answers on; use
/// [`new_with_address`](blocking::Scd4x::new_with_address) for a bus that
/// translates it.
pub const I2C_ADDRESS: SevenBitAddress = 0x62;

/// How long the sensor takes to reach the idle state after power-up, at
/// VDD ≥ 2.25 V (datasheet table 7).
///
/// Nothing in the driver waits this out — it cannot know when the supply came
/// up — so allow for it before the first command.
pub const POWER_UP_TIME: Duration = Duration::from_millis(30);

mod sealed {
    pub trait Sealed {}
    impl Sealed for super::Scd40 {}
    impl Sealed for super::Scd41 {}
    impl Sealed for super::Scd43 {}
    impl Sealed for super::Idle {}
    impl Sealed for super::Periodic {}
    impl Sealed for super::LowPowerPeriodic {}
    impl Sealed for super::Sleep {}
    impl Sealed for super::SingleShot {}
    impl Sealed for super::SingleShotRhtOnly {}
}

/// Which sensor of the SCD4x family the driver talks to, tracked in the type
/// system.
///
/// Implemented only by [`Scd40`], [`Scd41`] and [`Scd43`]. All three share
/// one command set apart from the single shot measurement mode of datasheet
/// section 3.11, which the SCD40 does not have; see
/// [`SingleShotVariant`].
pub trait DeviceVariant: sealed::Sealed + Copy + fmt::Debug {
    /// The runtime tag for this variant.
    const VARIANT: Variant;

    /// Whether this variant implements the single shot measurement mode of
    /// datasheet section 3.11, and with it `power_down` and `wake_up`.
    ///
    /// Equivalent to implementing [`SingleShotVariant`], as a value rather
    /// than a bound, so that code generic over every variant — the recovery
    /// sequence in [`recover`](blocking::Scd4x::recover), which has to know
    /// whether the sensor can be asleep — can branch on it.
    const HAS_SINGLE_SHOT_MODE: bool;
}

/// Variants that implement the datasheet's single shot measurement mode
/// (section 3.11): the SCD41 and the SCD43, but not the SCD40.
///
/// Besides the two single shot commands this gates everything else that
/// section covers — [`power_down`](blocking::Scd4x::power_down),
/// [`wake_up`](blocking::Scd4x::wake_up) and the ASC initial and standard
/// period parameters — so an SCD40 driver cannot send a command it would not
/// understand:
///
/// ```compile_fail
/// # use sensirion_scd4x::{blocking::Scd40Driver};
/// # use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
/// let mut sensor = Scd40Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
/// sensor.measure_singleshot(); // error: SCD41 and SCD43 only
/// ```
pub trait SingleShotVariant: DeviceVariant {}

/// Runtime counterpart of [`DeviceVariant`], as reported by
/// [`sensor_variant`](blocking::Scd4x::sensor_variant).
///
/// Marked `#[non_exhaustive]` so another sensor of the family can be added
/// without a breaking change: [`DeviceVariant`] is sealed, so gaining a marker
/// type is additive, but matching this enum exhaustively would not be.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum Variant {
    /// The SCD40: base accuracy, specified for 400–2'000 ppm.
    Scd40,

    /// The SCD41: improved accuracy, specified for 400–5'000 ppm, with
    /// single shot operation.
    Scd41,

    /// The SCD42, which Sensirion's reference driver gives an identifier but
    /// no public datasheet.
    ///
    /// Reported if a sensor answers with it, so that
    /// [`sensor_variant`](blocking::Scd4x::sensor_variant) does not call a
    /// part Sensirion names "unknown". There is no marker type and so no
    /// typestate driver for it: with no datasheet there is no way to know
    /// which commands it implements, and guessing that it behaves like an
    /// SCD41 is exactly the kind of assumption this crate exists to avoid.
    /// Drive one as whichever variant its documentation matches.
    Scd42,

    /// The SCD43: high accuracy, specified for 400–5'000 ppm, with single
    /// shot operation.
    Scd43,
}

/// The SCD40: base accuracy, and no single shot measurement mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scd40;

/// The SCD41: improved accuracy, with single shot measurement mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scd41;

/// The SCD43: high accuracy, with single shot measurement mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scd43;

impl DeviceVariant for Scd40 {
    const VARIANT: Variant = Variant::Scd40;
    const HAS_SINGLE_SHOT_MODE: bool = false;
}

impl DeviceVariant for Scd41 {
    const VARIANT: Variant = Variant::Scd41;
    const HAS_SINGLE_SHOT_MODE: bool = true;
}

impl DeviceVariant for Scd43 {
    const VARIANT: Variant = Variant::Scd43;
    const HAS_SINGLE_SHOT_MODE: bool = true;
}

impl SingleShotVariant for Scd41 {}
impl SingleShotVariant for Scd43 {}

/// Operating mode of the sensor, tracked in the type system.
///
/// Implemented only by [`Idle`], [`Periodic`], [`LowPowerPeriodic`],
/// [`SingleShot`], [`SingleShotRhtOnly`] and [`Sleep`]. The datasheet
/// restricts which commands may be issued in each, and the driver turns that
/// into a compile-time restriction rather than a runtime one.
pub trait Mode: sealed::Sealed {
    /// The mode's name, for the driver's [`Debug`](core::fmt::Debug) output.
    const NAME: &'static str;
}

/// The two periodic measurement modes, which accept the same commands and
/// differ only in how often the sensor produces a result.
///
/// Implemented only by [`Periodic`] and [`LowPowerPeriodic`].
pub trait PeriodicMode: Mode {
    /// How often the sensor updates its output in this mode.
    const SIGNAL_UPDATE_INTERVAL: Duration;
}

/// The two modes a triggered single shot measurement can be waiting in,
/// which accept the same commands and differ only in how long the
/// measurement takes.
///
/// Implemented only by [`SingleShot`] and [`SingleShotRhtOnly`].
pub trait SingleShotMode: Mode {
    /// How long the sensor needs to finish the measurement that has been
    /// triggered.
    const MEASUREMENT_DURATION: Duration;
}

/// Every mode in which the sensor answers commands at all, i.e. all but
/// [`Sleep`].
///
/// This is what the handful of commands the datasheet permits both in idle
/// and during a measurement are bounded on — ambient pressure and the data
/// ready status.
pub trait AwakeMode: Mode {}

impl AwakeMode for Idle {}
impl AwakeMode for Periodic {}
impl AwakeMode for LowPowerPeriodic {}
impl AwakeMode for SingleShot {}
impl AwakeMode for SingleShotRhtOnly {}

/// Idle: the sensor is not measuring and every configuration command is
/// available.
///
/// This is the state the sensor reaches after power-up, and the one the
/// datasheet requires for reading or writing settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Idle;

/// Periodic measurement mode, with a 5 s signal update interval.
///
/// The datasheet (section 3.6) allows only five commands while a periodic
/// measurement is running: read measurement, data ready status, stop, and
/// getting or setting the ambient pressure. Everything else requires
/// [`Idle`] and is rejected at compile time:
///
/// ```compile_fail
/// # use sensirion_scd4x::blocking::Scd41Driver;
/// # use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
/// let sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
/// let mut periodic = sensor
///     .periodic_measurement_start()
///     .map_err(|e| e.error)
///     .unwrap();
/// periodic.serial_number(); // error: idle-only
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Periodic;

/// Low power periodic measurement mode, with a signal update interval of
/// approximately 30 s.
///
/// Accepts exactly the same commands as [`Periodic`]; only the update
/// interval and the resulting current draw differ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LowPowerPeriodic;

/// A single shot CO2, temperature and humidity measurement has been
/// triggered and is not finished yet.
///
/// Reached with
/// [`singleshot_measurement_start`](blocking::Scd4x::singleshot_measurement_start),
/// which returns as soon as the command is on the bus instead of blocking for
/// the 5 s the measurement takes. That time is yours to spend: sleep the MCU,
/// service something else, or poll
/// [`data_ready`](blocking::Scd4x::data_ready). Then
/// [`singleshot_measurement_fetch`](blocking::Scd4x::singleshot_measurement_fetch)
/// reads the result and
/// [`singleshot_measurement_finish`](blocking::Scd4x::singleshot_measurement_finish)
/// returns the driver to [`Idle`].
///
/// Only the commands the datasheet permits alongside a measurement are
/// available here — the fetch, the data ready status and the ambient
/// pressure. Configuration is [`Idle`]-only as always, so it cannot be
/// changed out from under a measurement in flight.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SingleShot;

/// A single shot relative humidity and temperature measurement has been
/// triggered and is not finished yet.
///
/// As [`SingleShot`], but reached with
/// [`singleshot_rht_only_measurement_start`](blocking::Scd4x::singleshot_rht_only_measurement_start)
/// and finished after 50 ms rather than 5 s, because no CO2 measurement runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SingleShotRhtOnly;

/// Sleep: the sensor has been powered down and answers only
/// [`wake_up`](blocking::Scd4x::wake_up).
///
/// Reached with [`power_down`](blocking::Scd4x::power_down) on an SCD41 or
/// SCD43.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sleep;

impl Mode for Idle {
    const NAME: &'static str = "Idle";
}

impl Mode for Periodic {
    const NAME: &'static str = "Periodic";
}

impl Mode for LowPowerPeriodic {
    const NAME: &'static str = "LowPowerPeriodic";
}

impl Mode for SingleShot {
    const NAME: &'static str = "SingleShot";
}

impl Mode for SingleShotRhtOnly {
    const NAME: &'static str = "SingleShotRhtOnly";
}

impl Mode for Sleep {
    const NAME: &'static str = "Sleep";
}

impl PeriodicMode for Periodic {
    const SIGNAL_UPDATE_INTERVAL: Duration = Duration::from_secs(5);
}

impl PeriodicMode for LowPowerPeriodic {
    const SIGNAL_UPDATE_INTERVAL: Duration = Duration::from_secs(30);
}

impl SingleShotMode for SingleShot {
    const MEASUREMENT_DURATION: Duration = Duration::from_secs(5);
}

impl SingleShotMode for SingleShotRhtOnly {
    const MEASUREMENT_DURATION: Duration = Duration::from_millis(50);
}

/// A configuration value outside the range the datasheet specifies for it.
///
/// The sensor accepts an out-of-range setting without complaint and then
/// compensates against it, so nothing downstream would report the mistake;
/// the checked constructors on [`SensorAltitude`] and [`AmbientPressure`]
/// return this instead.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutOfRange {
    value: i64,
    min: i64,
    max: i64,
    unit: &'static str,
}

impl OutOfRange {
    const fn new(value: i64, min: i64, max: i64, unit: &'static str) -> Self {
        OutOfRange {
            value,
            min,
            max,
            unit,
        }
    }

    /// The value that was rejected, in [`unit`](Self::unit).
    pub const fn value(self) -> i64 {
        self.value
    }

    /// The smallest value the datasheet specifies, in [`unit`](Self::unit).
    pub const fn min(self) -> i64 {
        self.min
    }

    /// The largest value the datasheet specifies, in [`unit`](Self::unit).
    pub const fn max(self) -> i64 {
        self.max
    }

    /// The unit all three are given in.
    pub const fn unit(self) -> &'static str {
        self.unit
    }
}

impl fmt::Display for OutOfRange {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "{} {} is outside the specified range {} to {} {}",
            self.value, self.unit, self.min, self.max, self.unit
        )
    }
}

impl core::error::Error for OutOfRange {}

/// A failed mode transition. The driver is handed back, still in its
/// original mode, so the caller can retry, reset or release the bus.
pub struct ModeChangeError<E: embedded_hal::i2c::Error, S> {
    /// What went wrong on the bus.
    pub error: Error<E>,
    /// The driver, still in the mode it was in before the attempt.
    pub device: S,
}

impl<E: embedded_hal::i2c::Error, S> ModeChangeError<E, S> {
    /// Splits the error into the underlying error and the driver.
    pub fn into_parts(self) -> (Error<E>, S) {
        (self.error, self.device)
    }
}

impl<E: embedded_hal::i2c::Error, S> fmt::Debug for ModeChangeError<E, S> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("ModeChangeError")
            .field("error", &self.error)
            .finish_non_exhaustive()
    }
}

impl<E: embedded_hal::i2c::Error, S> fmt::Display for ModeChangeError<E, S> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "mode change failed: {}", self.error)
    }
}

impl<E: embedded_hal::i2c::Error, S> core::error::Error for ModeChangeError<E, S> {}

/// A measurement as the raw 16-bit sensor words, before conversion.
///
/// Use this on targets without a floating-point unit: the integer accessors
/// avoid `f64` entirely, and CO2 needs no conversion at all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawMeasurement {
    /// CO2 concentration in ppm, which the sensor reports directly with no
    /// conversion (`word[0]` in the datasheet).
    ///
    /// Zero after
    /// [`measure_singleshot_rht_only`](blocking::Scd4x::measure_singleshot_rht_only),
    /// which does not run the CO2 measurement.
    pub co2: u16,

    /// Raw temperature word (`word[1]` in the datasheet).
    pub temperature: u16,

    /// Raw relative humidity word (`word[2]` in the datasheet).
    pub humidity: u16,
}

impl RawMeasurement {
    /// CO2 concentration in ppm.
    ///
    /// The sensor's output range is 0–40'000 ppm; the specified accuracy
    /// range is narrower and depends on the [`Variant`].
    pub const fn co2_ppm(&self) -> u16 {
        self.co2
    }

    /// Temperature in thousandths of a degree Celsius.
    ///
    /// Uses Sensirion's integer approximation (dividing by 2¹⁶ instead of
    /// 2¹⁶ − 1), which is within 4 m°C of the exact formula and fits in
    /// `i32` arithmetic.
    pub const fn temperature_milli_celsius(&self) -> i32 {
        ((21875 * self.temperature as i32) >> 13) - 45000
    }

    /// Relative humidity in thousandths of a percent.
    ///
    /// Uses Sensirion's integer approximation (dividing by 2¹⁶ instead of
    /// 2¹⁶ − 1), which is within 3 m%RH of the exact formula and fits in
    /// `u32` arithmetic.
    pub const fn humidity_milli_percent(&self) -> u32 {
        (12500 * self.humidity as u32) >> 13
    }

    /// Parses a measurement from the 9-byte bus response (CO2 word, CRC,
    /// temperature word, CRC, humidity word, CRC).
    ///
    /// The CRCs are expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 9]) -> Self {
        RawMeasurement {
            co2: u16::from_be_bytes([buffer[0], buffer[1]]),
            temperature: u16::from_be_bytes([buffer[3], buffer[4]]),
            humidity: u16::from_be_bytes([buffer[6], buffer[7]]),
        }
    }
}

#[cfg(test)]
impl From<RawMeasurement> for Vec<u8> {
    fn from(value: RawMeasurement) -> Self {
        let mut bytes = word_with_crc(value.co2);
        bytes.extend(word_with_crc(value.temperature));
        bytes.extend(word_with_crc(value.humidity));
        bytes
    }
}

/// A measurement in physical units.
#[cfg(feature = "measurements")]
#[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measurement {
    /// CO2 concentration in ppm.
    ///
    /// Left as an integer: ppm is what the sensor reports and what the
    /// datasheet specifies accuracy in, and `measurements` has no
    /// concentration type to convert it into.
    pub co2: u16,

    /// The temperature reported by the sensor.
    pub temperature: Temperature,

    /// The relative humidity reported by the sensor.
    pub relative_humidity: Humidity,
}

#[cfg(feature = "measurements")]
impl From<RawMeasurement> for Measurement {
    fn from(raw: RawMeasurement) -> Self {
        Measurement {
            co2: raw.co2,
            temperature: Temperature::from_celsius(raw.temperature_milli_celsius() as f64 / 1000.0),
            relative_humidity: Humidity::from_percent(raw.humidity_milli_percent() as f64 / 1000.0),
        }
    }
}

/// The temperature offset the sensor subtracts from its RH/T output to
/// compensate for self-heating and the heat of nearby components.
///
/// The default is 4 °C, and the datasheet recommends values between 0 °C and
/// 20 °C. Determine it after integration, in thermal equilibrium under the
/// device's typical operating conditions, with the datasheet's equation (1):
///
/// ```text
/// offset_actual = T_scd4x - T_reference + offset_previous
/// ```
///
/// The offset lives in RAM until
/// [`persist_settings`](blocking::Scd4x::persist_settings) writes it to the
/// EEPROM. Values are stored as the sensor's own ticks, so the integer entry
/// points need no floating-point support.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct TemperatureOffset(u16);

impl TemperatureOffset {
    /// The factory default offset of 4 °C.
    pub const DEFAULT: Self = TemperatureOffset(1498);

    /// Wraps a raw offset word as stored by the sensor.
    pub const fn from_ticks(ticks: u16) -> Self {
        TemperatureOffset(ticks)
    }

    /// The raw offset word as stored by the sensor.
    pub const fn ticks(self) -> u16 {
        self.0
    }

    /// Builds an offset from thousandths of a degree Celsius, without
    /// floating point.
    ///
    /// The sensor stores the offset unsigned, so negative values clamp to
    /// zero and values above 175 °C clamp to the maximum.
    pub fn from_milli_celsius(milli_celsius: i32) -> Self {
        TemperatureOffset(offset_ticks(i64::from(milli_celsius)))
    }

    /// The offset in thousandths of a degree Celsius.
    ///
    /// Uses the same integer approximation as
    /// [`RawMeasurement::temperature_milli_celsius`].
    pub const fn as_milli_celsius(self) -> i32 {
        (21875 * self.0 as i32) >> 13
    }

    /// Builds an offset from a temperature difference, clamped to the
    /// sensor's range as [`from_milli_celsius`](Self::from_milli_celsius)
    /// does.
    ///
    /// `measurements` has no type for a temperature *difference*, so this
    /// takes degrees Celsius directly.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn from_celsius(celsius: f64) -> Self {
        TemperatureOffset(offset_ticks((celsius * 1000.0) as i64))
    }

    /// The offset in degrees Celsius.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn as_celsius(self) -> f64 {
        self.as_milli_celsius() as f64 / 1000.0
    }

    /// Parses the offset from the 3-byte bus response (word + CRC).
    ///
    /// The CRC is expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 3]) -> Self {
        TemperatureOffset(u16::from_be_bytes([buffer[0], buffer[1]]))
    }
}

impl Default for TemperatureOffset {
    fn default() -> Self {
        TemperatureOffset::DEFAULT
    }
}

/// The ambient pressure the sensor compensates its CO2 output against.
///
/// Setting this is strongly recommended for anything that sees significant
/// pressure changes, and it overrides the
/// [`sensor_altitude`](blocking::Scd4x::sensor_altitude) compensation. Unlike
/// most settings it may be written while a measurement is running, and it is
/// *not* stored in the EEPROM by
/// [`persist_settings`](blocking::Scd4x::persist_settings).
///
/// The sensor stores the pressure in hectopascals (Pa / 100), which is the
/// resolution of this type.
///
/// The datasheet specifies 700 to 1200 hPa, so the constructors reject
/// anything outside that with [`OutOfRange`] rather than let a mistyped
/// reading quietly skew every subsequent CO2 figure. Reading the setting back
/// off the sensor does not go through them, so a value some other software
/// wrote is reported as it stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct AmbientPressure(u16);

impl AmbientPressure {
    /// Standard atmospheric pressure, 1013 hPa, which is what the sensor
    /// assumes at its default altitude of 0 m.
    pub const STANDARD: Self = AmbientPressure(1013);

    /// The lowest pressure the datasheet specifies, 700 hPa.
    pub const MIN_HECTO_PASCALS: u16 = 700;

    /// The highest pressure the datasheet specifies, 1200 hPa.
    pub const MAX_HECTO_PASCALS: u16 = 1200;

    const fn checked(hecto_pascals: i64) -> Result<Self, OutOfRange> {
        if hecto_pascals < Self::MIN_HECTO_PASCALS as i64
            || hecto_pascals > Self::MAX_HECTO_PASCALS as i64
        {
            return Err(OutOfRange::new(
                hecto_pascals,
                Self::MIN_HECTO_PASCALS as i64,
                Self::MAX_HECTO_PASCALS as i64,
                "hPa",
            ));
        }
        Ok(AmbientPressure(hecto_pascals as u16))
    }

    /// Wraps a pressure in hectopascals, as the sensor stores it.
    ///
    /// # Errors
    ///
    /// [`OutOfRange`] outside the datasheet's 700 to 1200 hPa.
    pub const fn from_hecto_pascals(hecto_pascals: u16) -> Result<Self, OutOfRange> {
        Self::checked(hecto_pascals as i64)
    }

    /// The pressure in hectopascals, as the sensor stores it.
    pub const fn hecto_pascals(self) -> u16 {
        self.0
    }

    /// Builds a pressure from pascals, rounding to the nearest hectopascal
    /// the sensor can store.
    ///
    /// # Errors
    ///
    /// [`OutOfRange`] outside the datasheet's 70'000 to 120'000 Pa, reported
    /// in the hectopascals the sensor stores.
    pub const fn from_pascals(pascals: u32) -> Result<Self, OutOfRange> {
        // In i64, so that rounding up from a pressure near `u32::MAX` cannot
        // overflow before it is checked.
        Self::checked((pascals as i64 + 50) / 100)
    }

    /// The pressure in pascals.
    pub const fn as_pascals(self) -> u32 {
        self.0 as u32 * 100
    }

    /// Builds a pressure from a [`Pressure`], rounding as
    /// [`from_pascals`](Self::from_pascals) does.
    ///
    /// # Errors
    ///
    /// [`OutOfRange`] outside the datasheet's 700 to 1200 hPa.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn new(pressure: Pressure) -> Result<Self, OutOfRange> {
        let hecto_pascals = pressure.as_hectopascals();
        // `as` saturates rather than wrapping, so anything this far out — a
        // NaN included, which compares false against both bounds — is
        // reported at the end of the range it failed, not at whatever the
        // cast happened to produce.
        if !(i32::MIN as f64..=i32::MAX as f64).contains(&hecto_pascals) {
            let reported = if hecto_pascals > 0.0 {
                i64::from(i32::MAX)
            } else {
                i64::from(i32::MIN)
            };
            return Err(OutOfRange::new(
                reported,
                Self::MIN_HECTO_PASCALS as i64,
                Self::MAX_HECTO_PASCALS as i64,
                "hPa",
            ));
        }
        Self::checked((hecto_pascals + 0.5) as i64)
    }

    /// The pressure as a [`Pressure`].
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn as_pressure(self) -> Pressure {
        Pressure::from_hectopascals(f64::from(self.0))
    }

    /// Parses the pressure from the 3-byte bus response (word + CRC).
    ///
    /// The CRC is expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 3]) -> Self {
        AmbientPressure(u16::from_be_bytes([buffer[0], buffer[1]]))
    }
}

impl Default for AmbientPressure {
    fn default() -> Self {
        AmbientPressure::STANDARD
    }
}

/// The sensor's altitude above sea level, which it uses to compensate its
/// CO2 output when no [`AmbientPressure`] has been set.
///
/// The datasheet specifies 0 to 3'000 m and defaults to 0. It is typically
/// set once, at installation, and needs
/// [`persist_settings`](blocking::Scd4x::persist_settings) to survive a power
/// cycle. Anything written with
/// [`set_ambient_pressure`](blocking::Scd4x::set_ambient_pressure) overrides
/// it.
///
/// As with [`AmbientPressure`], the sensor accepts an out-of-range altitude
/// silently, so [`from_metres`](Self::from_metres) checks the range; reading
/// the setting back does not.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct SensorAltitude(u16);

impl SensorAltitude {
    /// The factory default, sea level.
    pub const DEFAULT: Self = SensorAltitude(0);

    /// The highest altitude the datasheet specifies, 3'000 m.
    pub const MAX_METRES: u16 = 3_000;

    /// Wraps an altitude in metres above sea level.
    ///
    /// # Errors
    ///
    /// [`OutOfRange`] above the datasheet's 3'000 m.
    pub const fn from_metres(metres: u16) -> Result<Self, OutOfRange> {
        if metres > Self::MAX_METRES {
            return Err(OutOfRange::new(
                metres as i64,
                0,
                Self::MAX_METRES as i64,
                "m",
            ));
        }
        Ok(SensorAltitude(metres))
    }

    /// The altitude in metres above sea level.
    pub const fn metres(self) -> u16 {
        self.0
    }

    /// Parses the altitude from the 3-byte bus response (word + CRC),
    /// without checking the range, because what the sensor reports is what
    /// it will compensate against whether or not the datasheet specifies it.
    ///
    /// The CRC is expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 3]) -> Self {
        SensorAltitude(u16::from_be_bytes([buffer[0], buffer[1]]))
    }
}

impl Default for SensorAltitude {
    fn default() -> Self {
        SensorAltitude::DEFAULT
    }
}

/// Result of the end-of-line self test.
///
/// The datasheet gives a verdict and nothing more: a zero word means no
/// malfunction was detected, and anything else means one was. The raw word is
/// kept because Sensirion documents no meaning for its bits, so a nonzero
/// value is worth reporting rather than discarding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SelfTest(u16);

impl SelfTest {
    /// Whether the sensor detected no malfunction.
    pub const fn passed(self) -> bool {
        self.0 == 0
    }

    /// The raw status word. Zero when the test passed; otherwise a value
    /// whose bits the datasheet does not define.
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Parses the result from the 3-byte bus response (word + CRC).
    ///
    /// The CRC is expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 3]) -> Self {
        SelfTest(u16::from_be_bytes([buffer[0], buffer[1]]))
    }
}

impl fmt::Display for SelfTest {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.passed() {
            f.write_str("no malfunction detected")
        } else {
            write!(f, "malfunction detected (status {:#06x})", self.0)
        }
    }
}

/// Which sensor of the family answered
/// [`sensor_variant`](blocking::Scd4x::sensor_variant).
///
/// Only bits 15 to 12 of the response identify the sensor; the datasheet
/// leaves the rest unspecified and warns that they differ between parts. The
/// raw word is therefore kept, and [`variant`](Self::variant) returns `None`
/// rather than guessing when the sensor is one this crate does not know.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SensorVariant(u16);

impl SensorVariant {
    /// The sensor this is, or `None` for an unrecognized identifier.
    pub const fn variant(self) -> Option<Variant> {
        match self.0 >> 12 {
            0b0000 => Some(Variant::Scd40),
            0b0001 => Some(Variant::Scd41),
            0b0010 => Some(Variant::Scd42),
            0b0101 => Some(Variant::Scd43),
            _ => None,
        }
    }

    /// The raw response word, including the bits the datasheet leaves
    /// unspecified.
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Parses the identifier from the 3-byte bus response (word + CRC).
    ///
    /// The CRC is expected to have been validated already.
    pub(crate) fn from_words(buffer: &[u8; 3]) -> Self {
        SensorVariant(u16::from_be_bytes([buffer[0], buffer[1]]))
    }
}

impl fmt::Display for SensorVariant {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.variant() {
            Some(variant) => write!(f, "{variant:?}"),
            None => write!(f, "unknown SCD4x variant ({:#06x})", self.0),
        }
    }
}

/// Converts a command's execution time to whole microseconds for
/// [`DelayNs`](embedded_hal::delay::DelayNs), rounding up so the sensor is
/// never polled early and saturating instead of wrapping.
///
/// `sensirion-core` does this itself for every command it sends; the driver
/// needs its own copy for the two places it has to drive the bus directly,
/// `wake_up` and the recovery sequence, where a command's result is
/// deliberately ignored and so core's "wait only if the write succeeded"
/// cannot be used.
pub(crate) fn wait_micros(duration: Duration) -> u32 {
    u32::try_from(duration.as_nanos().div_ceil(1_000)).unwrap_or(u32::MAX)
}

/// The bits of the data ready status word that carry the answer; the rest are
/// not part of it (datasheet section 3.9.2).
const DATA_READY_BITS: u16 = 0x07ff;

/// The value the sensor returns from a forced recalibration it could not
/// perform, because it had not been measuring beforehand.
const FRC_FAILED: u16 = 0xffff;

/// The offset Sensirion biases the forced-recalibration correction by, so
/// that a negative correction fits in an unsigned word.
const FRC_CORRECTION_OFFSET: u16 = 0x8000;

/// Scales thousandths of a degree Celsius to the sensor's temperature-offset
/// ticks, rounding to the nearest tick and clamping to the unsigned range the
/// sensor stores.
///
/// Divides by 2¹⁶, matching [`TemperatureOffset::as_milli_celsius`] and
/// Sensirion's own integer arithmetic, so the two are inverses of each other
/// up to the tick resolution. One tick is 175 °C / 2¹⁶ ≈ 2.67 m°C, so a
/// round trip through the sensor's representation is only ever accurate to
/// within about half of that — the datasheet's own examples (5.4 °C as
/// 0x07e6, 0x0912 as 6.2 °C) are both a fraction of a tick off.
fn offset_ticks(milli_celsius: i64) -> u16 {
    if milli_celsius <= 0 {
        return 0;
    }
    let ticks = (milli_celsius * 65_536 + 87_500) / 175_000;
    ticks.min(i64::from(u16::MAX)) as u16
}

/// A word followed by its CRC, as sent on the bus (test helper).
#[cfg(test)]
pub(crate) fn word_with_crc(word: u16) -> Vec<u8> {
    let bytes = word.to_be_bytes();
    vec![bytes[0], bytes[1], sensirion_i2c::crc8::calculate(&bytes)]
}

#[cfg(test)]
mod tests {
    use super::*;
    use ctor::ctor;
    use env_logger::{Builder, Env};

    #[ctor(unsafe)]
    fn init_logger() {
        let _ = Builder::from_env(Env::default()).try_init();
    }

    #[test]
    fn test_raw_measurement_matches_the_datasheet_example() {
        // Datasheet table 11: 0x01f4 / 0x6667 / 0x5eb9 is 500 ppm, 25 °C,
        // 37 %RH.
        let raw =
            RawMeasurement::from_words(&[0x01, 0xf4, 0x33, 0x66, 0x67, 0xa2, 0x5e, 0xb9, 0x3c]);
        assert_eq!(
            raw,
            RawMeasurement {
                co2: 500,
                temperature: 0x6667,
                humidity: 0x5eb9,
            }
        );
        assert_eq!(raw.co2_ppm(), 500);
        // Within a millidegree / millipercent of the datasheet's figures.
        assert_eq!(raw.temperature_milli_celsius(), 25_001);
        assert_eq!(raw.humidity_milli_percent(), 37_001);
    }

    #[test]
    fn test_raw_measurement_range_ends() {
        let low = RawMeasurement {
            co2: 0,
            temperature: 0,
            humidity: 0,
        };
        assert_eq!(low.temperature_milli_celsius(), -45_000);
        assert_eq!(low.humidity_milli_percent(), 0);

        let high = RawMeasurement {
            co2: 40_000,
            temperature: u16::MAX,
            humidity: u16::MAX,
        };
        // -45 + 175 = 130 °C and 100 %RH, up to the integer approximation.
        assert_eq!(high.temperature_milli_celsius(), 129_997);
        assert_eq!(high.humidity_milli_percent(), 99_998);
    }

    #[cfg(feature = "measurements")]
    #[test]
    fn test_measurement_from_raw() {
        let measurement = Measurement::from(RawMeasurement {
            co2: 500,
            temperature: 0x6667,
            humidity: 0x5eb9,
        });
        assert_eq!(measurement.co2, 500);
        assert!((measurement.temperature.as_celsius() - 25.0).abs() < 0.01);
        assert!((measurement.relative_humidity.as_percent() - 37.0).abs() < 0.01);
    }

    #[test]
    fn test_temperature_offset_matches_the_datasheet_examples() {
        // Datasheet table 13: an offset of 5.4 °C is written as 0x07e6.
        assert_eq!(TemperatureOffset::from_milli_celsius(5_400).ticks(), 0x07e6);
        // Table 14: 0x0912 reads back as 6.2 °C.
        let read = TemperatureOffset::from_words(&[0x09, 0x12, 0x63]);
        assert_eq!(read.ticks(), 0x0912);
        assert_eq!(read.as_milli_celsius(), 6_200);
    }

    #[test]
    fn test_temperature_offset_default_is_four_celsius() {
        // The datasheet's default is 4 °C; the tick value must agree.
        assert_eq!(
            TemperatureOffset::DEFAULT,
            TemperatureOffset::from_milli_celsius(4_000)
        );
        assert_eq!(TemperatureOffset::default(), TemperatureOffset::DEFAULT);
        assert_eq!(TemperatureOffset::DEFAULT.as_milli_celsius(), 4_000);
    }

    #[test]
    fn test_temperature_offset_clamps() {
        // The sensor stores the offset unsigned, so a negative offset is not
        // representable.
        assert_eq!(TemperatureOffset::from_milli_celsius(-1).ticks(), 0);
        assert_eq!(TemperatureOffset::from_milli_celsius(-50_000).ticks(), 0);
        assert_eq!(TemperatureOffset::from_milli_celsius(0).ticks(), 0);
        assert_eq!(
            TemperatureOffset::from_milli_celsius(175_000).ticks(),
            u16::MAX
        );
        assert_eq!(
            TemperatureOffset::from_milli_celsius(i32::MAX).ticks(),
            u16::MAX
        );
    }

    #[test]
    fn test_temperature_offset_round_trips_within_one_tick() {
        // One tick is 175 °C / 2^16 ≈ 2.67 m°C, so this is as exact as the
        // sensor's representation gets. The point is that encoding and
        // decoding use the same divisor and so do not drift further apart
        // than that.
        for milli_celsius in [0, 1, 2_670, 4_000, 5_400, 6_200, 20_000, 174_999] {
            let round_tripped =
                TemperatureOffset::from_milli_celsius(milli_celsius).as_milli_celsius();
            assert!(
                (round_tripped - milli_celsius).abs() <= 3,
                "{milli_celsius} m°C came back as {round_tripped} m°C"
            );
        }
    }

    #[cfg(feature = "measurements")]
    #[test]
    fn test_temperature_offset_float_and_integer_agree() {
        for celsius in [0.0, 4.0, 5.4, 10.0, 20.0, 175.0] {
            let float = TemperatureOffset::from_celsius(celsius);
            let integer = TemperatureOffset::from_milli_celsius((celsius * 1000.0) as i32);
            assert!(
                float.ticks().abs_diff(integer.ticks()) <= 1,
                "{celsius} °C: {} vs {}",
                float.ticks(),
                integer.ticks()
            );
            assert!((float.as_celsius() - celsius).abs() < 0.01, "{celsius} °C");
        }
    }

    #[test]
    fn test_ambient_pressure_matches_the_datasheet_example() {
        // Datasheet tables 17 and 18: 98'700 Pa is 0x03db.
        assert_eq!(
            AmbientPressure::from_pascals(98_700)
                .unwrap()
                .hecto_pascals(),
            0x03db
        );
        let read = AmbientPressure::from_words(&[0x03, 0xdb, 0x42]);
        assert_eq!(read.as_pascals(), 98_700);
    }

    #[test]
    fn test_ambient_pressure_rounds() {
        // 70'049 Pa rounds down to 700 hPa, 70'050 Pa up to 701 hPa.
        assert_eq!(
            AmbientPressure::from_pascals(70_049)
                .unwrap()
                .hecto_pascals(),
            700
        );
        assert_eq!(
            AmbientPressure::from_pascals(70_050)
                .unwrap()
                .hecto_pascals(),
            701
        );
        assert_eq!(AmbientPressure::STANDARD.as_pascals(), 101_300);
        assert_eq!(AmbientPressure::default(), AmbientPressure::STANDARD);
    }

    #[test]
    fn test_ambient_pressure_rejects_values_the_datasheet_does_not_specify() {
        // The datasheet's range is 700 to 1200 hPa, inclusive at both ends.
        assert!(AmbientPressure::from_hecto_pascals(700).is_ok());
        assert!(AmbientPressure::from_hecto_pascals(1200).is_ok());

        let error = AmbientPressure::from_hecto_pascals(699).unwrap_err();
        assert_eq!(error.value(), 699);
        assert_eq!(error.min(), 700);
        assert_eq!(error.max(), 1200);
        assert_eq!(error.unit(), "hPa");
        assert_eq!(
            error.to_string(),
            "699 hPa is outside the specified range 700 to 1200 hPa"
        );

        assert!(AmbientPressure::from_hecto_pascals(1201).is_err());
        assert!(AmbientPressure::from_hecto_pascals(0).is_err());
        assert!(AmbientPressure::from_hecto_pascals(u16::MAX).is_err());
        assert!(AmbientPressure::from_pascals(0).is_err());
        // Would have overflowed a rounding step done in `u32`.
        assert!(AmbientPressure::from_pascals(u32::MAX).is_err());
    }

    #[test]
    fn test_ambient_pressure_read_back_is_not_range_checked() {
        // Whatever the sensor reports is what it compensates against, in or
        // out of the specified range.
        assert_eq!(
            AmbientPressure::from_words(&[0x00, 0x00, 0x81]).hecto_pascals(),
            0
        );
        assert_eq!(
            AmbientPressure::from_words(&[0xff, 0xff, 0xac]).hecto_pascals(),
            u16::MAX
        );
    }

    #[cfg(feature = "measurements")]
    #[test]
    fn test_ambient_pressure_from_measurements() {
        assert_eq!(
            AmbientPressure::new(Pressure::from_pascals(98_700.0)).unwrap(),
            AmbientPressure::from_pascals(98_700).unwrap()
        );
        assert_eq!(
            AmbientPressure::STANDARD.as_pressure().as_hectopascals(),
            1013.0
        );
        // Out of range in both directions, and past what the cast to an
        // integer could represent at all.
        assert!(AmbientPressure::new(Pressure::from_pascals(-1.0)).is_err());
        assert!(AmbientPressure::new(Pressure::from_bars(1000.0)).is_err());
        assert!(AmbientPressure::new(Pressure::from_bars(f64::MAX)).is_err());
        assert!(AmbientPressure::new(Pressure::from_bars(f64::NAN)).is_err());
    }

    #[test]
    fn test_sensor_altitude() {
        assert_eq!(SensorAltitude::default(), SensorAltitude::DEFAULT);
        assert_eq!(SensorAltitude::DEFAULT.metres(), 0);
        assert_eq!(SensorAltitude::from_metres(1_500).unwrap().metres(), 1_500);
        // The datasheet's range is 0 to 3'000 m, inclusive.
        assert!(SensorAltitude::from_metres(3_000).is_ok());

        let error = SensorAltitude::from_metres(3_001).unwrap_err();
        assert_eq!(
            error.to_string(),
            "3001 m is outside the specified range 0 to 3000 m"
        );
        assert!(SensorAltitude::from_metres(u16::MAX).is_err());

        // As with the pressure, a read-back is reported as it stands.
        assert_eq!(
            SensorAltitude::from_words(&[0xff, 0xff, 0xac]).metres(),
            u16::MAX
        );
    }

    #[test]
    fn test_self_test() {
        // Datasheet table 28: a zero word means no malfunction.
        let passed = SelfTest::from_words(&[0x00, 0x00, 0x81]);
        assert!(passed.passed());
        assert_eq!(passed.raw(), 0);
        assert_eq!(passed.to_string(), "no malfunction detected");

        let failed = SelfTest::from_words(&[0x01, 0x23, 0x00]);
        assert!(!failed.passed());
        assert_eq!(failed.raw(), 0x0123);
        assert_eq!(failed.to_string(), "malfunction detected (status 0x0123)");
    }

    #[test]
    fn test_sensor_variant_matches_the_datasheet_examples() {
        // Datasheet table 31. The low 12 bits differ between parts and must
        // not affect the answer.
        for (word, expected) in [
            (0x0440u16, Some(Variant::Scd40)),
            (0x1440, Some(Variant::Scd41)),
            (0x5441, Some(Variant::Scd43)),
            (0x0000, Some(Variant::Scd40)),
            (0x1fff, Some(Variant::Scd41)),
            (0x5000, Some(Variant::Scd43)),
            // Sensirion's reference driver defines this one; the datasheet
            // does not describe the part.
            (0x2000, Some(Variant::Scd42)),
            (0x2fff, Some(Variant::Scd42)),
            // Identifiers nothing defines.
            (0x3000, None),
            (0xf000, None),
        ] {
            let bytes = word.to_be_bytes();
            let variant = SensorVariant::from_words(&[bytes[0], bytes[1], 0]);
            assert_eq!(variant.variant(), expected, "{word:#06x}");
            assert_eq!(variant.raw(), word);
        }
    }

    #[test]
    fn test_sensor_variant_display() {
        assert_eq!(
            SensorVariant::from_words(&[0x14, 0x40, 0x51]).to_string(),
            "Scd41"
        );
        assert_eq!(
            SensorVariant::from_words(&[0xf0, 0x00, 0x00]).to_string(),
            "unknown SCD4x variant (0xf000)"
        );
    }

    #[test]
    fn test_signal_update_intervals_match_datasheet() {
        assert_eq!(Periodic::SIGNAL_UPDATE_INTERVAL, Duration::from_secs(5));
        assert_eq!(
            LowPowerPeriodic::SIGNAL_UPDATE_INTERVAL,
            Duration::from_secs(30)
        );
    }
}

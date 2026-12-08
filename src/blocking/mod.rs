//! Blocking driver, over any `embedded-hal` I2C bus and delay provider.
//!
//! [`crate::asynchronous`] is the same API with `.await`; the two are kept
//! deliberately identical so a project can switch without relearning it.
//!
//! ```rust,no_run
//! use embedded_hal::delay::DelayNs;
//! use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
//! use sensirion_scd4x::{blocking::Scd41Driver, PeriodicMode, Periodic, TemperatureOffset};
//!
//! // Replace these two with your platform's I2C bus and delay provider;
//! // nothing below changes. `Scd40Driver` drives an SCD40, `Scd43Driver` an
//! // SCD43.
//! let mut sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
//!
//! println!("serial number: {:#014x}", sensor.serial_number().unwrap());
//!
//! // Settings have to be written while the sensor is idle, which is where it
//! // starts. The offset compensates self-heating inside your enclosure, so
//! // measure it in place rather than trusting the 4 °C default.
//! sensor
//!     .set_temperature_offset(TemperatureOffset::from_milli_celsius(6_200))
//!     .unwrap();
//!
//! // Without this the offset is forgotten on the next power cycle.
//! sensor.persist_settings().unwrap();
//!
//! // Starting a measurement consumes the idle driver and hands back one that
//! // only exposes the commands the datasheet allows while measuring.
//! let mut sensor = sensor.periodic_measurement_start().unwrap();
//!
//! let mut timer = NoopDelay::new();
//! for _ in 0..3 {
//!     // The sensor NACKs a read with nothing new to give, so wait out the
//!     // update interval — 5 s here, 30 s in low power mode.
//!     timer.delay_ms(Periodic::SIGNAL_UPDATE_INTERVAL.as_millis() as u32);
//!
//!     let measurement = sensor.periodic_measurement_fetch().unwrap();
//!     println!(
//!         "{} ppm, {:.1} °C, {:.1} %RH",
//!         measurement.co2,
//!         measurement.temperature.as_celsius(),
//!         measurement.relative_humidity.as_percent(),
//!     );
//! }
//!
//! // Back to idle, which is the only place the configuration commands live.
//! let sensor = sensor.periodic_measurement_stop().unwrap();
//! let (_i2c, _delay) = sensor.release();
//! ```
//!
//! See `examples/blocking.rs` for the same sequence as a program that runs.

use core::{fmt, marker::PhantomData};
use embedded_hal::i2c::SevenBitAddress;
use sensirion_core::{blocking::SensirionI2c, Error, SensirionCommand};

use crate::{
    command::Command, is_nack, AmbientPressure, AwakeMode, DeviceVariant, Idle, LowPowerPeriodic,
    Mode, ModeChangeError, Periodic, PeriodicMode, RawMeasurement, Scd40, Scd41, Scd43, SelfTest,
    SensorVariant, SingleShotVariant, Sleep, TemperatureOffset, DATA_READY_BITS,
    FRC_CORRECTION_OFFSET, FRC_FAILED, I2C_ADDRESS, WAKE_UP_TIME_US,
};

#[cfg(feature = "measurements")]
use crate::Measurement;

/// A blocking driver for the SCD4x.
///
/// Two type parameters carry what the datasheet treats as compile-time facts.
/// `V` is the sensor being driven — [`Scd41`] (the default), [`Scd40`] or
/// [`Scd43`] — and gates the single shot commands the SCD40 does not have.
/// `M` is the sensor's operating mode, which decides what may be sent at all:
/// a driver starts in [`Idle`], and
/// [`periodic_measurement_start`](Self::periodic_measurement_start) and its
/// siblings consume it and hand back one in the new mode.
///
/// ```rust,no_run
/// # use sensirion_scd4x::{blocking::Scd4x, Scd40};
/// # use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
/// let scd40: Scd4x<_, _, Scd40> = Scd4x::new(i2c::Mock::new(&[]), NoopDelay::new());
/// let (_i2c, _delay) = scd40.release();
/// ```
pub struct Scd4x<I2C, D, V = Scd41, M = Idle> {
    i2c: I2C,
    address: SevenBitAddress,
    delay: D,
    variant: PhantomData<V>,
    mode: PhantomData<M>,
}

impl<I2C, D, V, M> SensirionI2c<I2C, D> for Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: DeviceVariant,
    M: Mode,
{
    fn i2c(&mut self) -> &mut I2C {
        &mut self.i2c
    }

    fn address(&self) -> SevenBitAddress {
        self.address
    }

    fn delay(&mut self) -> &mut D {
        &mut self.delay
    }
}

/// A blocking driver for an idle SCD40.
///
/// Spelling the variant out as a type lets `new` infer it:
/// `Scd40Driver::new(i2c, delay)`. The `V = Scd41` default on [`Scd4x`] only
/// applies in type position, not to inference.
pub type Scd40Driver<I2C, D> = Scd4x<I2C, D, Scd40, Idle>;

/// Blocking driver for an idle SCD41, the shape [`Scd4x`] defaults to.
pub type Scd41Driver<I2C, D> = Scd4x<I2C, D, Scd41, Idle>;

/// Blocking driver for an idle SCD43.
pub type Scd43Driver<I2C, D> = Scd4x<I2C, D, Scd43, Idle>;

impl<I2C, D, V: DeviceVariant, M: Mode> fmt::Debug for Scd4x<I2C, D, V, M> {
    /// Reports the address, the variant and the mode. The bus and delay
    /// providers are left out deliberately, so that printing a driver does
    /// not require `I2C: Debug`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Scd4x")
            .field("address", &self.address)
            .field("variant", &V::VARIANT)
            .field("mode", &M::NAME)
            .finish_non_exhaustive()
    }
}

impl<I2C, D, V, M> Scd4x<I2C, D, V, M> {
    /// Releases the I2C bus and delay provider.
    pub fn release(self) -> (I2C, D) {
        (self.i2c, self.delay)
    }

    /// Reinterprets the driver as talking to a different sensor in the
    /// family, keeping the bus, the address, the delay provider and the mode.
    ///
    /// Useful for a board that can be populated with either sensor: read
    /// [`sensor_variant`](Self::sensor_variant) and convert accordingly.
    pub fn into_variant<W: DeviceVariant>(self) -> Scd4x<I2C, D, W, M> {
        self.convert()
    }

    /// Rebuilds the driver with different type parameters, moving the bus,
    /// the address and the delay provider across.
    fn convert<W, N>(self) -> Scd4x<I2C, D, W, N> {
        Scd4x {
            i2c: self.i2c,
            address: self.address,
            delay: self.delay,
            variant: PhantomData,
            mode: PhantomData,
        }
    }
}

impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: DeviceVariant,
    M: Mode,
{
    /// Sends `command` and, if it succeeds, moves the driver to mode `N`.
    #[allow(clippy::type_complexity)]
    fn transition<N: Mode>(
        mut self,
        command: Command,
    ) -> Result<Scd4x<I2C, D, V, N>, ModeChangeError<I2C::Error, Self>> {
        match self.write_command(command) {
            Ok(()) => Ok(self.convert()),
            Err(error) => Err(ModeChangeError {
                error,
                device: self,
            }),
        }
    }

    /// Sends `command`, waits its execution time and reads a single word,
    /// returning it with its CRC already checked.
    fn read_word(&mut self, command: Command) -> Result<[u8; 3], Error<I2C::Error>> {
        let mut buffer = [0u8; 3];
        self.read_command(command, &mut buffer)?;
        Ok(buffer)
    }

    /// Reads the sensor's CO2, temperature and humidity output.
    fn read_raw_measurement(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        let mut buffer = [0u8; 9];
        self.read_command(Command::ReadMeasurement, &mut buffer)?;
        Ok(RawMeasurement::from_words(&buffer))
    }
}

/// Commands the datasheet permits both in idle and while a measurement is
/// running.
impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: DeviceVariant,
    M: AwakeMode,
{
    /// Whether a measurement is ready to be read out.
    ///
    /// An alternative to letting a fetch NACK: poll this to synchronise with
    /// the sensor's own measurement interval. It also covers a single shot
    /// measurement, though
    /// [`measure_singleshot`](Self::measure_singleshot) already waits for
    /// one to finish.
    pub fn data_ready(&mut self) -> Result<bool, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetDataReadyStatus)?;
        // Only the low 11 bits of the word carry the answer; the rest are
        // not part of it (datasheet section 3.9.2).
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]) & DATA_READY_BITS != 0)
    }

    /// Read the ambient pressure the sensor compensates its CO2 output
    /// against.
    pub fn ambient_pressure(&mut self) -> Result<AmbientPressure, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAmbientPressure)?;
        Ok(AmbientPressure::from_words(&buffer))
    }

    /// Set the ambient pressure the sensor compensates its CO2 output
    /// against, overriding any
    /// [`sensor_altitude`](Self::sensor_altitude) compensation.
    ///
    /// Unlike the other settings this one may be written while a measurement
    /// is running, which is the point of it: feed a barometer's reading in as
    /// the weather changes. It is *not* saved by
    /// [`persist_settings`](Self::persist_settings), so set it again after
    /// every power cycle.
    pub fn set_ambient_pressure(
        &mut self,
        pressure: AmbientPressure,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAmbientPressure, &[pressure.hecto_pascals()])
    }
}

impl<I2C, D, V> Scd4x<I2C, D, V, Idle>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: DeviceVariant,
{
    /// Instantiate a new blocking SCD4x device driver at [`I2C_ADDRESS`].
    ///
    /// The driver assumes the sensor is idle, which is the state it reaches
    /// [`POWER_UP_TIME`](crate::POWER_UP_TIME) after the supply comes up. If
    /// it might still be measuring from a previous run, call
    /// [`reinit`](Self::reinit) first.
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self::new_with_address(i2c, I2C_ADDRESS, delay)
    }

    /// Instantiate a new blocking SCD4x device driver at a raw 7-bit
    /// address, for buses that translate addresses.
    pub fn new_with_address(i2c: I2C, address: SevenBitAddress, delay: D) -> Self {
        Self {
            i2c,
            address,
            delay,
            variant: PhantomData,
            mode: PhantomData,
        }
    }

    /// Start periodic measurements, moving the driver into [`Periodic`] mode.
    ///
    /// The sensor produces a result every
    /// [`Periodic::SIGNAL_UPDATE_INTERVAL`](PeriodicMode::SIGNAL_UPDATE_INTERVAL).
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub fn periodic_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, Periodic>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StartPeriodicMeasurement)
    }

    /// Start low power periodic measurements, moving the driver into
    /// [`LowPowerPeriodic`] mode.
    ///
    /// Same commands as [`Periodic`], but the sensor measures roughly every
    /// 30 s instead of every 5 s and draws correspondingly less current.
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub fn low_power_periodic_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, LowPowerPeriodic>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StartLowPowerPeriodicMeasurement)
    }

    /// Read the temperature offset the sensor subtracts from its RH/T
    /// output.
    pub fn temperature_offset(&mut self) -> Result<TemperatureOffset, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetTemperatureOffset)?;
        Ok(TemperatureOffset::from_words(&buffer))
    }

    /// Set the temperature offset the sensor subtracts from its RH/T output.
    ///
    /// Lives in RAM until [`persist_settings`](Self::persist_settings) saves
    /// it. See [`TemperatureOffset`] for how to determine the right value.
    pub fn set_temperature_offset(
        &mut self,
        offset: TemperatureOffset,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetTemperatureOffset, &[offset.ticks()])
    }

    /// Read the configured sensor altitude, in metres above sea level.
    pub fn sensor_altitude(&mut self) -> Result<u16, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetSensorAltitude)?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]))
    }

    /// Set the sensor altitude used to compensate the CO2 output, in metres
    /// above sea level.
    ///
    /// The datasheet's valid range is 0 to 3'000 m and the default is 0; it
    /// is typically set once, at installation, and needs
    /// [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle. A value passed to
    /// [`set_ambient_pressure`](Self::set_ambient_pressure) overrides this.
    pub fn set_sensor_altitude(&mut self, metres: u16) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetSensorAltitude, &[metres])
    }

    /// Recalibrate the CO2 output against an externally obtained reference
    /// concentration, in ppm.
    ///
    /// Returns the correction the sensor applied, in ppm, or `None` if the
    /// recalibration failed because the sensor had not been measuring
    /// beforehand.
    ///
    /// The datasheet's procedure (section 3.8.1) is strict, and skipping it
    /// is what produces that failure:
    ///
    /// 1. Run the sensor in the mode it will normally be used in, in a
    ///    homogeneous and constant CO2 concentration, for at least 3 minutes
    ///    — or more than three single shots at a 1 minute interval — at the
    ///    supply voltage the application uses. Set the altitude or pressure
    ///    reference first if you use one.
    /// 2. Stop the measurement, which this driver makes a precondition by
    ///    requiring [`Idle`].
    /// 3. Call this.
    pub fn forced_recalibration(
        &mut self,
        target_co2_ppm: u16,
    ) -> Result<Option<i16>, Error<I2C::Error>> {
        let mut buffer = [0u8; 3];
        self.read_command_with_args(
            Command::PerformForcedRecalibration,
            &[target_co2_ppm],
            &mut buffer,
        )?;
        Ok(frc_correction(&buffer))
    }

    /// Whether automatic self calibration (ASC) is enabled. It is by
    /// default.
    pub fn automatic_self_calibration_enabled(&mut self) -> Result<bool, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAutomaticSelfCalibrationEnabled)?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]) != 0)
    }

    /// Enable or disable automatic self calibration (ASC).
    ///
    /// ASC keeps the sensor accurate over its life without user
    /// intervention, by assuming it sees a known minimum background
    /// concentration — the
    /// [target](Self::set_automatic_self_calibration_target), 400 ppm by
    /// default — at least once per period of operation. Needs
    /// [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle.
    pub fn set_automatic_self_calibration_enabled(
        &mut self,
        enabled: bool,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(
            Command::SetAutomaticSelfCalibrationEnabled,
            &[u16::from(enabled)],
        )
    }

    /// Read the CO2 concentration in ppm that ASC assumes as its
    /// lower-bound background. The factory default is 400 ppm.
    pub fn automatic_self_calibration_target(&mut self) -> Result<u16, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAutomaticSelfCalibrationTarget)?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]))
    }

    /// Set the CO2 concentration in ppm that ASC assumes as its lower-bound
    /// background.
    ///
    /// Needs [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle.
    pub fn set_automatic_self_calibration_target(
        &mut self,
        target_co2_ppm: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(
            Command::SetAutomaticSelfCalibrationTarget,
            &[target_co2_ppm],
        )
    }

    /// Store the current configuration in the sensor's EEPROM, so it
    /// survives a power cycle.
    ///
    /// The temperature offset, sensor altitude and ASC settings live in RAM
    /// until this is called. The EEPROM is only guaranteed for 2'000 write
    /// cycles, so call it after a deliberate configuration change rather
    /// than on every boot. The FRC and ASC calibration history is kept
    /// separately and saved automatically.
    pub fn persist_settings(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::PersistSettings)
    }

    /// Read the sensor's unique 48-bit serial number.
    ///
    /// Doubles as a way to check the sensor is present and answering, which
    /// is what the datasheet suggests it for after a
    /// [`wake_up`](Self::wake_up).
    pub fn serial_number(&mut self) -> Result<u64, Error<I2C::Error>> {
        let mut buffer = [0u8; 9];
        self.read_command(Command::GetSerialNumber, &mut buffer)?;
        Ok(u64::from_be_bytes([
            0, 0, buffer[0], buffer[1], buffer[3], buffer[4], buffer[6], buffer[7],
        ]))
    }

    /// Run the end-of-line self test, which takes **10 seconds** on the bus.
    ///
    /// Intended as a production-line check that the sensor works, not
    /// something to run on every boot.
    pub fn self_test(&mut self) -> Result<SelfTest, Error<I2C::Error>> {
        let buffer = self.read_word(Command::PerformSelfTest)?;
        Ok(SelfTest::from_words(&buffer))
    }

    /// Reset the EEPROM configuration to its factory values and erase the
    /// FRC and ASC calibration history.
    ///
    /// Takes 1.2 s. Everything the sensor has learned about its environment
    /// is lost, so the ASC starts over from its shorter initial period.
    pub fn factory_reset(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::PerformFactoryReset)
    }

    /// Reinitialize the sensor by reloading the user settings from EEPROM.
    ///
    /// Requires the sensor to be idle, which the type system has already
    /// established. If this does not bring it back to a working state, the
    /// datasheet says to power-cycle it instead.
    pub fn reinit(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::Reinit)
    }

    /// Ask the sensor which member of the family it is.
    ///
    /// Pair with [`into_variant`](Self::into_variant) on a board that may be
    /// populated with more than one of them.
    pub fn sensor_variant(&mut self) -> Result<SensorVariant, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetSensorVariant)?;
        Ok(SensorVariant::from_words(&buffer))
    }
}

/// The single shot measurement mode of datasheet section 3.11, which the
/// SCD41 and SCD43 have and the SCD40 does not.
impl<I2C, D, V> Scd4x<I2C, D, V, Idle>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: SingleShotVariant,
{
    /// Measure CO2, temperature and relative humidity once, on demand.
    ///
    /// Blocks for the 5 s the measurement takes and then reads the result, so
    /// there is nothing to poll. Sampling faster than once every 5 s is not
    /// possible; averaging several readings in a row reduces noise.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn measure_singleshot(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.measure_singleshot_raw().map(Measurement::from)
    }

    /// Measure once on demand, returning raw sensor words.
    ///
    /// See [`measure_singleshot`](Self::measure_singleshot).
    pub fn measure_singleshot_raw(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.write_command(Command::MeasureSingleShot)?;
        self.read_raw_measurement()
    }

    /// Measure temperature and relative humidity once, on demand, without
    /// the CO2 measurement.
    ///
    /// Takes 50 ms rather than 5 s and draws far less current, because the
    /// photoacoustic measurement is what costs both.
    /// [`co2`](RawMeasurement::co2) comes back as 0 ppm.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn measure_singleshot_rht_only(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.measure_singleshot_rht_only_raw()
            .map(Measurement::from)
    }

    /// Measure temperature and relative humidity once on demand, returning
    /// raw sensor words.
    ///
    /// See
    /// [`measure_singleshot_rht_only`](Self::measure_singleshot_rht_only).
    pub fn measure_singleshot_rht_only_raw(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.write_command(Command::MeasureSingleShotRhtOnly)?;
        self.read_raw_measurement()
    }

    /// Put the sensor to sleep, moving the driver into [`Sleep`] mode.
    ///
    /// For power-cycled single shot operation. Note that ASC does not work
    /// across a power down, in either this form or by cutting the supply.
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub fn power_down(self) -> Result<Scd4x<I2C, D, V, Sleep>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::PowerDown)
    }

    /// Read the ASC initial period, in hours. The default is 44.
    pub fn automatic_self_calibration_initial_period(&mut self) -> Result<u16, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAutomaticSelfCalibrationInitialPeriod)?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]))
    }

    /// Set the ASC initial period, in hours, which is used exactly once: on
    /// first operation, or after a
    /// [`factory_reset`](Self::factory_reset).
    ///
    /// Must be a multiple of 4; 0 corrects immediately. In single shot
    /// operation the sensor counts elapsed time by assuming one measurement
    /// every 5 minutes, so scale this if you sample at another interval —
    /// for a 10 minute interval, halve it. Needs
    /// [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle.
    pub fn set_automatic_self_calibration_initial_period(
        &mut self,
        hours: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAutomaticSelfCalibrationInitialPeriod, &[hours])
    }

    /// Read the ASC standard period, in hours. The default is 156.
    pub fn automatic_self_calibration_standard_period(&mut self) -> Result<u16, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAutomaticSelfCalibrationStandardPeriod)?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]))
    }

    /// Set the ASC standard period, in hours: the measuring time, counted in
    /// 4 hour blocks, between automatic self calibrations after the initial
    /// period has passed.
    ///
    /// Must be a multiple of 4; 0 corrects immediately. Scales with the
    /// single shot interval the same way
    /// [`set_automatic_self_calibration_initial_period`](Self::set_automatic_self_calibration_initial_period)
    /// does. Needs [`persist_settings`](Self::persist_settings) to survive a
    /// power cycle.
    pub fn set_automatic_self_calibration_standard_period(
        &mut self,
        hours: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAutomaticSelfCalibrationStandardPeriod, &[hours])
    }
}

impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: DeviceVariant,
    M: PeriodicMode,
{
    /// How often the sensor updates its output in this mode: 5 s in
    /// [`Periodic`], about 30 s in [`LowPowerPeriodic`].
    pub const fn signal_update_interval(&self) -> core::time::Duration {
        M::SIGNAL_UPDATE_INTERVAL
    }

    /// Fetch the latest measurement.
    ///
    /// Each measurement can be fetched once; the sensor empties its buffer on
    /// read-out and NACKs a read with nothing new to give, which surfaces as
    /// [`Error::I2c`] with a `NoAcknowledge` kind. Poll no faster than
    /// [`signal_update_interval`](Self::signal_update_interval), or check
    /// [`data_ready`](Self::data_ready) first.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub fn periodic_measurement_fetch(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.periodic_measurement_fetch_raw().map(Measurement::from)
    }

    /// Fetch the latest measurement as raw sensor words.
    ///
    /// See
    /// [`periodic_measurement_fetch`](Self::periodic_measurement_fetch) for
    /// behaviour when no new measurement is ready.
    pub fn periodic_measurement_fetch_raw(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.read_raw_measurement()
    }

    /// Stop measuring, returning the driver to [`Idle`].
    ///
    /// Takes 500 ms, which the driver waits out, because the sensor answers
    /// nothing else until then. On failure the driver is returned, still
    /// measuring, inside the error.
    #[allow(clippy::type_complexity)]
    pub fn periodic_measurement_stop(
        self,
    ) -> Result<Scd4x<I2C, D, V, Idle>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StopPeriodicMeasurement)
    }
}

impl<I2C, D, V> Scd4x<I2C, D, V, Sleep>
where
    I2C: embedded_hal::i2c::I2c,
    D: embedded_hal::delay::DelayNs,
    V: SingleShotVariant,
{
    /// Wake the sensor from sleep, returning the driver to [`Idle`].
    ///
    /// The sensor does not acknowledge this command, so a NACK is the
    /// expected answer rather than a failure and is not reported as one; any
    /// other bus error is. Because a NACK cannot be told apart from an
    /// absent sensor, the datasheet suggests confirming the sensor is awake
    /// by reading its [`serial_number`](Scd4x::serial_number).
    #[allow(clippy::type_complexity)]
    pub fn wake_up(mut self) -> Result<Scd4x<I2C, D, V, Idle>, ModeChangeError<I2C::Error, Self>> {
        let address = self.address;
        let code = Command::WakeUp.code().to_be_bytes();

        match self.i2c.write(address, &code) {
            Ok(()) => {}
            Err(error) if is_nack(&error) => {}
            Err(error) => {
                return Err(ModeChangeError {
                    error: Error::I2c(error),
                    device: self,
                })
            }
        }

        self.delay.delay_us(WAKE_UP_TIME_US);
        Ok(self.convert())
    }
}

/// Decodes the correction a forced recalibration applied, or `None` if the
/// sensor reports that it failed.
///
/// The CRC is expected to have been validated already.
fn frc_correction(buffer: &[u8; 3]) -> Option<i16> {
    let word = u16::from_be_bytes([buffer[0], buffer[1]]);
    if word == FRC_FAILED {
        return None;
    }
    // Sensirion biases the correction so that a negative one fits in an
    // unsigned word.
    Some(word.wrapping_sub(FRC_CORRECTION_OFFSET) as i16)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{word_with_crc, Variant};
    use assert_matches::assert_matches;
    use embedded_hal::i2c::{ErrorKind, NoAcknowledgeSource};
    use embedded_hal_mock::eh1::{
        delay::{CheckedDelay, Transaction as DelayTransaction},
        i2c::{Mock as I2cMock, Transaction},
    };
    use sensirion_core::SensirionCommand;

    type TestDevice<'a, V, M> = Scd4x<&'a mut I2cMock, &'a mut CheckedDelay, V, M>;

    /// Run `action` against an idle driver backed by mocks that verify both
    /// the bus traffic and every delay the driver performs.
    fn run<V: DeviceVariant, T: FnOnce(TestDevice<V, Idle>)>(
        i2c_expectations: &[Transaction],
        delay_expectations: &[DelayTransaction],
        action: T,
    ) {
        let mut i2c = I2cMock::new(i2c_expectations);
        let mut delay = CheckedDelay::new(delay_expectations);
        action(Scd4x::new(&mut i2c, &mut delay));
        i2c.done();
        delay.done();
    }

    fn write(command: Command, args: &[u16]) -> Transaction {
        let mut bytes = command.code().to_be_bytes().to_vec();
        args.iter()
            .for_each(|&arg| bytes.extend(word_with_crc(arg)));
        Transaction::write(I2C_ADDRESS, bytes)
    }

    fn read(words: &[u16]) -> Transaction {
        let bytes: Vec<u8> = words.iter().flat_map(|&word| word_with_crc(word)).collect();
        Transaction::read(I2C_ADDRESS, bytes)
    }

    /// `delay_ms` rather than a hand-rolled nanosecond count, because the
    /// SCD4x's longest waits (10 s for the self test) overflow a `u32` of
    /// nanoseconds. The mock normalises every unit to nanoseconds, so this
    /// still matches the driver's `delay_us` call.
    fn wait_ms(milliseconds: u32) -> DelayTransaction {
        DelayTransaction::delay_ms(milliseconds)
    }

    fn nack() -> ErrorKind {
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
    }

    /// The datasheet's example measurement: 500 ppm, 25 °C, 37 %RH.
    const EXAMPLE_MEASUREMENT: RawMeasurement = RawMeasurement {
        co2: 500,
        temperature: 0x6667,
        humidity: 0x5eb9,
    };

    #[test]
    fn test_new_uses_the_default_address() {
        run::<Scd41, _>(
            &[write(Command::PersistSettings, &[])],
            &[wait_ms(800)],
            |mut device| device.persist_settings().unwrap(),
        );
    }

    #[test]
    fn test_new_accepts_raw_address() {
        let mut i2c = I2cMock::new(&[Transaction::write(0x61, vec![0x36, 0x15])]);
        let mut delay = CheckedDelay::new(&[wait_ms(800)]);
        let mut device: Scd4x<_, _, Scd41, Idle> =
            Scd4x::new_with_address(&mut i2c, 0x61, &mut delay);
        device.persist_settings().unwrap();
        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_debug_reports_variant_and_mode() {
        let mut i2c = I2cMock::new(&[]);
        let mut delay = CheckedDelay::new(&[]);
        let device: Scd4x<_, _, Scd43, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let rendered = format!("{device:?}");
        assert!(rendered.contains("Scd43"), "{rendered}");
        assert!(rendered.contains("Idle"), "{rendered}");
        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_serial_number() {
        // Datasheet table 27's example: 0xf896 0x9f07 0x3bbe.
        run::<Scd40, _>(
            &[
                write(Command::GetSerialNumber, &[]),
                read(&[0xf896, 0x9f07, 0x3bbe]),
            ],
            &[wait_ms(1)],
            |mut device| {
                assert_eq!(device.serial_number().unwrap(), 273_325_796_834_238);
            },
        );
    }

    #[test]
    fn test_self_test_waits_ten_seconds() {
        run::<Scd41, _>(
            &[write(Command::PerformSelfTest, &[]), read(&[0x0000])],
            &[wait_ms(10_000)],
            |mut device| {
                let result = device.self_test().unwrap();
                assert!(result.passed());
            },
        );
    }

    #[test]
    fn test_self_test_reports_a_malfunction() {
        run::<Scd41, _>(
            &[write(Command::PerformSelfTest, &[]), read(&[0x0001])],
            &[wait_ms(10_000)],
            |mut device| {
                let result = device.self_test().unwrap();
                assert!(!result.passed());
                assert_eq!(result.raw(), 1);
            },
        );
    }

    #[test]
    fn test_sensor_variant() {
        run::<Scd41, _>(
            &[write(Command::GetSensorVariant, &[]), read(&[0x1440])],
            &[wait_ms(1)],
            |mut device| {
                assert_eq!(
                    device.sensor_variant().unwrap().variant(),
                    Some(Variant::Scd41)
                );
            },
        );
    }

    #[test]
    fn test_temperature_offset_round_trip() {
        // Datasheet tables 13 and 14.
        run::<Scd41, _>(
            &[
                write(Command::SetTemperatureOffset, &[0x07e6]),
                write(Command::GetTemperatureOffset, &[]),
                read(&[0x0912]),
            ],
            &[wait_ms(1), wait_ms(1)],
            |mut device| {
                device
                    .set_temperature_offset(TemperatureOffset::from_milli_celsius(5_400))
                    .unwrap();
                assert_eq!(
                    device.temperature_offset().unwrap(),
                    TemperatureOffset::from_ticks(0x0912)
                );
            },
        );
    }

    #[test]
    fn test_sensor_altitude_round_trip() {
        // Datasheet tables 15 and 16.
        run::<Scd41, _>(
            &[
                write(Command::SetSensorAltitude, &[1_950]),
                write(Command::GetSensorAltitude, &[]),
                read(&[1_100]),
            ],
            &[wait_ms(1), wait_ms(1)],
            |mut device| {
                device.set_sensor_altitude(1_950).unwrap();
                assert_eq!(device.sensor_altitude().unwrap(), 1_100);
            },
        );
    }

    #[test]
    fn test_ambient_pressure_round_trip() {
        // Datasheet tables 17 and 18: one command code for both directions,
        // 98'700 Pa stored as 987 hPa.
        run::<Scd41, _>(
            &[
                write(Command::SetAmbientPressure, &[987]),
                write(Command::GetAmbientPressure, &[]),
                read(&[987]),
            ],
            &[wait_ms(1), wait_ms(1)],
            |mut device| {
                device
                    .set_ambient_pressure(AmbientPressure::from_pascals(98_700))
                    .unwrap();
                assert_eq!(device.ambient_pressure().unwrap().as_pascals(), 98_700);
            },
        );
    }

    #[test]
    fn test_forced_recalibration() {
        // Datasheet table 19: a 480 ppm reference against a sensor reading
        // 530 ppm answers 0x7fce, i.e. a -50 ppm correction.
        run::<Scd41, _>(
            &[
                write(Command::PerformForcedRecalibration, &[480]),
                read(&[0x7fce]),
            ],
            &[wait_ms(400)],
            |mut device| {
                assert_eq!(device.forced_recalibration(480).unwrap(), Some(-50));
            },
        );
    }

    #[test]
    fn test_forced_recalibration_positive_correction() {
        run::<Scd41, _>(
            &[
                write(Command::PerformForcedRecalibration, &[480]),
                read(&[0x8032]),
            ],
            &[wait_ms(400)],
            |mut device| {
                assert_eq!(device.forced_recalibration(480).unwrap(), Some(50));
            },
        );
    }

    #[test]
    fn test_forced_recalibration_failure_is_not_a_correction() {
        // 0xffff means the sensor had not been operated beforehand. Decoded
        // as a correction it would be a plausible-looking +32767 ppm.
        run::<Scd41, _>(
            &[
                write(Command::PerformForcedRecalibration, &[480]),
                read(&[0xffff]),
            ],
            &[wait_ms(400)],
            |mut device| assert_eq!(device.forced_recalibration(480).unwrap(), None),
        );
    }

    #[test]
    fn test_automatic_self_calibration_enabled_round_trip() {
        // Datasheet tables 20 and 21.
        run::<Scd41, _>(
            &[
                write(Command::SetAutomaticSelfCalibrationEnabled, &[1]),
                write(Command::GetAutomaticSelfCalibrationEnabled, &[]),
                read(&[0x0000]),
                write(Command::SetAutomaticSelfCalibrationEnabled, &[0]),
            ],
            &[wait_ms(1), wait_ms(1), wait_ms(1)],
            |mut device| {
                device.set_automatic_self_calibration_enabled(true).unwrap();
                assert!(!device.automatic_self_calibration_enabled().unwrap());
                device
                    .set_automatic_self_calibration_enabled(false)
                    .unwrap();
            },
        );
    }

    #[test]
    fn test_automatic_self_calibration_target_round_trip() {
        // Datasheet tables 22 and 23.
        run::<Scd41, _>(
            &[
                write(Command::SetAutomaticSelfCalibrationTarget, &[435]),
                write(Command::GetAutomaticSelfCalibrationTarget, &[]),
                read(&[420]),
            ],
            &[wait_ms(1), wait_ms(1)],
            |mut device| {
                device.set_automatic_self_calibration_target(435).unwrap();
                assert_eq!(device.automatic_self_calibration_target().unwrap(), 420);
            },
        );
    }

    #[test]
    fn test_automatic_self_calibration_periods_round_trip() {
        // Datasheet tables 36 to 39.
        run::<Scd41, _>(
            &[
                write(Command::SetAutomaticSelfCalibrationInitialPeriod, &[76]),
                write(Command::GetAutomaticSelfCalibrationInitialPeriod, &[]),
                read(&[76]),
                write(Command::SetAutomaticSelfCalibrationStandardPeriod, &[156]),
                write(Command::GetAutomaticSelfCalibrationStandardPeriod, &[]),
                read(&[156]),
            ],
            &[wait_ms(1), wait_ms(1), wait_ms(1), wait_ms(1)],
            |mut device| {
                device
                    .set_automatic_self_calibration_initial_period(76)
                    .unwrap();
                assert_eq!(
                    device.automatic_self_calibration_initial_period().unwrap(),
                    76
                );
                device
                    .set_automatic_self_calibration_standard_period(156)
                    .unwrap();
                assert_eq!(
                    device.automatic_self_calibration_standard_period().unwrap(),
                    156
                );
            },
        );
    }

    #[test]
    fn test_data_ready() {
        run::<Scd41, _>(
            &[
                write(Command::GetDataReadyStatus, &[]),
                // Datasheet table 25: the high bits set but the low 11 clear
                // means "not ready".
                read(&[0x8000]),
                write(Command::GetDataReadyStatus, &[]),
                read(&[0x8001]),
            ],
            &[wait_ms(1), wait_ms(1)],
            |mut device| {
                assert!(!device.data_ready().unwrap());
                assert!(device.data_ready().unwrap());
            },
        );
    }

    #[test]
    fn test_factory_reset_and_reinit_wait_their_durations() {
        run::<Scd41, _>(
            &[
                write(Command::PerformFactoryReset, &[]),
                write(Command::Reinit, &[]),
            ],
            &[wait_ms(1_200), wait_ms(30)],
            |mut device| {
                device.factory_reset().unwrap();
                device.reinit().unwrap();
            },
        );
    }

    #[test]
    fn test_periodic_measurement_cycle() {
        let mut i2c = I2cMock::new(&[
            write(Command::StartPeriodicMeasurement, &[]),
            write(Command::ReadMeasurement, &[]),
            Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            write(Command::StopPeriodicMeasurement, &[]),
        ]);
        let mut delay = CheckedDelay::new(&[wait_ms(1), wait_ms(1), wait_ms(500)]);

        let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let mut device = device.periodic_measurement_start().unwrap();
        assert_eq!(
            device.signal_update_interval(),
            core::time::Duration::from_secs(5)
        );
        assert_eq!(
            device.periodic_measurement_fetch_raw().unwrap(),
            EXAMPLE_MEASUREMENT
        );
        let device = device.periodic_measurement_stop().unwrap();

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_low_power_periodic_measurement_cycle() {
        let mut i2c = I2cMock::new(&[
            write(Command::StartLowPowerPeriodicMeasurement, &[]),
            write(Command::ReadMeasurement, &[]),
            Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            write(Command::StopPeriodicMeasurement, &[]),
        ]);
        let mut delay = CheckedDelay::new(&[wait_ms(1), wait_ms(1), wait_ms(500)]);

        let device: Scd4x<_, _, Scd40, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let mut device = device.low_power_periodic_measurement_start().unwrap();
        assert_eq!(
            device.signal_update_interval(),
            core::time::Duration::from_secs(30)
        );
        assert_eq!(
            device.periodic_measurement_fetch_raw().unwrap(),
            EXAMPLE_MEASUREMENT
        );
        let device = device.periodic_measurement_stop().unwrap();

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[cfg(feature = "measurements")]
    #[test]
    fn test_periodic_measurement_fetch_converts() {
        let mut i2c = I2cMock::new(&[
            write(Command::StartPeriodicMeasurement, &[]),
            write(Command::ReadMeasurement, &[]),
            Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
        ]);
        let mut delay = CheckedDelay::new(&[wait_ms(1), wait_ms(1)]);

        let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let mut device = device.periodic_measurement_start().unwrap();
        let measurement = device.periodic_measurement_fetch().unwrap();
        assert_eq!(measurement.co2, 500);
        assert!((measurement.temperature.as_celsius() - 25.0).abs() < 0.01);
        assert!((measurement.relative_humidity.as_percent() - 37.0).abs() < 0.01);

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_periodic_measurement_fetch_surfaces_a_nack() {
        let mut i2c = I2cMock::new(&[
            write(Command::StartPeriodicMeasurement, &[]),
            write(Command::ReadMeasurement, &[]),
            Transaction::read(I2C_ADDRESS, vec![0; 9]).with_error(nack()),
        ]);
        let mut delay = CheckedDelay::new(&[wait_ms(1), wait_ms(1)]);

        let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let mut device = device.periodic_measurement_start().unwrap();
        assert_matches!(
            device.periodic_measurement_fetch_raw(),
            Err(Error::I2c(ErrorKind::NoAcknowledge(_)))
        );

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_failed_transition_hands_the_driver_back_in_its_old_mode() {
        let mut i2c =
            I2cMock::new(&[write(Command::StartPeriodicMeasurement, &[]).with_error(nack())]);
        // The write failed, so the driver must not wait afterwards.
        let mut delay = CheckedDelay::new(&[]);

        let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let error = device.periodic_measurement_start().unwrap_err();
        assert_matches!(error.error, Error::I2c(ErrorKind::NoAcknowledge(_)));

        // Still idle, so an idle-only command is still callable on it.
        let (_error, device) = error.into_parts();
        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_measure_singleshot() {
        // Two transactions: the measurement command, then a separate
        // read_measurement, as the datasheet's sequence specifies.
        run::<Scd41, _>(
            &[
                write(Command::MeasureSingleShot, &[]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            ],
            &[wait_ms(5_000), wait_ms(1)],
            |mut device| {
                assert_eq!(
                    device.measure_singleshot_raw().unwrap(),
                    EXAMPLE_MEASUREMENT
                );
            },
        );
    }

    #[test]
    fn test_measure_singleshot_rht_only_is_faster_and_reports_no_co2() {
        let rht_only = RawMeasurement {
            co2: 0,
            ..EXAMPLE_MEASUREMENT
        };
        run::<Scd43, _>(
            &[
                write(Command::MeasureSingleShotRhtOnly, &[]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, rht_only.into()),
            ],
            // 50 ms rather than the full measurement's 5 s.
            &[wait_ms(50), wait_ms(1)],
            |mut device| {
                let measurement = device.measure_singleshot_rht_only_raw().unwrap();
                assert_eq!(measurement.co2, 0);
                assert_eq!(measurement.temperature, EXAMPLE_MEASUREMENT.temperature);
            },
        );
    }

    #[test]
    fn test_power_down_and_wake_up() {
        let mut i2c = I2cMock::new(&[
            write(Command::PowerDown, &[]),
            // The sensor does not acknowledge wake_up.
            write(Command::WakeUp, &[]).with_error(nack()),
            write(Command::GetSerialNumber, &[]),
            read(&[0x0000, 0x1234, 0x5678]),
        ]);
        let mut delay = CheckedDelay::new(&[wait_ms(1), wait_ms(30), wait_ms(1)]);

        let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
        let device = device.power_down().unwrap();
        let mut device = device.wake_up().unwrap();
        // The datasheet's way of confirming the sensor really woke up.
        assert_eq!(device.serial_number().unwrap(), 0x0000_1234_5678);

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_wake_up_accepts_an_acknowledged_write() {
        // Nothing says the sensor must NACK, only that it may; an ACK is just
        // as good and must not be mistaken for a problem.
        let mut i2c = I2cMock::new(&[write(Command::WakeUp, &[])]);
        let mut delay = CheckedDelay::new(&[wait_ms(30)]);

        let device: Scd4x<&mut I2cMock, &mut CheckedDelay, Scd41, Sleep> = Scd4x {
            i2c: &mut i2c,
            address: I2C_ADDRESS,
            delay: &mut delay,
            variant: PhantomData,
            mode: PhantomData,
        };
        let device = device.wake_up().unwrap();

        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_wake_up_reports_errors_other_than_a_nack() {
        let mut i2c = I2cMock::new(&[write(Command::WakeUp, &[]).with_error(ErrorKind::Bus)]);
        // The write failed for a real reason, so no wait.
        let mut delay = CheckedDelay::new(&[]);

        let device: Scd4x<&mut I2cMock, &mut CheckedDelay, Scd41, Sleep> = Scd4x {
            i2c: &mut i2c,
            address: I2C_ADDRESS,
            delay: &mut delay,
            variant: PhantomData,
            mode: PhantomData,
        };
        let error = device.wake_up().unwrap_err();
        assert_matches!(error.error, Error::I2c(ErrorKind::Bus));

        let (_error, device) = error.into_parts();
        let (i2c, delay) = device.release();
        i2c.done();
        delay.done();
    }

    #[test]
    fn test_wake_up_time_matches_the_command_execution_time() {
        // `wake_up` cannot let sensirion-core time its wait, so the constant
        // it uses instead has to stay in step with the command table.
        assert_eq!(
            u128::from(WAKE_UP_TIME_US) * 1_000,
            Command::WakeUp.execution_time().as_nanos()
        );
    }

    #[test]
    fn test_into_variant_keeps_the_mode() {
        run::<Scd40, _>(
            &[
                write(Command::GetSensorVariant, &[]),
                read(&[0x1440]),
                write(Command::MeasureSingleShot, &[]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            ],
            &[wait_ms(1), wait_ms(5_000), wait_ms(1)],
            |mut device| {
                // A board that turns out to be populated with an SCD41 can be
                // driven as one, single shot included.
                assert_eq!(
                    device.sensor_variant().unwrap().variant(),
                    Some(Variant::Scd41)
                );
                let mut device = device.into_variant::<Scd41>();
                assert_eq!(
                    device.measure_singleshot_raw().unwrap(),
                    EXAMPLE_MEASUREMENT
                );
            },
        );
    }

    #[test]
    fn test_bad_crc_is_reported() {
        let mut response: Vec<u8> = EXAMPLE_MEASUREMENT.into();
        response[2] ^= 0xff;
        run::<Scd41, _>(
            &[
                write(Command::MeasureSingleShot, &[]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, response),
            ],
            &[wait_ms(5_000), wait_ms(1)],
            |mut device| {
                assert_matches!(device.measure_singleshot_raw(), Err(Error::Crc));
            },
        );
    }
}

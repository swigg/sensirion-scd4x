//! Asynchronous driver, available with the `embedded-hal-async` feature.
//!
//! The mirror of [`crate::blocking`]: the same methods, awaited. This example
//! drives it with `futures`' executor so it runs on a host; on a target it
//! would be an embassy task or whatever your runtime provides.
//!
//! ```rust,no_run
//! use embedded_hal_async::delay::DelayNs;
//! use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
//! use sensirion_scd4x::{asynchronous::Scd41Driver, PeriodicMode, Periodic, TemperatureOffset};
//!
//! futures::executor::block_on(async {
//!     // Replace these two with your platform's async I2C bus and delay
//!     // provider; nothing below changes.
//!     let mut sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
//!
//!     println!("serial number: {:#014x}", sensor.serial_number().await.unwrap());
//!
//!     // Settings have to be written while the sensor is idle, which is where
//!     // it starts. The offset compensates self-heating inside your
//!     // enclosure, so measure it in place rather than trusting the 4 °C
//!     // default.
//!     sensor
//!         .set_temperature_offset(TemperatureOffset::from_milli_celsius(6_200))
//!         .await
//!         .unwrap();
//!
//!     // Without this the offset is forgotten on the next power cycle.
//!     sensor.persist_settings().await.unwrap();
//!
//!     // Starting a measurement consumes the idle driver and hands back one
//!     // that only exposes the commands the datasheet allows while measuring.
//!     let mut sensor = sensor.periodic_measurement_start().await.unwrap();
//!
//!     let mut timer = NoopDelay::new();
//!     for _ in 0..3 {
//!         // The sensor NACKs a read with nothing new to give, so wait out
//!         // the update interval — 5 s here, 30 s in low power mode.
//!         timer
//!             .delay_ms(Periodic::SIGNAL_UPDATE_INTERVAL.as_millis() as u32)
//!             .await;
//!
//!         let measurement = sensor.periodic_measurement_fetch().await.unwrap();
//!         println!(
//!             "{} ppm, {:.1} °C, {:.1} %RH",
//!             measurement.co2,
//!             measurement.temperature.as_celsius(),
//!             measurement.relative_humidity.as_percent(),
//!         );
//!     }
//!
//!     // Back to idle, which is the only place the configuration commands
//!     // live.
//!     let sensor = sensor.periodic_measurement_stop().await.unwrap();
//!     let (_i2c, _delay) = sensor.release();
//! });
//! ```
//!
//! See `examples/asynchronous.rs` for the same sequence as a program that runs.

use core::{fmt, marker::PhantomData};
use embedded_hal_async::i2c::SevenBitAddress;
use sensirion_core::{asynchronous::SensirionI2c, Error, SensirionCommand};

use crate::{
    command::Command, wait_micros, AmbientPressure, AwakeMode, DeviceVariant, Idle,
    LowPowerPeriodic, Mode, ModeChangeError, Periodic, PeriodicMode, RawMeasurement, Scd40, Scd41,
    Scd43, SelfTest, SensorAltitude, SensorVariant, SingleShot, SingleShotMode, SingleShotRhtOnly,
    SingleShotVariant, Sleep, TemperatureOffset, DATA_READY_BITS, FRC_CORRECTION_OFFSET,
    FRC_FAILED, I2C_ADDRESS,
};

#[cfg(feature = "measurements")]
use crate::Measurement;

/// An async driver for the SCD4x.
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
/// # use sensirion_scd4x::{asynchronous::Scd4x, Scd40};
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
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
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

/// An async driver for an idle SCD40.
///
/// Spelling the variant out as a type lets `new` infer it:
/// `Scd40Driver::new(i2c, delay)`. The `V = Scd41` default on [`Scd4x`] only
/// applies in type position, not to inference.
pub type Scd40Driver<I2C, D> = Scd4x<I2C, D, Scd40, Idle>;

/// Async driver for an idle SCD41, the shape [`Scd4x`] defaults to.
pub type Scd41Driver<I2C, D> = Scd4x<I2C, D, Scd41, Idle>;

/// Async driver for an idle SCD43.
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
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
    V: DeviceVariant,
    M: Mode,
{
    /// Sends `command` and, if it succeeds, moves the driver to mode `N`.
    #[allow(clippy::type_complexity)]
    async fn transition<N: Mode>(
        mut self,
        command: Command,
    ) -> Result<Scd4x<I2C, D, V, N>, ModeChangeError<I2C::Error, Self>> {
        match self.write_command(command).await {
            Ok(()) => Ok(self.convert()),
            Err(error) => Err(ModeChangeError {
                error,
                device: self,
            }),
        }
    }

    /// Sends `command` without waiting its execution time, and on success
    /// moves the driver to mode `N`.
    ///
    /// For the two single shot starts, which hand the wait back to the
    /// caller instead of awaiting it.
    #[allow(clippy::type_complexity)]
    async fn transition_without_waiting<N: Mode>(
        mut self,
        command: Command,
    ) -> Result<Scd4x<I2C, D, V, N>, ModeChangeError<I2C::Error, Self>> {
        let address = self.address;
        match self.i2c.write(address, &command.code().to_be_bytes()).await {
            Ok(()) => Ok(self.convert()),
            Err(error) => Err(ModeChangeError {
                error: Error::I2c(error),
                device: self,
            }),
        }
    }

    /// Sends `command` and waits its execution time, discarding whatever the
    /// bus made of it.
    ///
    /// For the commands whose failure carries no information: `wake_up`,
    /// which the sensor does not acknowledge, and the stop that opens
    /// [`recover`](Self::recover), which a sensor that was already idle has
    /// no reason to answer. The wait happens either way, because a sensor
    /// that did act on the command needs it and one that did not is no worse
    /// off for it.
    async fn write_command_best_effort(&mut self, command: Command) {
        let address = self.address;
        let _ = self.i2c.write(address, &command.code().to_be_bytes()).await;
        let micros = wait_micros(command.execution_time());
        self.delay.delay_us(micros).await;
    }

    /// Sends `command`, waits its execution time and reads a single word,
    /// returning it with its CRC already checked.
    async fn read_word(&mut self, command: Command) -> Result<[u8; 3], Error<I2C::Error>> {
        let mut buffer = [0u8; 3];
        self.read_command(command, &mut buffer).await?;
        Ok(buffer)
    }

    /// Reads the sensor's CO2, temperature and humidity output.
    async fn read_raw_measurement(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        let mut buffer = [0u8; 9];
        self.read_command(Command::ReadMeasurement, &mut buffer)
            .await?;
        Ok(RawMeasurement::from_words(&buffer))
    }
}

/// Commands the datasheet permits both in idle and while a measurement is
/// running.
impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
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
    pub async fn data_ready(&mut self) -> Result<bool, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetDataReadyStatus).await?;
        // Only the low 11 bits of the word carry the answer; the rest are
        // not part of it (datasheet section 3.9.2).
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]) & DATA_READY_BITS != 0)
    }

    /// Read the ambient pressure the sensor compensates its CO2 output
    /// against.
    pub async fn ambient_pressure(&mut self) -> Result<AmbientPressure, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetAmbientPressure).await?;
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
    pub async fn set_ambient_pressure(
        &mut self,
        pressure: AmbientPressure,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAmbientPressure, &[pressure.hecto_pascals()])
            .await
    }
}

impl<I2C, D, V> Scd4x<I2C, D, V, Idle>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
    V: DeviceVariant,
{
    /// Instantiate a new async SCD4x device driver at [`I2C_ADDRESS`].
    ///
    /// The driver assumes the sensor is idle, which is the state it reaches
    /// [`POWER_UP_TIME`](crate::POWER_UP_TIME) after the supply comes up. If
    /// it might still be measuring from a previous run, call
    /// [`reinit`](Self::reinit) first.
    pub fn new(i2c: I2C, delay: D) -> Self {
        Self::new_with_address(i2c, I2C_ADDRESS, delay)
    }

    /// Instantiate a new async SCD4x device driver at a raw 7-bit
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
    pub async fn periodic_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, Periodic>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StartPeriodicMeasurement).await
    }

    /// Start low power periodic measurements, moving the driver into
    /// [`LowPowerPeriodic`] mode.
    ///
    /// Same commands as [`Periodic`], but the sensor measures roughly every
    /// 30 s instead of every 5 s and draws correspondingly less current.
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub async fn low_power_periodic_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, LowPowerPeriodic>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StartLowPowerPeriodicMeasurement)
            .await
    }

    /// Read the temperature offset the sensor subtracts from its RH/T
    /// output.
    pub async fn temperature_offset(&mut self) -> Result<TemperatureOffset, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetTemperatureOffset).await?;
        Ok(TemperatureOffset::from_words(&buffer))
    }

    /// Set the temperature offset the sensor subtracts from its RH/T output.
    ///
    /// Lives in RAM until [`persist_settings`](Self::persist_settings) saves
    /// it. See [`TemperatureOffset`] for how to determine the right value.
    pub async fn set_temperature_offset(
        &mut self,
        offset: TemperatureOffset,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetTemperatureOffset, &[offset.ticks()])
            .await
    }

    /// Read the configured sensor altitude.
    pub async fn sensor_altitude(&mut self) -> Result<SensorAltitude, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetSensorAltitude).await?;
        Ok(SensorAltitude::from_words(&buffer))
    }

    /// Set the sensor altitude used to compensate the CO2 output.
    ///
    /// Typically set once, at installation; needs
    /// [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle. A value passed to
    /// [`set_ambient_pressure`](Self::set_ambient_pressure) overrides it.
    /// See [`SensorAltitude`] for the range the datasheet specifies.
    pub async fn set_sensor_altitude(
        &mut self,
        altitude: SensorAltitude,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetSensorAltitude, &[altitude.metres()])
            .await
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
    pub async fn forced_recalibration(
        &mut self,
        target_co2_ppm: u16,
    ) -> Result<Option<i16>, Error<I2C::Error>> {
        let mut buffer = [0u8; 3];
        self.read_command_with_args(
            Command::PerformForcedRecalibration,
            &[target_co2_ppm],
            &mut buffer,
        )
        .await?;
        Ok(frc_correction(&buffer))
    }

    /// Whether automatic self calibration (ASC) is enabled. It is by
    /// default.
    pub async fn automatic_self_calibration_enabled(&mut self) -> Result<bool, Error<I2C::Error>> {
        let buffer = self
            .read_word(Command::GetAutomaticSelfCalibrationEnabled)
            .await?;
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
    pub async fn set_automatic_self_calibration_enabled(
        &mut self,
        enabled: bool,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(
            Command::SetAutomaticSelfCalibrationEnabled,
            &[u16::from(enabled)],
        )
        .await
    }

    /// Read the CO2 concentration in ppm that ASC assumes as its
    /// lower-bound background. The factory default is 400 ppm.
    pub async fn automatic_self_calibration_target(&mut self) -> Result<u16, Error<I2C::Error>> {
        let buffer = self
            .read_word(Command::GetAutomaticSelfCalibrationTarget)
            .await?;
        Ok(u16::from_be_bytes([buffer[0], buffer[1]]))
    }

    /// Set the CO2 concentration in ppm that ASC assumes as its lower-bound
    /// background.
    ///
    /// Needs [`persist_settings`](Self::persist_settings) to survive a power
    /// cycle.
    pub async fn set_automatic_self_calibration_target(
        &mut self,
        target_co2_ppm: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(
            Command::SetAutomaticSelfCalibrationTarget,
            &[target_co2_ppm],
        )
        .await
    }

    /// Store the current configuration in the sensor's EEPROM, so it
    /// survives a power cycle.
    ///
    /// The temperature offset, sensor altitude and ASC settings live in RAM
    /// until this is called. The EEPROM is only guaranteed for 2'000 write
    /// cycles, so call it after a deliberate configuration change rather
    /// than on every boot. The FRC and ASC calibration history is kept
    /// separately and saved automatically.
    pub async fn persist_settings(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::PersistSettings).await
    }

    /// Read the sensor's unique 48-bit serial number.
    ///
    /// Doubles as a way to check the sensor is present and answering, which
    /// is what the datasheet suggests it for after a
    /// [`wake_up`](Self::wake_up).
    pub async fn serial_number(&mut self) -> Result<u64, Error<I2C::Error>> {
        let mut buffer = [0u8; 9];
        self.read_command(Command::GetSerialNumber, &mut buffer)
            .await?;
        Ok(u64::from_be_bytes([
            0, 0, buffer[0], buffer[1], buffer[3], buffer[4], buffer[6], buffer[7],
        ]))
    }

    /// Run the end-of-line self test, which takes **10 seconds** on the bus.
    ///
    /// Intended as a production-line check that the sensor works, not
    /// something to run on every boot.
    pub async fn self_test(&mut self) -> Result<SelfTest, Error<I2C::Error>> {
        let buffer = self.read_word(Command::PerformSelfTest).await?;
        Ok(SelfTest::from_words(&buffer))
    }

    /// Reset the EEPROM configuration to its factory values and erase the
    /// FRC and ASC calibration history.
    ///
    /// Takes 1.2 s. Everything the sensor has learned about its environment
    /// is lost, so the ASC starts over from its shorter initial period.
    pub async fn factory_reset(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::PerformFactoryReset).await
    }

    /// Reinitialize the sensor by reloading the user settings from EEPROM.
    ///
    /// Requires the sensor to be idle, which the type system has already
    /// established. If this does not bring it back to a working state, the
    /// datasheet says to power-cycle it instead.
    ///
    /// Use [`recover`](Self::recover) rather than this if the sensor might
    /// *not* be idle: the datasheet requires a stop before a reinit, and a
    /// sensor that kept measuring across an MCU-only reset will ignore this.
    pub async fn reinit(&mut self) -> Result<(), Error<I2C::Error>> {
        self.write_command(Command::Reinit).await
    }

    /// Bring a sensor in an unknown state back to idle, so that the driver's
    /// [`Idle`] really is the sensor's.
    ///
    /// A driver is created idle because that is where a sensor is after
    /// power-up, but only the sensor's own supply decides that. After a
    /// watchdog reset, a debugger attach or any other restart the MCU takes
    /// without the sensor, it may still be in a periodic measurement or
    /// asleep — and in neither state will it answer the configuration
    /// commands the driver is about to offer. There is no way to ask it which
    /// it is, so this walks it back from all of them, in the order the
    /// datasheet requires:
    ///
    /// 1. `wake_up`, on a variant that can sleep, since a sleeping sensor
    ///    answers nothing else. The sensor does not acknowledge it.
    /// 2. `stop_periodic_measurement`, then the 500 ms the sensor needs
    ///    before it will answer anything.
    /// 3. `reinit`, which reloads the stored settings.
    ///
    /// Only the last of those is reported: the first two are expected to go
    /// unanswered by a sensor that was already idle, so their failure says
    /// nothing. If `reinit` fails the sensor is not reachable at all, and the
    /// datasheet's next step is a power cycle. Reading the
    /// [`serial_number`](Self::serial_number) afterwards confirms it is
    /// answering.
    ///
    /// Takes a little over 500 ms, so this belongs in start-up rather than on
    /// the path of every measurement. Nothing in the crate calls it for you.
    ///
    /// ```rust,no_run
    /// # use sensirion_scd4x::asynchronous::Scd41Driver;
    /// # use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
    /// # async fn example() -> Result<(), sensirion_scd4x::Error<embedded_hal::i2c::ErrorKind>> {
    /// let mut sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
    /// sensor.recover().await?;
    /// let serial = sensor.serial_number().await?;
    /// # Ok(())
    /// # }
    /// ```
    pub async fn recover(&mut self) -> Result<(), Error<I2C::Error>> {
        // A sleeping sensor ignores everything else, so this has to come
        // first. Not sent to an SCD40, which has no sleep state and no
        // `wake_up` command to misinterpret.
        if V::HAS_SINGLE_SHOT_MODE {
            self.write_command_best_effort(Command::WakeUp).await;
        }

        // Harmless if the sensor was idle, necessary if it was not, and
        // required by the datasheet before the reinit either way.
        self.write_command_best_effort(Command::StopPeriodicMeasurement)
            .await;

        self.write_command(Command::Reinit).await
    }

    /// Ask the sensor which member of the family it is.
    ///
    /// Pair with [`into_variant`](Self::into_variant) on a board that may be
    /// populated with more than one of them.
    pub async fn sensor_variant(&mut self) -> Result<SensorVariant, Error<I2C::Error>> {
        let buffer = self.read_word(Command::GetSensorVariant).await?;
        Ok(SensorVariant::from_words(&buffer))
    }
}

/// The single shot measurement mode of datasheet section 3.11, which the
/// SCD41 and SCD43 have and the SCD40 does not.
impl<I2C, D, V> Scd4x<I2C, D, V, Idle>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
    V: SingleShotVariant,
{
    /// Measure CO2, temperature and relative humidity once, on demand.
    ///
    /// Awaits the 5 s the measurement takes and then reads the result, so
    /// there is nothing to poll. Sampling faster than once every 5 s is not
    /// possible; averaging several readings in a row reduces noise. Use
    /// [`singleshot_measurement_start`](Self::singleshot_measurement_start)
    /// instead to hold the 5 s yourself rather than inside one future.
    ///
    /// # Discard the first measurement after power-up
    ///
    /// The sensor needs one single shot to stabilise, so Sensirion's low
    /// power application note says to always throw away the CO2 figure of
    /// the first one after a power cycle — including after a
    /// [`wake_up`](Self::wake_up), which is the whole point of power-cycled
    /// single shot operation. The driver cannot do this for you, because it
    /// does not know when the supply came up.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub async fn measure_singleshot(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.measure_singleshot_raw().await.map(Measurement::from)
    }

    /// Measure once on demand, returning raw sensor words.
    ///
    /// See [`measure_singleshot`](Self::measure_singleshot).
    pub async fn measure_singleshot_raw(&mut self) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.write_command(Command::MeasureSingleShot).await?;
        self.read_raw_measurement().await
    }

    /// Measure temperature and relative humidity once, on demand, without
    /// the CO2 measurement.
    ///
    /// Takes 50 ms rather than 5 s and draws far less current, because the
    /// photoacoustic measurement is what costs both.
    /// [`co2`](RawMeasurement::co2) comes back as 0 ppm, and the
    /// stabilisation that makes the first CO2 reading after power-up worth
    /// discarding does not apply to RH/T.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub async fn measure_singleshot_rht_only(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.measure_singleshot_rht_only_raw()
            .await
            .map(Measurement::from)
    }

    /// Measure temperature and relative humidity once on demand, returning
    /// raw sensor words.
    ///
    /// See
    /// [`measure_singleshot_rht_only`](Self::measure_singleshot_rht_only).
    pub async fn measure_singleshot_rht_only_raw(
        &mut self,
    ) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.write_command(Command::MeasureSingleShotRhtOnly)
            .await?;
        self.read_raw_measurement().await
    }

    /// Trigger a single shot CO2, temperature and humidity measurement and
    /// return straight away, moving the driver into [`SingleShot`] mode.
    ///
    /// Where [`measure_singleshot`](Self::measure_singleshot) holds the 5 s
    /// the measurement takes inside one future, this hands them back: the
    /// task can sleep, await something else, or poll
    /// [`data_ready`](Self::data_ready). That matters for exactly the
    /// battery-powered application the single shot mode exists for, where
    /// the executor may want to idle the MCU rather than hold a timer.
    ///
    /// Wait at least
    /// [`measurement_duration`](Self::measurement_duration) — or until
    /// `data_ready` — then
    /// [`singleshot_measurement_fetch`](Self::singleshot_measurement_fetch)
    /// for the result and
    /// [`singleshot_measurement_finish`](Self::singleshot_measurement_finish)
    /// to get back to [`Idle`]. The first measurement after a power-up or
    /// [`wake_up`](Self::wake_up) should be discarded; see
    /// [`measure_singleshot`](Self::measure_singleshot).
    ///
    /// On failure the driver is returned, still idle, inside the error.
    ///
    /// ```rust,no_run
    /// use embedded_hal_async::delay::DelayNs;
    /// # use sensirion_scd4x::asynchronous::Scd41Driver;
    /// # use embedded_hal_mock::eh1::{delay::NoopDelay, i2c};
    /// # async fn example() -> Result<(), sensirion_scd4x::Error<embedded_hal::i2c::ErrorKind>> {
    /// let sensor = Scd41Driver::new(i2c::Mock::new(&[]), NoopDelay::new());
    ///
    /// let mut pending = sensor
    ///     .singleshot_measurement_start()
    ///     .await
    ///     .map_err(|e| e.error)?;
    ///
    /// // 5 s to spend as you like; a real application would sleep here.
    /// let mut timer = NoopDelay::new();
    /// timer
    ///     .delay_ms(pending.measurement_duration().as_millis() as u32)
    ///     .await;
    ///
    /// let measurement = pending.singleshot_measurement_fetch().await?;
    /// let sensor = pending.singleshot_measurement_finish();
    /// # Ok(())
    /// # }
    /// ```
    #[allow(clippy::type_complexity)]
    pub async fn singleshot_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, SingleShot>, ModeChangeError<I2C::Error, Self>> {
        self.transition_without_waiting(Command::MeasureSingleShot)
            .await
    }

    /// Trigger a single shot relative humidity and temperature measurement
    /// and return straight away, moving the driver into
    /// [`SingleShotRhtOnly`] mode.
    ///
    /// As
    /// [`singleshot_measurement_start`](Self::singleshot_measurement_start),
    /// but the measurement is finished after 50 ms rather than 5 s and
    /// [`co2`](RawMeasurement::co2) comes back as 0 ppm.
    ///
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub async fn singleshot_rht_only_measurement_start(
        self,
    ) -> Result<Scd4x<I2C, D, V, SingleShotRhtOnly>, ModeChangeError<I2C::Error, Self>> {
        self.transition_without_waiting(Command::MeasureSingleShotRhtOnly)
            .await
    }

    /// Put the sensor to sleep, moving the driver into [`Sleep`] mode.
    ///
    /// For power-cycled single shot operation. Note that ASC does not work
    /// across a power down, in either this form or by cutting the supply,
    /// and that the first single shot after the following
    /// [`wake_up`](Self::wake_up) should be discarded.
    /// On failure the driver is returned, still idle, inside the error.
    #[allow(clippy::type_complexity)]
    pub async fn power_down(
        self,
    ) -> Result<Scd4x<I2C, D, V, Sleep>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::PowerDown).await
    }

    /// Read the ASC initial period, in hours. The default is 44.
    pub async fn automatic_self_calibration_initial_period(
        &mut self,
    ) -> Result<u16, Error<I2C::Error>> {
        let buffer = self
            .read_word(Command::GetAutomaticSelfCalibrationInitialPeriod)
            .await?;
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
    pub async fn set_automatic_self_calibration_initial_period(
        &mut self,
        hours: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAutomaticSelfCalibrationInitialPeriod, &[hours])
            .await
    }

    /// Read the ASC standard period, in hours. The default is 156.
    pub async fn automatic_self_calibration_standard_period(
        &mut self,
    ) -> Result<u16, Error<I2C::Error>> {
        let buffer = self
            .read_word(Command::GetAutomaticSelfCalibrationStandardPeriod)
            .await?;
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
    pub async fn set_automatic_self_calibration_standard_period(
        &mut self,
        hours: u16,
    ) -> Result<(), Error<I2C::Error>> {
        self.write_command_with_args(Command::SetAutomaticSelfCalibrationStandardPeriod, &[hours])
            .await
    }
}

impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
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
    /// [`Error::I2c`]. Whether its
    /// [`kind`](embedded_hal::i2c::Error::kind) is
    /// [`NoAcknowledge`](embedded_hal::i2c::ErrorKind::NoAcknowledge) is up
    /// to the HAL and not reliable across them — `linux-embedded-hal`, for
    /// one, reports a NACK that arrives as `EREMOTEIO` as
    /// [`Other`](embedded_hal::i2c::ErrorKind::Other) — so do not use the
    /// kind to tell "not ready yet" from a real bus fault. Poll no faster
    /// than [`signal_update_interval`](Self::signal_update_interval), or
    /// check [`data_ready`](Self::data_ready) first, and there is nothing to
    /// tell apart.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub async fn periodic_measurement_fetch(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.periodic_measurement_fetch_raw()
            .await
            .map(Measurement::from)
    }

    /// Fetch the latest measurement as raw sensor words.
    ///
    /// See
    /// [`periodic_measurement_fetch`](Self::periodic_measurement_fetch) for
    /// behaviour when no new measurement is ready.
    pub async fn periodic_measurement_fetch_raw(
        &mut self,
    ) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.read_raw_measurement().await
    }

    /// Stop measuring, returning the driver to [`Idle`].
    ///
    /// Takes 500 ms, which the driver waits out, because the sensor answers
    /// nothing else until then. On failure the driver is returned, still
    /// measuring, inside the error.
    #[allow(clippy::type_complexity)]
    pub async fn periodic_measurement_stop(
        self,
    ) -> Result<Scd4x<I2C, D, V, Idle>, ModeChangeError<I2C::Error, Self>> {
        self.transition(Command::StopPeriodicMeasurement).await
    }
}

/// A single shot measurement that has been triggered and not yet read.
impl<I2C, D, V, M> Scd4x<I2C, D, V, M>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
    V: SingleShotVariant,
    M: SingleShotMode,
{
    /// How long the triggered measurement takes: 5 s in [`SingleShot`],
    /// 50 ms in [`SingleShotRhtOnly`].
    ///
    /// Nothing has waited this out — that is the point of the split — so wait
    /// at least this long, or until [`data_ready`](Self::data_ready), before
    /// fetching.
    pub const fn measurement_duration(&self) -> core::time::Duration {
        M::MEASUREMENT_DURATION
    }

    /// Fetch the triggered measurement.
    ///
    /// The sensor NACKs a read with nothing to give, so fetching before the
    /// measurement has finished surfaces as [`Error::I2c`] — see
    /// [`periodic_measurement_fetch`](Self::periodic_measurement_fetch) for
    /// the caveat about which kind. The driver is left in the same mode
    /// either way, so a fetch that came too early can simply be retried.
    #[cfg(feature = "measurements")]
    #[cfg_attr(docsrs, doc(cfg(feature = "measurements")))]
    pub async fn singleshot_measurement_fetch(&mut self) -> Result<Measurement, Error<I2C::Error>> {
        self.singleshot_measurement_fetch_raw()
            .await
            .map(Measurement::from)
    }

    /// Fetch the triggered measurement as raw sensor words.
    ///
    /// See
    /// [`singleshot_measurement_fetch`](Self::singleshot_measurement_fetch).
    pub async fn singleshot_measurement_fetch_raw(
        &mut self,
    ) -> Result<RawMeasurement, Error<I2C::Error>> {
        self.read_raw_measurement().await
    }

    /// Return the driver to [`Idle`], where the configuration commands live.
    ///
    /// Sends nothing and cannot fail: the sensor was never in a mode of its
    /// own here, only in the middle of a measurement it has by now finished.
    /// Leaving a result unfetched is allowed — it stays in the sensor's
    /// buffer until something reads it or the next measurement replaces it —
    /// but there is no reason to.
    pub fn singleshot_measurement_finish(self) -> Scd4x<I2C, D, V, Idle> {
        self.convert()
    }
}

impl<I2C, D, V> Scd4x<I2C, D, V, Sleep>
where
    I2C: embedded_hal_async::i2c::I2c,
    D: embedded_hal_async::delay::DelayNs,
    V: SingleShotVariant,
{
    /// Wake the sensor from sleep, returning the driver to [`Idle`].
    ///
    /// Returns no [`Result`], because there is no outcome to report. The
    /// datasheet states that the SCD4x does not acknowledge this one
    /// command, so the bus has nothing to say about it either way, and what
    /// a given HAL makes of the missing acknowledgement is not something a
    /// driver can read anything into: `embedded-hal` asks for
    /// [`ErrorKind::NoAcknowledge`](embedded_hal::i2c::ErrorKind::NoAcknowledge),
    /// but a NACK arrives as, for instance, `EREMOTEIO` on Linux, which
    /// `linux-embedded-hal` maps to
    /// [`ErrorKind::Other`](embedded_hal::i2c::ErrorKind::Other). Reporting
    /// that as a failed wake-up would make the only way out of [`Sleep`]
    /// look broken on a working sensor. Sensirion's own driver likewise
    /// ignores the result.
    ///
    /// So confirm the sensor is awake the way the datasheet suggests, by
    /// reading its [`serial_number`](Scd4x::serial_number) — and discard the
    /// first single shot afterwards, per
    /// [`measure_singleshot`](Scd4x::measure_singleshot).
    pub async fn wake_up(mut self) -> Scd4x<I2C, D, V, Idle> {
        self.write_command_best_effort(Command::WakeUp).await;
        self.convert()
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
    use core::ops::AsyncFnOnce;
    use embedded_hal_async::i2c::{ErrorKind, NoAcknowledgeSource};
    use embedded_hal_mock::eh1::{
        delay::{CheckedDelay, Transaction as DelayTransaction},
        i2c::{Mock as I2cMock, Transaction},
    };

    type TestDevice<'a, V, M> = Scd4x<&'a mut I2cMock, &'a mut CheckedDelay, V, M>;

    /// Run `action` against an idle driver backed by mocks that verify both
    /// the bus traffic and every delay the driver performs.
    fn run<V: DeviceVariant, T: AsyncFnOnce(TestDevice<V, Idle>)>(
        i2c_expectations: &[Transaction],
        delay_expectations: &[DelayTransaction],
        action: T,
    ) {
        let mut i2c = I2cMock::new(i2c_expectations);
        let mut delay = CheckedDelay::new(delay_expectations);
        futures::executor::block_on(action(Scd4x::new(&mut i2c, &mut delay)));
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
            async |mut device| device.persist_settings().await.unwrap(),
        );
    }

    #[test]
    fn test_new_accepts_raw_address() {
        let mut i2c = I2cMock::new(&[Transaction::write(0x61, vec![0x36, 0x15])]);
        let mut delay = CheckedDelay::new(&[wait_ms(800)]);
        let mut device: Scd4x<_, _, Scd41, Idle> =
            Scd4x::new_with_address(&mut i2c, 0x61, &mut delay);
        futures::executor::block_on(async {
            device.persist_settings().await.unwrap();
        });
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
            async |mut device| {
                assert_eq!(device.serial_number().await.unwrap(), 273_325_796_834_238);
            },
        );
    }

    #[test]
    fn test_self_test_waits_ten_seconds() {
        run::<Scd41, _>(
            &[write(Command::PerformSelfTest, &[]), read(&[0x0000])],
            &[wait_ms(10_000)],
            async |mut device| {
                assert!(device.self_test().await.unwrap().passed());
            },
        );
    }

    #[test]
    fn test_sensor_variant() {
        run::<Scd41, _>(
            &[write(Command::GetSensorVariant, &[]), read(&[0x1440])],
            &[wait_ms(1)],
            async |mut device| {
                assert_eq!(
                    device.sensor_variant().await.unwrap().variant(),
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
            async |mut device| {
                device
                    .set_temperature_offset(TemperatureOffset::from_milli_celsius(5_400))
                    .await
                    .unwrap();
                assert_eq!(
                    device.temperature_offset().await.unwrap(),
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
            async |mut device| {
                device
                    .set_sensor_altitude(SensorAltitude::from_metres(1_950).unwrap())
                    .await
                    .unwrap();
                assert_eq!(device.sensor_altitude().await.unwrap().metres(), 1_100);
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
            async |mut device| {
                device
                    .set_ambient_pressure(AmbientPressure::from_pascals(98_700).unwrap())
                    .await
                    .unwrap();
                assert_eq!(
                    device.ambient_pressure().await.unwrap().as_pascals(),
                    98_700
                );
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
            async |mut device| {
                assert_eq!(device.forced_recalibration(480).await.unwrap(), Some(-50));
            },
        );
    }

    #[test]
    fn test_forced_recalibration_failure_is_not_a_correction() {
        run::<Scd41, _>(
            &[
                write(Command::PerformForcedRecalibration, &[480]),
                read(&[0xffff]),
            ],
            &[wait_ms(400)],
            async |mut device| {
                assert_eq!(device.forced_recalibration(480).await.unwrap(), None);
            },
        );
    }

    #[test]
    fn test_automatic_self_calibration_round_trip() {
        // Datasheet tables 20 to 23 and 36 to 39.
        run::<Scd41, _>(
            &[
                write(Command::SetAutomaticSelfCalibrationEnabled, &[1]),
                write(Command::GetAutomaticSelfCalibrationEnabled, &[]),
                read(&[0x0001]),
                write(Command::SetAutomaticSelfCalibrationTarget, &[435]),
                write(Command::GetAutomaticSelfCalibrationTarget, &[]),
                read(&[420]),
                write(Command::SetAutomaticSelfCalibrationInitialPeriod, &[76]),
                write(Command::GetAutomaticSelfCalibrationInitialPeriod, &[]),
                read(&[76]),
                write(Command::SetAutomaticSelfCalibrationStandardPeriod, &[156]),
                write(Command::GetAutomaticSelfCalibrationStandardPeriod, &[]),
                read(&[156]),
            ],
            &[
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
                wait_ms(1),
            ],
            async |mut device| {
                device
                    .set_automatic_self_calibration_enabled(true)
                    .await
                    .unwrap();
                assert!(device.automatic_self_calibration_enabled().await.unwrap());
                device
                    .set_automatic_self_calibration_target(435)
                    .await
                    .unwrap();
                assert_eq!(
                    device.automatic_self_calibration_target().await.unwrap(),
                    420
                );
                device
                    .set_automatic_self_calibration_initial_period(76)
                    .await
                    .unwrap();
                assert_eq!(
                    device
                        .automatic_self_calibration_initial_period()
                        .await
                        .unwrap(),
                    76
                );
                device
                    .set_automatic_self_calibration_standard_period(156)
                    .await
                    .unwrap();
                assert_eq!(
                    device
                        .automatic_self_calibration_standard_period()
                        .await
                        .unwrap(),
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
            async |mut device| {
                assert!(!device.data_ready().await.unwrap());
                assert!(device.data_ready().await.unwrap());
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
            async |mut device| {
                device.factory_reset().await.unwrap();
                device.reinit().await.unwrap();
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

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let mut device = device.periodic_measurement_start().await.unwrap();
            assert_eq!(
                device.signal_update_interval(),
                core::time::Duration::from_secs(5)
            );
            assert_eq!(
                device.periodic_measurement_fetch_raw().await.unwrap(),
                EXAMPLE_MEASUREMENT
            );
            device.periodic_measurement_stop().await.unwrap();
        });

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

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd40, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let mut device = device.low_power_periodic_measurement_start().await.unwrap();
            assert_eq!(
                device.signal_update_interval(),
                core::time::Duration::from_secs(30)
            );
            assert_eq!(
                device.periodic_measurement_fetch_raw().await.unwrap(),
                EXAMPLE_MEASUREMENT
            );
            device.periodic_measurement_stop().await.unwrap();
        });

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

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let mut device = device.periodic_measurement_start().await.unwrap();
            let measurement = device.periodic_measurement_fetch().await.unwrap();
            assert_eq!(measurement.co2, 500);
            assert!((measurement.temperature.as_celsius() - 25.0).abs() < 0.01);
            assert!((measurement.relative_humidity.as_percent() - 37.0).abs() < 0.01);
        });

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

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let mut device = device.periodic_measurement_start().await.unwrap();
            assert_matches!(
                device.periodic_measurement_fetch_raw().await,
                Err(Error::I2c(ErrorKind::NoAcknowledge(_)))
            );
        });

        i2c.done();
        delay.done();
    }

    #[test]
    fn test_failed_transition_hands_the_driver_back_in_its_old_mode() {
        let mut i2c =
            I2cMock::new(&[write(Command::StartPeriodicMeasurement, &[]).with_error(nack())]);
        // The write failed, so the driver must not wait afterwards.
        let mut delay = CheckedDelay::new(&[]);

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let error = device.periodic_measurement_start().await.unwrap_err();
            assert_matches!(error.error, Error::I2c(ErrorKind::NoAcknowledge(_)));
            // Still idle, so an idle-only command is still callable on it.
            let (_error, _device) = error.into_parts();
        });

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
            async |mut device| {
                assert_eq!(
                    device.measure_singleshot_raw().await.unwrap(),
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
            async |mut device| {
                let measurement = device.measure_singleshot_rht_only_raw().await.unwrap();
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

        futures::executor::block_on(async {
            let device: Scd4x<_, _, Scd41, Idle> = Scd4x::new(&mut i2c, &mut delay);
            let device = device.power_down().await.unwrap();
            let mut device = device.wake_up().await;
            // The datasheet's way of confirming the sensor really woke up.
            assert_eq!(device.serial_number().await.unwrap(), 0x0000_1234_5678);
        });

        i2c.done();
        delay.done();
    }

    #[test]
    fn test_wake_up_ignores_whatever_the_bus_makes_of_it() {
        // The sensor does not acknowledge wake_up, and HALs disagree on what
        // the missing acknowledgement looks like: a NACK kind on some, a bus
        // error on others. None of it is reportable, so none of it is
        // reported — and the wait happens regardless, because the sensor may
        // well have acted on the command.
        for error in [
            None,
            Some(nack()),
            Some(ErrorKind::Bus),
            Some(ErrorKind::Other),
        ] {
            let mut transaction = write(Command::WakeUp, &[]);
            if let Some(error) = error {
                transaction = transaction.with_error(error);
            }
            let mut i2c = I2cMock::new(&[transaction]);
            let mut delay = CheckedDelay::new(&[wait_ms(30)]);

            futures::executor::block_on(async {
                let device: Scd4x<&mut I2cMock, &mut CheckedDelay, Scd41, Sleep> = Scd4x {
                    i2c: &mut i2c,
                    address: I2C_ADDRESS,
                    delay: &mut delay,
                    variant: PhantomData,
                    mode: PhantomData,
                };
                let _device = device.wake_up().await;
            });

            i2c.done();
            delay.done();
        }
    }

    #[test]
    fn test_recover_walks_the_sensor_back_from_every_state() {
        // Wake it in case it is asleep, stop any measurement, then reinit —
        // in that order, because a sleeping sensor answers nothing and the
        // datasheet requires the stop before the reinit.
        run::<Scd41, _>(
            &[
                write(Command::WakeUp, &[]),
                write(Command::StopPeriodicMeasurement, &[]),
                write(Command::Reinit, &[]),
            ],
            &[wait_ms(30), wait_ms(500), wait_ms(30)],
            async |mut device| device.recover().await.unwrap(),
        );
    }

    #[test]
    fn test_recover_does_not_send_wake_up_to_an_scd40() {
        // The SCD40 has no sleep state, so there is nothing to wake and no
        // `wake_up` command it would understand.
        run::<Scd40, _>(
            &[
                write(Command::StopPeriodicMeasurement, &[]),
                write(Command::Reinit, &[]),
            ],
            &[wait_ms(500), wait_ms(30)],
            async |mut device| device.recover().await.unwrap(),
        );
    }

    #[test]
    fn test_recover_ignores_the_commands_whose_failure_says_nothing() {
        // A sensor that was already idle has no reason to answer either of
        // the first two, and the waits still have to happen.
        run::<Scd41, _>(
            &[
                write(Command::WakeUp, &[]).with_error(nack()),
                write(Command::StopPeriodicMeasurement, &[]).with_error(nack()),
                write(Command::Reinit, &[]),
            ],
            &[wait_ms(30), wait_ms(500), wait_ms(30)],
            async |mut device| device.recover().await.unwrap(),
        );
    }

    #[test]
    fn test_recover_reports_a_failed_reinit() {
        // The one command in the sequence that a working sensor must answer.
        run::<Scd41, _>(
            &[
                write(Command::WakeUp, &[]),
                write(Command::StopPeriodicMeasurement, &[]),
                write(Command::Reinit, &[]).with_error(nack()),
            ],
            &[wait_ms(30), wait_ms(500)],
            async |mut device| {
                assert_matches!(
                    device.recover().await,
                    Err(Error::I2c(ErrorKind::NoAcknowledge(_)))
                );
            },
        );
    }

    #[test]
    fn test_singleshot_measurement_start_does_not_wait_for_the_measurement() {
        // The whole point of the split: the 5 s belongs to the caller, so the
        // only delay here is the 1 ms the read-out costs.
        run::<Scd41, _>(
            &[
                write(Command::MeasureSingleShot, &[]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            ],
            &[wait_ms(1)],
            async |device| {
                let mut pending = device.singleshot_measurement_start().await.unwrap();
                assert_eq!(
                    pending.measurement_duration(),
                    core::time::Duration::from_secs(5)
                );
                assert_eq!(
                    pending.singleshot_measurement_fetch_raw().await.unwrap(),
                    EXAMPLE_MEASUREMENT
                );
                // Costs nothing and sends nothing.
                let _idle = pending.singleshot_measurement_finish();
            },
        );
    }

    #[test]
    fn test_singleshot_rht_only_measurement_start_reports_the_shorter_duration() {
        run::<Scd43, _>(
            &[write(Command::MeasureSingleShotRhtOnly, &[])],
            &[],
            async |device| {
                let pending = device
                    .singleshot_rht_only_measurement_start()
                    .await
                    .unwrap();
                assert_eq!(
                    pending.measurement_duration(),
                    core::time::Duration::from_millis(50)
                );
                let _idle = pending.singleshot_measurement_finish();
            },
        );
    }

    #[test]
    fn test_a_pending_singleshot_can_be_polled_and_retried() {
        // Everything the datasheet allows alongside a measurement is
        // reachable while one is pending, and a fetch that came too early
        // leaves the driver where it was so it can simply be tried again.
        run::<Scd41, _>(
            &[
                write(Command::MeasureSingleShot, &[]),
                write(Command::GetDataReadyStatus, &[]),
                read(&[0x8000]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, vec![0; 9]).with_error(nack()),
                write(Command::GetDataReadyStatus, &[]),
                read(&[0x8001]),
                write(Command::ReadMeasurement, &[]),
                Transaction::read(I2C_ADDRESS, EXAMPLE_MEASUREMENT.into()),
            ],
            &[wait_ms(1), wait_ms(1), wait_ms(1), wait_ms(1)],
            async |device| {
                let mut pending = device.singleshot_measurement_start().await.unwrap();
                assert!(!pending.data_ready().await.unwrap());
                assert_matches!(
                    pending.singleshot_measurement_fetch_raw().await,
                    Err(Error::I2c(ErrorKind::NoAcknowledge(_)))
                );
                assert!(pending.data_ready().await.unwrap());
                assert_eq!(
                    pending.singleshot_measurement_fetch_raw().await.unwrap(),
                    EXAMPLE_MEASUREMENT
                );
                let _idle = pending.singleshot_measurement_finish();
            },
        );
    }

    #[test]
    fn test_failed_singleshot_start_hands_the_driver_back_idle() {
        run::<Scd41, _>(
            &[
                write(Command::MeasureSingleShot, &[]).with_error(nack()),
                write(Command::GetSerialNumber, &[]),
                read(&[0xf896, 0x9f07, 0x3bbe]),
            ],
            &[wait_ms(1)],
            async |device| {
                let error = device.singleshot_measurement_start().await.unwrap_err();
                assert_matches!(error.error, Error::I2c(ErrorKind::NoAcknowledge(_)));
                // Still idle, so an idle-only command is still callable.
                let (_error, mut device) = error.into_parts();
                device.serial_number().await.unwrap();
            },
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
            async |mut device| {
                // A board that turns out to be populated with an SCD41 can be
                // driven as one, single shot included.
                assert_eq!(
                    device.sensor_variant().await.unwrap().variant(),
                    Some(Variant::Scd41)
                );
                let mut device = device.into_variant::<Scd41>();
                assert_eq!(
                    device.measure_singleshot_raw().await.unwrap(),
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
            async |mut device| {
                assert_matches!(device.measure_singleshot_raw().await, Err(Error::Crc));
            },
        );
    }
}

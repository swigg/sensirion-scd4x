use core::time::Duration;

use sensirion_core::SensirionCommand;

/// Minimum wait time between two commands.
///
/// The datasheet gives a 1 ms maximum command duration for every command that
/// is not called out with a longer one, and "not applicable" for the two
/// start-measurement commands, which return immediately.
const MIN_WAIT_BETWEEN_COMMANDS: Duration = Duration::from_millis(1);

/// Enumeration of all possible commands (datasheet table 9).
///
/// Commands that exist only on the SCD41 and SCD43 are constructed only from
/// impl blocks bounded on [`SingleShotVariant`](crate::SingleShotVariant), so
/// an SCD40 driver cannot send them.
#[derive(Debug, Copy, Clone)]
pub(crate) enum Command {
    /// Start the periodic measurement mode, 5 s signal update interval.
    StartPeriodicMeasurement,

    /// Start the low power periodic measurement mode, ~30 s signal update
    /// interval.
    StartLowPowerPeriodicMeasurement,

    /// Read the CO2, temperature and relative humidity output.
    ReadMeasurement,

    /// Return a sensor in either periodic measurement mode to idle.
    StopPeriodicMeasurement,

    /// Write the temperature offset used to compensate the RH/T output.
    SetTemperatureOffset,

    /// Read the temperature offset.
    GetTemperatureOffset,

    /// Write the sensor altitude used for pressure compensation.
    SetSensorAltitude,

    /// Read the sensor altitude.
    GetSensorAltitude,

    /// Write the ambient pressure used for pressure compensation.
    ///
    /// Shares its command code with [`GetAmbientPressure`](Self::GetAmbientPressure);
    /// the read/write bit of the I2C header tells the two apart.
    SetAmbientPressure,

    /// Read the ambient pressure.
    GetAmbientPressure,

    /// Recalibrate against an externally obtained CO2 reference, returning
    /// the correction that was applied.
    PerformForcedRecalibration,

    /// Enable or disable automatic self calibration (ASC).
    SetAutomaticSelfCalibrationEnabled,

    /// Read whether automatic self calibration is enabled.
    GetAutomaticSelfCalibrationEnabled,

    /// Write the CO2 concentration the ASC algorithm assumes as its
    /// lower-bound background.
    SetAutomaticSelfCalibrationTarget,

    /// Read the ASC baseline target concentration.
    GetAutomaticSelfCalibrationTarget,

    /// Write the ASC initial period, in hours (SCD41 and SCD43 only).
    SetAutomaticSelfCalibrationInitialPeriod,

    /// Read the ASC initial period, in hours (SCD41 and SCD43 only).
    GetAutomaticSelfCalibrationInitialPeriod,

    /// Write the ASC standard period, in hours (SCD41 and SCD43 only).
    SetAutomaticSelfCalibrationStandardPeriod,

    /// Read the ASC standard period, in hours (SCD41 and SCD43 only).
    GetAutomaticSelfCalibrationStandardPeriod,

    /// Poll whether a measurement is ready to be read out.
    GetDataReadyStatus,

    /// Store the current configuration in the sensor's EEPROM.
    PersistSettings,

    /// Read the unique 48-bit serial number.
    GetSerialNumber,

    /// Run the end-of-line self test.
    PerformSelfTest,

    /// Reset the EEPROM configuration and erase the FRC and ASC history.
    PerformFactoryReset,

    /// Reload the user settings from EEPROM.
    Reinit,

    /// Read which sensor of the family this is.
    GetSensorVariant,

    /// Measure CO2, relative humidity and temperature on demand
    /// (SCD41 and SCD43 only).
    MeasureSingleShot,

    /// Measure relative humidity and temperature only, on demand
    /// (SCD41 and SCD43 only).
    MeasureSingleShotRhtOnly,

    /// Put the sensor from idle into sleep (SCD41 and SCD43 only).
    PowerDown,

    /// Wake the sensor from sleep into idle (SCD41 and SCD43 only).
    ///
    /// The sensor does not acknowledge this command; see
    /// [`wake_up`](crate::blocking::Scd4x::wake_up).
    WakeUp,
}

impl SensirionCommand for Command {
    fn code(&self) -> u16 {
        match *self {
            Command::StartPeriodicMeasurement => 0x21b1,
            Command::StartLowPowerPeriodicMeasurement => 0x21ac,
            Command::ReadMeasurement => 0xec05,
            Command::StopPeriodicMeasurement => 0x3f86,
            Command::SetTemperatureOffset => 0x241d,
            Command::GetTemperatureOffset => 0x2318,
            Command::SetSensorAltitude => 0x2427,
            Command::GetSensorAltitude => 0x2322,
            // One code for both directions, distinguished by the read/write
            // bit of the I2C header (datasheet section 3.7.5).
            Command::SetAmbientPressure | Command::GetAmbientPressure => 0xe000,
            Command::PerformForcedRecalibration => 0x362f,
            Command::SetAutomaticSelfCalibrationEnabled => 0x2416,
            Command::GetAutomaticSelfCalibrationEnabled => 0x2313,
            Command::SetAutomaticSelfCalibrationTarget => 0x243a,
            Command::GetAutomaticSelfCalibrationTarget => 0x233f,
            Command::SetAutomaticSelfCalibrationInitialPeriod => 0x2445,
            Command::GetAutomaticSelfCalibrationInitialPeriod => 0x2340,
            Command::SetAutomaticSelfCalibrationStandardPeriod => 0x244e,
            Command::GetAutomaticSelfCalibrationStandardPeriod => 0x234b,
            Command::GetDataReadyStatus => 0xe4b8,
            Command::PersistSettings => 0x3615,
            Command::GetSerialNumber => 0x3682,
            Command::PerformSelfTest => 0x3639,
            Command::PerformFactoryReset => 0x3632,
            Command::Reinit => 0x3646,
            Command::GetSensorVariant => 0x202f,
            Command::MeasureSingleShot => 0x219d,
            Command::MeasureSingleShotRhtOnly => 0x2196,
            Command::PowerDown => 0x36e0,
            Command::WakeUp => 0x36f6,
        }
    }

    /// How long to wait after issuing a command before the sensor is ready
    /// for the next bus transaction (result read-out or the next command).
    ///
    /// These are the datasheet's maximum command durations (table 9). The two
    /// start-measurement commands are listed as "not applicable" because the
    /// sensor is ready for the next command straight away; they still take
    /// the minimum inter-command wait.
    fn execution_time(&self) -> Duration {
        match *self {
            Command::StopPeriodicMeasurement => Duration::from_millis(500),
            Command::PerformForcedRecalibration => Duration::from_millis(400),
            Command::PersistSettings => Duration::from_millis(800),
            Command::PerformSelfTest => Duration::from_millis(10_000),
            Command::PerformFactoryReset => Duration::from_millis(1_200),
            Command::Reinit | Command::WakeUp => Duration::from_millis(30),
            Command::MeasureSingleShot => Duration::from_millis(5_000),
            Command::MeasureSingleShotRhtOnly => Duration::from_millis(50),
            _ => MIN_WAIT_BETWEEN_COMMANDS,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Expected values are copied from the datasheet (table 9 and the
    // per-command tables in sections 3.6 to 3.11), not derived from
    // `Command::code`, so a mistake in the table cannot agree with itself.

    #[test]
    fn test_codes_match_datasheet() {
        for (command, code) in [
            (Command::StartPeriodicMeasurement, 0x21b1),
            (Command::StartLowPowerPeriodicMeasurement, 0x21ac),
            (Command::ReadMeasurement, 0xec05),
            (Command::StopPeriodicMeasurement, 0x3f86),
            (Command::SetTemperatureOffset, 0x241d),
            (Command::GetTemperatureOffset, 0x2318),
            (Command::SetSensorAltitude, 0x2427),
            (Command::GetSensorAltitude, 0x2322),
            (Command::SetAmbientPressure, 0xe000),
            (Command::GetAmbientPressure, 0xe000),
            (Command::PerformForcedRecalibration, 0x362f),
            (Command::SetAutomaticSelfCalibrationEnabled, 0x2416),
            (Command::GetAutomaticSelfCalibrationEnabled, 0x2313),
            (Command::SetAutomaticSelfCalibrationTarget, 0x243a),
            (Command::GetAutomaticSelfCalibrationTarget, 0x233f),
            (Command::SetAutomaticSelfCalibrationInitialPeriod, 0x2445),
            (Command::GetAutomaticSelfCalibrationInitialPeriod, 0x2340),
            (Command::SetAutomaticSelfCalibrationStandardPeriod, 0x244e),
            (Command::GetAutomaticSelfCalibrationStandardPeriod, 0x234b),
            (Command::GetDataReadyStatus, 0xe4b8),
            (Command::PersistSettings, 0x3615),
            (Command::GetSerialNumber, 0x3682),
            (Command::PerformSelfTest, 0x3639),
            (Command::PerformFactoryReset, 0x3632),
            (Command::Reinit, 0x3646),
            (Command::GetSensorVariant, 0x202f),
            (Command::MeasureSingleShot, 0x219d),
            (Command::MeasureSingleShotRhtOnly, 0x2196),
            (Command::PowerDown, 0x36e0),
            (Command::WakeUp, 0x36f6),
        ] {
            assert_eq!(command.code(), code, "{command:?}");
        }
    }

    #[test]
    fn test_execution_times_match_datasheet() {
        for (command, millis) in [
            (Command::StopPeriodicMeasurement, 500),
            (Command::PerformForcedRecalibration, 400),
            (Command::PersistSettings, 800),
            (Command::PerformSelfTest, 10_000),
            (Command::PerformFactoryReset, 1_200),
            (Command::Reinit, 30),
            (Command::WakeUp, 30),
            (Command::MeasureSingleShot, 5_000),
            (Command::MeasureSingleShotRhtOnly, 50),
        ] {
            assert_eq!(
                command.execution_time(),
                Duration::from_millis(millis),
                "{command:?}"
            );
        }
    }

    #[test]
    fn test_remaining_commands_take_the_minimum_wait() {
        // Everything the datasheet does not give a longer duration for, the
        // two "not applicable" start commands included.
        for command in [
            Command::StartPeriodicMeasurement,
            Command::StartLowPowerPeriodicMeasurement,
            Command::ReadMeasurement,
            Command::SetTemperatureOffset,
            Command::GetTemperatureOffset,
            Command::SetSensorAltitude,
            Command::GetSensorAltitude,
            Command::SetAmbientPressure,
            Command::GetAmbientPressure,
            Command::SetAutomaticSelfCalibrationEnabled,
            Command::GetAutomaticSelfCalibrationEnabled,
            Command::SetAutomaticSelfCalibrationTarget,
            Command::GetAutomaticSelfCalibrationTarget,
            Command::SetAutomaticSelfCalibrationInitialPeriod,
            Command::GetAutomaticSelfCalibrationInitialPeriod,
            Command::SetAutomaticSelfCalibrationStandardPeriod,
            Command::GetAutomaticSelfCalibrationStandardPeriod,
            Command::GetDataReadyStatus,
            Command::GetSerialNumber,
            Command::GetSensorVariant,
            Command::PowerDown,
        ] {
            assert_eq!(
                command.execution_time(),
                MIN_WAIT_BETWEEN_COMMANDS,
                "{command:?}"
            );
        }
    }
}

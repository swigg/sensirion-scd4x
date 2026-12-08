//! Bus traffic for the mocked I2C bus the examples run against.
//!
//! Shared by `examples/blocking.rs` and `examples/asynchronous.rs` so that
//! the only visible difference between them is the `.await`. None of this is
//! needed on real hardware, where the sensor answers for itself: the CRC byte
//! after every word is the sensor's, and the driver checks each one.
//!
//! Not an example target itself — Cargo only picks up `examples/*.rs` and
//! `examples/*/main.rs`.

use embedded_hal_mock::eh1::i2c::Transaction;
use sensirion_i2c::crc8;
use sensirion_scd4x::{AmbientPressure, TemperatureOffset, I2C_ADDRESS};

/// How many measurements the examples fetch before stopping.
pub const MEASUREMENTS: usize = 3;

/// The temperature offset the examples configure: 6.2 °C, as a sensor sitting
/// in a warm enclosure might need.
pub fn temperature_offset() -> TemperatureOffset {
    TemperatureOffset::from_milli_celsius(6_200)
}

/// The ambient pressure the examples configure, from the datasheet's own
/// example: 98'700 Pa.
pub fn ambient_pressure() -> AmbientPressure {
    AmbientPressure::from_pascals(98_700).expect("in the datasheet's own range")
}

/// The bus traffic the driver is expected to produce, in order.
pub fn expectations() -> Vec<Transaction> {
    let mut transactions = vec![
        // `recover` first, so the driver's idea of "idle" is the sensor's:
        // wake it in case it was asleep, stop any measurement it was still
        // running, then reload its settings. A sensor that was already idle
        // answers the first two with a NACK, which the driver expects; the
        // mock ACKs them, which it is equally happy with.
        Transaction::write(I2C_ADDRESS, command(0x36f6, &[])),
        Transaction::write(I2C_ADDRESS, command(0x3f86, &[])),
        Transaction::write(I2C_ADDRESS, command(0x3646, &[])),
        // Serial number: three words, the datasheet's example value.
        Transaction::write(I2C_ADDRESS, command(0x3682, &[])),
        Transaction::read(I2C_ADDRESS, words(&[0xf896, 0x9f07, 0x3bbe])),
        // Which sensor is this? Bits 15..12 of 0x1440 say SCD41.
        Transaction::write(I2C_ADDRESS, command(0x202f, &[])),
        Transaction::read(I2C_ADDRESS, words(&[0x1440])),
        // Temperature offset and ambient pressure, then persist the former.
        Transaction::write(
            I2C_ADDRESS,
            command(0x241d, &[temperature_offset().ticks()]),
        ),
        Transaction::write(
            I2C_ADDRESS,
            command(0xe000, &[ambient_pressure().hecto_pascals()]),
        ),
        Transaction::write(I2C_ADDRESS, command(0x3615, &[])),
        // Start measuring.
        Transaction::write(I2C_ADDRESS, command(0x21b1, &[])),
    ];

    // Each fetch is a data ready poll followed by a read-out. The CO2 figures
    // drift upwards the way a closed room's would.
    for index in 0..MEASUREMENTS {
        transactions.extend([
            Transaction::write(I2C_ADDRESS, command(0xe4b8, &[])),
            // Low 11 bits nonzero: a measurement is waiting.
            Transaction::read(I2C_ADDRESS, words(&[0x8001])),
            Transaction::write(I2C_ADDRESS, command(0xec05, &[])),
            Transaction::read(
                I2C_ADDRESS,
                words(&[
                    620 + 15 * index as u16,
                    // 0x6667 is the datasheet's 25 °C, 0x5eb9 its 37 %RH.
                    0x6667,
                    0x5eb9,
                ]),
            ),
        ]);
    }

    // Stop measuring, which returns the driver to idle.
    transactions.push(Transaction::write(I2C_ADDRESS, command(0x3f86, &[])));

    transactions
}

/// A command code followed by each argument and its CRC.
fn command(code: u16, args: &[u16]) -> Vec<u8> {
    let mut bytes = code.to_be_bytes().to_vec();
    bytes.extend(words(args));
    bytes
}

/// Words as the sensor sends them: two bytes each, followed by a CRC.
fn words(values: &[u16]) -> Vec<u8> {
    values
        .iter()
        .flat_map(|value| {
            let bytes = value.to_be_bytes();
            [bytes[0], bytes[1], crc8::calculate(&bytes)]
        })
        .collect()
}

//! The async driver, start to finish, against a mocked I2C bus so that it
//! runs anywhere:
//!
//! ```text
//! cargo run --example asynchronous --features embedded-hal-async
//! ```
//!
//! This is `examples/blocking.rs` with `.await` added and the body moved into
//! an async block — diff the two. `futures`' executor stands in for a real
//! runtime here; on a target this would be an embassy task.
//!
//! On real hardware, replace `i2c::Mock` with your platform's
//! `embedded-hal-async` I2C bus and `NoopDelay` with its delay provider.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_mock::eh1::{delay::NoopDelay, i2c::Mock as I2cMock};
use sensirion_scd4x::{asynchronous::Scd41Driver, Periodic, PeriodicMode};

#[path = "shared/transactions.rs"]
mod transactions;

use transactions::{ambient_pressure, expectations, temperature_offset, MEASUREMENTS};

fn main() {
    let mut i2c = I2cMock::new(&expectations());

    futures::executor::block_on(async {
        let mut sensor = Scd41Driver::new(&mut i2c, NoopDelay::new());

        // ---- everything below is what you write on real hardware --------

        // Not every application needs this, but one whose MCU can restart
        // without its sensor does: after a watchdog reset the sensor may
        // still be measuring or asleep, and the driver has no way to tell.
        // This walks it back to idle and reports whether it is answering at
        // all.
        sensor.recover().await.unwrap();

        println!(
            "serial number: {:#014x}",
            sensor.serial_number().await.unwrap()
        );
        println!("sensor variant: {}", sensor.sensor_variant().await.unwrap());

        // The driver starts idle, which is the only mode the datasheet allows
        // configuration in — so these calls cannot be made in the wrong
        // order.
        sensor
            .set_temperature_offset(temperature_offset())
            .await
            .unwrap();

        // Pressure compensation matters more than it sounds: the CO2 reading
        // depends on it. This one is never kept in the EEPROM, so it has to
        // be set again after every power cycle.
        sensor
            .set_ambient_pressure(ambient_pressure())
            .await
            .unwrap();

        // The offset, on the other hand, is worth persisting once.
        sensor.persist_settings().await.unwrap();

        // Starting a measurement consumes the idle driver and hands back one
        // whose methods are the five commands the datasheet permits while the
        // sensor is measuring. Calling `persist_settings` on it would not
        // compile.
        let mut sensor = sensor.periodic_measurement_start().await.unwrap();

        let mut timer = NoopDelay::new();
        for _ in 0..MEASUREMENTS {
            // On hardware this awaits 5 s; `NoopDelay` returns at once, which
            // is why the example finishes immediately.
            timer
                .delay_ms(Periodic::SIGNAL_UPDATE_INTERVAL.as_millis() as u32)
                .await;

            // Polling this is the alternative to letting a too-early fetch be
            // NACKed by the sensor.
            if !sensor.data_ready().await.unwrap() {
                continue;
            }

            let measurement = sensor.periodic_measurement_fetch().await.unwrap();
            println!(
                "CO2 {} ppm, {:.1} °C, {:.1} %RH",
                measurement.co2,
                measurement.temperature.as_celsius(),
                measurement.relative_humidity.as_percent(),
            );
        }

        // Stopping gives back an idle driver, so the configuration commands
        // are reachable again.
        let _sensor = sensor.periodic_measurement_stop().await.unwrap();

        // ---- end of the part that is the same on hardware ---------------
    });

    i2c.done();
}

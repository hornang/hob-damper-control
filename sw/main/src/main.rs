#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{Config as I2cConfig, I2c};
use embassy_time::{Delay, Duration, Timer};
use embedded_hal::digital::{OutputPin, PinState};
use sdp8xx::Sdp8xx;
use {defmt_rtt as _, panic_probe as _};

const SDP_ADDR: u8 = 0x25;

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    let p = embassy_rp::init(Default::default());
    let mut pin = Output::new(p.PIN_21, Level::Low);

    let i2c = I2c::new_blocking(p.I2C0, p.PIN_1, p.PIN_0, I2cConfig::default());
    let sdp = Sdp8xx::new(i2c, SDP_ADDR, Delay);
    let mut sdp = match sdp.start_sampling_differential_pressure(true) {
        Ok(s) => s,
        Err(_) => {
            defmt::error!("SDP start_sampling failed");
            panic!();
        }
    };

    loop {
        match sdp.read_continuous_sample() {
            Ok(sample) => {
                defmt::info!(
                    "Pressure: {=f32} Pa, Temp: {=f32} C",
                    sample.get_differential_pressure(),
                    sample.get_temperature()
                );

                let high = match sample.get_differential_pressure() {
                    p if p > 100.0 => PinState::High,

                    _ => PinState::Low,
                };

                defmt::info!("Pressure: {=f32} Pa", sample.get_differential_pressure());

                pin.set_state(high);
            }
            Err(_) => defmt::error!("SDP read failed"),
        }

        Timer::after(Duration::from_millis(100)).await;
    }
}

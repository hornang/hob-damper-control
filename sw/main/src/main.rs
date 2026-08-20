#![no_std]
#![no_main]

use controller::{
    CascadeConfig, CascadeController, DamperCommand, LimitTrigger, LimitTriggerConfig,
};
use embassy_executor::Spawner;
use embassy_rp::gpio::{Level, Output};
use embassy_rp::i2c::{Config as I2cConfig, I2c};
use embassy_time::{Delay, Duration, Timer};
use sdp8xx::Sdp8xx;
use {defmt_rtt as _, panic_probe as _};

const SDP_ADDR: u8 = 0x25;
const SAMPLE_PERIOD_MS: u64 = 100;
const DAMPER_TRAVEL_TIME_S: f32 = 40.0;
const PRESSURE_TRIGGER_HIGH_PA: f32 = 70.0;
const POSITION_TRIGGER_HIGH: f32 = 0.8;
const PRESSURE_TRIGGER_LOW_PA: f32 = 10.0;
const POSITION_TRIGGER_LOW: f32 = 0.5;
// Drive against the closed end stop a bit longer than full travel so
// that the actuator is guaranteed to be at position 0.0 at startup.
const HOMING_DURATION_MS: u64 = 30_000;

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    let p = embassy_rp::init(Default::default());

    let mut open_pin = Output::new(p.PIN_21, Level::High);
    let mut close_pin = Output::new(p.PIN_20, Level::High);
    let mut house_fan = Output::new(p.PIN_19, Level::High);
    let mut output_enable_inverse = Output::new(p.PIN_22, Level::Low);

    let i2c = I2c::new_blocking(p.I2C0, p.PIN_1, p.PIN_0, I2cConfig::default());
    let sdp = Sdp8xx::new(i2c, SDP_ADDR, Delay);
    let mut sdp = match sdp.start_sampling_differential_pressure(true) {
        Ok(s) => s,
        Err(_) => {
            defmt::error!("SDP start_sampling failed");
            panic!();
        }
    };

    /* defmt::info!("Homing damper to closed position");
    close_pin.set_high();
    Timer::after(Duration::from_millis(HOMING_DURATION_MS)).await;
    close_pin.set_low(); */

    let mut ctrl = CascadeController::new(CascadeConfig {
        kp: 0.01,
        ki: 0.005,
        kd: 0.0,
        sample_time_s: (SAMPLE_PERIOD_MS as f32) / 1000.0,
        damper_travel_time_s: DAMPER_TRAVEL_TIME_S,
        position_deadband: 0.01,
        initial_position: 0.0,
        pressure_setpoint: 0.0,
        pressure_filter_tc_s: 0.5,
        inner_gain: 10.0,
        inner_pwm_period_samples: 20,
        inner_pwm_min_pulse_samples: 2,
    });

    let mut pressure_trigger = LimitTrigger::new(LimitTriggerConfig {
        pressure_high: PRESSURE_TRIGGER_HIGH_PA,
        position_high: POSITION_TRIGGER_HIGH,
        pressure_low: PRESSURE_TRIGGER_LOW_PA,
        position_low: POSITION_TRIGGER_LOW,
    });

    defmt::info!("Entering control loop");
    loop {
        match sdp.read_continuous_sample() {
            Ok(sample) => {
                let pressure = sample.get_differential_pressure();
                let cmd = ctrl.update(pressure);
                apply_command(cmd, &mut open_pin, &mut close_pin);

                let triggered =
                    pressure_trigger.update(ctrl.filtered_pressure(), ctrl.estimated_position());
                apply_trigger(triggered, &mut house_fan);

                defmt::info!(
                    "p={=f32}\tPa pos={=f32}\tsp={=f32}\tcmd={} trig={=bool}",
                    ctrl.filtered_pressure(),
                    ctrl.estimated_position(),
                    ctrl.position_setpoint(),
                    command_str(cmd),
                    triggered,
                );
            }
            Err(_) => {
                defmt::error!("SDP read failed; stopping actuator");
                apply_command(DamperCommand::Stop, &mut open_pin, &mut close_pin);
                apply_trigger(false, &mut house_fan);
            }
        }

        Timer::after(Duration::from_millis(SAMPLE_PERIOD_MS)).await;
    }
}

fn apply_command<'a>(cmd: DamperCommand, open_pin: &mut Output<'a>, close_pin: &mut Output<'a>) {
    match cmd {
        DamperCommand::Open => {
            close_pin.set_high();
            open_pin.set_low();
        }
        DamperCommand::Close => {
            open_pin.set_high();
            close_pin.set_low();
        }
        DamperCommand::Stop => {
            open_pin.set_high();
            close_pin.set_high();
        }
    }
}

fn apply_trigger<'a>(active: bool, pin: &mut Output<'a>) {
    // Active-low polarity, matching the relay outputs.
    if active {
        pin.set_low();
    } else {
        pin.set_high();
    }
}

fn command_str(cmd: DamperCommand) -> &'static str {
    match cmd {
        DamperCommand::Open => "open",
        DamperCommand::Close => "close",
        DamperCommand::Stop => "stop",
    }
}

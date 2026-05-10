#![cfg_attr(not(test), no_std)]

use core::time::Duration;
use discrete_pid::{pid, time};

/// Digital output command for the damper actuator. The actuator has
/// two relays (open / close); both off means the motor is stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DamperCommand {
    Open,
    Close,
    Stop,
}

/// Estimates damper position by integrating the time spent driving in
/// each direction. There is no position feedback from the actuator, so
/// this estimate drifts over long horizons; it is intended to be reset
/// by driving fully to one of the end stops periodically.
///
/// Position is normalized: 0.0 = fully closed, 1.0 = fully open.
pub struct PositionEstimator {
    position: f32,
    travel_time_s: f32,
}

impl PositionEstimator {
    pub fn new(travel_time_s: f32, initial_position: f32) -> Self {
        Self {
            position: initial_position.clamp(0.0, 1.0),
            travel_time_s,
        }
    }

    pub fn position(&self) -> f32 {
        self.position
    }

    pub fn reset(&mut self, position: f32) {
        self.position = position.clamp(0.0, 1.0);
    }

    /// Update the estimate given the command applied for the last
    /// `dt_s` seconds.
    pub fn update(&mut self, command: DamperCommand, dt_s: f32) {
        let speed = 1.0 / self.travel_time_s;
        let delta = match command {
            DamperCommand::Open => speed * dt_s,
            DamperCommand::Close => -speed * dt_s,
            DamperCommand::Stop => 0.0,
        };
        self.position = (self.position + delta).clamp(0.0, 1.0);
    }
}

/// Inner control loop: bang-bang with a symmetric deadband around the
/// position setpoint. The deadband must be wider than the distance
/// travelled in one sample, otherwise the actuator will chatter.
pub struct InnerPositionController {
    deadband: f32,
}

impl InnerPositionController {
    pub fn new(deadband: f32) -> Self {
        Self { deadband }
    }

    pub fn compute(&self, setpoint: f32, estimated: f32) -> DamperCommand {
        let error = setpoint - estimated;
        if error > self.deadband {
            DamperCommand::Open
        } else if error < -self.deadband {
            DamperCommand::Close
        } else {
            DamperCommand::Stop
        }
    }
}

/// Outer control loop: PID that maps differential pressure to a
/// desired damper position in [0.0, 1.0].
///
/// Sign convention: opening the damper *reduces* the duct pressure,
/// so the process gain is negative. We feed the PID with negated
/// pressure values so that a positive error corresponds to "open
/// more", which is what the inner loop expects.
pub struct OuterPressureController {
    controller: pid::FuncPidController<f32>,
    ctx: pid::PidContext<time::SecondsF64, f32>,
    timestamp: time::SecondsF64,
    sample_time_s: f32,
}

impl OuterPressureController {
    pub fn new(kp: f32, ki: f32, kd: f32, sample_time_s: f32) -> Self {
        let cfg = pid::PidConfigBuilder::<f32>::default()
            .kp(kp)
            .ki(ki)
            .kd(kd)
            .sample_time(Duration::from_micros((sample_time_s * 1_000_000.0) as u64))
            .filter_tc(0.1)
            .output_limits(0.0, 1.0)
            .build()
            .expect("invalid outer-loop PID configuration");
        Self {
            controller: pid::FuncPidController::new(cfg),
            ctx: pid::PidContext::new_uninit(),
            timestamp: time::SecondsF64(0.0),
            sample_time_s,
        }
    }

    pub fn compute(&mut self, pressure: f32, setpoint: f32) -> f32 {
        let (output, new_ctx) =
            self.controller
                .compute(self.ctx, -pressure, -setpoint, self.timestamp, None);
        self.ctx = new_ctx;
        self.timestamp.0 += self.sample_time_s as f64;
        output
    }
}

/// Cascade controller wiring the outer pressure loop, the inner
/// position loop, and the position estimator together.
///
/// Call [`CascadeController::update`] once per sample interval with
/// the latest pressure measurement to get the digital command for
/// the next interval.
pub struct CascadeController {
    outer: OuterPressureController,
    inner: InnerPositionController,
    estimator: PositionEstimator,
    pressure_setpoint: f32,
    sample_time_s: f32,
    last_command: DamperCommand,
}

pub struct CascadeConfig {
    /// Outer loop proportional gain. Units: position-fraction per Pa.
    pub kp: f32,
    /// Outer loop integral gain. Units: position-fraction per (Pa·s).
    pub ki: f32,
    /// Outer loop derivative gain. Units: position-fraction per (Pa/s).
    pub kd: f32,
    /// How often [`CascadeController::update`] is called, in seconds.
    pub sample_time_s: f32,
    /// Time for the damper to travel from fully closed to fully open.
    pub damper_travel_time_s: f32,
    /// Position deadband for the inner loop, as a fraction of full
    /// travel. Must be larger than `sample_time_s / damper_travel_time_s`.
    pub position_deadband: f32,
    /// Initial estimated position; safest to assume 0.0 (closed) and
    /// drive the actuator against the closed end stop at startup.
    pub initial_position: f32,
    /// Target differential pressure in Pa.
    pub pressure_setpoint: f32,
}

impl CascadeController {
    pub fn new(cfg: CascadeConfig) -> Self {
        Self {
            outer: OuterPressureController::new(cfg.kp, cfg.ki, cfg.kd, cfg.sample_time_s),
            inner: InnerPositionController::new(cfg.position_deadband),
            estimator: PositionEstimator::new(cfg.damper_travel_time_s, cfg.initial_position),
            pressure_setpoint: cfg.pressure_setpoint,
            sample_time_s: cfg.sample_time_s,
            last_command: DamperCommand::Stop,
        }
    }

    pub fn set_pressure_setpoint(&mut self, setpoint: f32) {
        self.pressure_setpoint = setpoint;
    }

    pub fn estimated_position(&self) -> f32 {
        self.estimator.position()
    }

    /// Reset the position estimate, e.g. after driving to a known
    /// end stop.
    pub fn set_estimated_position(&mut self, position: f32) {
        self.estimator.reset(position);
    }

    pub fn update(&mut self, pressure: f32) -> DamperCommand {
        // Account for the motion that happened during the last sample
        // interval before deciding on the next command.
        self.estimator.update(self.last_command, self.sample_time_s);

        let desired_position = self.outer.compute(pressure, self.pressure_setpoint);
        let command = self
            .inner
            .compute(desired_position, self.estimator.position());
        self.last_command = command;
        command
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn estimator_opens_at_correct_rate() {
        let mut e = PositionEstimator::new(25.0, 0.0);
        for _ in 0..125 {
            e.update(DamperCommand::Open, 0.1);
        }
        assert!((e.position() - 0.5).abs() < 1e-3, "got {}", e.position());
    }

    #[test]
    fn estimator_clamps_at_end_stops() {
        let mut e = PositionEstimator::new(25.0, 0.9);
        for _ in 0..1000 {
            e.update(DamperCommand::Open, 0.1);
        }
        assert_eq!(e.position(), 1.0);

        for _ in 0..1000 {
            e.update(DamperCommand::Close, 0.1);
        }
        assert_eq!(e.position(), 0.0);
    }

    #[test]
    fn inner_loop_respects_deadband() {
        let inner = InnerPositionController::new(0.02);
        assert_eq!(inner.compute(0.5, 0.5), DamperCommand::Stop);
        assert_eq!(inner.compute(0.51, 0.5), DamperCommand::Stop);
        assert_eq!(inner.compute(0.55, 0.5), DamperCommand::Open);
        assert_eq!(inner.compute(0.45, 0.5), DamperCommand::Close);
    }

    /// Simulated plant: pressure is determined linearly by damper
    /// position with an unloaded offset. Steady-state position that
    /// drives pressure to zero is `base_pressure / pressure_per_unit`.
    struct Plant {
        position: f32,
        travel_time_s: f32,
        base_pressure: f32,
        pressure_per_unit: f32,
    }

    impl Plant {
        fn step(&mut self, command: DamperCommand, dt_s: f32) -> f32 {
            let speed = 1.0 / self.travel_time_s;
            let delta = match command {
                DamperCommand::Open => speed * dt_s,
                DamperCommand::Close => -speed * dt_s,
                DamperCommand::Stop => 0.0,
            };
            self.position = (self.position + delta).clamp(0.0, 1.0);
            self.base_pressure - self.pressure_per_unit * self.position
        }
    }

    #[test]
    fn cascade_drives_pressure_to_setpoint() {
        let dt = 0.1;
        let travel = 25.0;
        let mut ctrl = CascadeController::new(CascadeConfig {
            kp: 0.05,
            ki: 0.02,
            kd: 0.0,
            sample_time_s: dt,
            damper_travel_time_s: travel,
            position_deadband: 0.02,
            initial_position: 0.0,
            pressure_setpoint: 0.0,
        });

        let mut plant = Plant {
            position: 0.0,
            travel_time_s: travel,
            base_pressure: 50.0,
            pressure_per_unit: 100.0,
        };
        let mut pressure = plant.base_pressure;

        // 5 minutes of simulation.
        for _ in 0..3000 {
            let cmd = ctrl.update(pressure);
            pressure = plant.step(cmd, dt);
        }

        assert!(
            pressure.abs() < 1.0,
            "pressure {} did not converge to 0",
            pressure
        );
        assert!(
            (plant.position - 0.5).abs() < 0.05,
            "plant position {} did not approach 0.5",
            plant.position
        );
    }
}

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

/// First-order IIR lowpass filter (exponential moving average):
/// `y[n] = y[n-1] + alpha * (x[n] - y[n-1])`, with
/// `alpha = dt / (tau + dt)` for a continuous time constant `tau`.
/// A non-positive time constant disables filtering (passthrough).
/// The first sample is passed through unfiltered to avoid a startup
/// transient from a zero-initialized state.
pub struct LowpassFilter {
    alpha: f32,
    state: Option<f32>,
}

impl LowpassFilter {
    pub fn new(time_constant_s: f32, sample_time_s: f32) -> Self {
        let alpha = if time_constant_s <= 0.0 {
            1.0
        } else {
            sample_time_s / (time_constant_s + sample_time_s)
        };
        Self { alpha, state: None }
    }

    pub fn update(&mut self, sample: f32) -> f32 {
        let next = match self.state {
            Some(prev) => prev + self.alpha * (sample - prev),
            None => sample,
        };
        self.state = Some(next);
        next
    }

    pub fn reset(&mut self) {
        self.state = None;
    }
}

pub struct LimitTriggerConfig {
    /// Pressure must exceed this for the trigger to activate.
    pub pressure_high: f32,
    /// Position must exceed this for the trigger to activate.
    pub position_high: f32,
    /// Pressure must drop below this for the trigger to deactivate.
    pub pressure_low: f32,
    /// Position must drop below this for the trigger to deactivate.
    pub position_low: f32,
}

/// Two-input latching trigger.
///
/// Activates when `pressure > pressure_high` AND `position > position_high`.
/// Deactivates when `pressure < pressure_low` AND `position < position_low`.
/// In between either condition, the output latches its current state.
pub struct LimitTrigger {
    cfg: LimitTriggerConfig,
    active: bool,
}

impl LimitTrigger {
    pub fn new(cfg: LimitTriggerConfig) -> Self {
        Self { cfg, active: false }
    }

    pub fn update(&mut self, pressure: f32, position: f32) -> bool {
        if self.active {
            if pressure < self.cfg.pressure_low && position < self.cfg.position_low {
                self.active = false;
            }
        } else if pressure > self.cfg.pressure_high && position > self.cfg.position_high {
            self.active = true;
        }
        self.active
    }

    pub fn is_active(&self) -> bool {
        self.active
    }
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
    pressure_filter: LowpassFilter,
    pressure_setpoint: f32,
    sample_time_s: f32,
    last_command: DamperCommand,
    position_setpoint: f32,
    filtered_pressure: f32,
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
    /// Time constant for the pressure-measurement lowpass filter, in
    /// seconds. Set to 0.0 to disable filtering.
    pub pressure_filter_tc_s: f32,
}

impl CascadeController {
    pub fn new(cfg: CascadeConfig) -> Self {
        Self {
            outer: OuterPressureController::new(cfg.kp, cfg.ki, cfg.kd, cfg.sample_time_s),
            inner: InnerPositionController::new(cfg.position_deadband),
            estimator: PositionEstimator::new(cfg.damper_travel_time_s, cfg.initial_position),
            pressure_filter: LowpassFilter::new(cfg.pressure_filter_tc_s, cfg.sample_time_s),
            pressure_setpoint: cfg.pressure_setpoint,
            sample_time_s: cfg.sample_time_s,
            last_command: DamperCommand::Stop,
            position_setpoint: 0.0,
            filtered_pressure: 0.0,
        }
    }

    pub fn set_pressure_setpoint(&mut self, setpoint: f32) {
        self.pressure_setpoint = setpoint;
    }

    pub fn estimated_position(&self) -> f32 {
        self.estimator.position()
    }

    pub fn position_setpoint(&self) -> f32 {
        self.position_setpoint
    }

    pub fn filtered_pressure(&self) -> f32 {
        self.filtered_pressure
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

        let filtered = self.pressure_filter.update(pressure);
        self.filtered_pressure = filtered;

        let desired_position = self.outer.compute(filtered, self.pressure_setpoint);
        self.position_setpoint = desired_position;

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
    fn lowpass_passthrough_when_disabled() {
        let mut f = LowpassFilter::new(0.0, 0.1);
        assert_eq!(f.update(10.0), 10.0);
        assert_eq!(f.update(-5.0), -5.0);
    }

    #[test]
    fn lowpass_first_sample_initializes_state() {
        let mut f = LowpassFilter::new(1.0, 0.1);
        assert_eq!(f.update(42.0), 42.0);
    }

    #[test]
    fn lowpass_converges_to_step_input() {
        // tau = 0.5 s, dt = 0.1 s; 50 samples = 10 time constants.
        let mut f = LowpassFilter::new(0.5, 0.1);
        f.update(0.0);
        let mut y = 0.0;
        for _ in 0..50 {
            y = f.update(1.0);
        }
        assert!((y - 1.0).abs() < 1e-3, "got {}", y);
    }

    fn trigger() -> LimitTrigger {
        LimitTrigger::new(LimitTriggerConfig {
            pressure_high: 40.0,
            position_high: 0.8,
            pressure_low: 10.0,
            position_low: 0.3,
        })
    }

    #[test]
    fn limit_trigger_requires_both_highs_to_activate() {
        let mut t = trigger();
        assert!(!t.update(50.0, 0.5), "position below high");
        assert!(!t.update(30.0, 0.9), "pressure below high");
        assert!(t.update(50.0, 0.9), "both above high");
    }

    #[test]
    fn limit_trigger_requires_both_lows_to_deactivate() {
        let mut t = trigger();
        assert!(t.update(50.0, 0.9));
        assert!(t.update(5.0, 0.5), "position above low — hold");
        assert!(t.update(20.0, 0.1), "pressure above low — hold");
        assert!(!t.update(5.0, 0.1), "both below low — release");
    }

    #[test]
    fn limit_trigger_latches_in_middle_zone() {
        let mut t = trigger();
        assert!(!t.update(25.0, 0.5), "middle zone, inactive stays inactive");
        assert!(t.update(50.0, 0.9));
        assert!(t.update(25.0, 0.5), "middle zone, active stays active");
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
            pressure_filter_tc_s: 0.0,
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

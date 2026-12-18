use super::robot_state::{RobotPose, RobotVel};
use core::f32::consts::PI;
use embassy_time::Duration;
use libm::{cosf, roundf, sinf, sqrtf};

pub const CONTROL_PERIOD: Duration = Duration::from_millis(10);

// PWM timer period: it counts 0..FULL_DUTY-1, so a timestamp of FULL_DUTY is 100 % duty
pub const FULL_DUTY: u16 = 1000;

// PID per world axis (x, y, theta), then projected onto the three omni wheels
#[derive(Clone, Copy, Debug)]
pub struct ControlParams {
    // Gains give wheel speed in mm/s: kp per mm, ki per mm.s, kd per mm/s
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    // Anti-windup clamp, in mm.s
    pub integral_limit: f32,
    // Robot centre to wheel contact, in mm
    pub wheel_distance: f32,
    // Wheel surface speed at full duty, in mm/s
    pub max_wheel_speed: f32,
    // How much the strongest wheel's duty may rise per control period, so hard starts don't twist the robot
    pub max_duty_rise: f32,
    // Deceleration the approach to a target is planned for, in mm/s^2
    pub braking: f32,
}

impl ControlParams {
    // Tuned on 5 to 15 cm squares; kd 3.5 shook at 11 Hz. TODO: check on long moves, measure max_wheel_speed
    pub const DEFAULT: Self = Self {
        kp: 22.0,
        ki: 60.0,
        kd: 1.3,
        integral_limit: 2.5,
        wheel_distance: 67.25,
        // JGA25-370, 280 rpm at 6 V, on a 7.4 V battery and 60 mm wheels
        max_wheel_speed: 1085.0,
        // Full duty in 0.5 s
        max_duty_rise: 20.0,
        braking: 1000.0,
    };
}

// Integral reset beyond this error so long moves don't wind up, in mm
pub const INTEGRAL_ZONE_MM: f32 = 50.0;
// Smaller errors count as zero so the motors don't jitter while holding, in mm
pub const DEADZONE_MM: f32 = 1.0;

// Motor i sits at this angle in the robot frame, CCW from the robot x axis, which points forward between
// motors 1 and 2
pub const WHEEL_ANGLES: [f32; 3] = [-PI / 3.0, PI / 3.0, PI];

pub struct ControlLoop {
    pub params: ControlParams,
    error_integral: [f32; 3],
    last_peak_duty: f32,
}

impl Default for ControlLoop {
    fn default() -> Self {
        Self { params: ControlParams::DEFAULT, error_integral: [0.0; 3], last_peak_duty: 0.0 }
    }
}

impl ControlLoop {
    // Call on each new target so integral windup doesn't carry over
    pub fn reset(&mut self) {
        self.error_integral = [0.0; 3];
    }

    // error = target - current. Targets are still, so the error derivative is -velocity.
    pub fn calculate_motor_commands(
        &mut self, error: RobotPose, velocity: RobotVel, current_heading: f32, dt: Duration,
    ) -> [i16; 3] {
        let dt_s = dt.as_micros() as f32 * 1e-6;
        let wheel_distance = self.params.wheel_distance;

        // Theta scaled to wheel travel so one set of gains fits all three axes
        let position_error = [error.x, error.y, error.theta * wheel_distance].map(apply_deadzone);
        let velocity_error = [-velocity.vx, -velocity.vy, -velocity.omega * wheel_distance];

        let axis_command = self.axis_commands(position_error, velocity_error, dt_s);
        let wheel_commands = self.wheel_commands(axis_command, current_heading);
        self.cap_duty_keeping_direction(wheel_commands)
    }

    fn axis_commands(
        &mut self, position_error: [f32; 3], velocity_error: [f32; 3], dt_s: f32,
    ) -> [f32; 3] {
        let ControlParams { kp, ki, kd, .. } = self.params;
        let [x_error, y_error, _] = position_error;
        let approach_gain = self.approach_gain(sqrtf(x_error * x_error + y_error * y_error));
        let position_gain = [approach_gain, approach_gain, kp];
        let mut axis_command = [0.0; 3];
        for axis in 0..3 {
            let integral = self.update_integral(axis, position_error[axis], dt_s);
            axis_command[axis] = position_gain[axis] * position_error[axis]
                + ki * integral
                + kd * velocity_error[axis];
        }
        axis_command
    }

    // kp near the target; further out, the gain asking for the speed the robot can still stop from
    fn approach_gain(&self, distance: f32) -> f32 {
        let ControlParams { kp, kd, braking, .. } = self.params;
        // The D term takes off kd * speed, hence 1 + kd
        kp.min((1.0 + kd) * sqrtf(2.0 * braking / distance))
    }

    fn update_integral(&mut self, axis: usize, error: f32, dt_s: f32) -> f32 {
        let limit = self.params.integral_limit;
        let is_near_target = error.abs() < INTEGRAL_ZONE_MM;
        self.error_integral[axis] = if is_near_target {
            (self.error_integral[axis] + error * dt_s).clamp(-limit, limit)
        } else {
            0.0
        };
        self.error_integral[axis]
    }

    // Each wheel pushes along the tangent of its world angle; rotation adds equally to all wheels
    fn wheel_commands(&self, axis_command: [f32; 3], current_heading: f32) -> [f32; 3] {
        let [x_command, y_command, rotation_command] = axis_command;
        let max_wheel_speed = self.params.max_wheel_speed;
        WHEEL_ANGLES.map(|wheel_angle| {
            let world_angle = wheel_angle + current_heading;
            let wheel_speed =
                -sinf(world_angle) * x_command + cosf(world_angle) * y_command + rotation_command;
            wheel_speed / max_wheel_speed * FULL_DUTY as f32
        })
    }

    fn cap_duty_keeping_direction(&mut self, wheel_duties: [f32; 3]) -> [i16; 3] {
        let peak_command = wheel_duties.iter().fold(0.0f32, |acc, duty| acc.max(duty.abs()));
        let duty_ceiling = (self.last_peak_duty + self.params.max_duty_rise).min(FULL_DUTY as f32);
        self.last_peak_duty = peak_command.min(duty_ceiling);
        let scale = (duty_ceiling / peak_command).min(1.0);
        wheel_duties.map(|duty| roundf(duty * scale) as i16)
    }
}

fn apply_deadzone(error: f32) -> f32 {
    if error.abs() < DEADZONE_MM { 0.0 } else { error }
}

// DRV8871 (IN1, IN2) duty: one input stays high, the PWM on the other alternates drive and brake.
// Coasting between pulses instead would leave almost no torque at low duty.
pub fn motor_duty(command: i16) -> (u16, u16) {
    let brake_duty = FULL_DUTY - command.unsigned_abs().min(FULL_DUTY);
    if command >= 0 { (FULL_DUTY, brake_duty) } else { (brake_duty, FULL_DUTY) }
}

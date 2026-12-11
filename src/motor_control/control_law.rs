use super::robot_state::{RobotPose, RobotVel};
use core::f32::consts::PI;
use embassy_time::Duration;
use libm::{cosf, roundf, sinf};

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
}

impl ControlParams {
    // Gains tuned in sim/ against a guessed plant. TODO: calibrate on the robot, measure wheel_distance and max_wheel_speed
    pub const DEFAULT: Self = Self {
        kp: 20.0,
        ki: 30.0,
        kd: 2.0,
        integral_limit: 10.0,
        wheel_distance: 80.0,
        // JGA25-370 at 600 rpm on 58 mm wheels
        max_wheel_speed: 1822.0,
    };
}

// Integral reset beyond this error so long moves don't wind up, in mm
pub const INTEGRAL_ZONE_MM: f32 = 50.0;
// Smaller errors count as zero so the motors don't jitter while holding, in mm
pub const DEADZONE_MM: f32 = 1.0;

// Motor i sits at this angle in the robot frame, CCW from the robot x axis (TODO: check order and spin sign)
pub const WHEEL_ANGLES: [f32; 3] = [0.0, 2.0 * PI / 3.0, 4.0 * PI / 3.0];

pub struct ControlLoop {
    pub params: ControlParams,
    error_integral: [f32; 3],
}

impl Default for ControlLoop {
    fn default() -> Self {
        Self {
            params: ControlParams::DEFAULT,
            error_integral: [0.0; 3],
        }
    }
}

impl ControlLoop {
    // Call on each new target so integral windup doesn't carry over
    pub fn reset(&mut self) {
        self.error_integral = [0.0; 3];
    }

    // error = target - current. Targets are still, so the error derivative is -velocity.
    // current_heading is needed on top of the error: it says which world direction each wheel faces.
    pub fn calculate_motor_commands(
        &mut self,
        error: RobotPose,
        velocity: RobotVel,
        current_heading: f32,
        dt: Duration,
    ) -> [i16; 3] {
        let dt_s = dt.as_micros() as f32 * 1e-6;
        let wheel_distance = self.params.wheel_distance;

        // Theta scaled to wheel travel so one set of gains fits all three axes
        let position_error = [error.x, error.y, error.theta * wheel_distance].map(apply_deadzone);
        let velocity_error = [-velocity.vx, -velocity.vy, -velocity.omega * wheel_distance];

        let axis_command = self.axis_commands(position_error, velocity_error, dt_s);
        let wheel_commands = self.wheel_commands(axis_command, current_heading);
        limit_keeping_direction(wheel_commands)
    }

    fn axis_commands(
        &mut self,
        position_error: [f32; 3],
        velocity_error: [f32; 3],
        dt_s: f32,
    ) -> [f32; 3] {
        let ControlParams { kp, ki, kd, .. } = self.params;
        let mut axis_command = [0.0; 3];
        for axis in 0..3 {
            let integral = self.update_integral(axis, position_error[axis], dt_s);
            axis_command[axis] =
                kp * position_error[axis] + ki * integral + kd * velocity_error[axis];
        }
        axis_command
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
}

fn apply_deadzone(error: f32) -> f32 {
    if error.abs() < DEADZONE_MM {
        0.0
    } else {
        error
    }
}

// Scale all wheels together when one saturates, so the direction is kept
fn limit_keeping_direction(wheel_commands: [f32; 3]) -> [i16; 3] {
    let largest = wheel_commands
        .iter()
        .fold(0.0f32, |acc, command| acc.max(command.abs()));
    let scale = (FULL_DUTY as f32 / largest).min(1.0);
    wheel_commands.map(|command| roundf(command * scale) as i16)
}

// DRV8871 sign-magnitude: (IN1, IN2) duty, PWM on IN1 forward, on IN2 backward
pub fn motor_duty(command: i16) -> (u16, u16) {
    let duty = command.unsigned_abs().min(FULL_DUTY);
    if command >= 0 { (duty, 0) } else { (0, duty) }
}

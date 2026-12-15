use crate::control_law::{ControlParams, WHEEL_ANGLES};
use crate::robot_state::{RobotPose, RobotVel};
use std::f64::consts::PI;

// One step is one 20 kHz PWM period, in s
pub const STEP_S: f64 = 50e-6;

const WHEEL_DIAMETER_M: f64 = 0.060;
const MOTOR_RATED_V: f64 = 6.0;
// DRV8871 current limit, 64 / 24 kΩ on ILIM
const CURRENT_LIMIT_A: f64 = 64.0 / 24.0;
const GRAVITY: f64 = 9.81;
// Wheel force per m/s of slip, until the wheel loses grip
const SLIP_STIFFNESS: f64 = 400.0;

// Everything the sweep varies. Estimates until measured on the robot, except battery, rpm and wheel_distance
#[derive(Clone, Copy, Debug)]
pub struct Robot {
    pub battery_v: f64,
    // No-load speed at 6 V
    pub motor_rpm: f64,
    pub resistance_ohm: f64,
    pub inductance_mh: f64,
    // Lowest duty (0..1) that starts a stopped wheel
    pub breakaway_duty: f64,
    // Breakaway friction over moving friction
    pub stiction: f64,
    pub gear_efficiency: f64,
    pub backlash_mm: f64,
    pub mass_kg: f64,
    // Motor rotor seen through the gearbox, as a mass at the wheel surface
    pub rotor_mass_kg: f64,
    // Friction coefficient between wheels and table
    pub grip: f64,
    // Robot centre to wheel contact
    pub wheel_distance_mm: f64,
    pub gyration_radius_mm: f64,
    // Control tick to PWM update, mostly the I2C read
    pub latency_ms: f64,
}

impl Default for Robot {
    fn default() -> Self {
        Self {
            battery_v: 7.4,
            motor_rpm: 280.0,
            resistance_ohm: 4.0,
            inductance_mh: 2.0,
            breakaway_duty: 0.1,
            stiction: 1.45,
            gear_efficiency: 0.72,
            backlash_mm: 0.7,
            mass_kg: 1.6,
            rotor_mass_kg: 0.45,
            grip: 0.6,
            wheel_distance_mm: ControlParams::DEFAULT.wheel_distance as f64,
            gyration_radius_mm: 50.0,
            latency_ms: 1.7,
        }
    }
}

impl Robot {
    // Wheel surface speed at full duty without friction, in m/s
    pub fn free_speed(&self) -> f64 {
        self.motor_rpm / 60.0 * PI * WHEEL_DIAMETER_M * self.battery_v / MOTOR_RATED_V
    }
}

#[derive(Clone, Copy, Default)]
struct Wheel {
    // Surface speed, in m/s
    speed: f64,
    current: f64,
    // Position inside the gear backlash, in m
    gap: f64,
}

// SI units, world frame
pub struct Plant {
    robot: Robot,
    pub x: f64,
    pub y: f64,
    // Unwrapped, so the recorded series has no jumps
    pub theta: f64,
    pub vx: f64,
    pub vy: f64,
    pub omega: f64,
    pub ax: f64,
    pub ay: f64,
    wheels: [Wheel; 3],
}

impl Plant {
    pub fn new(robot: Robot, start: RobotPose) -> Self {
        Self {
            robot,
            x: start.x as f64 * 1e-3,
            y: start.y as f64 * 1e-3,
            theta: start.theta as f64,
            vx: 0.0,
            vy: 0.0,
            omega: 0.0,
            ax: 0.0,
            ay: 0.0,
            wheels: [Wheel::default(); 3],
        }
    }

    pub fn pose(&self) -> RobotPose {
        RobotPose { x: (self.x * 1e3) as f32, y: (self.y * 1e3) as f32, theta: self.theta as f32 }
    }

    pub fn velocity(&self) -> RobotVel {
        RobotVel {
            vx: (self.vx * 1e3) as f32,
            vy: (self.vy * 1e3) as f32,
            omega: self.omega as f32,
        }
    }

    // duties: -1..1
    pub fn step(&mut self, duties: [f64; 3]) {
        let robot = self.robot;
        let wheel_distance = robot.wheel_distance_mm * 1e-3;
        let max_grip_force = robot.grip * robot.mass_kg * GRAVITY / 3.0;

        let (mut force_x, mut force_y, mut torque) = (0.0, 0.0, 0.0);
        for ((wheel, duty), wheel_angle) in self.wheels.iter_mut().zip(duties).zip(WHEEL_ANGLES) {
            let (sin, cos) = (wheel_angle as f64 + self.theta).sin_cos();
            let ground_speed = -sin * self.vx + cos * self.vy + wheel_distance * self.omega;
            let ground_force = wheel.ground_force(&robot, ground_speed, max_grip_force);
            wheel.step(&robot, duty, ground_force);
            force_x -= sin * ground_force;
            force_y += cos * ground_force;
            torque += wheel_distance * ground_force;
        }

        let gyration_radius = robot.gyration_radius_mm * 1e-3;
        self.ax = force_x / robot.mass_kg;
        self.ay = force_y / robot.mass_kg;
        self.vx += self.ax * STEP_S;
        self.vy += self.ay * STEP_S;
        self.omega += torque / (robot.mass_kg * gyration_radius * gyration_radius) * STEP_S;
        self.x += self.vx * STEP_S;
        self.y += self.vy * STEP_S;
        self.theta += self.omega * STEP_S;
    }
}

impl Wheel {
    // Force the wheel puts on the robot: none inside the backlash, capped by grip
    fn ground_force(&mut self, robot: &Robot, ground_speed: f64, max_grip_force: f64) -> f64 {
        let slip = self.speed - ground_speed;
        let half_backlash = robot.backlash_mm * 1e-3 / 2.0;
        self.gap = (self.gap + slip * STEP_S).clamp(-half_backlash, half_backlash);
        let is_engaged =
            half_backlash == 0.0 || (self.gap.abs() >= half_backlash && self.gap * slip > 0.0);
        if is_engaged {
            (SLIP_STIFFNESS * slip).clamp(-max_grip_force, max_grip_force)
        } else {
            0.0
        }
    }

    fn step(&mut self, robot: &Robot, duty: f64, ground_force: f64) {
        // Back-EMF in V per m/s, which is also the force in N per A
        let motor_constant = robot.battery_v / robot.free_speed();
        let newtons_per_amp = motor_constant * robot.gear_efficiency;
        let mean_current = self.step_current(robot, duty, motor_constant * self.speed);
        let push = newtons_per_amp * mean_current - ground_force;

        let breakaway_force =
            robot.breakaway_duty * robot.battery_v / robot.resistance_ohm * newtons_per_amp;
        let friction = breakaway_force / robot.stiction;
        let speed_lost = friction * STEP_S / robot.rotor_mass_kg;

        let is_stuck = self.speed == 0.0 && push.abs() <= breakaway_force;
        let pushed_speed = self.speed + push * STEP_S / robot.rotor_mass_kg;
        self.speed = if is_stuck || pushed_speed.abs() <= speed_lost {
            0.0
        } else {
            pushed_speed - pushed_speed.signum() * speed_lost
        };
    }

    // Drive for `duty` of the PWM period then brake, like motor_duty. Returns the mean current
    fn step_current(&mut self, robot: &Robot, duty: f64, back_emf: f64) -> f64 {
        let drive_s = duty.abs() * STEP_S;
        let drive_v = robot.battery_v * duty.signum() - back_emf;
        let (after_drive, drive_charge) = winding_current(robot, self.current, drive_v, drive_s);
        let (after_brake, brake_charge) =
            winding_current(robot, after_drive, -back_emf, STEP_S - drive_s);
        self.current = after_brake.clamp(-CURRENT_LIMIT_A, CURRENT_LIMIT_A);
        ((drive_charge + brake_charge) / STEP_S).clamp(-CURRENT_LIMIT_A, CURRENT_LIMIT_A)
    }
}

// RL circuit under a constant voltage for `duration` s: (current at the end, charge that went through)
fn winding_current(robot: &Robot, start: f64, voltage: f64, duration: f64) -> (f64, f64) {
    let time_constant = robot.inductance_mh * 1e-3 / robot.resistance_ohm;
    let settled = voltage / robot.resistance_ohm;
    let decay = (-duration / time_constant).exp();
    let end = settled + (start - settled) * decay;
    (end, settled * duration + (start - settled) * (1.0 - decay) * time_constant)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(robot: Robot, duties: [f64; 3]) -> Plant {
        let mut plant = Plant::new(robot, RobotPose::default());
        for _ in 0..(1.0 / STEP_S) as usize {
            plant.step(duties);
        }
        plant
    }

    #[test]
    fn equal_duties_rotate_in_place() {
        let robot = Robot::default();
        let plant = run(robot, [0.5; 3]);
        assert!(plant.x.abs() < 1e-6 && plant.y.abs() < 1e-6);
        // Drive/brake is linear: the speed follows the duty, minus friction
        let friction_duty = robot.breakaway_duty / robot.stiction;
        let wheel_speed = (0.5 - friction_duty) * robot.free_speed();
        let expected = wheel_speed / (robot.wheel_distance_mm * 1e-3);
        assert!((plant.omega / expected - 1.0).abs() < 0.02, "{} != {expected}", plant.omega);
    }

    // Wheel i pushes along (-sin, cos) of its angle, so these duties add up to +x
    #[test]
    fn opposite_side_wheels_drive_forward() {
        let plant = run(Robot::default(), [0.0, -0.5, 0.5]);
        assert!(plant.x > 0.1, "x {}", plant.x);
        assert!(plant.y.abs() < 1e-3 && plant.theta.abs() < 1e-3);
    }

    #[test]
    fn wheels_stay_still_below_the_breakaway_duty() {
        let robot = Robot::default();
        assert_eq!(run(robot, [robot.breakaway_duty * 0.95; 3]).theta, 0.0);
        assert!(run(robot, [robot.breakaway_duty * 1.05; 3]).theta > 0.0);
    }
}

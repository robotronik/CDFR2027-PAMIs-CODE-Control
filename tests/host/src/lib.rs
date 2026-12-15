// Firmware maths that is free of HAL types, tested on the host: `cargo test` in this folder.
// On-device suites live in ../hil and run with `cargo hil`.

#[path = "../../../src/motor_control/control_law.rs"]
pub mod control_law;
#[path = "../../../src/motor_control/robot_state.rs"]
pub mod robot_state;

#[cfg(test)]
mod tests {
    use crate::control_law::{ControlLoop, ControlParams, motor_duty};
    use crate::robot_state::{RobotPose, RobotVel, wrap_angle};
    use core::f32::consts::{PI, TAU};
    use embassy_time::Duration;

    fn assert_close(actual: f32, expected: f32) {
        assert!((actual - expected).abs() < 1e-5, "{} != {}", actual, expected);
    }

    #[test]
    fn wrap_angle_keeps_in_range_values() {
        assert_close(wrap_angle(0.0), 0.0);
        assert_close(wrap_angle(-0.5), -0.5);
    }

    // Both ends of the range map to -pi, since the range is [-pi, pi)
    #[test]
    fn wrap_angle_maps_pi_to_minus_pi() {
        assert_close(wrap_angle(PI), -PI);
        assert_close(wrap_angle(-PI), -PI);
    }

    #[test]
    fn wrap_angle_removes_full_turns() {
        assert_close(wrap_angle(TAU + 0.5), 0.5);
        assert_close(wrap_angle(-TAU - 0.5), -0.5);
    }

    // Pose difference: x/y subtract plainly, theta takes the short way across ±pi (6 - 2pi, not 6)
    #[test]
    fn robot_pose_sub_takes_shortest_rotation() {
        let a = RobotPose { x: 1.0, y: 2.0, theta: 3.0 };
        let b = RobotPose { x: 0.5, y: 3.0, theta: -3.0 };
        let d = a - b;
        assert_close(d.x, 0.5);
        assert_close(d.y, -1.0);
        assert_close(d.theta, 6.0 - TAU);
    }

    #[test]
    fn motor_duty_holds_one_input_high_by_sign() {
        // Both high = brake
        assert_eq!(motor_duty(0), (1000, 1000));
        assert_eq!(motor_duty(300), (1000, 700));
        assert_eq!(motor_duty(-300), (700, 1000));
    }

    // Out-of-range speeds clamp to full duty (1000), including i16::MIN without overflow
    #[test]
    fn motor_duty_clamps_to_full_duty() {
        assert_eq!(motor_duty(2000), (1000, 0));
        assert_eq!(motor_duty(i16::MIN), (0, 1000));
    }

    // Round gains, and max wheel speed = FULL_DUTY so duty equals wheel speed in mm/s
    fn unit_loop() -> ControlLoop {
        let mut control = ControlLoop::default();
        control.params = ControlParams {
            kp: 1.0,
            ki: 0.1,
            kd: 0.1,
            integral_limit: 100.0,
            max_wheel_speed: 1000.0,
            max_duty_rise: 1000.0,
            braking: f32::INFINITY,
            ..ControlParams::DEFAULT
        };
        control
    }

    fn y_error_command(control: &mut ControlLoop, y: f32, dt: Duration) -> [i16; 3] {
        control.calculate_motor_commands(
            RobotPose { y, ..Default::default() },
            RobotVel::default(),
            0.0,
            dt,
        )
    }

    // Zero dt and velocity leave only P (KP = 1): wheels at -60/60/180° split a +y error 1/2 : 1/2 : -1
    #[test]
    fn motor_commands_project_error_on_wheels() {
        let cmd = |x, y, theta, heading| {
            unit_loop().calculate_motor_commands(
                RobotPose { x, y, theta },
                RobotVel::default(),
                heading,
                Duration::from_ticks(0),
            )
        };
        assert_eq!(cmd(0.0, 100.0, 0.0, 0.0), [50, 50, -100]);
        // Same move seen from a robot turned 90°: the error is now along -x in the world
        assert_eq!(cmd(-100.0, 0.0, 0.0, PI / 2.0), [50, 50, -100]);
        // Pure rotation drives all wheels the same way
        let [a, b, c] = cmd(0.0, 0.0, 1.0, 0.0);
        assert!(a == b && b == c && a != 0);
        // Saturation scales all wheels together, keeping the ratio
        assert_eq!(cmd(0.0, 10000.0, 0.0, 0.0), [500, 500, -1000]);
    }

    // Wheel speed maps to duty through max_wheel_speed: 100 mm/s out of 2000 is 5 % duty
    #[test]
    fn motor_commands_scale_by_max_wheel_speed() {
        let mut control = unit_loop();
        control.params.max_wheel_speed = 2000.0;
        let cmd = y_error_command(&mut control, 100.0, Duration::from_ticks(0));
        assert_eq!(cmd, [25, 25, -50]);
    }

    // I term is capped: a 10 mm y error for 20 s integrates to 200, clamped to 100, so P 10 + I 0.1 * 100 = 20
    #[test]
    fn motor_commands_clamp_integral() {
        let cmd = y_error_command(&mut unit_loop(), 10.0, Duration::from_secs(20));
        assert_eq!(cmd, [10, 10, -20]);
    }

    // Outside INTEGRAL_ZONE_MM the integral is reset: a 100 mm error for 20 s gives P alone
    #[test]
    fn motor_commands_skip_integral_far_from_target() {
        let mut control = unit_loop();
        y_error_command(&mut control, 10.0, Duration::from_secs(20));
        let cmd = y_error_command(&mut control, 100.0, Duration::from_secs(20));
        assert_eq!(cmd, [50, 50, -100]);
    }

    // Inside DEADZONE_MM the error counts as zero and the integral is held, not grown
    #[test]
    fn motor_commands_ignore_tiny_errors() {
        assert_eq!(y_error_command(&mut unit_loop(), 0.5, Duration::from_secs(20)), [0, 0, 0]);
        let mut control = unit_loop();
        y_error_command(&mut control, 10.0, Duration::from_secs(2));
        let cmd = y_error_command(&mut control, 0.5, Duration::from_secs(20));
        assert_eq!(cmd, [1, 1, -2]);
    }

    // From rest the strongest wheel climbs by max_duty_rise per call, keeping the ratio; easing off is immediate
    #[test]
    fn motor_commands_ramp_up_but_not_down() {
        let mut control = unit_loop();
        control.params.max_duty_rise = 20.0;
        let mut cmd = |y| y_error_command(&mut control, y, Duration::from_ticks(0));
        assert_eq!(cmd(500.0), [10, 10, -20]);
        assert_eq!(cmd(500.0), [20, 20, -40]);
        assert_eq!(cmd(10.0), [5, 5, -10]);
        assert_eq!(cmd(500.0), [15, 15, -30]);
    }

    // Stopping from 400 mm at 50 mm/s^2 allows 200 mm/s, times 1 + KD = 220; at 10 mm KP alone is slower
    #[test]
    fn motor_commands_slow_down_to_stop_in_time() {
        let mut control = unit_loop();
        control.params.braking = 50.0;
        let mut cmd = |y| y_error_command(&mut control, y, Duration::from_ticks(0));
        assert_eq!(cmd(400.0), [110, 110, -220]);
        assert_eq!(cmd(10.0), [5, 5, -10]);
        assert_eq!(cmd(0.0), [0, 0, 0]);
    }

    // D term damps: moving +y at 1000 mm/s with no error (KD = 0.1) pushes back like a -100 mm y error
    #[test]
    fn motor_commands_damp_velocity() {
        let velocity = RobotVel { vy: 1000.0, ..Default::default() };
        let cmd = unit_loop().calculate_motor_commands(
            RobotPose::default(),
            velocity,
            0.0,
            Duration::from_ticks(0),
        );
        assert_eq!(cmd, [-50, -50, 100]);
    }

    // Real gains over a sequence that exercises the integral, deadzone, saturation and heading,
    // so a refactor of the control law cannot change a rounding unnoticed
    #[test]
    fn motor_commands_match_recorded_outputs() {
        let step = |x, y, theta, vx, vy, omega, heading, millis| {
            (
                RobotPose { x, y, theta },
                RobotVel { vx, vy, omega },
                heading,
                Duration::from_millis(millis),
            )
        };
        let steps = [
            step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 10),
            step(30.0, -20.0, 0.05, 5.0, -3.0, 0.02, 0.3, 10),
            step(30.0, -20.0, 0.05, 5.0, -3.0, 0.02, 0.3, 10),
            step(30.0, -20.0, 0.05, 5.0, -3.0, 0.02, 0.3, 10),
            step(400.0, -250.0, 1.2, 100.0, -50.0, 0.5, -1.0, 10),
            step(5000.0, 3000.0, 3.0, 0.0, 0.0, 0.0, 2.5, 10),
            step(0.9, -0.9, 0.0, 1.0, 1.0, 0.1, 0.0, 10),
            step(49.0, 49.0, 0.2, -10.0, 20.0, -0.3, 3.0, 50),
        ];
        let mut control = ControlLoop::default();
        control.params.max_duty_rise = 1000.0;
        control.params.braking = f32::INFINITY;
        let outputs = steps.map(|(error, velocity, heading, dt)| {
            control.calculate_motor_commands(error, velocity, heading, dt)
        });
        assert_eq!(
            outputs,
            [
                [0, 0, 0],
                [186, -627, 646],
                [191, -643, 663],
                [196, -660, 681],
                [1000, -344, -220],
                [-788, -104, 1000],
                [-10, -8, -7],
                [-715, 346, 1000],
            ]
        );
    }
}

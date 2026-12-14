// OTOS tests, run on the board with `cargo hil`. `otos_*` tests need the sensor on connector I2C1.

#![no_std]
#![no_main]

esp_bootloader_esp_idf::esp_app_desc!();

#[cfg(test)]
#[embedded_test::tests(executor = esp_rtos::embassy::Executor::new())]
mod tests {
    use core::f32::consts::PI;
    use pami_control::board::Board;
    use pami_control::motor_control::{Otos, RobotPose, decode_pose_and_velocity, encode_pose};

    fn assert_close(actual: f32, expected: f32) {
        assert!((actual - expected).abs() < 1e-3, "{} != {}", actual, expected);
    }

    fn raw(values: [i16; 6]) -> [u8; 12] {
        let mut raw = [0u8; 12];
        for (i, v) in values.iter().enumerate() {
            raw[i * 2..i * 2 + 2].copy_from_slice(&v.to_le_bytes());
        }
        raw
    }

    #[init]
    fn init() -> Board {
        rtt_target::rtt_init_log!();
        Board::init()
    }

    #[test]
    fn decode_pose_zero() {
        let (pose, vel) = decode_pose_and_velocity(&[0; 12]);
        assert_eq!(
            (pose.x, pose.y, pose.theta, vel.vx, vel.vy, vel.omega),
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        );
    }

    // Most negative raw values decode to the sensor limits: -10 m, -pi, -5 m/s, -2000 °/s
    #[test]
    fn decode_pose_full_scale() {
        let (pose, vel) = decode_pose_and_velocity(&raw([i16::MIN; 6]));
        assert_close(pose.x, -10_000.0);
        assert_close(pose.y, -10_000.0);
        assert_close(pose.theta, -PI);
        assert_close(vel.vx, -5_000.0);
        assert_close(vel.vy, -5_000.0);
        assert_close(vel.omega, -2000.0 * PI / 180.0);
    }

    #[test]
    fn decode_pose_field_order_and_sign() {
        // 1 m, -0.5 m, +90°, 1 m/s, -1 m/s, -180 °/s
        let (pose, vel) = decode_pose_and_velocity(&raw([3277, -1638, 16384, 6554, -6554, -2949]));
        assert!((pose.x - 1000.0).abs() < 0.5);
        assert!((pose.y + 500.0).abs() < 0.5);
        assert_close(pose.theta, PI / 2.0);
        assert!((vel.vx - 1000.0).abs() < 0.2);
        assert!((vel.vy + 1000.0).abs() < 0.2);
        assert!((vel.omega + PI).abs() < 1e-3);
    }

    // Table-frame pose through the registers and back, theta wrapped into ]-pi, pi]
    #[test]
    fn encode_pose_round_trips_through_decode() {
        let mut raw = [0u8; 12];
        raw[..6].copy_from_slice(&encode_pose(&RobotPose {
            x: -1500.0,
            y: 1000.0,
            theta: 3.0 * PI / 2.0,
        }));
        let (pose, _) = decode_pose_and_velocity(&raw);
        assert!((pose.x + 1500.0).abs() < 0.5);
        assert!((pose.y - 1000.0).abs() < 0.5);
        assert_close(pose.theta, -PI / 2.0);
    }

    // Needs the OTOS plugged in: probe-rs starts each test with a software reset, where init must keep the pose
    #[test]
    #[timeout(10)]
    async fn otos_init_keeps_pose_after_software_restart(board: Board) {
        assert!(Board::was_restarted_by_software());
        let mut otos = Otos::new(board.i2c, board.peripherals.i2c0);
        otos.init().await;
        let set = RobotPose { x: 300.0, y: -200.0, theta: -0.5 };
        otos.set_pose(&set).await.expect("OTOS write failed");
        // The OTOS applies a host write on its next loop
        embassy_time::Timer::after_millis(20).await;
        otos.init().await;
        let (pose, _) = otos.read_pose_and_velocity().await.expect("OTOS read failed");
        assert!(
            (pose.x - set.x).abs() < 5.0
                && (pose.y - set.y).abs() < 5.0
                && (pose.theta - set.theta).abs() < 0.02,
            "{:?}",
            pose
        );
    }

    // Needs the OTOS plugged in: a written pose reads back, the robot at rest
    #[test]
    #[timeout(10)]
    async fn otos_set_pose_then_read_it_back(board: Board) {
        let mut otos = Otos::new(board.i2c, board.peripherals.i2c0);
        otos.init().await;
        let set = RobotPose { x: -1200.0, y: 800.0, theta: 1.0 };
        otos.set_pose(&set).await.expect("OTOS write failed");
        // The OTOS applies a host write on its next loop
        embassy_time::Timer::after_millis(20).await;
        let (pose, _) = otos.read_pose_and_velocity().await.expect("OTOS read failed");
        assert!(
            (pose.x - set.x).abs() < 5.0
                && (pose.y - set.y).abs() < 5.0
                && (pose.theta - set.theta).abs() < 0.02,
            "{:?}",
            pose
        );
    }
}

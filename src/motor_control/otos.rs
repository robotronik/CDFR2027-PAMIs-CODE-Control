// Robotronik board running the SparkFun OTOS firmware, see
// https://github.com/robotronik/Optical_Tracking_Odometry_Sensor (Firmware/SFE/Inc/registers.h)

use super::robot_state::{RobotPose, RobotVel, wrap_angle};
use crate::board::{Board, I2cPins};
use core::f32::consts::PI;
use embassy_time::{Duration, Timer, with_timeout};
use esp_hal::Async;
use esp_hal::i2c::master::{Config, Error, I2c};
use esp_hal::peripherals::I2C0;
use esp_hal::time::Rate;
use log::{info, warn};

const ADDRESS: u8 = 0x17;
const PRODUCT_ID: u8 = 0x5F;

const REG_PRODUCT_ID: u8 = 0x00;
const REG_IMU_CALIBRATION: u8 = 0x06;
const REG_RESET: u8 = 0x07;

const REG_SELF_TEST: u8 = 0x0F;
const SELF_TEST_START: u8 = 1 << 0;
const SELF_TEST_PASSED: u8 = 1 << 2;
const SELF_TEST_FAILED: u8 = 1 << 3;
const SELF_TEST_POLLS: u32 = 20;
const SELF_TEST_POLL_MS: u64 = 5;
// Same settling time as the OTOS firmware gives the gyro at power-on
const GYRO_SETTLE_MS: u64 = 100;

const REG_STATUS: u8 = 0x1F;
const STATUS_ERROR_PAA: u8 = 1 << 6; // optical chip failure
const STATUS_ERROR_LSM: u8 = 1 << 7; // IMU failure

// Sensor pose on the robot: x, y, h, same units as the position
const REG_OFFSET: u8 = 0x10;
// Angle that makes the robot move where the wheels push it, fitted on a 5 cm square. TODO: confirm on longer moves
const MOUNTING_OFFSET: RobotPose = RobotPose { x: 0.0, y: 0.0, theta: -4.0 * PI / 180.0 };

// Position x, y, h then velocity x, y, h: six i16 LE
const REG_POSITION: u8 = 0x20;

// ~2.4 ms per sample, so ~0.6 s with the robot still
const IMU_CALIBRATION_SAMPLES: u8 = 255;
const RESET_TRACKING: u8 = 0x01;
const CALIBRATION_POLLS: u32 = 200;
const CALIBRATION_POLL_MS: u64 = 10;
const INIT_RETRY_MS: u64 = 500;

// The default esp-hal I2C config never times out; a stuck bus would freeze the control loop
const I2C_TIMEOUT: Duration = Duration::from_millis(5);

// i16 full scale: ±10 m, ±180°, ±5 m/s, ±2000 °/s
const MM_PER_LSB: f32 = 10_000.0 / 32768.0;
const RAD_PER_LSB: f32 = PI / 32768.0;
const MM_S_PER_LSB: f32 = 5_000.0 / 32768.0;
const RAD_S_PER_LSB: f32 = 2000.0 * PI / 180.0 / 32768.0;

// World frame: x forward and y left at reset, theta counter-clockwise; the table frame once SetPose wrote it
pub fn decode_pose_and_velocity(raw: &[u8; 12]) -> (RobotPose, RobotVel) {
    let at = |i: usize| i16::from_le_bytes([raw[i], raw[i + 1]]) as f32;
    let pose =
        RobotPose { x: at(0) * MM_PER_LSB, y: at(2) * MM_PER_LSB, theta: at(4) * RAD_PER_LSB };
    let vel = RobotVel {
        vx: at(6) * MM_S_PER_LSB,
        vy: at(8) * MM_S_PER_LSB,
        omega: at(10) * RAD_S_PER_LSB,
    };
    (pose, vel)
}

// Inverse of decode_pose_and_velocity for the three position registers; the float to i16 cast saturates
pub fn encode_pose(pose: &RobotPose) -> [u8; 6] {
    let values = [pose.x / MM_PER_LSB, pose.y / MM_PER_LSB, wrap_angle(pose.theta) / RAD_PER_LSB];
    let mut raw = [0u8; 6];
    for (i, value) in values.iter().enumerate() {
        raw[i * 2..i * 2 + 2].copy_from_slice(&(*value as i16).to_le_bytes());
    }
    raw
}

async fn within_timeout<T>(operation: impl Future<Output = Result<T, Error>>) -> Result<T, Error> {
    with_timeout(I2C_TIMEOUT, operation).await.map_err(|_| Error::Timeout)?
}

pub struct Otos {
    i2c: I2c<'static, Async>,
}

impl Otos {
    // Call on Core 1: async esp-hal drivers bind their interrupt to the creating core
    pub fn new(pins: I2cPins, i2c0: I2C0<'static>) -> Self {
        let config = Config::default().with_frequency(Rate::from_khz(400));
        let i2c =
            I2c::new(i2c0, config).unwrap().with_sda(pins.sda).with_scl(pins.scl).into_async();
        Self { i2c }
    }

    pub async fn init(&mut self) {
        self.wait_until_detected().await;
        if Board::was_restarted_by_software() {
            info!("OTOS: software restart, keeping the current pose");
            return;
        }

        while let Err(err) = self.calibrate_and_reset().await {
            warn!("OTOS: init failed ({:?}), retrying", err);
            Timer::after_millis(INIT_RETRY_MS).await;
        }
        info!("OTOS: ready");
    }

    async fn wait_until_detected(&mut self) {
        loop {
            match self.read_reg(REG_PRODUCT_ID).await {
                Ok(PRODUCT_ID) => return,
                Ok(id) => warn!("OTOS: unexpected product id {:#04x}, retrying", id),
                Err(err) => warn!("OTOS: not responding ({:?}), retrying", err),
            }
            Timer::after_millis(INIT_RETRY_MS).await;
        }
    }

    async fn run_self_test(&mut self) -> Result<bool, Error> {
        self.write_reg(REG_SELF_TEST, SELF_TEST_START).await?;
        for _ in 0..SELF_TEST_POLLS {
            Timer::after_millis(SELF_TEST_POLL_MS).await;
            let test_state = self.read_reg(REG_SELF_TEST).await?;
            if test_state & SELF_TEST_PASSED != 0 {
                return Ok(true);
            }
            if test_state & SELF_TEST_FAILED != 0 {
                return Ok(false);
            }
        }
        Ok(false)
    }

    async fn check_status_errors(&mut self) -> Result<(), Error> {
        let status = self.read_reg(REG_STATUS).await?;
        if status & STATUS_ERROR_LSM != 0 {
            warn!("OTOS: IMU error detected, heading unreliable");
        }
        if status & STATUS_ERROR_PAA != 0 {
            warn!("OTOS: optical chip error detected, position unreliable");
        }
        Ok(())
    }

    #[allow(
        clippy::large_stack_frames,
        reason = "clippy sums every awaited future (~400 B each); the futures live in the task's static storage \
        and the compiled frame is under 256 B"
    )]
    async fn calibrate_and_reset(&mut self) -> Result<(), Error> {
        if !self.run_self_test().await? {
            warn!("OTOS: IMU self-test failed, heading may be wrong");
        }
        self.check_status_errors().await?;
        self.write_pose_registers(REG_OFFSET, &MOUNTING_OFFSET).await?;
        // The self-test offsets the gyro: calibrating too soon stores a false rotation
        Timer::after_millis(GYRO_SETTLE_MS).await;
        self.write_reg(REG_IMU_CALIBRATION, IMU_CALIBRATION_SAMPLES).await?;
        let is_calibrated = self.wait_for_calibration().await?;
        if !is_calibrated {
            warn!("OTOS: IMU calibration did not finish, heading may drift");
        }
        self.write_reg(REG_RESET, RESET_TRACKING).await
    }

    // Bounded: if the IMU stops answering, the firmware aborts with the counter stuck above 0
    async fn wait_for_calibration(&mut self) -> Result<bool, Error> {
        for _ in 0..CALIBRATION_POLLS {
            // Wait first: the OTOS reads back 0 until its main loop has picked up the request
            Timer::after_millis(CALIBRATION_POLL_MS).await;
            let samples_left = self.read_reg(REG_IMU_CALIBRATION).await?;
            if samples_left == 0 {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub async fn read_pose_and_velocity(&mut self) -> Result<(RobotPose, RobotVel), Error> {
        let mut raw = [0u8; 12];
        let read = self.i2c.write_read_async(ADDRESS, &[REG_POSITION], &mut raw);
        within_timeout(read).await?;
        Ok(decode_pose_and_velocity(&raw))
    }

    pub async fn set_pose(&mut self, pose: &RobotPose) -> Result<(), Error> {
        self.write_pose_registers(REG_POSITION, pose).await
    }

    // The OTOS applies it only once all six bytes are written, so one write carries them all
    async fn write_pose_registers(&mut self, reg: u8, pose: &RobotPose) -> Result<(), Error> {
        let mut bytes = [0u8; 7];
        bytes[0] = reg;
        bytes[1..].copy_from_slice(&encode_pose(pose));
        let write = self.i2c.write_async(ADDRESS, &bytes);
        within_timeout(write).await
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Error> {
        let register = [reg];
        let mut value = [0u8];
        let read = self.i2c.write_read_async(ADDRESS, &register, &mut value);
        within_timeout(read).await?;
        Ok(value[0])
    }

    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error> {
        let bytes = [reg, value];
        let write = self.i2c.write_async(ADDRESS, &bytes);
        within_timeout(write).await
    }
}

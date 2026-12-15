// What the control law sees: the OTOS's own Kalman filter, noise and register resolution.
// Filter gains and the 2.4 ms loop come from its firmware (main.cpp, otosKalmanFilter.cpp)

use crate::plant::Plant;
use crate::robot_state::{RobotPose, RobotVel, wrap_angle};
use std::f64::consts::{PI, TAU};

pub const LOOP_S: f64 = 2.4e-3;

const LINEAR_PROCESS_NOISE: [f64; 3] = [1e-8, 1e-6, 1e-4];
const HEADING_PROCESS_NOISE: [f64; 3] = [1e-10, 1e-7, 1e-1];
const VELOCITY_VARIANCE: f64 = 6e-3;
const ACCELERATION_VARIANCE: f64 = 9e-4;
const HEADING_RATE_VARIANCE: f64 = 1e-3;

// Standard deviations: the first two are SparkFun's, the gyro one is an estimate
const VELOCITY_NOISE: f64 = 0.0776;
const ACCELERATION_NOISE: f64 = 0.03;
const GYRO_NOISE: f64 = 0.002;
// The optical noise is full above this speed and fades out at rest, in m/s
const FULL_NOISE_SPEED: f64 = 0.5;

// Register full scales: ±10 m, ±180°, ±5 m/s, ±2000 °/s
const MM_PER_LSB: f64 = 10_000.0 / 32768.0;
const RAD_PER_LSB: f64 = PI / 32768.0;
const MM_S_PER_LSB: f64 = 5_000.0 / 32768.0;
const RAD_S_PER_LSB: f64 = 2000.0 * PI / 180.0 / 32768.0;

pub struct Otos {
    x: KalmanFilter,
    y: KalmanFilter,
    heading: KalmanFilter,
    noise: Rng,
}

impl Otos {
    pub fn new(start: RobotPose, seed: u64) -> Self {
        Self {
            x: KalmanFilter::new(start.x as f64 * 1e-3, LINEAR_PROCESS_NOISE),
            y: KalmanFilter::new(start.y as f64 * 1e-3, LINEAR_PROCESS_NOISE),
            heading: KalmanFilter::new(start.theta as f64, HEADING_PROCESS_NOISE),
            noise: Rng::new(seed),
        }
    }

    // Call every LOOP_S
    pub fn update(&mut self, plant: &Plant) {
        self.heading.predict();
        let gyro = plant.omega + GYRO_NOISE * self.noise.gauss();
        self.heading.update(gyro, HEADING_RATE_VARIANCE, VELOCITY);

        let speed = plant.vx.hypot(plant.vy);
        let velocity_noise = VELOCITY_NOISE * (speed / FULL_NOISE_SPEED).min(1.0);
        for (filter, velocity, acceleration) in
            [(&mut self.x, plant.vx, plant.ax), (&mut self.y, plant.vy, plant.ay)]
        {
            filter.predict();
            let measured = acceleration + ACCELERATION_NOISE * self.noise.gauss();
            filter.update(measured, ACCELERATION_VARIANCE, ACCELERATION);
            let measured = velocity + velocity_noise * self.noise.gauss();
            filter.update(measured, VELOCITY_VARIANCE, VELOCITY);
        }
    }

    // The registers, as the firmware reads them
    pub fn read(&self) -> (RobotPose, RobotVel) {
        let heading = wrap_angle(self.heading.state[POSITION] as f32) as f64;
        let pose = RobotPose {
            x: quantize(self.x.state[POSITION] * 1e3, MM_PER_LSB),
            y: quantize(self.y.state[POSITION] * 1e3, MM_PER_LSB),
            theta: quantize(heading, RAD_PER_LSB),
        };
        let velocity = RobotVel {
            vx: quantize(self.x.state[VELOCITY] * 1e3, MM_S_PER_LSB),
            vy: quantize(self.y.state[VELOCITY] * 1e3, MM_S_PER_LSB),
            omega: quantize(self.heading.state[VELOCITY], RAD_S_PER_LSB),
        };
        (pose, velocity)
    }

    pub fn unwrapped_heading(&self) -> f32 {
        self.heading.state[POSITION] as f32
    }
}

fn quantize(value: f64, lsb: f64) -> f32 {
    ((value / lsb) as i16 as f64 * lsb) as f32
}

const POSITION: usize = 0;
const VELOCITY: usize = 1;
const ACCELERATION: usize = 2;

struct KalmanFilter {
    state: [f64; 3],
    covariance: [[f64; 3]; 3],
    process_noise: [f64; 3],
}

impl KalmanFilter {
    fn new(position: f64, process_noise: [f64; 3]) -> Self {
        Self { state: [position, 0.0, 0.0], covariance: [[0.0; 3]; 3], process_noise }
    }

    // Drops the dt² terms, like the sensor
    fn predict(&mut self) {
        self.state[0] += self.state[1] * LOOP_S;
        self.state[1] += self.state[2] * LOOP_S;
        let old = self.covariance;
        for row in 0..3 {
            for column in 0..3 {
                let from_row = if row < 2 { old[row + 1][column] } else { 0.0 };
                let from_column = if column < 2 { old[row][column + 1] } else { 0.0 };
                self.covariance[row][column] += (from_row + from_column) * LOOP_S;
            }
            self.covariance[row][row] += self.process_noise[row];
        }
    }

    fn update(&mut self, measurement: f64, variance: f64, measured: usize) {
        let innovation = measurement - self.state[measured];
        let measured_row = self.covariance[measured];
        let total_variance = measured_row[measured] + variance;
        let gains = self.covariance.map(|row| row[measured] / total_variance);
        for (row, gain) in gains.into_iter().enumerate() {
            self.state[row] += gain * innovation;
            for (column, covariance) in measured_row.into_iter().enumerate() {
                self.covariance[row][column] -= gain * covariance;
            }
        }
    }
}

// xorshift64: repeatable, so the same settings always give the same run
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        // xorshift is stuck at 0
        Self(seed | 1)
    }

    pub fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.unit()
    }

    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> f64 {
        (-2.0 * self.unit().max(1e-12).ln()).sqrt() * (TAU * self.unit()).cos()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::plant::Robot;

    #[test]
    fn filter_follows_a_steady_move() {
        let mut plant = Plant::new(Robot::default(), RobotPose::default());
        (plant.vx, plant.omega) = (0.5, 1.0);
        let mut otos = Otos::new(RobotPose { x: 100.0, y: 0.0, theta: 0.0 }, 1);
        for _ in 0..(1.0 / LOOP_S) as usize {
            otos.update(&plant);
        }
        // The filter starts at rest, so it misses a little of the first metre
        let (pose, velocity) = otos.read();
        assert!((velocity.vx - 500.0).abs() < 50.0, "{velocity:?}");
        assert!((velocity.omega - 1.0).abs() < 0.02, "{velocity:?}");
        assert!((pose.theta - 1.0).abs() < 0.05, "{pose:?}");
    }
}

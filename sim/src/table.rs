// The 2027 table: zones from the rules (plan G.1), and how well a drive across it went

use crate::brain::{self, Box, Table};
use crate::robot_state::RobotPose;
use crate::{RunResult, Sample};
use std::f32::consts::FRAC_PI_4;

// The PAMIs may only leave their stable for the last 15 s
pub const ATTACK_S: f32 = 15.0;

const ARRIVED_MM: f32 = 10.0;

// angle: the long side, from the x axis
pub struct Zone {
    pub name: &'static str,
    pub x: f32,
    pub y: f32,
    pub angle: f32,
    pub half_width: f32,
    pub half_length: f32,
}

const fn stable(name: &'static str, x: f32, y: f32) -> Zone {
    Zone { name, x, y, angle: 0.0, half_width: 150.0, half_length: 100.0 }
}

const fn moat(name: &'static str, x: f32, y: f32, angle: f32) -> Zone {
    Zone { name, x, y, angle, half_width: 200.0, half_length: 100.0 }
}

pub const BLUE_STABLES: [Zone; 2] =
    [stable("left stable", -850.0, 1400.0), stable("right stable", 850.0, 1400.0)];
pub const YELLOW_MOATS: [Zone; 3] = [
    moat("left moat", -571.0, -679.0, FRAC_PI_4),
    moat("middle moat", 0.0, -450.0, 0.0),
    moat("right moat", 571.0, -679.0, -FRAC_PI_4),
];

impl Zone {
    pub fn center(&self) -> RobotPose {
        RobotPose { x: self.x, y: self.y, theta: 0.0 }
    }

    pub fn corners(&self) -> [[f64; 2]; 4] {
        let (sin, cos) = self.angle.sin_cos();
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(side_x, side_y)| {
            let (dx, dy) = (side_x * self.half_width, side_y * self.half_length);
            [(self.x + cos * dx - sin * dy) as f64, (self.y + sin * dx + cos * dy) as f64]
        })
    }
}

pub struct Trip {
    // When the OTOS pose got to the goal for good: the control law can't see its drift
    pub arrival_s: Option<f32>,
    // From the real pose, drift included
    pub final_error_mm: f32,
    pub travel_mm: f32,
    // Closest the robot's edge came to a stone, then to the border: negative is a collision
    pub stone_clearance_mm: f32,
    pub border_clearance_mm: f32,
    pub top_speed: f32,
    pub target_changes: usize,
}

pub fn analyze(run: &RunResult, goal: RobotPose) -> Trip {
    let distance_to_goal = |pose: RobotPose| (goal.x - pose.x).hypot(goal.y - pose.y);
    let samples = &run.samples;
    let table = brain::table();
    let arrival_s = match samples.iter().rposition(|s| distance_to_goal(s.measured) > ARRIVED_MM) {
        None => Some(0.0),
        Some(last) => samples.get(last + 1).map(|s| s.t),
    };
    let step =
        |pair: &[Sample]| (pair[1].pose.x - pair[0].pose.x).hypot(pair[1].pose.y - pair[0].pose.y);
    let closest = |distance: &dyn Fn(RobotPose) -> f32| {
        samples.iter().map(|s| distance(s.pose)).fold(f32::MAX, f32::min) - table.robot_radius
    };
    Trip {
        arrival_s,
        final_error_mm: samples.last().map_or(0.0, |s| distance_to_goal(s.pose)),
        travel_mm: samples.windows(2).map(step).sum(),
        stone_clearance_mm: closest(&|pose| distance_to_stones(&table, pose)),
        border_clearance_mm: closest(&|pose| distance_to_border(&table, pose)),
        top_speed: samples.iter().map(|s| s.vel.vx.hypot(s.vel.vy)).fold(0.0, f32::max),
        target_changes: samples.windows(2).filter(|pair| pair[0].target != pair[1].target).count(),
    }
}

fn distance_to_border(table: &Table, pose: RobotPose) -> f32 {
    (table.half_width - pose.x.abs()).min(table.half_length - pose.y.abs())
}

fn distance_to_stones(table: &Table, pose: RobotPose) -> f32 {
    let distance_to = |stones: &Box| {
        let dx = ((pose.x - stones.x).abs() - stones.half_width).max(0.0);
        let dy = ((pose.y - stones.y).abs() - stones.half_length).max(0.0);
        dx.hypot(dy)
    };
    table.quarries.iter().map(distance_to).fold(f32::MAX, f32::min)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{SimConfig, simulate};

    // About 85 with the Brain's safety margin, 32 without
    const MIN_STONE_CLEARANCE_MM: f32 = 50.0;

    // The whole chain: path.cpp, the control law, the motors and the OTOS noise
    #[test]
    fn every_moat_is_reached_without_a_collision() {
        for stable in &BLUE_STABLES {
            for moat in &YELLOW_MOATS {
                let config = SimConfig::table(stable.center(), moat.center());
                let trip = analyze(&simulate(&config), config.target);
                let label = format!("{} to {}", stable.name, moat.name);
                println!(
                    "{label}: {:?} s, {:.0} mm, {:.0} mm from stones, {:.0} mm/s, {} targets",
                    trip.arrival_s,
                    trip.travel_mm,
                    trip.stone_clearance_mm,
                    trip.top_speed,
                    trip.target_changes
                );
                assert!(trip.arrival_s.is_some_and(|t| t < ATTACK_S), "{label} is late");
                assert!(trip.stone_clearance_mm > MIN_STONE_CLEARANCE_MM, "{label} grazes a stone");
                assert!(trip.border_clearance_mm > 0.0, "{label} hits the border");
            }
        }
    }
}

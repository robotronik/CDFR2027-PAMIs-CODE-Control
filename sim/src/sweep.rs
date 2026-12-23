// `cargo run --release -- sweep`: scores many gains on robots that vary around Robot::default()

use crate::control_law::ControlParams;
use crate::otos::Rng;
use crate::plant::Robot;
use crate::robot_state::{RobotPose, wrap_angle};
use crate::{SUBSTEPS, SimConfig, simulate};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

const KP: [f32; 7] = [12.0, 15.0, 18.0, 22.0, 25.0, 30.0, 40.0];
const KI_PER_KP: [f32; 5] = [1.0, 1.5, 2.0, 2.7, 4.0];
const KD_PER_KP: [f32; 6] = [0.08, 0.1, 0.12, 0.14, 0.16, 0.18];
const INTEGRAL_LIMIT: [f32; 2] = [2.5, 5.0];

// (x mm, y mm, theta rad) from the origin
const MOVES: [(f32, f32, f32); 7] = [
    (500.0, 300.0, 1.57),
    (1000.0, 0.0, 0.0),
    (50.0, 0.0, 0.0),
    (10.0, -5.0, 0.0),
    (0.0, 0.0, 3.0),
    (0.0, 0.0, 0.15),
    (150.0, -200.0, -0.8),
];
const MOVE_DURATION_S: f32 = 4.0;
const SETTLED_MM: f32 = 2.0;
const SETTLED_DEG: f32 = 1.0;
// Mean duty while holding that is still normal, more is chatter
const QUIET_HOLD_DUTY: f32 = 80.0;

const TUNING_ROBOTS: usize = 20;
const CHECK_ROBOTS: usize = 100;
const TUNING_SEED: u64 = 77;
const CHECK_SEED: u64 = 4242;
const FINALISTS: usize = 8;

pub fn run() {
    let mut candidates = vec![];
    for kp in KP {
        for ki_per_kp in KI_PER_KP {
            for kd_per_kp in KD_PER_KP {
                for integral_limit in INTEGRAL_LIMIT {
                    candidates.push(ControlParams {
                        kp,
                        ki: kp * ki_per_kp,
                        kd: kp * kd_per_kp,
                        integral_limit,
                        ..ControlParams::DEFAULT
                    });
                }
            }
        }
    }
    println!("{} gain sets on {TUNING_ROBOTS} robots...", candidates.len());
    let ranked = score_all(&candidates, &varied_robots(TUNING_ROBOTS, TUNING_SEED));

    // Fresh robots, so a set that was only lucky on the first ones drops
    let mut finalists: Vec<_> = ranked.iter().take(FINALISTS).map(|(params, _)| *params).collect();
    finalists.push(ControlParams::DEFAULT);
    println!("Best {FINALISTS} and the current gains (*), on {CHECK_ROBOTS} other robots:");
    for (params, score) in score_all(&finalists, &varied_robots(CHECK_ROBOTS, CHECK_SEED)) {
        print_score(&params, &score);
    }
}

// Spread of each estimate, as a fraction of it. Shrink one once it is measured on the robot
fn varied_robots(count: usize, seed: u64) -> Vec<Robot> {
    let mut rng = Rng::new(seed);
    let mut vary = |value: f64, spread: f64| value * rng.between(1.0 - spread, 1.0 + spread);
    let robot = Robot::default();
    (0..count)
        .map(|_| Robot {
            battery_v: vary(robot.battery_v, 0.1),
            motor_rpm: vary(robot.motor_rpm, 0.08),
            resistance_ohm: vary(robot.resistance_ohm, 0.5),
            inductance_mh: vary(robot.inductance_mh, 0.6),
            breakaway_duty: vary(robot.breakaway_duty, 0.6),
            stiction: vary(robot.stiction, 0.2),
            gear_efficiency: vary(robot.gear_efficiency, 0.17),
            backlash_mm: vary(robot.backlash_mm, 0.7),
            mass_kg: vary(robot.mass_kg, 0.5),
            rotor_mass_kg: vary(robot.rotor_mass_kg, 0.55),
            grip: vary(robot.grip, 0.33),
            wheel_distance_mm: vary(robot.wheel_distance_mm, 0.1),
            gyration_radius_mm: vary(robot.gyration_radius_mm, 0.2),
            latency_ms: vary(robot.latency_ms, 0.7),
        })
        .collect()
}

struct MoveResult {
    settling_time: f32,
    overshoot_mm: f32,
    overshoot_deg: f32,
    final_error_mm: f32,
    hold_duty: f32,
}

// Judged on the OTOS pose: odometry drift isn't the control law's fault
fn run_move(robot: Robot, params: ControlParams, target: RobotPose, seed: u64) -> MoveResult {
    let start = RobotPose::default();
    let duration = MOVE_DURATION_S;
    let config = SimConfig { start, target, params, robot, duration, seed, is_on_table: false };
    let samples = simulate(&config).samples;
    let distance = target.x.hypot(target.y);

    let mut result = MoveResult {
        settling_time: 0.0,
        overshoot_mm: 0.0,
        overshoot_deg: 0.0,
        final_error_mm: 0.0,
        hold_duty: 0.0,
    };
    let mut held_ticks = 0.0;
    for sample in samples.iter().step_by(SUBSTEPS as usize) {
        let pose = sample.measured;
        let error_mm = (target.x - pose.x).hypot(target.y - pose.y);
        let error_deg = wrap_angle(target.theta - pose.theta).to_degrees().abs();
        if error_mm > SETTLED_MM || error_deg > SETTLED_DEG {
            result.settling_time = sample.t;
        }
        // Past the target along the move, or any drift when only turning
        let past_target = if distance > 0.0 {
            (pose.x * target.x + pose.y * target.y) / distance - distance
        } else {
            error_mm
        };
        result.overshoot_mm = result.overshoot_mm.max(past_target);
        if target.theta != 0.0 {
            let past_heading = (pose.theta - target.theta) * target.theta.signum();
            result.overshoot_deg = result.overshoot_deg.max(past_heading.to_degrees());
        }
        if sample.t > MOVE_DURATION_S - 0.5 {
            held_ticks += 1.0;
            result.final_error_mm += error_mm;
            result.hold_duty +=
                sample.commands.iter().map(|c| c.unsigned_abs() as f32).sum::<f32>() / 3.0;
        }
    }
    result.final_error_mm /= held_ticks;
    result.hold_duty /= held_ticks;
    result
}

struct Score {
    // Lower is better
    cost: f32,
    settled_pct: f32,
    mean_settling_time: f32,
    overshoot_mm: f32,
    overshoot_deg: f32,
    final_error_mm: f32,
    hold_duty: f32,
}

fn score(params: ControlParams, robots: &[Robot]) -> Score {
    let mut results = vec![];
    for (i, robot) in robots.iter().enumerate() {
        for (j, (x, y, theta)) in MOVES.into_iter().enumerate() {
            let seed = (i * MOVES.len() + j) as u64 * 7919 + 12345;
            results.push(run_move(*robot, params, RobotPose { x, y, theta }, seed));
        }
    }
    let mean =
        |f: &dyn Fn(&MoveResult) -> f32| results.iter().map(f).sum::<f32>() / results.len() as f32;
    let percentile_95 = |f: &dyn Fn(&MoveResult) -> f32| {
        let mut values: Vec<f32> = results.iter().map(f).collect();
        values.sort_by(f32::total_cmp);
        values[values.len() * 95 / 100]
    };
    // Seconds to settle, plus penalties for overshoot, a wrong final pose and chatter
    let move_cost = |r: &MoveResult| {
        r.settling_time
            + 0.05 * (r.overshoot_mm - SETTLED_MM).max(0.0)
            + 0.05 * (r.overshoot_deg - SETTLED_DEG).max(0.0)
            + 0.1 * r.final_error_mm
            + 0.01 * (r.hold_duty - QUIET_HOLD_DUTY).max(0.0)
    };
    let is_settled = |r: &MoveResult| r.settling_time < MOVE_DURATION_S - 0.1;
    Score {
        cost: mean(&move_cost) + 0.5 * percentile_95(&|r| r.settling_time),
        settled_pct: 100.0 * mean(&|r| is_settled(r) as u8 as f32),
        mean_settling_time: mean(&|r| r.settling_time),
        overshoot_mm: percentile_95(&|r| r.overshoot_mm),
        overshoot_deg: percentile_95(&|r| r.overshoot_deg),
        final_error_mm: percentile_95(&|r| r.final_error_mm),
        hold_duty: mean(&|r| r.hold_duty),
    }
}

// Best first
fn score_all(candidates: &[ControlParams], robots: &[Robot]) -> Vec<(ControlParams, Score)> {
    let next = AtomicUsize::new(0);
    let scores = Mutex::new(vec![]);
    std::thread::scope(|scope| {
        for _ in 0..std::thread::available_parallelism().map_or(1, usize::from) {
            scope.spawn(|| {
                while let Some(params) = candidates.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let score = score(*params, robots);
                    scores.lock().unwrap().push((*params, score));
                }
            });
        }
    });
    let mut scores = scores.into_inner().unwrap();
    scores.sort_by(|a, b| a.1.cost.total_cmp(&b.1.cost));
    scores
}

fn print_score(params: &ControlParams, score: &Score) {
    let ControlParams { kp, ki, kd, integral_limit, .. } = *params;
    let current = ControlParams::DEFAULT;
    let is_current = (kp, ki, kd, integral_limit)
        == (current.kp, current.ki, current.kd, current.integral_limit);
    println!(
        "{} kp {kp:>4.1} ki {ki:>5.1} kd {kd:>4.2} limit {integral_limit:>3.1} | cost {:.2}, settled {:>3.0} % in {:.2} s, \
         95 %: overshoot {:>4.1} mm {:>4.1}°, final error {:.1} mm | hold duty {:.0}",
        if is_current { "*" } else { " " },
        score.cost,
        score.settled_pct,
        score.mean_settling_time,
        score.overshoot_mm,
        score.overshoot_deg,
        score.final_error_mm,
        score.hold_duty,
    );
}

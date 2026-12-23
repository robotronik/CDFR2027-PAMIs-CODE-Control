mod brain;
#[allow(dead_code)]
#[path = "../../src/motor_control/control_law.rs"]
mod control_law;
mod gui;
mod metrics;
mod otos;
mod plant;
#[allow(dead_code)]
#[path = "../../src/motor_control/robot_state.rs"]
mod robot_state;
mod sweep;
mod table;

use control_law::{CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY};
use metrics::AxisMetrics;
use otos::Otos;
use plant::{Plant, Robot, STEP_S};
use robot_state::{RobotPose, RobotVel};

// Colour thresholds, lower is better: (green up to, yellow up to), red above
const RISE_TIME_S: (f32, f32) = (1.0, 2.0);
const SETTLING_TIME_S: (f32, f32) = (1.0, 2.0);
const OVERSHOOT_PCT: (f32, f32) = (5.0, 20.0);
// In multiples of the settling band
const STEADY_STATE_BANDS: (f32, f32) = (1.0, 5.0);
const SIGN_CHANGES: (f32, f32) = (2.0, 6.0);
const SATURATION_PCT: (f32, f32) = (20.0, 50.0);

// Recorded samples per control tick, so slow replays stay smooth
const SUBSTEPS: u32 = 20;

// Enough to cross the table
const TABLE_DURATION_S: f32 = 8.0;

// Metrics table columns after the axis name
const COLUMNS: [&str; 6] = ["step", "rise", "settle", "overshoot", "ss error", "osc"];
const AXES: [(&str, &str); 3] = [("x", "mm"), ("y", "mm"), ("θ", "°")];

#[derive(Clone, Copy)]
struct SimConfig {
    start: RobotPose,
    target: RobotPose,
    params: ControlParams,
    robot: Robot,
    duration: f32,
    // Drive across the table with the Brain's pathfinding, instead of straight to the target
    is_on_table: bool,
    // Same seed, same sensor noise
    seed: u64,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            start: RobotPose { x: 0.0, y: 0.0, theta: 0.0 },
            target: RobotPose { x: 500.0, y: 300.0, theta: core::f32::consts::FRAC_PI_2 },
            params: ControlParams::DEFAULT,
            robot: Robot::default(),
            duration: 5.0,
            is_on_table: false,
            seed: 1,
        }
    }
}

impl SimConfig {
    fn table(start: RobotPose, target: RobotPose) -> Self {
        Self { start, target, duration: TABLE_DURATION_S, is_on_table: true, ..Self::default() }
    }
}

struct Sample {
    t: f32,
    pose: RobotPose,
    // OTOS pose the control law steers on, theta unwrapped
    measured: RobotPose,
    vel: RobotVel,
    commands: [i16; 3],
    // What the control law drives to: the path's first point when pathfinding
    target: RobotPose,
}

struct Plan {
    t: f32,
    points: Vec<RobotPose>,
}

struct RunResult {
    samples: Vec<Sample>,
    // From the Brain, one per planning period. Empty without pathfinding
    plans: Vec<Plan>,
}

fn simulate(cfg: &SimConfig) -> RunResult {
    let mut control = ControlLoop::default();
    control.params = cfg.params;
    let mut plant = Plant::new(cfg.robot, cfg.start);
    let mut otos = Otos::new(cfg.start, cfg.seed);

    let steps_in = |seconds: f64| (seconds / STEP_S).round() as usize;
    let tick_steps = steps_in(CONTROL_PERIOD.as_micros() as f64 * 1e-6);
    let otos_steps = steps_in(otos::LOOP_S);
    let sample_steps = tick_steps / SUBSTEPS as usize;
    let latency_steps = steps_in(cfg.robot.latency_ms * 1e-3).min(tick_steps - 1);
    let plan_steps = steps_in(brain::PLAN_PERIOD_S);
    let plan_latency_steps = steps_in(brain::LATENCY_S);
    // At least one tick, the metrics need a sample
    let total_steps = steps_in(cfg.duration as f64).max(tick_steps);

    let mut samples = Vec::with_capacity(total_steps / sample_steps + 1);
    let mut next_commands = [0; 3];
    let mut commands = [0; 3];
    let mut plans: Vec<Plan> = vec![];
    // Holds still until the Brain's first target
    let mut target = if cfg.is_on_table { cfg.start } else { cfg.target };
    let mut planned_points = vec![];
    for step in 0..total_steps {
        if step % otos_steps == 0 {
            otos.update(&plant);
        }
        if cfg.is_on_table && step % plan_steps == 0 {
            planned_points = brain::plan_path(otos.read().0, cfg.target);
        }
        if cfg.is_on_table && step % plan_steps == plan_latency_steps {
            let last_sent = plans.last().map(|plan| plan.points.first().copied());
            let next = planned_points.first().copied();
            // Like LogicTask, only a new target is sent. No path: stop where it is
            if last_sent != Some(next) {
                target = next.unwrap_or(otos.read().0);
                control.reset();
            }
            let t = (step as f64 * STEP_S) as f32;
            plans.push(Plan { t, points: std::mem::take(&mut planned_points) });
        }
        if step % tick_steps == 0 {
            let (pose, vel) = otos.read();
            next_commands =
                control.calculate_motor_commands(target - pose, vel, pose.theta, CONTROL_PERIOD);
        }
        if step % tick_steps == latency_steps {
            commands = next_commands;
        }
        if step % sample_steps == 0 {
            let measured = RobotPose { theta: otos.unwrapped_heading(), ..otos.read().0 };
            samples.push(Sample {
                t: (step as f64 * STEP_S) as f32,
                pose: plant.pose(),
                measured,
                vel: plant.velocity(),
                commands,
                target,
            });
        }
        plant.step(commands.map(|command| command as f64 / FULL_DUTY as f64));
    }
    RunResult { samples, plans }
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Grade {
    Good,
    Warn,
    Bad,
}

impl Grade {
    fn of(value: f32, (good, warn): (f32, f32)) -> Self {
        if value <= good {
            Grade::Good
        } else if value <= warn {
            Grade::Warn
        } else {
            Grade::Bad
        }
    }
}

fn verdict(m: &AxisMetrics) -> Grade {
    match m.settling_time {
        None => Grade::Bad,
        Some(t) if t > SETTLING_TIME_S.1 || m.overshoot_pct.unwrap_or(0.0) > OVERSHOOT_PCT.1 => {
            Grade::Warn
        }
        Some(_) => Grade::Good,
    }
}

fn verdict_text(grade: Grade) -> &'static str {
    match grade {
        Grade::Good => "SETTLED",
        Grade::Warn => "SLOW/OVERSHOOT",
        Grade::Bad => "NOT SETTLED",
    }
}

// Cells in COLUMNS order with their grade, and the axis verdict
fn metric_cells(unit: &str, m: &AxisMetrics) -> ([(String, Option<Grade>); 6], Grade) {
    let seconds = |t: Option<f32>, thresholds| match t {
        Some(t) => (format!("{t:.2} s"), Some(Grade::of(t, thresholds))),
        None => ("never".to_string(), Some(Grade::Bad)),
    };
    let dash = || ("—".to_string(), None);
    let rise = if m.overshoot_pct.is_some() { seconds(m.rise_time, RISE_TIME_S) } else { dash() };
    let overshoot = match m.overshoot_pct {
        Some(o) => (format!("{o:.1} %"), Some(Grade::of(o, OVERSHOOT_PCT))),
        None => dash(),
    };
    let cells = [
        (format!("{:.1} {unit}", m.step), None),
        rise,
        seconds(m.settling_time, SETTLING_TIME_S),
        overshoot,
        (
            format!("{:.2} {unit}", m.steady_state_error),
            Some(Grade::of(m.steady_state_error / m.band, STEADY_STATE_BANDS)),
        ),
        (m.sign_changes.to_string(), Some(Grade::of(m.sign_changes as f32, SIGN_CHANGES))),
    ];
    (cells, verdict(m))
}

// Unwrapped theta target, so the metrics follow the shortest rotation the controller takes
fn axis_metrics(cfg: &SimConfig, samples: &[Sample]) -> [AxisMetrics; 3] {
    let (s, t) = (cfg.start, cfg.target);
    let times: Vec<f32> = samples.iter().map(|s| s.t).collect();
    let series =
        |f: fn(&RobotPose) -> f32| samples.iter().map(|s| f(&s.measured)).collect::<Vec<_>>();
    let theta_target = s.theta + robot_state::wrap_angle(t.theta - s.theta);
    [
        metrics::analyze(&times, &series(|p| p.x), s.x, t.x, 2.0),
        metrics::analyze(&times, &series(|p| p.y), s.y, t.y, 2.0),
        metrics::analyze(
            &times,
            &series(|p| p.theta.to_degrees()),
            s.theta.to_degrees(),
            theta_target.to_degrees(),
            1.0,
        ),
    ]
}

fn saturation_pct(samples: &[Sample]) -> f32 {
    let saturated =
        samples.iter().filter(|s| s.commands.iter().any(|c| c.unsigned_abs() >= FULL_DUTY)).count();
    100.0 * saturated as f32 / samples.len() as f32
}

fn main() -> eframe::Result {
    if std::env::args().nth(1).as_deref() == Some("sweep") {
        sweep::run();
        return Ok(());
    }
    gui::run()
}

// The BrainBoard's side: its real pathfinding, compiled from C++ by build.rs, and when its targets arrive

use crate::robot_state::RobotPose;
use std::slice;
use std::sync::Mutex;

// Period of the Brain's pathfinding task
pub const PLAN_PERIOD_S: f64 = 0.1;
// Pose read to target received: up to 10 ms of SPI, 25 ms of A*, 20 ms of logic cycle, then SPI again
pub const LATENCY_S: f64 = 0.06;

const MAX_POINTS: usize = 64;

// Same layout as the C++ Pose
#[repr(C)]
#[derive(Clone, Copy, Default)]
struct Pose {
    x: f32,
    y: f32,
    theta: f32,
}

// Aligned with the table, in mm. Same layout as the C++ Box
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Box {
    pub x: f32,
    pub y: f32,
    pub half_width: f32,
    pub half_length: f32,
}

#[repr(C)]
struct RawTable {
    costs: *const u8,
    lines: usize,
    columns: usize,
    quarries: *const Box,
    quarry_count: usize,
    half_width: f32,
    half_length: f32,
    robot_radius: f32,
    blocked: u8,
}

unsafe extern "C" {
    safe fn brainTable() -> RawTable;
    fn brainPlan(
        pose: *const Pose, goal: *const Pose, points: *mut Pose, max_points: usize,
    ) -> usize;
}

pub struct Table {
    // One cost per tile, line by line. Lines go along x, columns along y
    pub costs: &'static [u8],
    pub lines: usize,
    pub columns: usize,
    // Cost of a tile the robot can't enter
    pub blocked: u8,
    pub half_width: f32,
    pub half_length: f32,
    pub quarries: &'static [Box],
    pub robot_radius: f32,
}

pub fn table() -> Table {
    let raw = brainTable();
    // SAFETY: both point to C++ static arrays of these sizes, never written again
    let (costs, quarries) = unsafe {
        (
            slice::from_raw_parts(raw.costs, raw.lines * raw.columns),
            slice::from_raw_parts(raw.quarries, raw.quarry_count),
        )
    };
    Table {
        costs,
        lines: raw.lines,
        columns: raw.columns,
        blocked: raw.blocked,
        half_width: raw.half_width,
        half_length: raw.half_length,
        quarries,
        robot_radius: raw.robot_radius,
    }
}

// Empty when there is no path
pub fn plan_path(pose: RobotPose, goal: RobotPose) -> Vec<RobotPose> {
    // The C++ works in static arrays: one call at a time
    static LOCK: Mutex<()> = Mutex::new(());
    let _guard = LOCK.lock().unwrap();
    let to_c = |pose: RobotPose| Pose { x: pose.x, y: pose.y, theta: pose.theta };
    let mut points = [Pose::default(); MAX_POINTS];
    // SAFETY: brainPlan writes at most MAX_POINTS poses
    let count = unsafe { brainPlan(&to_c(pose), &to_c(goal), points.as_mut_ptr(), MAX_POINTS) };
    points[..count].iter().map(|p| RobotPose { x: p.x, y: p.y, theta: p.theta }).collect()
}

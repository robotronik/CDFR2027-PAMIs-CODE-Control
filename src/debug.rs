// false = not started
pub const DEBUG_ENABLE_BRAIN_COMM: bool = true; // if false, no OTA: reflash over USB
pub const DEBUG_ENABLE_MOTOR_CONTROL: bool = true; // OTOS and motors; if false, OTA pushes end up refused
pub const DEBUG_ENABLE_MOTORS: bool = true; // if false, wheels roll freely but the OTOS is still read
pub const DEBUG_ENABLE_SERVOS: bool = true;
pub const DEBUG_ENABLE_BATTERY: bool = true; // if false, battery low is never reported
// disable brain comm if the following is true
pub const DEBUG_MOTION_COMMANDS: bool = false; // false by default, only use to tune control

pub const IS_EVERYTHING_ENABLED: bool = DEBUG_ENABLE_BRAIN_COMM
    && DEBUG_ENABLE_MOTOR_CONTROL
    && DEBUG_ENABLE_MOTORS
    && DEBUG_ENABLE_SERVOS
    && DEBUG_ENABLE_BATTERY;

use crate::motor_control::{MotionCommand, MotionCommandSender, RobotPose};
use embassy_executor::Spawner;
use embassy_time::Timer;

const SEND_DELAY_MS: u64 = 1000;

#[embassy_executor::task]
async fn run_debug_move_commands(sender: MotionCommandSender) {
    let pose_list: [RobotPose; 1] = [RobotPose { x: 0.0, y: 0.0, theta: 0.0 }];
    for pose in pose_list {
        sender.send(MotionCommand::TargetPose(pose)).await;
        Timer::after_millis(SEND_DELAY_MS).await;
    }
}

pub struct DebugMotionCommandsTask;

impl DebugMotionCommandsTask {
    pub fn spawn(spawner: &Spawner, sender: MotionCommandSender) {
        let token = run_debug_move_commands(sender)
            .expect("Failed to create DebugMotionCommandsTask (token exhaustion)");
        spawner.spawn(token);
    }
}

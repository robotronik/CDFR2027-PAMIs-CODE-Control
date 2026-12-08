use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{self, Channel};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotionCommand {
    Stop,
    TargetPose { x: f32, y: f32, theta: f32 },
    // Overwrites the OTOS pose: the Brain sends the start pose, in the table frame
    SetPose { x: f32, y: f32, theta: f32 },
}

pub const MOTION_COMMAND_DEPTH: usize = 4;

pub type MotionCommandChannel =
    Channel<CriticalSectionRawMutex, MotionCommand, MOTION_COMMAND_DEPTH>;
pub type MotionCommandSender =
    channel::Sender<'static, CriticalSectionRawMutex, MotionCommand, MOTION_COMMAND_DEPTH>;
pub type MotionCommandReceiver =
    channel::Receiver<'static, CriticalSectionRawMutex, MotionCommand, MOTION_COMMAND_DEPTH>;

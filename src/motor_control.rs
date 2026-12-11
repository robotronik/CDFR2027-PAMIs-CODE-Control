mod control_law;
mod motor_commands;
mod motors;
mod otos;
mod robot_state;
mod task;

pub use control_law::{
    CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES, motor_duty,
};
pub use motor_commands::{MotionCommand, MotionCommandChannel, MotionCommandSender};
pub use motors::Motors;
pub use otos::{Otos, decode_pose_and_velocity, encode_pose};
pub use robot_state::{RobotPose, RobotPoseReceiver, RobotPoseWatch, RobotVel, wrap_angle};
pub use task::MotorControlTask;

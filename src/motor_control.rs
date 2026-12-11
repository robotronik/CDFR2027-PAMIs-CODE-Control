mod control_law;
mod motor_commands;
mod motor_control_task;
mod motors;
mod otos;
mod robot_state;

pub use control_law::{
    CONTROL_PERIOD, ControlLoop, ControlParams, FULL_DUTY, WHEEL_ANGLES, motor_duty,
};
pub use motor_commands::{MotionCommand, MotionCommandChannel, MotionCommandSender};
pub use motor_control_task::MotorControlTask;
pub use motors::Motors;
pub use otos::{Otos, decode_pose_and_velocity, encode_pose};
pub use robot_state::{RobotPose, RobotPoseReceiver, RobotPoseWatch, RobotVel, wrap_angle};

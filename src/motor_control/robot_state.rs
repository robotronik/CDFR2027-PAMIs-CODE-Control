use core::f32::consts::{PI, TAU};
use core::ops::Sub;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::{self, Watch};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RobotPose {
    pub x: f32,
    pub y: f32,
    pub theta: f32,
}

// mm/s and rad/s, world frame
#[derive(Clone, Copy, Debug, Default)]
pub struct RobotVel {
    pub vx: f32,
    pub vy: f32,
    pub omega: f32,
}

// Radians, wrapped to [-PI, PI)
pub fn wrap_angle(angle: f32) -> f32 {
    let wrapped = (angle + PI) % TAU;
    if wrapped < 0.0 {
        wrapped + TAU - PI
    } else {
        wrapped - PI
    }
}

// Theta is wrapped so the error takes the shortest rotation
impl Sub for RobotPose {
    type Output = RobotPose;

    fn sub(self, rhs: RobotPose) -> RobotPose {
        RobotPose {
            x: self.x - rhs.x,
            y: self.y - rhs.y,
            theta: wrap_angle(self.theta - rhs.theta),
        }
    }
}

pub const ROBOT_POSE_RECEIVERS: usize = 1;

pub type RobotPoseWatch = Watch<CriticalSectionRawMutex, RobotPose, ROBOT_POSE_RECEIVERS>;
pub type RobotPoseSender =
    watch::Sender<'static, CriticalSectionRawMutex, RobotPose, ROBOT_POSE_RECEIVERS>;
pub type RobotPoseReceiver =
    watch::Receiver<'static, CriticalSectionRawMutex, RobotPose, ROBOT_POSE_RECEIVERS>;

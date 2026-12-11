use super::control_law::{CONTROL_PERIOD, ControlLoop};
use super::motor_commands::{MotionCommand, MotionCommandReceiver};
use super::motors::Motors;
use super::otos::Otos;
use super::robot_state::{RobotPose, RobotPoseSender, RobotVel};
use crate::board::DcMotorPins;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use esp_hal::peripherals::MCPWM0;
use log::{debug, info, warn};

const MAX_DT: Duration = Duration::from_millis(50);

struct MotionState {
    target_pose: RobotPose,
    // Stop needs the current pose, only known after the OTOS read. Pending at boot so the robot
    // holds where it is: after a warm restart the OTOS pose is kept and origin may be far away.
    is_stop_pending: bool,
    // Retried every tick until the OTOS takes it
    pending_pose: Option<RobotPose>,
    control_loop: ControlLoop,
}

impl MotionState {
    fn new() -> Self {
        Self {
            target_pose: RobotPose::default(),
            is_stop_pending: true,
            pending_pose: None,
            control_loop: ControlLoop::default(),
        }
    }

    fn handle_command(&mut self, command: MotionCommand) {
        match command {
            MotionCommand::Stop => self.is_stop_pending = true,
            MotionCommand::TargetPose { x, y, theta } => {
                self.target_pose = RobotPose { x, y, theta };
                self.is_stop_pending = false;
            }
            // Holds where it is in the new frame, unless a TargetPose follows in the same drain
            MotionCommand::SetPose { x, y, theta } => {
                self.pending_pose = Some(RobotPose { x, y, theta });
                self.is_stop_pending = true;
            }
        }
        self.control_loop.reset();
    }

    // Brake, then hold the pose where the robot was when Stop arrived
    fn hold_if_stop_pending(&mut self, current_pose: RobotPose) {
        if self.is_stop_pending {
            self.target_pose = current_pose;
            self.is_stop_pending = false;
        }
    }
}

struct MotorController {
    motors: Motors,
    otos: Otos,
    command_receiver: MotionCommandReceiver,
    pose_sender: RobotPoseSender,
    motion: MotionState,
    is_otos_responding: bool,
    last_read_time: Instant,
}

impl MotorController {
    // One control period
    async fn tick(&mut self) {
        // Before the OTOS read so commands keep flowing during a sensor outage
        self.handle_pending_commands();

        let is_pose_applied = self.apply_pending_pose_or_brake().await;
        if !is_pose_applied {
            return;
        }

        let read_time = Instant::now();
        let Some((pose, velocity)) = self.read_pose_or_brake().await else {
            return;
        };
        let dt = self.time_since_last_read(read_time);

        self.motion.hold_if_stop_pending(pose);
        self.drive_to_target(pose, velocity, dt);
        self.pose_sender.send(pose);
    }

    // The last command wins
    fn handle_pending_commands(&mut self) {
        while let Ok(command) = self.command_receiver.try_receive() {
            debug!("MotorControl (Core 1) received command: {:?}", command);
            self.motion.handle_command(command);
        }
    }

    // False when the OTOS refused the pose and the robot was braked
    async fn apply_pending_pose_or_brake(&mut self) -> bool {
        let Some(pose) = self.motion.pending_pose else {
            return true;
        };
        if let Err(err) = self.otos.set_pose(&pose).await {
            // Steering with the old frame's pose toward a table-frame target would go anywhere
            warn!("MotorControl: OTOS set pose failed ({:?}), braking", err);
            self.motors.brake();
            return false;
        }
        self.motion.pending_pose = None;
        true
    }

    // None when the read failed and the robot was braked
    async fn read_pose_or_brake(&mut self) -> Option<(RobotPose, RobotVel)> {
        match self.otos.read_pose_and_velocity().await {
            Ok(reading) => {
                if !self.is_otos_responding {
                    info!("MotorControl: OTOS reads recovered");
                    self.is_otos_responding = true;
                }
                Some(reading)
            }
            Err(err) => {
                if self.is_otos_responding {
                    warn!("MotorControl: OTOS read failed ({:?}), braking", err);
                    self.is_otos_responding = false;
                }
                // Steering on a stale position is worse than braking for a tick
                self.motors.brake();
                // Empty watch: BrainComm reports ODOMETRY_NOT_READY
                self.pose_sender.clear();
                None
            }
        }
    }

    // Clamped so a stall doesn't produce a huge step
    fn time_since_last_read(&mut self, read_time: Instant) -> Duration {
        let dt = (read_time - self.last_read_time).min(MAX_DT);
        self.last_read_time = read_time;
        dt
    }

    fn drive_to_target(&mut self, pose: RobotPose, velocity: RobotVel, dt: Duration) {
        let error = self.motion.target_pose - pose;
        let commands = self
            .motion
            .control_loop
            .calculate_motor_commands(error, velocity, pose.theta, dt);
        self.motors.drive(commands);
    }
}

#[embassy_executor::task]
async fn run_motor_control(
    motor_pins: [DcMotorPins; 3],
    mcpwm0: MCPWM0<'static>,
    mut otos: Otos,
    command_receiver: MotionCommandReceiver,
    pose_sender: RobotPoseSender,
) {
    let motors = Motors::new(motor_pins, mcpwm0);
    otos.init().await;

    let mut ticker = Ticker::every(CONTROL_PERIOD);
    let mut controller = MotorController {
        motors,
        otos,
        command_receiver,
        pose_sender,
        motion: MotionState::new(),
        is_otos_responding: true,
        last_read_time: Instant::now(),
    };
    loop {
        ticker.next().await;
        controller.tick().await;
    }
}

pub struct MotorControlTask;

impl MotorControlTask {
    pub fn spawn(
        spawner: &Spawner,
        motor_pins: [DcMotorPins; 3],
        mcpwm0: MCPWM0<'static>,
        otos: Otos,
        command_receiver: MotionCommandReceiver,
        pose_sender: RobotPoseSender,
    ) {
        let token = run_motor_control(motor_pins, mcpwm0, otos, command_receiver, pose_sender)
            .expect("Failed to create MotorControlTask (token exhaustion)");
        spawner.spawn(token);
    }
}

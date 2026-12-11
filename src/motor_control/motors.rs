use super::control_law::{CONTROL_PERIOD, ControlLoop, FULL_DUTY, motor_duty};
use super::motor_commands::{MotionCommand, MotionCommandReceiver};
use super::otos::Otos;
use super::robot_state::{RobotPose, RobotPoseSender, RobotVel};
use crate::board::DcMotorPins;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Ticker};
use esp_hal::mcpwm::{McPwm, PeripheralClockConfig, operator::PwmPinConfig, timer::PwmWorkingMode};
use esp_hal::peripherals::MCPWM0;
use esp_hal::time::Rate;
use log::{debug, info, warn};

const MAX_DT: Duration = Duration::from_millis(50);

const PWM_FREQ: Rate = Rate::from_khz(20);

type Duties = [(u16, u16); 3];

// Both inputs high = DRV8871 brake (both low would coast)
const BRAKE: Duties = [(FULL_DUTY, FULL_DUTY); 3];

struct MotionState {
    target_pose: RobotPose,
    // Stop needs the current pose, only known after the OTOS read. Pending at boot so the robot
    // holds where it is: after a warm restart the OTOS pose is kept and origin may be far away.
    stop_pending: bool,
    // Retried every tick until the OTOS takes it
    pose_to_set: Option<RobotPose>,
    control_loop: ControlLoop,
}

impl MotionState {
    fn new() -> Self {
        Self {
            target_pose: RobotPose::default(),
            stop_pending: true,
            pose_to_set: None,
            control_loop: ControlLoop::default(),
        }
    }

    fn handle_command(&mut self, command: MotionCommand) {
        match command {
            MotionCommand::Stop => self.stop_pending = true,
            MotionCommand::TargetPose { x, y, theta } => {
                self.target_pose = RobotPose { x, y, theta };
                self.stop_pending = false;
            }
            // Holds where it is in the new frame, unless a TargetPose follows in the same drain
            MotionCommand::SetPose { x, y, theta } => {
                self.pose_to_set = Some(RobotPose { x, y, theta });
                self.stop_pending = true;
            }
        }
        self.control_loop.reset();
    }

    // Brake, then hold the pose where the robot was when Stop arrived
    fn hold_if_stop_pending(&mut self, current_pose: RobotPose) {
        if self.stop_pending {
            self.target_pose = current_pose;
            self.stop_pending = false;
        }
    }
}

// False when the OTOS refused the pose: the robot is braked and the tick is over
async fn apply_pose_to_set(
    otos: &mut Otos,
    motion: &mut MotionState,
    set_duties: &mut impl FnMut(Duties),
) -> bool {
    let Some(pose) = motion.pose_to_set else {
        return true;
    };
    match otos.set_pose(&pose).await {
        Ok(()) => {
            motion.pose_to_set = None;
            true
        }
        Err(err) => {
            // Steering with the old frame's pose toward a table-frame target would go anywhere
            warn!("MotorControl: OTOS set pose failed ({:?}), braking", err);
            set_duties(BRAKE);
            false
        }
    }
}

// None when the read failed: the robot is braked and the tick is over
async fn read_pose_or_brake(
    otos: &mut Otos,
    otos_ok: &mut bool,
    set_duties: &mut impl FnMut(Duties),
    pose_sender: &RobotPoseSender,
) -> Option<(RobotPose, RobotVel)> {
    match otos.read_pose_and_velocity().await {
        Ok(reading) => {
            if !*otos_ok {
                info!("MotorControl: OTOS reads recovered");
                *otos_ok = true;
            }
            Some(reading)
        }
        Err(err) => {
            // Steering on a stale position is worse than braking for a tick
            if *otos_ok {
                warn!("MotorControl: OTOS read failed ({:?}), braking", err);
                *otos_ok = false;
            }
            set_duties(BRAKE);
            // Empty watch: BrainComm reports ODOMETRY_NOT_READY
            pose_sender.clear();
            None
        }
    }
}

#[embassy_executor::task]
async fn run_motor_control(
    motors: [DcMotorPins; 3],
    mcpwm0: MCPWM0<'static>,
    mut otos: Otos,
    command_receiver: MotionCommandReceiver,
    pose_sender: RobotPoseSender,
) {
    let clock_cfg = PeripheralClockConfig::with_frequency(Rate::from_mhz(40)).unwrap();
    let mut mcpwm = McPwm::new(mcpwm0, clock_cfg);
    // All operators share timer0 so the three motors switch in phase
    mcpwm.operator0.set_timer(&mcpwm.timer0);
    mcpwm.operator1.set_timer(&mcpwm.timer0);
    mcpwm.operator2.set_timer(&mcpwm.timer0);

    let [m0, m1, m2] = motors;
    let mut pwm0 = mcpwm.operator0.with_pins(
        m0.in1,
        PwmPinConfig::UP_ACTIVE_HIGH,
        m0.in2,
        PwmPinConfig::UP_ACTIVE_HIGH,
    );
    let mut pwm1 = mcpwm.operator1.with_pins(
        m1.in1,
        PwmPinConfig::UP_ACTIVE_HIGH,
        m1.in2,
        PwmPinConfig::UP_ACTIVE_HIGH,
    );
    let mut pwm2 = mcpwm.operator2.with_pins(
        m2.in1,
        PwmPinConfig::UP_ACTIVE_HIGH,
        m2.in2,
        PwmPinConfig::UP_ACTIVE_HIGH,
    );

    let timer_cfg = clock_cfg
        .timer_clock_with_frequency(FULL_DUTY - 1, PwmWorkingMode::Increase, PWM_FREQ)
        .unwrap();
    mcpwm.timer0.start(timer_cfg);

    let mut set_duties = |duties: Duties| {
        pwm0.0.set_timestamp(duties[0].0);
        pwm0.1.set_timestamp(duties[0].1);
        pwm1.0.set_timestamp(duties[1].0);
        pwm1.1.set_timestamp(duties[1].1);
        pwm2.0.set_timestamp(duties[2].0);
        pwm2.1.set_timestamp(duties[2].1);
    };

    otos.init().await;

    let mut motion = MotionState::new();
    let mut otos_ok = true;

    let mut ticker = Ticker::every(CONTROL_PERIOD);
    let mut last_read_time = Instant::now();

    loop {
        ticker.next().await;

        // Drained before the OTOS read so commands keep flowing during a sensor outage; the last one wins
        while let Ok(command) = command_receiver.try_receive() {
            debug!("MotorControl (Core 1) received command: {:?}", command);
            motion.handle_command(command);
        }

        if !apply_pose_to_set(&mut otos, &mut motion, &mut set_duties).await {
            continue;
        }

        let read_time = Instant::now();
        let Some((current_pose, current_vel)) =
            read_pose_or_brake(&mut otos, &mut otos_ok, &mut set_duties, &pose_sender).await
        else {
            continue;
        };

        motion.hold_if_stop_pending(current_pose);

        // Clamped so a stall doesn't produce a huge step
        let dt = (read_time - last_read_time).min(MAX_DT);
        last_read_time = read_time;

        let commands = motion.control_loop.calculate_motor_commands(
            motion.target_pose - current_pose,
            current_vel,
            current_pose.theta,
            dt,
        );
        set_duties(commands.map(motor_duty));

        pose_sender.send(current_pose);
    }
}

pub struct MotorControlTask;

impl MotorControlTask {
    pub fn spawn(
        spawner: &Spawner,
        motors: [DcMotorPins; 3],
        mcpwm0: MCPWM0<'static>,
        otos: Otos,
        command_receiver: MotionCommandReceiver,
        pose_sender: RobotPoseSender,
    ) {
        let token = run_motor_control(motors, mcpwm0, otos, command_receiver, pose_sender)
            .expect("Failed to create MotorControlTask (token exhaustion)");
        spawner.spawn(token);
    }
}

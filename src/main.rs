#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use esp_hal::system::{Stack, software_reset};
use esp_storage::FlashStorage;
use static_cell::{ConstStaticCell, StaticCell};

use pami_control::board::Board;
use pami_control::brain_comm::{BrainCommLinks, BrainCommTask, Ota, trial_boot};
use pami_control::debug::{
    DEBUG_ENABLE_BATTERY, DEBUG_ENABLE_BRAIN_COMM, DEBUG_ENABLE_MOTOR_CONTROL, DEBUG_ENABLE_SERVOS,
    DEBUG_MOTION_COMMANDS, DebugMotionCommandsTask, IS_EVERYTHING_ENABLED,
};
use pami_control::motor_control::{MotionCommandChannel, MotorControlTask, Otos, RobotPoseWatch};
use pami_control::servo_control::{ServoCommandChannel, ServoControlTask};
use pami_control::utility::{BatteryLowWatch, BatteryTask, ButtonTask, LedTask};

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    Board::stop_motors_after_panic();
    log::error!("{}", info);
    // Resets both cores; the next boot keeps the OTOS pose and flags the restart to the Brain
    software_reset()
}

esp_bootloader_esp_idf::esp_app_desc!();

const LED_BLINK_MS: u64 = 500;

static STACK_CORE_1: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());
static EXECUTOR_CORE_1: StaticCell<esp_rtos::embassy::Executor> = StaticCell::new();

static MOTION_COMMANDS: MotionCommandChannel = MotionCommandChannel::new();
static ROBOT_POSE: RobotPoseWatch = RobotPoseWatch::new();
static SERVO_COMMANDS: ServoCommandChannel = ServoCommandChannel::new();
static BATTERY_LOW: BatteryLowWatch = BatteryLowWatch::new();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let board = Board::init();
    if !IS_EVERYTHING_ENABLED {
        log::warn!("debug: some components are disabled in debug.rs");
    }
    // The only FlashStorage: one created after a flash write reads the flash size as 0
    let mut flash = FlashStorage::new(board.peripherals.flash).multicore_auto_park();
    let has_rolled_back = trial_boot(&mut flash);
    if has_rolled_back {
        software_reset();
    }

    if DEBUG_ENABLE_MOTOR_CONTROL {
        let motors = board.motors;
        let mcpwm0 = board.peripherals.mcpwm0;
        let (otos_pins, i2c0) = (board.i2c, board.peripherals.i2c0);
        esp_rtos::start_second_core(
            board.peripherals.cpu_ctrl,
            board.peripherals.intr1,
            STACK_CORE_1.take(),
            move || {
                let otos = Otos::new(otos_pins, i2c0);
                let executor = EXECUTOR_CORE_1.init(esp_rtos::embassy::Executor::new());
                executor.run(|spawner_core1| {
                    MotorControlTask::spawn(
                        &spawner_core1,
                        motors,
                        mcpwm0,
                        otos,
                        MOTION_COMMANDS.receiver(),
                        ROBOT_POSE.sender(),
                    );
                });
            },
        );
        if DEBUG_MOTION_COMMANDS {
            DebugMotionCommandsTask::spawn(&spawner, MOTION_COMMANDS.sender());
        }
    }

    LedTask::spawn(&spawner, board.status_led, LED_BLINK_MS);
    ButtonTask::spawn(&spawner, board.boot_button);
    if DEBUG_ENABLE_BATTERY {
        BatteryTask::spawn(
            &spawner,
            board.battery_level,
            board.peripherals.adc1,
            BATTERY_LOW.sender(),
        );
    }

    if DEBUG_ENABLE_SERVOS {
        ServoControlTask::spawn(
            &spawner,
            board.servos,
            board.peripherals.ledc,
            SERVO_COMMANDS.receiver(),
        );
    }

    if DEBUG_ENABLE_BRAIN_COMM {
        BrainCommTask::spawn(
            &spawner,
            board.spi,
            board.peripherals.spi2,
            board.peripherals.dma0,
            BrainCommLinks {
                motion: MOTION_COMMANDS.sender(),
                servo: SERVO_COMMANDS.sender(),
                robot_pose: ROBOT_POSE
                    .receiver()
                    .expect("RobotPose watch has no free receiver slot"),
                battery_low: BATTERY_LOW
                    .receiver()
                    .expect("BatteryLow watch has no free receiver slot"),
            },
            Ota::new(flash),
        );
    }

    core::future::pending().await
}

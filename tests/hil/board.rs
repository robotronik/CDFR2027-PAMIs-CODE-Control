// Board safety tests, run on the board with `cargo hil`. No wiring needed.

#![no_std]
#![no_main]

esp_bootloader_esp_idf::esp_app_desc!();

#[cfg(test)]
#[embedded_test::tests(executor = esp_rtos::embassy::Executor::new())]
mod tests {
    use embassy_time::Timer;
    use esp_hal::peripherals::{GPIO, IO_MUX};
    use pami_control::board::Board;
    use pami_control::motor_control::Motors;

    // Real voltage level on GPIO4 (motor 0 IN1), read straight from the registers.
    // Input::new(GPIO4) would detach MCPWM from the pin, so the "high before" check would always fail.
    // Instead: enable the pad's input buffer (output-only pads can't be read back), then read the GPIO input register.
    fn motor0_in1_level_is_high() -> bool {
        IO_MUX::regs().gpio(4).modify(|_, w| w.fun_ie().set_bit());
        GPIO::regs().in_().read().bits() & (1 << 4) != 0
    }

    #[init]
    fn init() -> Board {
        rtt_target::rtt_init_log!();
        Board::init()
    }

    // With PWM driving IN1 high, the panic stop pulls the pin low
    #[test]
    async fn stop_motors_after_panic_overrides_running_pwm(board: Board) {
        let mut motors = Motors::new(board.motors, board.peripherals.mcpwm0);
        // Motor 0 at 100 % duty
        motors.drive([1000, 0, 0]);
        Timer::after_millis(1).await;
        assert!(
            motor0_in1_level_is_high(),
            "PWM didn't drive IN1 high, test setup is wrong"
        );

        Board::stop_motors_after_panic();
        Timer::after_millis(1).await;
        assert!(
            !motor0_in1_level_is_high(),
            "IN1 still high after stop_motors_after_panic"
        );
    }
}

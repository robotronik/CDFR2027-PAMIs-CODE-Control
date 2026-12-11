use super::control_law::{FULL_DUTY, motor_duty};
use crate::board::DcMotorPins;
use esp_hal::mcpwm::operator::{Operator, PwmPin, PwmPinConfig};
use esp_hal::mcpwm::timer::{PwmWorkingMode, Timer};
use esp_hal::mcpwm::{McPwm, PeripheralClockConfig};
use esp_hal::peripherals::MCPWM0;
use esp_hal::time::Rate;

const PWM_CLOCK: Rate = Rate::from_mhz(40);
const PWM_FREQ: Rate = Rate::from_khz(20);

// Both inputs high = DRV8871 brake (both low would coast)
const BRAKE: (u16, u16) = (FULL_DUTY, FULL_DUTY);

type Mcpwm = MCPWM0<'static>;
// The IN1 and IN2 outputs of one motor
type PwmPins<const MOTOR: u8> = (
    PwmPin<'static, Mcpwm, MOTOR, true>,
    PwmPin<'static, Mcpwm, MOTOR, false>,
);

pub struct Motors {
    pwm0: PwmPins<0>,
    pwm1: PwmPins<1>,
    pwm2: PwmPins<2>,
    // Kept because dropping it releases the PWM clock
    _timer: Timer<0, Mcpwm>,
}

impl Motors {
    pub fn new(pins: [DcMotorPins; 3], mcpwm0: Mcpwm) -> Self {
        let clock_cfg = PeripheralClockConfig::with_frequency(PWM_CLOCK).unwrap();
        let mcpwm = McPwm::new(mcpwm0, clock_cfg);
        let mut timer = mcpwm.timer0;

        let [pins0, pins1, pins2] = pins;
        let pwm0 = attach_pins(mcpwm.operator0, &timer, pins0);
        let pwm1 = attach_pins(mcpwm.operator1, &timer, pins1);
        let pwm2 = attach_pins(mcpwm.operator2, &timer, pins2);

        let timer_cfg = clock_cfg
            .timer_clock_with_frequency(FULL_DUTY - 1, PwmWorkingMode::Increase, PWM_FREQ)
            .unwrap();
        timer.start(timer_cfg);

        Self {
            pwm0,
            pwm1,
            pwm2,
            _timer: timer,
        }
    }

    // Commands go from -FULL_DUTY (full backward) to FULL_DUTY (full forward)
    pub fn drive(&mut self, commands: [i16; 3]) {
        self.set_duties(commands.map(motor_duty));
    }

    pub fn brake(&mut self) {
        self.set_duties([BRAKE; 3]);
    }

    fn set_duties(&mut self, [duty0, duty1, duty2]: [(u16, u16); 3]) {
        set_duty(&mut self.pwm0, duty0);
        set_duty(&mut self.pwm1, duty1);
        set_duty(&mut self.pwm2, duty2);
    }
}

// All motors share one timer so they switch in phase
fn attach_pins<const MOTOR: u8>(
    mut operator: Operator<'static, MOTOR, Mcpwm>,
    timer: &Timer<0, Mcpwm>,
    pins: DcMotorPins,
) -> PwmPins<MOTOR> {
    operator.set_timer(timer);
    operator.with_pins(
        pins.in1,
        PwmPinConfig::UP_ACTIVE_HIGH,
        pins.in2,
        PwmPinConfig::UP_ACTIVE_HIGH,
    )
}

fn set_duty<const MOTOR: u8>(pwm: &mut PwmPins<MOTOR>, (in1_duty, in2_duty): (u16, u16)) {
    let (in1, in2) = pwm;
    in1.set_timestamp(in1_duty);
    in2.set_timestamp(in2_duty);
}

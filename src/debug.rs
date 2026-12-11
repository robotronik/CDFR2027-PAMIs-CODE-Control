// false = not started
pub const DEBUG_ENABLE_BRAIN_COMM: bool = true; // if false, no OTA: reflash over USB
pub const DEBUG_ENABLE_MOTOR_CONTROL: bool = true; // OTOS and motors; if false, OTA pushes end up refused
pub const DEBUG_ENABLE_MOTORS: bool = true; // if false, wheels roll freely but the OTOS is still read
pub const DEBUG_ENABLE_SERVOS: bool = true;
pub const DEBUG_ENABLE_BATTERY: bool = true; // if false, battery low is never reported

pub const IS_EVERYTHING_ENABLED: bool = DEBUG_ENABLE_BRAIN_COMM
    && DEBUG_ENABLE_MOTOR_CONTROL
    && DEBUG_ENABLE_MOTORS
    && DEBUG_ENABLE_SERVOS
    && DEBUG_ENABLE_BATTERY;

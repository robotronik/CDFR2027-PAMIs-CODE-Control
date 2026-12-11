mod communication;
mod ota;
mod protocol;

pub use communication::{BrainCommLinks, BrainCommTask, handle_frame};
pub use ota::{Ota, OtaTransfer, trial_boot};
pub use protocol::{
    BATTERY_LOW_FLAG, FRAME_LEN, Frame, MAGIC, ODOMETRY_NOT_READY_FLAG, OtaRequest, RESTARTED_FLAG,
    Request, Status, crc8, decode, encode_ota_reply, encode_reply, reply_flags,
};

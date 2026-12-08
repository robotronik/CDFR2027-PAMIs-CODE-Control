// Wire format: https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol

use crate::motor_control::{MotionCommand, RobotPose};
use crate::servo_control::{SERVO_COUNT, ServoCommand};

pub const FRAME_LEN: usize = 16;
pub const MAGIC: u8 = 0xA5;

pub type Frame = [u8; FRAME_LEN];

#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Status {
    Ack = 0,
    BadMagic = 1,
    BadCrc = 2,
    UnknownOpcode = 3,
    BadArgument = 4,
    QueueFull = 5,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Request {
    Nop,
    Motion(MotionCommand),
    Servo(ServoCommand),
    Ota(OtaRequest),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OtaRequest {
    Begin { size: u32 },
    Data { offset: u32, bytes: [u8; 8] },
    End { crc: u32 },
    Confirm { crc: u32, size: u32 },
}

// CRC-8/SMBUS: poly 0x07, init 0x00
pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}

// Errors are checked in order and only the first is reported
pub fn decode(frame: &Frame) -> Result<Request, Status> {
    if frame[0] != MAGIC {
        return Err(Status::BadMagic);
    }
    if crc8(&frame[..15]) != frame[15] {
        return Err(Status::BadCrc);
    }
    let data = &frame[3..15];
    match frame[1] {
        0x00 => Ok(Request::Nop),
        0x01 => Ok(Request::Motion(MotionCommand::Stop)),
        0x02 => Ok(Request::Motion(MotionCommand::TargetPose {
            x: read_f32(data, 0)?,
            y: read_f32(data, 4)?,
            theta: read_f32(data, 8)?,
        })),
        0x03 if (data[0] as usize) < SERVO_COUNT && data[1] <= 180 => {
            Ok(Request::Servo(ServoCommand::SetAngle {
                id: data[0],
                angle_deg: data[1],
            }))
        }
        0x03 => Err(Status::BadArgument),
        0x04 => Ok(Request::Ota(OtaRequest::Begin {
            size: read_u32(data, 0),
        })),
        0x05 => Ok(Request::Ota(OtaRequest::Data {
            offset: read_u32(data, 0),
            bytes: data[4..12].try_into().unwrap(),
        })),
        0x06 => Ok(Request::Ota(OtaRequest::End {
            crc: read_u32(data, 0),
        })),
        0x07 => Ok(Request::Ota(OtaRequest::Confirm {
            crc: read_u32(data, 0),
            size: read_u32(data, 4),
        })),
        0x08 => Ok(Request::Motion(MotionCommand::SetPose {
            x: read_f32(data, 0)?,
            y: read_f32(data, 4)?,
            theta: read_f32(data, 8)?,
        })),
        _ => Err(Status::UnknownOpcode),
    }
}

fn read_u32(data: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([data[at], data[at + 1], data[at + 2], data[at + 3]])
}

fn read_f32(data: &[u8], at: usize) -> Result<f32, Status> {
    let value = f32::from_bits(read_u32(data, at));
    if value.is_finite() {
        Ok(value)
    } else {
        Err(Status::BadArgument)
    }
}

// Reply status byte: bits 0-4 Status code, bits 5-7 flags OR-ed in by the caller
pub const RESTARTED_FLAG: u8 = 0x20;
pub const ODOMETRY_NOT_READY_FLAG: u8 = 0x40;
pub const BATTERY_LOW_FLAG: u8 = 0x80;

pub fn encode_reply(status: Status, flags: u8, seq: u8, pose: &RobotPose) -> Frame {
    let mut frame = [0u8; FRAME_LEN];
    frame[0] = MAGIC;
    frame[1] = status as u8 | flags;
    frame[2] = seq;
    frame[3..7].copy_from_slice(&pose.x.to_le_bytes());
    frame[7..11].copy_from_slice(&pose.y.to_le_bytes());
    frame[11..15].copy_from_slice(&pose.theta.to_le_bytes());
    frame[15] = crc8(&frame[..15]);
    frame
}

// Reply from OTA_BEGIN until the Control reboots: position and size replace the robot pose
pub fn encode_ota_reply(status: Status, flags: u8, seq: u8, position: u32, size: u32) -> Frame {
    let mut frame = [0u8; FRAME_LEN];
    frame[0] = MAGIC;
    frame[1] = status as u8 | flags;
    frame[2] = seq;
    frame[3..7].copy_from_slice(&position.to_le_bytes());
    frame[7..11].copy_from_slice(&size.to_le_bytes());
    frame[15] = crc8(&frame[..15]);
    frame
}

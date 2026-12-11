// Wire format: https://github.com/robotronik/CDFR2027-PAMIs-CODE-Control/wiki/BrainBoard-SPI-Protocol

use crate::motor_control::{MotionCommand, RobotPose};
use crate::servo_control::{SERVO_COUNT, ServoCommand};

pub const FRAME_LEN: usize = 16;
pub const MAGIC: u8 = 0xA5;
// Image bytes carried by one OTA DATA frame
pub const OTA_DATA_BYTES: usize = 8;

pub type Frame = [u8; FRAME_LEN];

// Byte positions in a frame: byte 1 is the opcode in a request, the status in a reply
const MAGIC_AT: usize = 0;
const OPCODE_AT: usize = 1;
const STATUS_AT: usize = 1;
pub const SEQ_AT: usize = 2;
const DATA_AT: usize = 3;
const CRC_AT: usize = FRAME_LEN - 1;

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
    Begin {
        size: u32,
    },
    Data {
        offset: u32,
        bytes: [u8; OTA_DATA_BYTES],
    },
    End {
        crc: u32,
    },
    Confirm {
        crc: u32,
        size: u32,
    },
}

// CRC-8/SMBUS, init 0x00
const CRC8_POLY: u8 = 0x07;

pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in bytes {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ CRC8_POLY
            } else {
                crc << 1
            };
        }
    }
    crc
}

mod opcode {
    pub const NOP: u8 = 0x00;
    pub const STOP: u8 = 0x01;
    pub const TARGET_POSE: u8 = 0x02;
    pub const SET_SERVO: u8 = 0x03;
    pub const OTA_BEGIN: u8 = 0x04;
    pub const OTA_DATA: u8 = 0x05;
    pub const OTA_END: u8 = 0x06;
    pub const OTA_CONFIRM: u8 = 0x07;
    pub const SET_POSE: u8 = 0x08;
}

const MAX_SERVO_ANGLE_DEG: u8 = 180;

// Errors are checked in order and only the first is reported
pub fn decode(frame: &Frame) -> Result<Request, Status> {
    if frame[MAGIC_AT] != MAGIC {
        return Err(Status::BadMagic);
    }
    if crc8(&frame[..CRC_AT]) != frame[CRC_AT] {
        return Err(Status::BadCrc);
    }
    let data = &frame[DATA_AT..CRC_AT];
    match frame[OPCODE_AT] {
        opcode::NOP => Ok(Request::Nop),
        opcode::STOP => Ok(Request::Motion(MotionCommand::Stop)),
        opcode::TARGET_POSE => {
            let pose = read_pose(data)?;
            Ok(Request::Motion(MotionCommand::TargetPose(pose)))
        }
        opcode::SET_SERVO => decode_servo(data),
        opcode::OTA_BEGIN => Ok(Request::Ota(OtaRequest::Begin {
            size: read_u32(data, 0),
        })),
        opcode::OTA_DATA => Ok(Request::Ota(OtaRequest::Data {
            offset: read_u32(data, 0),
            bytes: data[4..4 + OTA_DATA_BYTES].try_into().unwrap(),
        })),
        opcode::OTA_END => Ok(Request::Ota(OtaRequest::End {
            crc: read_u32(data, 0),
        })),
        opcode::OTA_CONFIRM => Ok(Request::Ota(OtaRequest::Confirm {
            crc: read_u32(data, 0),
            size: read_u32(data, 4),
        })),
        opcode::SET_POSE => {
            let pose = read_pose(data)?;
            Ok(Request::Motion(MotionCommand::SetPose(pose)))
        }
        _ => Err(Status::UnknownOpcode),
    }
}

fn read_pose(data: &[u8]) -> Result<RobotPose, Status> {
    Ok(RobotPose {
        x: read_f32(data, 0)?,
        y: read_f32(data, 4)?,
        theta: read_f32(data, 8)?,
    })
}

fn decode_servo(data: &[u8]) -> Result<Request, Status> {
    let (id, angle_deg) = (data[0], data[1]);
    let is_known_servo = (id as usize) < SERVO_COUNT;
    let is_reachable_angle = angle_deg <= MAX_SERVO_ANGLE_DEG;
    if !is_known_servo || !is_reachable_angle {
        return Err(Status::BadArgument);
    }
    Ok(Request::Servo(ServoCommand::SetAngle { id, angle_deg }))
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

fn reply_header(status: Status, flags: u8, seq: u8) -> Frame {
    let mut frame = [0u8; FRAME_LEN];
    frame[MAGIC_AT] = MAGIC;
    frame[STATUS_AT] = status as u8 | flags;
    frame[SEQ_AT] = seq;
    frame
}

fn append_crc(frame: &mut Frame) {
    frame[CRC_AT] = crc8(&frame[..CRC_AT]);
}

pub fn reply_flags(is_pose_known: bool, is_battery_low: bool, has_restarted: bool) -> u8 {
    let mut flags = 0;
    if !is_pose_known {
        flags |= ODOMETRY_NOT_READY_FLAG;
    }
    if is_battery_low {
        flags |= BATTERY_LOW_FLAG;
    }
    if has_restarted {
        flags |= RESTARTED_FLAG;
    }
    flags
}

pub fn encode_reply(status: Status, flags: u8, seq: u8, pose: &RobotPose) -> Frame {
    let mut frame = reply_header(status, flags, seq);
    let data = &mut frame[DATA_AT..CRC_AT];
    data[0..4].copy_from_slice(&pose.x.to_le_bytes());
    data[4..8].copy_from_slice(&pose.y.to_le_bytes());
    data[8..12].copy_from_slice(&pose.theta.to_le_bytes());
    append_crc(&mut frame);
    frame
}

// Reply from OTA_BEGIN until the Control reboots: position and size replace the robot pose
pub fn encode_ota_reply(status: Status, flags: u8, seq: u8, position: u32, size: u32) -> Frame {
    let mut frame = reply_header(status, flags, seq);
    let data = &mut frame[DATA_AT..CRC_AT];
    data[0..4].copy_from_slice(&position.to_le_bytes());
    data[4..8].copy_from_slice(&size.to_le_bytes());
    append_crc(&mut frame);
    frame
}

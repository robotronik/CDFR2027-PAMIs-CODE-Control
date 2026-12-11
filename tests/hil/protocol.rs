// BrainComm frame codec and request routing tests, run on the board with `cargo hil`

#![no_std]
#![no_main]

esp_bootloader_esp_idf::esp_app_desc!();

#[cfg(test)]
#[embedded_test::tests(executor = esp_rtos::embassy::Executor::new())]
mod tests {
    use embassy_sync::channel::Channel;
    use embassy_sync::watch::Watch;
    use esp_hal::peripherals::FLASH;
    use esp_storage::FlashStorage;
    use pami_control::brain_comm::{
        BATTERY_LOW_FLAG, BrainCommLinks, FRAME_LEN, Frame, MAGIC, ODOMETRY_NOT_READY_FLAG, Ota,
        OtaRequest, RESTARTED_FLAG, Request, Status, crc8, decode, encode_ota_reply, encode_reply,
        handle_frame, reply_flags,
    };
    use pami_control::motor_control::{
        MotionCommand, MotionCommandChannel, RobotPose, RobotPoseWatch,
    };
    use pami_control::servo_control::{ServoCommand, ServoCommandChannel};
    use pami_control::utility::BatteryLowWatch;

    // The board resets between tests, so every test gets fresh inboxes
    static MOTION: MotionCommandChannel = Channel::new();
    static SERVO: ServoCommandChannel = Channel::new();
    static POSE: RobotPoseWatch = Watch::new();
    static BATTERY_LOW: BatteryLowWatch = Watch::new();

    fn links() -> BrainCommLinks {
        BrainCommLinks {
            motion: MOTION.sender(),
            servo: SERVO.sender(),
            robot_pose: POSE.receiver().unwrap(),
            battery_low: BATTERY_LOW.receiver().unwrap(),
        }
    }

    fn ota(flash: FLASH<'static>) -> Ota {
        Ota::new(FlashStorage::new(flash).multicore_auto_park())
    }

    fn f32s(values: [f32; 3]) -> [u8; 12] {
        let mut d = [0u8; 12];
        for (i, v) in values.iter().enumerate() {
            d[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
        }
        d
    }

    fn frame(opcode: u8, seq: u8, data: &[u8]) -> Frame {
        let mut f = [0u8; FRAME_LEN];
        f[0] = MAGIC;
        f[1] = opcode;
        f[2] = seq;
        f[3..3 + data.len()].copy_from_slice(data);
        f[15] = crc8(&f[..15]);
        f
    }

    #[init]
    fn init() -> FLASH<'static> {
        rtt_target::rtt_init_log!();
        let peripherals = esp_hal::init(esp_hal::Config::default());
        let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
        esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
        peripherals.FLASH
    }

    // CRC-8/SMBUS standard check value: "123456789" gives 0xF4
    #[test]
    fn crc8_check_value() {
        assert_eq!(crc8(b"123456789"), 0xF4);
    }

    #[test]
    fn decode_nop_and_stop() {
        assert_eq!(decode(&frame(0x00, 7, &[])), Ok(Request::Nop));
        assert_eq!(
            decode(&frame(0x01, 8, &[])),
            Ok(Request::Motion(MotionCommand::Stop))
        );
    }

    #[test]
    fn decode_target_pose() {
        assert_eq!(
            decode(&frame(0x02, 1, &f32s([100.0, -50.5, 1.5]))),
            Ok(Request::Motion(MotionCommand::TargetPose(RobotPose {
                x: 100.0,
                y: -50.5,
                theta: 1.5
            })))
        );
    }

    #[test]
    fn decode_set_pose() {
        assert_eq!(
            decode(&frame(0x08, 1, &f32s([-1500.0, 1000.0, -1.5]))),
            Ok(Request::Motion(MotionCommand::SetPose(RobotPose {
                x: -1500.0,
                y: 1000.0,
                theta: -1.5
            })))
        );
    }

    // SetServo decodes id and angle, including the edge values id 0 and 180°
    #[test]
    fn decode_set_servo() {
        assert_eq!(
            decode(&frame(0x03, 2, &[3, 90])),
            Ok(Request::Servo(ServoCommand::SetAngle {
                id: 3,
                angle_deg: 90
            }))
        );
        assert_eq!(
            decode(&frame(0x03, 2, &[0, 180])),
            Ok(Request::Servo(ServoCommand::SetAngle {
                id: 0,
                angle_deg: 180
            }))
        );
    }

    // All-zero and all-0xFF frames (idle or floating bus) give BadMagic
    #[test]
    fn decode_rejects_garbage() {
        assert_eq!(decode(&[0x00; FRAME_LEN]), Err(Status::BadMagic));
        assert_eq!(decode(&[0xFF; FRAME_LEN]), Err(Status::BadMagic));
    }

    // Several errors at once report only the first one checked (magic)
    #[test]
    fn decode_reports_first_error_only() {
        let mut f = frame(0x7F, 0, &[]);
        f[0] = 0x00;
        f[15] ^= 0xFF;
        assert_eq!(decode(&f), Err(Status::BadMagic));
    }

    #[test]
    fn decode_rejects_unknown_opcode() {
        assert_eq!(decode(&frame(0x7F, 0, &[])), Err(Status::UnknownOpcode));
    }

    // NaN/infinite floats, angle 181° and servo id 4 all give BadArgument
    #[test]
    fn decode_rejects_bad_arguments() {
        for bad in [
            [f32::NAN, 0.0, 0.0],
            [0.0, f32::INFINITY, 0.0],
            [0.0, 0.0, f32::NEG_INFINITY],
        ] {
            assert_eq!(
                decode(&frame(0x02, 0, &f32s(bad))),
                Err(Status::BadArgument)
            );
            assert_eq!(
                decode(&frame(0x08, 0, &f32s(bad))),
                Err(Status::BadArgument)
            );
        }
        assert_eq!(decode(&frame(0x03, 0, &[0, 181])), Err(Status::BadArgument));
        assert_eq!(decode(&frame(0x03, 0, &[4, 90])), Err(Status::BadArgument));
    }

    // Reply bytes: magic, status, seq, x/y/theta as LE f32, then a valid CRC
    #[test]
    fn encode_reply_layout() {
        let pose = RobotPose {
            x: 1.0,
            y: 2.0,
            theta: -0.5,
        };
        let f = encode_reply(Status::QueueFull, 0, 9, &pose);
        assert_eq!(&f[0..3], &[MAGIC, 5, 9]);
        assert_eq!(&f[3..7], &1.0f32.to_le_bytes());
        assert_eq!(&f[7..11], &2.0f32.to_le_bytes());
        assert_eq!(&f[11..15], &(-0.5f32).to_le_bytes());
        assert_eq!(f[15], crc8(&f[..15]));
    }

    #[test]
    fn reply_flags_combines_the_three_flags() {
        assert_eq!(reply_flags(true, false, false), 0);
        assert_eq!(reply_flags(false, false, false), ODOMETRY_NOT_READY_FLAG);
        assert_eq!(reply_flags(true, true, false), BATTERY_LOW_FLAG);
        assert_eq!(reply_flags(true, false, true), RESTARTED_FLAG);
        assert_eq!(
            reply_flags(false, true, true),
            ODOMETRY_NOT_READY_FLAG | BATTERY_LOW_FLAG | RESTARTED_FLAG
        );
    }

    // Flags land in bits 5-7 of the status byte, the code stays readable with & 0x1F, CRC still valid
    #[test]
    fn encode_reply_ors_flags_into_status() {
        let flags = BATTERY_LOW_FLAG | ODOMETRY_NOT_READY_FLAG | RESTARTED_FLAG;
        let f = encode_reply(Status::QueueFull, flags, 1, &RobotPose::default());
        assert_eq!(f[1], 0xE0 | Status::QueueFull as u8);
        assert_eq!(f[1] & 0x1F, Status::QueueFull as u8);
        assert_eq!(f[15], crc8(&f[..15]));
    }

    #[test]
    fn handle_nop_queues_nothing(flash: FLASH<'static>) {
        let mut ota = ota(flash);
        assert_eq!(
            handle_frame(&frame(0x00, 3, &[]), &links(), &mut ota),
            Status::Ack
        );
        assert!(MOTION.is_empty() && SERVO.is_empty());
    }

    #[test]
    fn handle_routes_motion_commands(flash: FLASH<'static>) {
        let mut ota = ota(flash);
        let links = links();
        assert_eq!(
            handle_frame(&frame(0x01, 4, &[]), &links, &mut ota),
            Status::Ack
        );
        assert_eq!(MOTION.try_receive(), Ok(MotionCommand::Stop));

        assert_eq!(
            handle_frame(&frame(0x02, 5, &f32s([10.0, -20.0, 0.5])), &links, &mut ota),
            Status::Ack
        );
        assert_eq!(
            MOTION.try_receive(),
            Ok(MotionCommand::TargetPose(RobotPose {
                x: 10.0,
                y: -20.0,
                theta: 0.5
            }))
        );
        assert!(SERVO.is_empty());
    }

    #[test]
    fn handle_routes_servo_commands(flash: FLASH<'static>) {
        let mut ota = ota(flash);
        assert_eq!(
            handle_frame(&frame(0x03, 6, &[2, 45]), &links(), &mut ota),
            Status::Ack
        );
        assert_eq!(
            SERVO.try_receive(),
            Ok(ServoCommand::SetAngle {
                id: 2,
                angle_deg: 45
            })
        );
        assert!(MOTION.is_empty());
    }

    #[test]
    fn handle_drops_invalid_requests(flash: FLASH<'static>) {
        let mut ota = ota(flash);
        let mut f = frame(0x01, 7, &[]);
        f[15] ^= 0xFF;
        assert_eq!(handle_frame(&f, &links(), &mut ota), Status::BadCrc);
        assert!(MOTION.is_empty());
    }

    // A full motion inbox gives QueueFull, servo commands still go through
    #[test]
    fn handle_reports_full_inbox(flash: FLASH<'static>) {
        let mut ota = ota(flash);
        while !MOTION.is_full() {
            MOTION.try_send(MotionCommand::Stop).unwrap();
        }
        let links = links();
        assert_eq!(
            handle_frame(&frame(0x01, 8, &[]), &links, &mut ota),
            Status::QueueFull
        );
        assert_eq!(
            handle_frame(&frame(0x03, 9, &[0, 90]), &links, &mut ota),
            Status::Ack
        );
    }

    #[test]
    fn decode_ota_opcodes() {
        assert_eq!(
            decode(&frame(0x04, 1, &1024u32.to_le_bytes())),
            Ok(Request::Ota(OtaRequest::Begin { size: 1024 }))
        );
        let mut d = [0u8; 12];
        d[..4].copy_from_slice(&16u32.to_le_bytes());
        d[4..12].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        assert_eq!(
            decode(&frame(0x05, 1, &d)),
            Ok(Request::Ota(OtaRequest::Data {
                offset: 16,
                bytes: [1, 2, 3, 4, 5, 6, 7, 8]
            }))
        );
        assert_eq!(
            decode(&frame(0x06, 0xE0, &0xCBF4_3926u32.to_le_bytes())),
            Ok(Request::Ota(OtaRequest::End { crc: 0xCBF4_3926 }))
        );
        let mut c = [0u8; 8];
        c[..4].copy_from_slice(&7u32.to_le_bytes());
        c[4..].copy_from_slice(&64u32.to_le_bytes());
        assert_eq!(
            decode(&frame(0x07, 0xC0, &c)),
            Ok(Request::Ota(OtaRequest::Confirm { crc: 7, size: 64 }))
        );
    }

    #[test]
    fn ota_reply_layout() {
        let f = encode_ota_reply(Status::Ack, RESTARTED_FLAG, 0xE0, 136, 140_000);
        assert_eq!(f[1], RESTARTED_FLAG);
        assert_eq!(f[2], 0xE0);
        assert_eq!(&f[3..7], &136u32.to_le_bytes());
        assert_eq!(&f[7..11], &140_000u32.to_le_bytes());
        assert_eq!(&f[11..15], &[0; 4]);
        assert_eq!(f[15], crc8(&f[..15]));
    }
}

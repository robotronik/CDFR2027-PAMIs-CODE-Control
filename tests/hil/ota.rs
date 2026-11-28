// OTA flash writer tests, run on the board with `cargo hil`. They write ota_1 and otadata,
// then reset otadata so the board keeps booting ota_0.

#![no_std]
#![no_main]

esp_bootloader_esp_idf::esp_app_desc!();

#[cfg(test)]
#[embedded_test::tests(executor = esp_rtos::embassy::Executor::new())]
mod tests {
    use embassy_sync::channel::Channel;
    use esp_bootloader_esp_idf::ota::OtaImageState;
    use esp_bootloader_esp_idf::ota_updater::OtaUpdater;
    use esp_bootloader_esp_idf::partitions::{
        AppPartitionSubType, PARTITION_TABLE_MAX_LEN, read_partition_table,
    };
    use esp_hal::peripherals::FLASH;
    use esp_hal::rom::crc::crc32_le;
    use esp_storage::FlashStorage;
    use pami_control::brain_comm::{Ota, OtaRequest, Status};
    use pami_control::motor_control::{MotionCommand, MotionCommandChannel};

    // The board resets between tests, so every test gets a fresh inbox
    static MOTION: MotionCommandChannel = Channel::new();

    fn ota(flash: FLASH<'static>) -> Ota {
        Ota::new(FlashStorage::new(flash).multicore_auto_park())
    }

    // A second handle for checks, next to the one Ota owns. Made before any write: FlashStorage::new
    // reads the flash size, which reads as 0 after a write
    fn check_flash() -> FlashStorage<'static> {
        FlashStorage::new(unsafe { FLASH::steal() }).multicore_auto_park()
    }

    fn chunk(offset: u32, mask: u8) -> [u8; 8] {
        core::array::from_fn(|i| ((offset as usize + i) % 251) as u8 ^ mask)
    }

    fn begin(ota: &mut Ota, size: u32) -> Status {
        ota.handle(OtaRequest::Begin { size }, &MOTION.sender())
    }

    fn data(ota: &mut Ota, offset: u32, mask: u8) -> Status {
        let bytes = chunk(offset, mask);
        ota.handle(OtaRequest::Data { offset, bytes }, &MOTION.sender())
    }

    fn end(ota: &mut Ota, crc: u32) -> Status {
        ota.handle(OtaRequest::End { crc }, &MOTION.sender())
    }

    fn confirm(ota: &mut Ota, crc: u32, size: u32) -> Status {
        ota.handle(OtaRequest::Confirm { crc, size }, &MOTION.sender())
    }

    fn selected(flash: &mut FlashStorage<'static>) -> (AppPartitionSubType, OtaImageState) {
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let mut updater = OtaUpdater::new(flash, &mut buffer).unwrap();
        (
            updater.selected_partition().unwrap(),
            updater.current_ota_state().unwrap(),
        )
    }

    fn select_ota_0(flash: &mut FlashStorage<'static>, state: OtaImageState) {
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let mut updater = OtaUpdater::new(flash, &mut buffer).unwrap();
        let mut ota_data = updater.ota_data().unwrap();
        ota_data
            .set_current_app_partition(AppPartitionSubType::Ota0)
            .unwrap();
        ota_data.set_current_ota_state(state).unwrap();
    }

    fn reset_otadata(flash: &mut FlashStorage<'static>) {
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        OtaUpdater::new(flash, &mut buffer)
            .unwrap()
            .reset_data()
            .unwrap();
    }

    #[init]
    fn init() -> FLASH<'static> {
        rtt_target::rtt_init_log!();
        let peripherals = esp_hal::init(esp_hal::Config::default());
        let timg0 = esp_hal::timer::timg::TimerGroup::new(peripherals.TIMG0);
        esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
        peripherals.FLASH
    }

    // Zero, not a multiple of 8, and larger than the 1 MB slot are refused; a good size stops the motors
    #[test]
    fn begin_rejects_bad_sizes(flash: FLASH<'static>) {
        let mut check = check_flash();
        let mut ota = ota(flash);
        // Blank otadata, as after a USB flash
        reset_otadata(&mut check);
        for size in [0, 12, 0x100008] {
            assert_eq!(begin(&mut ota, size), Status::BadArgument);
        }
        assert_eq!(ota.progress(), None);
        assert_eq!(begin(&mut ota, 64), Status::Ack);
        assert_eq!(ota.progress(), Some((0, 64)));
        assert_eq!(MOTION.try_receive(), Ok(MotionCommand::Stop));
        reset_otadata(&mut check);
    }

    #[test]
    fn begin_queue_full(flash: FLASH<'static>) {
        let mut check = check_flash();
        let mut ota = ota(flash);
        while MOTION.try_send(MotionCommand::Stop).is_ok() {}
        assert_eq!(begin(&mut ota, 64), Status::QueueFull);
        assert_eq!(ota.progress(), None);
        reset_otadata(&mut check);
    }

    #[test]
    fn data_out_of_order_is_ignored(flash: FLASH<'static>) {
        let mut check = check_flash();
        let mut ota = ota(flash);
        assert_eq!(data(&mut ota, 0, 0), Status::BadArgument);
        assert_eq!(begin(&mut ota, 64), Status::Ack);
        assert_eq!(data(&mut ota, 8, 0), Status::Ack);
        assert_eq!(ota.progress(), Some((0, 64)));
        assert_eq!(data(&mut ota, 0, 0), Status::Ack);
        assert_eq!(ota.progress(), Some((8, 64)));
        assert_eq!(data(&mut ota, 0, 0), Status::Ack);
        assert_eq!(ota.progress(), Some((8, 64)));
        reset_otadata(&mut check);
    }

    #[test]
    fn end_checks_position_and_crc(flash: FLASH<'static>) {
        let mut check = check_flash();
        let mut ota = ota(flash);
        let size = 4096;
        // Each pass writes the other's bit pattern, so reading it back only matches if DATA erased first
        for mask in [0xFF, 0x00] {
            let image_crc = (0..size)
                .step_by(8)
                .fold(0, |sum, offset| crc32_le(sum, &chunk(offset, mask)));
            assert_eq!(begin(&mut ota, size), Status::Ack);
            for offset in (0..size - 8).step_by(8) {
                assert_eq!(data(&mut ota, offset, mask), Status::Ack);
            }
            assert_eq!(end(&mut ota, image_crc), Status::BadArgument);
            assert_eq!(data(&mut ota, size - 8, mask), Status::Ack);
            // A stray chunk past the end is ignored
            assert_eq!(data(&mut ota, size, mask), Status::Ack);
            assert_eq!(ota.progress(), Some((size, size)));
            assert_eq!(end(&mut ota, image_crc ^ 1), Status::BadArgument);
            // Only the first pass's END has been accepted before
            assert_eq!(ota.reset_pending(), mask == 0x00);
            assert_eq!(end(&mut ota, image_crc), Status::Ack);
            assert!(ota.reset_pending());
        }
        let selected = selected(&mut check);
        reset_otadata(&mut check);
        assert_eq!(selected, (AppPartitionSubType::Ota1, OtaImageState::New));
    }

    #[test]
    fn confirm_checks_booted_image(flash: FLASH<'static>) {
        let mut check = check_flash();
        let mut ota = ota(flash);
        let size = 4096;
        let booted_crc = {
            let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
            let booted = read_partition_table(&mut check, &mut buffer)
                .unwrap()
                .booted_partition()
                .unwrap()
                .unwrap();
            let mut region = booted.as_flash_region(&mut check);
            let mut bytes = [0; 256];
            (0..size).step_by(256).fold(0, |sum, offset| {
                region.read(offset, &mut bytes).unwrap();
                crc32_le(sum, &bytes)
            })
        };

        select_ota_0(&mut check, OtaImageState::Valid);
        let valid = [
            confirm(&mut ota, booted_crc, size),
            confirm(&mut ota, booted_crc, size),
            confirm(&mut ota, booted_crc ^ 1, size),
        ];
        select_ota_0(&mut check, OtaImageState::New);
        let new = confirm(&mut ota, booted_crc, size);
        select_ota_0(&mut check, OtaImageState::PendingVerify);
        let pending = confirm(&mut ota, booted_crc, size);
        let after_pending = selected(&mut check).1;
        reset_otadata(&mut check);

        assert_eq!(valid, [Status::Ack, Status::Ack, Status::BadArgument]);
        assert_eq!(new, Status::BadArgument);
        assert_eq!(pending, Status::Ack);
        assert_eq!(after_pending, OtaImageState::Valid);
    }
}

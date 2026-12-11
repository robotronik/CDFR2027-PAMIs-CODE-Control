use super::protocol::{OTA_DATA_BYTES, OtaRequest, Status};
use crate::motor_control::{MotionCommand, MotionCommandSender};
use embedded_storage::nor_flash::NorFlash;
use esp_bootloader_esp_idf::ota::OtaImageState;
use esp_bootloader_esp_idf::ota_updater::OtaUpdater;
use esp_bootloader_esp_idf::partitions::{
    AppPartitionSubType, Error, FlashRegion, PARTITION_TABLE_MAX_LEN, read_partition_table,
};
use esp_hal::rom::crc::crc32_le;
use esp_storage::FlashStorage;
use log::warn;

// Both in bytes; position is where the next chunk goes
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OtaTransfer {
    pub position: u32,
    pub size: u32,
}

impl OtaTransfer {
    fn is_complete(&self) -> bool {
        self.position == self.size
    }
}

pub struct Ota {
    flash: FlashStorage<'static>,
    transfer: Option<OtaTransfer>,
    is_reset_pending: bool,
}

impl Ota {
    pub fn new(flash: FlashStorage<'static>) -> Self {
        Self {
            flash,
            transfer: None,
            is_reset_pending: false,
        }
    }

    pub fn handle(&mut self, request: OtaRequest, motion: &MotionCommandSender) -> Status {
        self.try_handle(request, motion).unwrap_or_else(|err| {
            warn!("Ota: {:?} failed: {:?}", request, err);
            Status::BadArgument
        })
    }

    // Drop the transfer, keep flash as is
    pub fn cancel(&mut self) {
        self.transfer = None;
    }

    // None while no transfer is open
    pub fn progress(&self) -> Option<OtaTransfer> {
        self.transfer
    }

    // END accepted: reset after the next exchange
    pub fn is_reset_pending(&self) -> bool {
        self.is_reset_pending
    }

    fn try_handle(
        &mut self,
        request: OtaRequest,
        motion: &MotionCommandSender,
    ) -> Result<Status, Error> {
        match request {
            OtaRequest::Begin { size } => self.begin(size, motion),
            OtaRequest::Data { offset, bytes } => self.write_chunk(offset, bytes),
            OtaRequest::End { crc } => self.end(crc),
            OtaRequest::Confirm { crc, size } => self.confirm(crc, size),
        }
    }

    fn begin(&mut self, size: u32, motion: &MotionCommandSender) -> Result<Status, Error> {
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let mut updater = OtaUpdater::new(&mut self.flash, &mut buffer)?;
        // OtaUpdater's slot maths underflows on blank otadata: select ota_0, the booted slot
        if is_otadata_blank(&mut updater)? {
            updater
                .ota_data()?
                .set_current_app_partition(AppPartitionSubType::Ota0)?;
        }
        let slot_size = updater.next_partition()?.0.partition_size();
        let size_bytes = size as usize;
        let is_whole_chunks = size_bytes.is_multiple_of(OTA_DATA_BYTES);
        let fits_in_slot = size_bytes <= slot_size;
        if size == 0 || !is_whole_chunks || !fits_in_slot {
            return Ok(Status::BadArgument);
        }
        // shortcut: flash erases park Core 1 ~45 ms (motors keep their last duty), fine at boot; wait for a stop if pushes ever run mid-match
        if motion.try_send(MotionCommand::Stop).is_err() {
            return Ok(Status::QueueFull);
        }
        self.transfer = Some(OtaTransfer { position: 0, size });
        Ok(Status::Ack)
    }

    fn write_chunk(&mut self, offset: u32, bytes: [u8; OTA_DATA_BYTES]) -> Result<Status, Error> {
        let Some(transfer) = &mut self.transfer else {
            return Ok(Status::BadArgument);
        };
        let is_next_chunk = offset == transfer.position;
        if !is_next_chunk || transfer.is_complete() {
            return Ok(Status::Ack);
        }
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let mut updater = OtaUpdater::new(&mut self.flash, &mut buffer)?;
        let (mut slot, _) = updater.next_partition()?;
        let is_sector_start = offset.is_multiple_of(FlashStorage::SECTOR_SIZE);
        if is_sector_start {
            slot.erase(offset, offset + FlashStorage::SECTOR_SIZE)?;
        }
        // FlashRegion::write would erase the whole sector again for every 8 bytes
        slot.as_nor_flash()?.write(offset, &bytes)?;
        transfer.position += OTA_DATA_BYTES as u32;
        Ok(Status::Ack)
    }

    fn end(&mut self, crc: u32) -> Result<Status, Error> {
        let Some(transfer) = self.transfer.filter(OtaTransfer::is_complete) else {
            return Ok(Status::BadArgument);
        };
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let mut updater = OtaUpdater::new(&mut self.flash, &mut buffer)?;
        let (mut slot, _) = updater.next_partition()?;
        if crc32(&mut slot, transfer.size)? != crc {
            return Ok(Status::BadArgument);
        }
        // shortcut: a power cut between these two writes boots the new image without a trial; revisit if both can be written at once
        updater.activate_next_partition()?;
        updater.set_current_ota_state(OtaImageState::New)?;
        self.is_reset_pending = true;
        Ok(Status::Ack)
    }

    fn confirm(&mut self, crc: u32, size: u32) -> Result<Status, Error> {
        let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
        let booted = read_partition_table(&mut self.flash, &mut buffer)?
            .booted_partition()?
            .ok_or(Error::Invalid)?;
        if crc32(&mut booted.as_flash_region(&mut self.flash), size)? != crc {
            return Ok(Status::BadArgument);
        }
        let mut updater = OtaUpdater::new(&mut self.flash, &mut buffer)?;
        match updater.current_ota_state()? {
            OtaImageState::PendingVerify => updater.set_current_ota_state(OtaImageState::Valid)?,
            OtaImageState::Valid => {}
            _ => return Ok(Status::BadArgument),
        }
        Ok(Status::Ack)
    }
}

// After a USB flash, which erases otadata
fn is_otadata_blank(updater: &mut OtaUpdater<'_, 'static>) -> Result<bool, Error> {
    Ok(updater.selected_partition()? == AppPartitionSubType::Factory)
}

// CRC32 of the first `size` bytes of `region`
fn crc32(region: &mut FlashRegion<'_, 'static>, size: u32) -> Result<u32, Error> {
    const CHUNK: usize = 256;
    let mut chunk = [0; CHUNK];
    let mut crc = 0;
    for offset in (0..size).step_by(CHUNK) {
        let bytes = &mut chunk[..((size - offset) as usize).min(CHUNK)];
        region.read(offset, bytes)?;
        crc = crc32_le(crc, bytes);
    }
    Ok(crc)
}

// First thing at boot. A New image gets one trial boot; booting again before CONFIRM rolls back.
// Returns true when it rolled back and the caller must reset.
pub fn trial_boot(flash: &mut FlashStorage<'static>) -> bool {
    try_trial_boot(flash).unwrap_or_else(|err| {
        warn!("Ota: trial boot check failed: {:?}", err);
        false
    })
}

fn try_trial_boot(flash: &mut FlashStorage<'static>) -> Result<bool, Error> {
    let mut buffer = [0; PARTITION_TABLE_MAX_LEN];
    let mut updater = OtaUpdater::new(flash, &mut buffer)?;
    // Nothing to check, and the slot maths would underflow
    if is_otadata_blank(&mut updater)? {
        return Ok(false);
    }
    match updater.current_ota_state()? {
        OtaImageState::New => updater.set_current_ota_state(OtaImageState::PendingVerify)?,
        OtaImageState::PendingVerify => {
            warn!("Ota: trial image was never confirmed, rolling back");
            // No Invalid mark: if power drops mid-rollback, this entry stays PendingVerify and the next boot retries
            updater.activate_next_partition()?;
            updater.set_current_ota_state(OtaImageState::Valid)?;
            return Ok(true);
        }
        _ => {}
    }
    Ok(false)
}

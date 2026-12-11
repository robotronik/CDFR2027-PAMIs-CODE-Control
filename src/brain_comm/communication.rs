use super::ota::Ota;
use super::protocol::{
    FRAME_LEN, Frame, Request, SEQ_AT, Status, decode, encode_ota_reply, encode_reply, reply_flags,
};
use crate::board::{Board, SpiPins};
use crate::motor_control::{MotionCommand, MotionCommandSender, RobotPoseReceiver};
use crate::servo_control::ServoCommandSender;
use crate::utility::BatteryLowReceiver;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::Blocking;
use esp_hal::dma::{DmaRxBuf, DmaTxBuf};
use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::peripherals::{DMA_CH0, SPI2};
use esp_hal::spi::Mode;
use esp_hal::spi::slave::Spi;
use esp_hal::spi::slave::dma::{SpiDma, SpiDmaTransfer};
use esp_hal::system::software_reset;
use esp_hal::{dma_rx_buffer, dma_tx_buffer};
use log::{debug, warn};

pub struct BrainCommLinks {
    pub motion: MotionCommandSender,
    pub servo: ServoCommandSender,
    pub robot_pose: RobotPoseReceiver,
    pub battery_low: BatteryLowReceiver,
}

// No valid frame from the Brain for this long stops the motors
const BRAIN_TIMEOUT: Duration = Duration::from_millis(500);

const POLL_US: u64 = 100;

struct SpiLink {
    spi: SpiDma<'static, Blocking>,
    rx: DmaRxBuf,
    tx: DmaTxBuf,
    handshake: Output<'static>,
}

impl SpiLink {
    fn new(pins: SpiPins, spi2: SPI2<'static>, dma_channel: DMA_CH0<'static>) -> Self {
        // Pull-up keeps CS high when no Brain is connected, otherwise the floating line clocks in noise
        // (esp-hal 1.2 keeps the pull-up when this Input is dropped at return)
        let cs = Input::new(pins.cs, InputConfig::default().with_pull(Pull::Up));
        let spi = Spi::new(spi2, Mode::_0)
            .with_sck(pins.sclk)
            .with_mosi(pins.mosi)
            .with_miso(pins.miso)
            .with_cs(cs.peripheral_input())
            .with_dma(dma_channel);
        Self {
            spi,
            rx: dma_rx_buffer!(FRAME_LEN).unwrap(),
            tx: dma_tx_buffer!(FRAME_LEN).unwrap(),
            handshake: Output::new(pins.handshake, Level::Low, OutputConfig::default()),
        }
    }

    // One transaction: arm DMA with `reply`, raise handshake, wait for the Brain to clock it.
    // Takes and gives back the link because the DMA transfer owns the SPI and buffers while it runs.
    // shortcut: reply is frozen once armed, so pose can be stale if the Brain is slow; re-arm on a timer if that matters
    async fn exchange(
        mut self,
        reply: &Frame,
        motion: &MotionCommandSender,
        last_valid_frame_at: Instant,
    ) -> (Self, Frame) {
        self.tx.fill(reply);
        let transfer = match self.spi.transfer(FRAME_LEN, self.rx, FRAME_LEN, self.tx) {
            Ok(transfer) => transfer,
            Err((err, ..)) => panic!("BrainComm: cannot arm SPI transfer: {:?}", err),
        };
        self.handshake.set_high();
        wait_for_brain(&transfer, motion, last_valid_frame_at).await;
        let (spi, (rx, tx)) = transfer.wait();
        self.handshake.set_low();

        let request = rx.as_slice()[..FRAME_LEN].try_into().unwrap();
        let link = Self {
            spi,
            rx,
            tx,
            handshake: self.handshake,
        };
        (link, request)
    }
}

// The slave driver has no async API, so poll instead of blocking Core 0
async fn wait_for_brain(
    transfer: &SpiDmaTransfer<'static, Blocking, (DmaRxBuf, DmaTxBuf)>,
    motion: &MotionCommandSender,
    last_valid_frame_at: Instant,
) {
    let mut has_sent_stop = false;
    while !transfer.is_done() {
        let is_brain_silent = last_valid_frame_at.elapsed() > BRAIN_TIMEOUT;
        if is_brain_silent && !has_sent_stop {
            // Retried at each poll while the inbox is full
            has_sent_stop = try_stop_motors(motion);
        }
        Timer::after_micros(POLL_US).await;
    }
}

// True once the Stop is queued
fn try_stop_motors(motion: &MotionCommandSender) -> bool {
    let is_queued = motion.try_send(MotionCommand::Stop).is_ok();
    if is_queued {
        warn!(
            "BrainComm: no valid frame for {} ms, stopping and holding position",
            BRAIN_TIMEOUT.as_millis()
        );
    }
    is_queued
}

pub fn handle_frame(frame: &Frame, links: &BrainCommLinks, ota: &mut Ota) -> Status {
    let request = match decode(frame) {
        Ok(request) => request,
        Err(err) => {
            warn!("BrainComm: seq {} rejected: {:?}", frame[SEQ_AT], err);
            return err;
        }
    };
    debug!("BrainComm: seq {} {:?}", frame[SEQ_AT], request);
    let is_queued = match request {
        Request::Ota(request) => return ota.handle(request, &links.motion),
        Request::Nop => true,
        Request::Motion(command) => links.motion.try_send(command).is_ok(),
        Request::Servo(command) => links.servo.try_send(command).is_ok(),
    };
    // A Brain that rebooted mid-push gets pose replies again
    ota.cancel();
    if !is_queued {
        warn!("BrainComm: inbox full, dropping {:?}", request);
        return Status::QueueFull;
    }
    Status::Ack
}

fn build_reply(
    links: &mut BrainCommLinks,
    ota: &Ota,
    status: Status,
    seq: u8,
    has_restarted: bool,
) -> Frame {
    // The pose watch stays empty until MotorControl's first OTOS read
    let pose = links.robot_pose.try_get();
    let is_pose_known = pose.is_some();
    let is_battery_low = links.battery_low.try_get() == Some(true);
    let flags = reply_flags(is_pose_known, is_battery_low, has_restarted);
    match ota.progress() {
        Some(transfer) => encode_ota_reply(status, flags, seq, transfer.position, transfer.size),
        None => encode_reply(status, flags, seq, &pose.unwrap_or_default()),
    }
}

#[embassy_executor::task]
async fn run_brain_comm(
    spi: SpiPins,
    spi2: SPI2<'static>,
    dma_channel: DMA_CH0<'static>,
    mut links: BrainCommLinks,
    mut ota: Ota,
) {
    let mut link = SpiLink::new(spi, spi2, dma_channel);

    let mut seq = 0;
    let mut status = Status::Ack;
    // Cleared once a valid frame shows the Brain clocked a reply carrying it
    let mut has_restarted = Board::was_restarted_by_software();
    let mut last_valid_frame_at = Instant::now();
    loop {
        let reply = build_reply(&mut links, &ota, status, seq, has_restarted);
        let (next_link, request) = link
            .exchange(&reply, &links.motion, last_valid_frame_at)
            .await;
        link = next_link;
        // That exchange delivered END's Ack: boot the new image
        if ota.is_reset_pending() {
            software_reset();
        }
        status = handle_frame(&request, &links, &mut ota);
        seq = request[SEQ_AT];
        let is_frame_valid = !matches!(status, Status::BadMagic | Status::BadCrc);
        if is_frame_valid {
            has_restarted = false;
            last_valid_frame_at = Instant::now();
        }
    }
}

pub struct BrainCommTask;

impl BrainCommTask {
    pub fn spawn(
        spawner: &Spawner,
        spi: SpiPins,
        spi2: SPI2<'static>,
        dma_channel: DMA_CH0<'static>,
        links: BrainCommLinks,
        ota: Ota,
    ) {
        let token = run_brain_comm(spi, spi2, dma_channel, links, ota)
            .expect("Failed to create BrainCommTask (token exhaustion)");
        spawner.spawn(token);
    }
}

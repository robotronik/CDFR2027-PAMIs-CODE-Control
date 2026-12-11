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
use esp_hal::spi::slave::dma::SpiDma;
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

// True once the Stop is queued. A silent Brain with a full inbox returns false, so it is retried at each poll.
fn stop_if_brain_silent(last_valid: Instant, motion: &MotionCommandSender) -> bool {
    if last_valid.elapsed() <= BRAIN_TIMEOUT {
        return false;
    }
    if motion.try_send(MotionCommand::Stop).is_err() {
        return false;
    }
    warn!(
        "BrainComm: no valid frame for {} ms, stopping and holding position",
        BRAIN_TIMEOUT.as_millis()
    );
    true
}

// One transaction: arm DMA with `reply`, raise handshake, wait for the Brain to clock it.
// shortcut: reply is frozen once armed, so pose can be stale if the Brain is slow; re-arm on a timer if that matters
async fn exchange(
    link: SpiLink,
    reply: &Frame,
    motion: &MotionCommandSender,
    last_valid: Instant,
) -> (SpiLink, Frame) {
    let SpiLink {
        spi,
        rx,
        mut tx,
        mut handshake,
    } = link;
    tx.fill(reply);
    let transfer = match spi.transfer(FRAME_LEN, rx, FRAME_LEN, tx) {
        Ok(transfer) => transfer,
        Err((err, ..)) => panic!("BrainComm: cannot arm SPI transfer: {:?}", err),
    };
    handshake.set_high();
    let mut stopped = false;
    // The slave driver has no async API, so poll instead of blocking Core 0
    while !transfer.is_done() {
        if !stopped {
            stopped = stop_if_brain_silent(last_valid, motion);
        }
        Timer::after_micros(POLL_US).await;
    }
    let (spi, (rx, tx)) = transfer.wait();
    handshake.set_low();

    let request = rx.as_slice()[..FRAME_LEN].try_into().unwrap();
    (
        SpiLink {
            spi,
            rx,
            tx,
            handshake,
        },
        request,
    )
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
    let sent = match request {
        Request::Ota(request) => return ota.handle(request, &links.motion),
        Request::Nop => true,
        Request::Motion(command) => links.motion.try_send(command).is_ok(),
        Request::Servo(command) => links.servo.try_send(command).is_ok(),
    };
    // A Brain that rebooted mid-push gets pose replies again
    ota.cancel();
    if !sent {
        warn!("BrainComm: inbox full, dropping {:?}", request);
        return Status::QueueFull;
    }
    Status::Ack
}

fn init_spi_link(spi: SpiPins, spi2: SPI2<'static>, dma_channel: DMA_CH0<'static>) -> SpiLink {
    // Pull-up keeps CS high when no Brain is connected, otherwise the floating line clocks in noise
    // (esp-hal 1.2 keeps the pull-up when this Input is dropped at return)
    let cs = Input::new(spi.cs, InputConfig::default().with_pull(Pull::Up));
    let spi_slave = Spi::new(spi2, Mode::_0)
        .with_sck(spi.sclk)
        .with_mosi(spi.mosi)
        .with_miso(spi.miso)
        .with_cs(cs.peripheral_input())
        .with_dma(dma_channel);
    SpiLink {
        spi: spi_slave,
        rx: dma_rx_buffer!(FRAME_LEN).unwrap(),
        tx: dma_tx_buffer!(FRAME_LEN).unwrap(),
        handshake: Output::new(spi.handshake, Level::Low, OutputConfig::default()),
    }
}

fn build_reply(
    links: &mut BrainCommLinks,
    ota: &Ota,
    status: Status,
    seq: u8,
    restarted: bool,
) -> Frame {
    // The pose watch stays empty until MotorControl's first OTOS read
    let pose = links.robot_pose.try_get();
    let battery_low = links.battery_low.try_get() == Some(true);
    let flags = reply_flags(pose.is_some(), battery_low, restarted);
    match ota.progress() {
        Some((position, size)) => encode_ota_reply(status, flags, seq, position, size),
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
    let mut link = init_spi_link(spi, spi2, dma_channel);

    let (mut seq, mut status) = (0, Status::Ack);
    // Cleared once a valid frame shows the Brain clocked a reply carrying it
    let mut restarted = Board::was_restarted_by_software();
    let mut last_valid = Instant::now();
    loop {
        let reply = build_reply(&mut links, &ota, status, seq, restarted);
        let (next_link, request) = exchange(link, &reply, &links.motion, last_valid).await;
        link = next_link;
        // That exchange delivered END's Ack: boot the new image
        if ota.reset_pending() {
            software_reset();
        }
        status = handle_frame(&request, &links, &mut ota);
        seq = request[SEQ_AT];
        let valid = !matches!(status, Status::BadMagic | Status::BadCrc);
        restarted &= !valid;
        if valid {
            last_valid = Instant::now();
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

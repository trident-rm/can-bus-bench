//! Dedicated DM-MC-02 firmware for one 9-joint arm on CAN2.
//!
//! The joint table is compiled in: three DM6248P, three DM4340, one DM4310 and two DM3507, all in
//! MIT position mode on CAN IDs 1-9. Unlike the general firmware this image starts with a fixed
//! motor list, so a START holds every joint where it is and `POS` moves it. The motor bytes still
//! come from `can-bus-core`; this crate only wires USB, CAN and the loop together.

#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod console;

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus, ControlMode, FrameQueue, Model, SlotConfig, to_classic, to_fd};
use dm_mc02::{FdCanRx, FdCanTx, Received, Usb};
use embassy_executor::Spawner;
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_time::{Duration, Instant, Ticker};
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State};
use embassy_usb::{Builder, UsbDevice};
use static_cell::StaticCell;

const USB_PACKET: usize = 64;
const LINE_BYTES: usize = 384;
const TELEMETRY_BITS: usize = 4608;
const POSITION_BITS: usize = 512;
const CONSOLE_BITS: usize = 2048;
const CONTROL_HZ: u64 = 1000;
const TELEMETRY_MS: u64 = 10;

const _: () = assert!(core::mem::size_of::<App<32>>() <= 10_000);

static USB_CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
static USB_CDC_STATE: StaticCell<State> = StaticCell::new();
static APP: StaticCell<App<32>> = StaticCell::new();
static CONSOLE: StaticCell<TextBuf<CONSOLE_BITS>> = StaticCell::new();
static TELEMETRY: StaticCell<TextBuf<TELEMETRY_BITS>> = StaticCell::new();
static POSITION: StaticCell<TextBuf<POSITION_BITS>> = StaticCell::new();

/// Text for the host. While no host reads it, it fills and further lines are dropped.
static TO_USB: Pipe<CriticalSectionRawMutex, 4608> = Pipe::new();
static FROM_USB: Channel<CriticalSectionRawMutex, Event, 4> = Channel::new();

/// One compiled-in joint. The gains and PMAX/VMAX/TMAX are starting values, not a tuned result;
/// they must match the values written into the motor with the DAMIAO tool.
#[derive(Clone, Copy)]
struct Joint {
    model: Model,
    can_id: u16,
    /// The test loop's output limit in Nm. Position control sends no torque feedforward, so this
    /// only bounds the speed PID that a later speed target would use.
    limit: f32,
    p_max_rad: f32,
    v_max_rad_s: f32,
    t_max_nm: f32,
    mit_kp: f32,
    mit_kd: f32,
}

const fn joint(
    model: Model,
    can_id: u16,
    limit: f32,
    v_max: f32,
    t_max: f32,
    kp: f32,
    kd: f32,
) -> Joint {
    Joint {
        model,
        can_id,
        limit,
        p_max_rad: core::f32::consts::PI,
        v_max_rad_s: v_max,
        t_max_nm: t_max,
        mit_kp: kp,
        mit_kd: kd,
    }
}

const JOINTS: [Joint; 9] = [
    joint(Model::Dm6248P, 1, 20.0, 7.0, 30.0, 50.0, 2.0),
    joint(Model::Dm6248P, 2, 20.0, 7.0, 30.0, 50.0, 2.0),
    joint(Model::Dm6248P, 3, 20.0, 7.0, 30.0, 50.0, 2.0),
    joint(Model::Dm4340, 4, 20.0, 10.0, 28.0, 40.0, 1.5),
    joint(Model::Dm4340, 5, 20.0, 10.0, 28.0, 40.0, 1.5),
    joint(Model::Dm4340, 6, 20.0, 10.0, 28.0, 40.0, 1.5),
    joint(Model::Dm4310, 7, 8.0, 30.0, 10.0, 30.0, 1.0),
    joint(Model::Dm3507, 8, 2.0, 48.0, 3.0, 12.0, 0.4),
    joint(Model::Dm3507, 9, 2.0, 48.0, 3.0, 12.0, 0.4),
];

#[derive(Clone, Copy)]
#[allow(
    clippy::large_enum_variant,
    reason = "The line buffer is fixed-size and the channel is small; a box would need a heap"
)]
enum Event {
    Line(Line),
    Closed,
}

#[derive(Clone, Copy)]
struct Line {
    bytes: [u8; LINE_BYTES],
    len: u16,
    overflow: bool,
}

impl Line {
    fn as_str(&self) -> Option<&str> {
        if self.overflow {
            return None;
        }
        core::str::from_utf8(&self.bytes[..usize::from(self.len)]).ok()
    }
}

struct LineReader {
    bytes: [u8; LINE_BYTES],
    len: usize,
    overflow: bool,
}

impl LineReader {
    const NEW: Self = Self {
        bytes: [0; LINE_BYTES],
        len: 0,
        overflow: false,
    };

    fn feed(&mut self, byte: u8) -> Option<Line> {
        match byte {
            b'\r' | b'\n' => {
                if self.len == 0 && !self.overflow {
                    return None;
                }
                let mut bytes = [0; LINE_BYTES];
                bytes[..self.len].copy_from_slice(&self.bytes[..self.len]);
                let line = Line {
                    bytes,
                    len: self.len as u16,
                    overflow: self.overflow,
                };
                self.len = 0;
                self.overflow = false;
                Some(line)
            }
            _ => {
                if self.len < self.bytes.len() {
                    self.bytes[self.len] = byte;
                    self.len += 1;
                } else {
                    self.overflow = true;
                }
                None
            }
        }
    }
}

fn try_send_bytes(bytes: &[u8]) -> bool {
    if TO_USB.free_capacity() < bytes.len() {
        return false;
    }
    TO_USB.try_write(bytes).is_ok()
}

fn send_notice(args: core::fmt::Arguments<'_>) {
    let mut buf = TextBuf::<1024>::new();
    let _ = core::fmt::Write::write_fmt(&mut buf, args);
    let mut line = TextBuf::<1024>::new();
    let _ = write_notice(&mut line, buf.as_str().unwrap_or(""));
    let _ = try_send_bytes(line.as_bytes());
}

fn write_notice(out: &mut TextBuf<1024>, text: &str) -> core::fmt::Result {
    use core::fmt::Write;
    writeln!(out, "# {text}\r")
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let channels = rtt_target::rtt_init! {
        up: {
            0: { size: 1024, name: "defmt" }
        }
    };
    rtt_target::set_defmt_channel(channels.up.0);
    defmt::info!("robot-arm-test-firmware starting");
    let board = dm_mc02::init();
    defmt::info!("last reset: {}", defmt::Debug2Format(&board.reset_cause));
    dm_mc02::log_last_fault();

    let (mut can2_tx, can2_rx) = board.can2.open_fd();
    let mut watchdog = board.watchdog.open(500_000);
    watchdog.unleash();

    let usb_driver = board.usb.open();
    let mut device_config = embassy_usb::Config::new(0xC0DE, 0xCAFE);
    device_config.manufacturer = Some("DM-MC-02 test");
    device_config.product = Some("Robot arm test platform");
    device_config.max_packet_size_0 = USB_PACKET as u8;
    let mut builder = Builder::new(
        usb_driver,
        device_config,
        USB_CONFIG_DESCRIPTOR.init([0; 256]),
        USB_BOS_DESCRIPTOR.init([0; 256]),
        &mut [],
        USB_CONTROL.init([0; 64]),
    );
    let serial = CdcAcmClass::new(
        &mut builder,
        USB_CDC_STATE.init(State::new()),
        USB_PACKET as u16,
    );
    let (usb_tx, usb_rx, usb_control) = serial.split_with_control();
    spawner.spawn(usb_device(builder.build()).unwrap());
    spawner.spawn(usb_in(usb_rx).unwrap());
    spawner.spawn(usb_out(usb_tx).unwrap());
    spawner.spawn(usb_closed(usb_control).unwrap());

    let now_us = Instant::now().as_micros();
    let app = APP.init(App::<32>::new(now_us, Bus::Can2));
    load_joints(app, now_us).expect("the compiled-in joint table is valid");
    let console = CONSOLE.init(TextBuf::new());
    let telemetry = TELEMETRY.init(TextBuf::new());
    let position = POSITION.init(TextBuf::new());
    let mut queue = FrameQueue::new();
    send_notice(format_args!(
        "ready: 9-joint arm on CAN2 FD, MIT position, IDs 1-9. Send START, then POS <slot> <rad>; \
         the loop stops 3 s after the last command."
    ));

    let mut ticker = Ticker::every(Duration::from_hz(CONTROL_HZ));
    let mut last_tick = Instant::now();
    let mut last_telemetry_us = 0;

    loop {
        ticker.next().await;
        let tick_start = Instant::now();
        let now_us = tick_start.as_micros();
        let dt_us = tick_start
            .saturating_duration_since(last_tick)
            .as_micros()
            .min(u64::from(u32::MAX)) as u32;
        last_tick = tick_start;

        while let Ok(event) = FROM_USB.try_receive() {
            match event {
                Event::Line(line) => {
                    let Some(text) = line.as_str() else {
                        send_notice(format_args!("command longer than {LINE_BYTES} bytes"));
                        continue;
                    };
                    console::handle_line(app, text, now_us, &mut *console);
                    if !console.as_bytes().is_empty() && !try_send_bytes(console.as_bytes()) {
                        send_notice(format_args!("command reply dropped: host not reading"));
                    }
                }
                Event::Closed => {
                    app.stop(now_us);
                    send_notice(format_args!("stopped: USB host disconnected"));
                }
            }
        }

        service_can2(app, &mut can2_tx, &can2_rx, now_us, dt_us, &mut queue);

        if now_us.saturating_sub(last_telemetry_us) >= TELEMETRY_MS * 1000 {
            last_telemetry_us = now_us;
            let ecr = pac::FDCAN2.ecr().read();
            let psr = pac::FDCAN2.psr().read();
            let seq = app.seq;
            telemetry.clear();
            let written = app.write_telemetry(
                now_us,
                can2_rx.budget_exhaustions(),
                ecr.tec(),
                ecr.rec(),
                psr.lec(),
                psr.bo(),
                psr.ep(),
                psr.ew(),
                &mut *telemetry,
            );
            if written.is_ok() {
                use core::fmt::Write;
                let _ = write!(telemetry, "\r\n");
                if !try_send_bytes(telemetry.as_bytes()) {
                    app.note_telemetry_drop();
                }
            } else {
                app.note_telemetry_drop();
            }

            position.clear();
            if write_positions(app, seq, now_us, &mut *position).is_ok() {
                use core::fmt::Write;
                let _ = write!(position, "\r\n");
                let _ = try_send_bytes(position.as_bytes());
            }
        }

        watchdog.pet();
    }
}

fn load_joints(app: &mut App<32>, now_us: u64) -> Result<(), can_bus_core::ConfigError> {
    for joint in JOINTS {
        let mut config = SlotConfig::new(joint.model, ControlMode::Mit, joint.can_id);
        config.master_id = joint.can_id;
        config.limit = joint.limit;
        config.p_max_rad = joint.p_max_rad;
        config.v_max_rad_s = joint.v_max_rad_s;
        config.t_max_nm = joint.t_max_nm;
        config.mit_kp = joint.mit_kp;
        config.mit_kd = joint.mit_kd;
        app.add_motor(config, now_us)?;
    }
    Ok(())
}

fn service_can2(
    app: &mut App<32>,
    tx: &mut FdCanTx,
    rx: &FdCanRx,
    now_us: u64,
    dt_us: u32,
    queue: &mut FrameQueue,
) {
    for (received, at) in rx.receive_batch() {
        let at = at.as_micros();
        match received {
            Received::Classic(frame) => {
                app.receive(&frame, at);
            }
            Received::Fd(frame) => {
                if let Some(frame) = to_classic(&frame) {
                    app.receive(&frame, at);
                }
            }
        }
    }
    let work_start = Instant::now();
    app.step(now_us, dt_us, queue);
    for frame in queue.as_slice() {
        let accepted = match to_fd(frame) {
            Some(frame) => tx.try_write_fd(frame),
            None => false,
        };
        app.note_tx(accepted);
    }
    let work_us = work_start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
    app.note_work(dt_us, work_us);
}

/// One sample of joint angles: `$P,<seq>,<t_ms>,<count>,<target0>,<angle0>,...` in radians.
fn write_positions(
    app: &App<32>,
    seq: u32,
    now_us: u64,
    out: &mut TextBuf<POSITION_BITS>,
) -> core::fmt::Result {
    use core::fmt::Write;
    write!(out, "$P,{seq},{},{}", now_us / 1000, app.count())?;
    for index in 0..app.count() {
        let target = app.position_target(index).unwrap_or(f32::NAN);
        let actual = app
            .slot(index)
            .and_then(|slot| slot.feedback(now_us))
            .map_or(f32::NAN, |feedback| feedback.position_rad);
        write!(out, ",{target:.4},{actual:.4}")?;
    }
    Ok(())
}

#[embassy_executor::task]
async fn usb_device(mut device: UsbDevice<'static, Usb>) {
    device.run().await
}

#[embassy_executor::task]
async fn usb_in(mut rx: Receiver<'static, Usb>) {
    let mut lines = LineReader::NEW;
    let mut packet = [0; USB_PACKET];
    loop {
        rx.wait_connection().await;
        while let Ok(n) = rx.read_packet(&mut packet).await {
            for &byte in &packet[..n] {
                if let Some(line) = lines.feed(byte) {
                    FROM_USB.send(Event::Line(line)).await;
                }
            }
        }
        FROM_USB.send(Event::Closed).await;
    }
}

#[embassy_executor::task]
async fn usb_out(mut tx: Sender<'static, Usb>) {
    let mut packet = [0; USB_PACKET - 1];
    loop {
        tx.wait_connection().await;
        loop {
            let n = TO_USB.read(&mut packet).await;
            if tx.write_packet(&packet[..n]).await.is_err() {
                break;
            }
        }
    }
}

#[embassy_executor::task]
async fn usb_closed(control: ControlChanged<'static>) {
    let mut open = false;
    loop {
        control.control_changed().await;
        let now = control.dtr();
        if open && !now {
            FROM_USB.send(Event::Closed).await;
        }
        open = now;
    }
}

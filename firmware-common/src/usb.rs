use crate::line::{LINE_BYTES, Line, LineReader};
use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus};
use core::fmt::Write;
use dm_mc02::Usb;
use embassy_executor::Spawner;
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, ControlChanged, Receiver, Sender, State};
use embassy_usb::{Builder, UsbDevice};
use static_cell::StaticCell;

const USB_PACKET: usize = 64;
const TELEMETRY_BYTES: usize = 4608;
const CONSOLE_BYTES: usize = 2048;

static USB_CONFIG_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_BOS_DESCRIPTOR: StaticCell<[u8; 256]> = StaticCell::new();
static USB_CONTROL: StaticCell<[u8; 64]> = StaticCell::new();
static USB_CDC_STATE: StaticCell<State> = StaticCell::new();
static CONSOLE: StaticCell<TextBuf<CONSOLE_BYTES>> = StaticCell::new();
static TELEMETRY: StaticCell<TextBuf<TELEMETRY_BYTES>> = StaticCell::new();

/// Text for the host. While no host reads it, it fills and further lines are dropped.
static TO_USB: Pipe<CriticalSectionRawMutex, TELEMETRY_BYTES> = Pipe::new();
static FROM_USB: Channel<CriticalSectionRawMutex, Event, 4> = Channel::new();

#[derive(Clone, Copy)]
#[allow(
    clippy::large_enum_variant,
    reason = "The line buffer is fixed-size and the channel is small; a box would need a heap"
)]
enum Event {
    Line(Line),
    Closed,
}

pub enum Profile {
    Bench,
    Arm,
}

pub struct Console {
    reply: &'static mut TextBuf<CONSOLE_BYTES>,
    telemetry: &'static mut TextBuf<TELEMETRY_BYTES>,
}

impl Console {
    pub fn start(spawner: Spawner, usb_driver: Usb, profile: Profile) -> Self {
        let mut device_config = embassy_usb::Config::new(0xC0DE, 0xCAFE);
        device_config.manufacturer = Some("DM-MC-02 test");
        device_config.product = Some(match profile {
            Profile::Bench => "CAN bus test platform",
            Profile::Arm => "Robot arm test platform",
        });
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
        spawner.spawn(usb_in(usb_rx, matches!(profile, Profile::Bench)).unwrap());
        spawner.spawn(usb_out(usb_tx).unwrap());
        spawner.spawn(usb_closed(usb_control).unwrap());

        Self {
            reply: CONSOLE.init(TextBuf::new()),
            telemetry: TELEMETRY.init(TextBuf::new()),
        }
    }

    pub fn poll<T>(
        &mut self,
        state: &mut T,
        now_us: u64,
        handle: impl Fn(&mut T, &str, u64, &mut TextBuf<CONSOLE_BYTES>),
        stop: impl Fn(&mut T, u64),
    ) {
        while let Ok(event) = FROM_USB.try_receive() {
            match event {
                Event::Line(line) => {
                    let Some(text) = line.as_str() else {
                        send_notice(format_args!("command longer than {LINE_BYTES} bytes"));
                        continue;
                    };
                    handle(state, text, now_us, self.reply);
                    if !self.reply.as_bytes().is_empty() && !try_send_bytes(self.reply.as_bytes()) {
                        send_notice(format_args!("command reply dropped: host not reading"));
                    }
                }
                Event::Closed => {
                    stop(state, now_us);
                    send_notice(format_args!("stopped: USB host disconnected"));
                }
            }
        }
    }

    pub fn send_telemetry<const N: usize>(&mut self, app: &mut App<N>, now_us: u64, budget: u32) {
        let can = match app.bus {
            Bus::Can1 => pac::FDCAN1,
            Bus::Can2 => pac::FDCAN2,
            Bus::Can3 => pac::FDCAN3,
        };
        let ecr = can.ecr().read();
        let psr = can.psr().read();
        self.telemetry.clear();
        let written = app.write_telemetry(
            now_us,
            budget,
            ecr.tec(),
            ecr.rec(),
            psr.lec(),
            psr.bo(),
            psr.ep(),
            psr.ew(),
            self.telemetry,
        );
        if written.is_err() || !try_send_line(self.telemetry) {
            app.note_telemetry_drop();
        }
    }
}

pub fn try_send_line<const N: usize>(line: &mut TextBuf<N>) -> bool {
    line.write_str("\r\n").is_ok() && try_send_bytes(line.as_bytes())
}

/// Retry a complete diagnostic record on backpressure without growing its buffer.
pub fn try_send_record(bytes: &[u8]) -> bool {
    if TO_USB.free_capacity() < bytes.len() + 2 {
        return false;
    }
    TO_USB.try_write(bytes).is_ok() && TO_USB.try_write(b"\r\n").is_ok()
}

fn try_send_bytes(bytes: &[u8]) -> bool {
    if TO_USB.free_capacity() < bytes.len() {
        return false;
    }
    TO_USB.try_write(bytes).is_ok()
}

pub fn send_notice(args: core::fmt::Arguments<'_>) {
    let mut line = TextBuf::<1024>::new();
    if writeln!(line, "# {args}\r").is_ok() {
        let _ = try_send_bytes(line.as_bytes());
    }
}

#[embassy_executor::task]
async fn usb_device(mut device: UsbDevice<'static, Usb>) {
    device.run().await
}

#[embassy_executor::task]
async fn usb_in(mut rx: Receiver<'static, Usb>, backspace: bool) {
    let mut lines = LineReader::new(backspace);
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

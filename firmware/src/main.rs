//! The DM-MC-02 firmware: USB CDC commands and telemetry, CAN1 classic and CAN2/CAN3 CAN FD, and
//! a 1 kHz loop that runs one `can_bus_core::App` per bus. The firmware knows no motor protocol;
//! it only moves frames.

#![no_std]
#![no_main]
#![forbid(unsafe_code)]

mod console;
mod fleet;

use can_bus_core::{App, Bus, BusMask, FrameQueue};
use dm_mc02::{CanRx, CanTx, FdCanRx, FdCanTx};
use embassy_executor::Spawner;
use embassy_time::Instant;
use firmware_common::can::{receive_fd, try_write_fd};
use firmware_common::runtime::{ControlLoop, init_board};
use firmware_common::usb::{Console, Profile, send_notice};
use static_cell::StaticCell;

const CONTROL_HZ: u64 = 1000;
const RUNNING_TELEMETRY_MS: u64 = 10;
const BUSY_TELEMETRY_MS: u64 = 20;

const _: () = assert!(core::mem::size_of::<App<64>>() <= 20_000);
const _: () = assert!(core::mem::size_of::<App<32>>() <= 10_000);

static APP_CAN1: StaticCell<App<64>> = StaticCell::new();
static APP_CAN2: StaticCell<App<32>> = StaticCell::new();
static APP_CAN3: StaticCell<App<32>> = StaticCell::new();

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let board = init_board("can-bus-test");
    let (mut can1_tx, can1_rx) = board.can1.open();
    let (mut can2_tx, can2_rx) = board.can2.open_fd();
    let (mut can3_tx, can3_rx) = board.can3.open_fd();
    let mut watchdog = board.watchdog.open(500_000);
    watchdog.unleash();

    let mut usb = Console::start(spawner, board.usb.open(), Profile::Bench);

    let now_us = Instant::now().as_micros();
    let can1 = APP_CAN1.init(App::<64>::new(now_us, Bus::Can1));
    let can2 = APP_CAN2.init(App::<32>::new(now_us, Bus::Can2));
    let can3 = APP_CAN3.init(App::<32>::new(now_us, Bus::Can3));
    let mut sessions = fleet::Sessions::new(can1, can2, can3, BusMask::only(Bus::Can1));
    let mut queue = FrameQueue::new();
    send_notice(format_args!(
        "ready: CAN1 classic 1 Mbit/s, {} slots; CAN2/CAN3 FD 1/5 Mbit/s, {} slots each. Send CAPS or HELP.",
        Bus::Can1.slots(),
        Bus::Can2.slots()
    ));

    let mut control = ControlLoop::new(CONTROL_HZ);

    loop {
        let (tick_start, dt_us) = control.tick().await;
        let now_us = tick_start.as_micros();

        usb.poll(
            &mut sessions,
            now_us,
            console::handle_line,
            fleet::Sessions::stop_all,
        );

        service_classic(
            Bus::Can1,
            &mut sessions,
            &mut can1_tx,
            &can1_rx,
            now_us,
            dt_us,
            &mut queue,
        );
        service_fd(
            Bus::Can2,
            &mut sessions,
            &mut can2_tx,
            &can2_rx,
            now_us,
            dt_us,
            &mut queue,
        );
        service_fd(
            Bus::Can3,
            &mut sessions,
            &mut can3_tx,
            &can3_rx,
            now_us,
            dt_us,
            &mut queue,
        );

        for bus in Bus::ALL {
            if !sessions.is_enabled(bus) {
                continue;
            }
            let period = if sessions.app(bus).count() > 16 {
                BUSY_TELEMETRY_MS
            } else {
                RUNNING_TELEMETRY_MS
            };
            if !sessions.telemetry_due(bus, now_us, period) {
                continue;
            }
            let budget = match bus {
                Bus::Can1 => can1_rx.budget_exhaustions(),
                Bus::Can2 => can2_rx.budget_exhaustions(),
                Bus::Can3 => can3_rx.budget_exhaustions(),
            };
            match sessions.app(bus) {
                fleet::AppRef::Can1(app) => usb.send_telemetry(app, now_us, budget),
                fleet::AppRef::Fd(app) => usb.send_telemetry(app, now_us, budget),
            }
        }
        watchdog.pet();
    }
}

fn service_classic(
    bus: Bus,
    sessions: &mut fleet::Sessions,
    tx: &mut CanTx,
    rx: &CanRx,
    now_us: u64,
    dt_us: u32,
    queue: &mut FrameQueue,
) {
    if !sessions.active(bus, now_us) {
        return;
    }
    for (frame, at) in rx.receive_batch() {
        sessions.receive(bus, &frame, at.as_micros());
    }
    let work_start = Instant::now();
    sessions.step(bus, now_us, dt_us, queue);
    for frame in queue.as_slice() {
        let accepted = tx.try_write(*frame);
        sessions.note_tx(bus, accepted);
    }
    let work_us = work_start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
    sessions.note_work(bus, dt_us, work_us);
}

fn service_fd(
    bus: Bus,
    sessions: &mut fleet::Sessions,
    tx: &mut FdCanTx,
    rx: &FdCanRx,
    now_us: u64,
    dt_us: u32,
    queue: &mut FrameQueue,
) {
    if !sessions.active(bus, now_us) {
        return;
    }
    for (frame, at) in receive_fd(rx) {
        sessions.receive(bus, &frame, at);
    }
    let work_start = Instant::now();
    sessions.step(bus, now_us, dt_us, queue);
    for frame in queue.as_slice() {
        let accepted = try_write_fd(tx, frame);
        sessions.note_tx(bus, accepted);
    }
    let work_us = work_start.elapsed().as_micros().min(u64::from(u32::MAX)) as u32;
    sessions.note_work(bus, dt_us, work_us);
}

#[path = "../../firmware/src/console.rs"]
mod console;
#[path = "../../firmware/src/fleet.rs"]
pub mod fleet;

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, Bus, BusMask, ControlMode, FrameQueue, Model, SlotConfig};
use can_frame::Frame;
use fleet::{AppRef, Sessions};

fn sessions() -> Sessions {
    let mut sessions = Sessions::new(
        Box::leak(Box::new(App::new(0, Bus::Can1))),
        Box::leak(Box::new(App::new(0, Bus::Can2))),
        Box::leak(Box::new(App::new(0, Bus::Can3))),
        BusMask::only(Bus::Can1),
    );
    for id in 1..=2 {
        let config = SlotConfig::new(Model::Gm6020, ControlMode::Current, id);
        sessions.app(Bus::Can1).add_motor(config, 0).unwrap();
        sessions.receive(Bus::Can1, &Frame::from_array(0x204 + id, [0; 8]), 1_000);
    }
    sessions.app(Bus::Can1).start(2_000).unwrap();
    sessions
}

#[test]
fn invalid_targets_neither_change_slots_nor_refresh_the_timeout() {
    let mut sessions = sessions();
    let mut out = TextBuf::new();
    console::handle_line(&mut sessions, "TARGET -50", 10_000, &mut out);
    console::handle_line(&mut sessions, "TARGET 1 100", 20_000, &mut out);
    for line in [
        "TARGET",
        "TARGET NaN",
        "TARGET 1 abc",
        "TARGET 1 inf",
        "TARGET -1 5",
        "TARGET 1.9 5",
        "TARGET 2 5",
        "TARGET 0 5 extra",
    ] {
        console::handle_line(&mut sessions, line, 3_000_000, &mut out);
        assert!(out.as_bytes().starts_with(b"#"), "{line}");
        let AppRef::Can1(app) = sessions.app(Bus::Can1) else {
            unreachable!()
        };
        assert_eq!(app.slot(0).unwrap().target_rpm, -50.0);
        assert_eq!(app.slot(1).unwrap().target_rpm, 100.0);
    }
    sessions.receive(Bus::Can1, &Frame::from_array(0x205, [0; 8]), 3_019_000);
    let mut queue = FrameQueue::new();
    sessions.step(Bus::Can1, 3_020_000, 1_000, &mut queue);
    assert!(sessions.app(Bus::Can1).running());
    sessions.step(Bus::Can1, 3_021_000, 1_000, &mut queue);
    assert!(!sessions.app(Bus::Can1).running());
}

#[test]
fn bus_off_and_clear_in_the_stop_tick_keep_the_bus_active() {
    let mut sessions = sessions();
    let mut out = TextBuf::new();
    for line in ["STOP", "BUS 1 OFF", "CFG CLEAR"] {
        console::handle_line(&mut sessions, line, 100_000, &mut out);
    }
    assert_eq!(sessions.app(Bus::Can1).count(), 0);
    assert!(sessions.active(Bus::Can1, 599_999));
    assert!(!sessions.active(Bus::Can1, 600_000));
}

#[test]
fn check_reports_all_enabled_buses_without_starting_them() {
    let mut sessions = sessions();
    let mut out = TextBuf::new();
    sessions.set_enabled(Bus::Can3, true, 2_000);
    sessions.stop_all(3_000);
    console::handle_line(&mut sessions, "CHECK 7", 4_000, &mut out);
    assert_eq!(out.as_str(), Some("$R,check,7,5,2,2,0,0,0,1\n"));
    sessions.receive(Bus::Can1, &Frame::from_array(0x205, [0; 8]), 503_000);
    console::handle_line(&mut sessions, "CHECK 8", 503_000, &mut out);
    assert_eq!(out.as_str(), Some("$R,check,8,5,2,2,0,0,0,1\n"));
    sessions.receive(Bus::Can1, &Frame::from_array(0x206, [0; 8]), 503_000);
    console::handle_line(&mut sessions, "CHECK 9", 503_000, &mut out);
    assert_eq!(out.as_str(), Some("$R,check,9,5,2,2,1,0,0,1\n"));
    assert!(!sessions.app(Bus::Can1).running());
    console::handle_line(&mut sessions, "CHECK 10", 703_001, &mut out);
    assert_eq!(out.as_str(), Some("$R,check,10,5,2,2,0,0,0,1\n"));
}

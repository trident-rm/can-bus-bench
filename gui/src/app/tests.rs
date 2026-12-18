use crate::app::GuiApp;
use crate::config::Config;
use crate::serial::LinkEvent;
use can_bus_core::Bus;
use can_bus_core::catalog::Model;
use std::time::Instant;

#[test]
fn feedback_timeout_preserves_diagnostics_but_requires_reconfiguration() {
    let mut app = GuiApp::with_ports(Vec::new(), false, true);
    app.config = Some(Config::new(app.enabled, true, Instant::now()));
    let state = app.state_mut(Bus::Can1);
    state.confirmed_version = Some(12);
    state.confirmed_motors = vec![(5, Model::Gm6020)];
    app.cancel_config("motor feedback check timed out");
    let state = app.state(Bus::Can1);
    assert_eq!(state.confirmed_version, Some(12));
    assert_eq!(state.confirmed_motors, [(5, Model::Gm6020)]);
    assert!(state.config_dirty);
    assert!(app.config.is_none());
}

#[test]
fn closing_the_port_in_the_same_batch_as_ready_cancels_start() {
    let mut app = GuiApp::with_ports(Vec::new(), false, true);
    let now = Instant::now();
    let mut config = Config::new(app.enabled, true, now);
    config.add_bus(Bus::Can1, &app.state(Bus::Can1).motors, Some(12));
    config.advance(now, &mut app.check_id).unwrap();
    config.advance(now, &mut app.check_id).unwrap();
    app.config = Some(config);
    app.handle_events(vec![
        LinkEvent::Line("$R,check,1,1,12,3,1".into()),
        LinkEvent::Closed,
    ]);
    assert!(app.config.is_none());
    assert!(app.state(Bus::Can1).config_dirty);
    app.handle_line("$R,check,1,1,12,3,1");
    assert!(app.config.is_none());
}

#[test]
fn stop_and_firmware_errors_drop_the_pending_request() {
    let mut app = GuiApp::with_ports(Vec::new(), false, true);
    app.config = Some(Config::new(app.enabled, true, Instant::now()));
    app.stop();
    assert!(app.config.is_none());
    app.config = Some(Config::new(app.enabled, true, Instant::now()));
    app.handle_line("# CAN ID 0x201 is already in use on this bus");
    assert!(app.config.is_none());
}

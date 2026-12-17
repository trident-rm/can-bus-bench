//! The serial test console: a motor list, the live bus counters, a speed plot and a CSV log. It
//! speaks the firmware's text protocol and knows the motor catalogue through `can-bus-core`.

// Release builds are the ones packaged for Windows. Without this attribute the linker emits a
// console-subsystem executable, so Explorer allocates a terminal window on every launch. Keeping
// the console in debug builds leaves backtraces and stderr visible under `cargo run`.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod config;
mod diagnostics;
mod model;
mod serial;
mod theme;

use can_bus_core::catalog::{ControlMode, Family, Model};
use can_bus_core::protocol::custom::{CustomSpec, Endian, FieldKind, FieldType, Quantity};
use can_bus_core::{Bus, BusMask};
use config::{Action, Config};
use diagnostics::{Diagnostics, Level, Source};
use eframe::egui::{self, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot};
use model::{
    ArmHistory, BusSnapshot, CsvLog, HISTORY_SECONDS, History, MotorEntry, MotorSample,
    PositionSample, Profile, Sample, allowed_models, allowed_modes, bytes_hex, endian_label,
    field_kind_label, field_type_label, next_id, quantity_label,
};
use serial::{LinkEvent, SerialLink, board_port, is_arm_port, list_ports};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// The firmware stops a running bus after 3 s without a TARGET, so refresh the setpoints once a
/// second. A bus whose telemetry has gone quiet is not refreshed, so the host cannot keep motors
/// running blind.
const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);

/// The nine joints of the dedicated arm image, in the order its `$S` and `$P` lines use.
const ARM_MODELS: [(u16, Model); 9] = [
    (1, Model::Dm6248P),
    (2, Model::Dm6248P),
    (3, Model::Dm6248P),
    (4, Model::Dm4340),
    (5, Model::Dm4340),
    (6, Model::Dm4340),
    (7, Model::Dm4310),
    (8, Model::Dm3507),
    (9, Model::Dm3507),
];

struct ArmState {
    latest: Option<Sample>,
    last_sample: Option<Instant>,
    position: Option<PositionSample>,
    last_position: Option<Instant>,
    history: ArmHistory,
}

impl ArmState {
    fn new() -> Self {
        Self {
            latest: None,
            last_sample: None,
            position: None,
            last_position: None,
            history: ArmHistory::new(ARM_MODELS.len()),
        }
    }
}

#[derive(Clone)]
struct CustomEditor {
    index: usize,
    spec: CustomSpec,
    enable_hex: String,
    disable_hex: String,
    error: Option<String>,
}

struct BusState {
    motors: Vec<MotorEntry>,
    selected: Option<usize>,
    closed_loop: bool,
    target_all: f32,
    open_all: f32,
    running: bool,
    latest: Option<Sample>,
    last_sample: Option<Instant>,
    history: History,
    config_dirty: bool,
    confirmed_version: Option<u32>,
    confirmed_motors: Vec<(u16, Model)>,
}

impl BusState {
    fn new(config_dirty: bool) -> Self {
        Self {
            motors: Vec::new(),
            selected: None,
            closed_loop: true,
            target_all: 100.0,
            open_all: 0.0,
            running: false,
            latest: None,
            last_sample: None,
            history: History::default(),
            config_dirty,
            confirmed_version: None,
            confirmed_motors: Vec::new(),
        }
    }
}

struct GuiApp {
    ports: Vec<String>,
    port: String,
    link: Option<SerialLink>,
    status: String,
    theme: egui::ThemePreference,
    log_open: bool,
    diagnostics: Diagnostics,
    buses: [BusState; 3],
    enabled: BusMask,
    view_bus: Bus,
    setup_bus: Bus,
    protocol_version: u32,
    config: Option<Config>,
    check_id: u32,
    csv: Option<CsvLog>,
    csv_path: Option<PathBuf>,
    show_motors: bool,
    custom: Option<CustomEditor>,
    profile_name: String,
    last_heartbeat: Instant,
    arm: ArmState,
    arm_mode: bool,
    show_arm: bool,
    arm_show_targets: bool,
    sim: bool,
    sim_started: Instant,
    sim_last: Instant,
    sim_seq: u64,
}

impl GuiApp {
    fn new(cc: &eframe::CreationContext<'_>, setup: bool, sim: bool) -> Self {
        theme::install(&cc.egui_ctx);

        Self::with_ports(list_ports(), setup, sim)
    }

    fn with_ports(ports: Vec<String>, setup: bool, sim: bool) -> Self {
        let port = preferred_port(&ports);
        let mut app = Self {
            ports,
            port,
            link: None,
            status: "disconnected".into(),
            theme: egui::ThemePreference::System,
            log_open: true,
            diagnostics: Diagnostics::new(),
            buses: [
                BusState::new(true),
                BusState::new(true),
                BusState::new(true),
            ],
            enabled: BusMask::only(Bus::Can1),
            view_bus: Bus::Can1,
            setup_bus: Bus::Can1,
            protocol_version: 2,
            config: None,
            check_id: 0,
            csv: None,
            csv_path: None,
            show_motors: setup,
            custom: None,
            profile_name: "default".into(),
            last_heartbeat: Instant::now(),
            arm: ArmState::new(),
            arm_mode: false,
            show_arm: false,
            arm_show_targets: false,
            sim,
            sim_started: Instant::now(),
            sim_last: Instant::now(),
            sim_seq: 0,
        };
        if sim {
            let bus = Bus::Can1;
            for (index, model) in [Model::Gm6020, Model::DjiM3508, Model::Gm6020]
                .into_iter()
                .enumerate()
            {
                app.buses[bus.index()]
                    .motors
                    .push(MotorEntry::new(model, index as u16 + 1));
            }
            let state = &mut app.buses[bus.index()];
            let count = state.motors.len();
            state.history.resize(count);
            state.config_dirty = false;
            app.status = "simulated".into();
            app.log("simulation: 3 motors on CAN1");
            return app;
        }
        app.log("Add motors under Motors, apply once, then START.");
        if let Some(port) = board_port() {
            app.port = port.clone();
            app.log(format!("found the test board on {port}; connecting"));
            app.connect();
        } else {
            app.log("no test board found; plug in its USB-C port, press Refresh, then Connect.");
        }
        app
    }

    fn state(&self, bus: Bus) -> &BusState {
        &self.buses[bus.index()]
    }

    fn state_mut(&mut self, bus: Bus) -> &mut BusState {
        &mut self.buses[bus.index()]
    }

    fn send_bus(&mut self, bus: Bus, line: &str) {
        self.cancel_config("runtime settings changed");
        self.send(&format!("{}{line}", model::bus_prefix(bus)));
    }

    fn set_bus_enabled(&mut self, bus: Bus, enabled: bool) {
        self.cancel_config("enabled buses changed");
        self.enabled.set(bus, enabled);
        if self.link.is_some() {
            self.send(&format!(
                "BUS {} {}",
                bus.number(),
                if enabled { "ON" } else { "OFF" }
            ));
        }
        if enabled {
            self.view_bus = bus;
            self.setup_bus = bus;
        } else {
            self.buses[bus.index()].running = false;
            if self.view_bus == bus {
                self.view_bus = self.enabled.iter().next().unwrap_or(Bus::Can1);
            }
            if self.setup_bus == bus {
                self.setup_bus = self.view_bus;
            }
        }
    }

    fn send_bus_mask(&mut self) {
        if self.link.is_none() {
            return;
        }
        for bus in Bus::ALL {
            self.send(&format!(
                "BUS {} {}",
                bus.number(),
                if self.enabled.contains(bus) {
                    "ON"
                } else {
                    "OFF"
                }
            ));
        }
    }

    fn log(&mut self, text: impl AsRef<str>) {
        self.diagnostics.log(Level::Info, Source::App, None, text);
    }

    fn refresh_ports(&mut self) {
        self.ports = list_ports();
        if let Some(port) = board_port() {
            self.port = port;
        } else if !self.ports.contains(&self.port) {
            self.port = preferred_port(&self.ports);
        }
    }

    fn connect(&mut self) {
        if self.port.is_empty() {
            self.diagnostics.log(
                Level::Warn,
                Source::Link,
                None,
                "no serial port: plug in the board's USB-C data port",
            );
            return;
        }
        match SerialLink::open(&self.port) {
            Ok(link) => {
                self.diagnostics.reset();
                self.config = None;
                self.protocol_version = 2;
                self.link = Some(link);
                self.arm_mode = is_arm_port(&self.port);
                self.arm = ArmState::new();
                self.status = "connected".into();
                self.csv = None;
                self.csv_path = None;
                self.diagnostics.log(
                    Level::Info,
                    Source::Link,
                    None,
                    format!("opened {}", self.port),
                );
                for state in &mut self.buses {
                    state.confirmed_motors.clear();
                    state.confirmed_version = None;
                }
                self.send("CAPS");
                self.send("STATUS");
                if self.arm_mode {
                    self.show_arm = true;
                    self.log("robot-arm-test-firmware detected; opening arm analysis");
                    return;
                }
                self.show_arm = false;
                // A previous session may have left the board running; STOP first, then replace
                // the motor list and select the buses this window uses.
                self.send("STOP");
                self.send_bus_mask();
                self.request_config(false);
            }
            Err(error) => {
                self.status = "open failed".into();
                self.diagnostics.log(
                    Level::Error,
                    Source::Link,
                    None,
                    format!("open failed: {error}"),
                );
            }
        }
    }

    fn disconnect(&mut self) {
        self.cancel_config("serial port closed");
        if self.link.is_some() && self.buses.iter().any(|state| state.running) {
            self.send("STOP");
        }
        self.link = None;
        self.diagnostics.reset();
        for state in &mut self.buses {
            state.running = false;
            state.confirmed_version = None;
        }
        self.status = "disconnected".into();
        self.csv = None;
        self.csv_path = None;
        self.diagnostics
            .log(Level::Info, Source::Link, None, "serial port closed");
    }

    fn toggle_connection(&mut self) {
        if self.link.is_some() {
            self.disconnect();
        } else {
            self.connect();
        }
    }

    fn send(&mut self, line: &str) {
        if self.sim {
            return;
        }
        let result = self.link.as_ref().map(|link| link.send(line));
        match result {
            Some(Ok(())) => self.diagnostics.write_result(None),
            Some(Err(error)) => {
                self.cancel_config("serial write failed");
                self.diagnostics.write_result(Some(&error));
            }
            None => self.diagnostics.log(
                Level::Warn,
                Source::Link,
                None,
                format!("not connected: {line}"),
            ),
        }
    }

    fn runtime_lines(&self, bus: Bus) -> Vec<String> {
        let state = self.state(bus);
        let mut lines = Vec::with_capacity(state.motors.len() * 4 + 1);
        for (index, entry) in state.motors.iter().enumerate() {
            lines.push(format!("TARGET {index} {:.1}", entry.target));
            lines.push(format!("OPEN {index} {:.3}", entry.open));
            lines.push(format!(
                "PID {index} {:.5} {:.5} {:.5}",
                entry.kp, entry.ki, entry.kd
            ));
            lines.push(format!(
                "MIT {index} {:.3} {:.3}",
                entry.mit_kp, entry.mit_kd
            ));
        }
        if state.closed_loop {
            lines.push("LOOP CLOSED".into());
        } else {
            lines.push(format!("LOOP OPEN {:.3}", state.open_all));
        }
        lines
            .into_iter()
            .map(|line| format!("{}{line}", model::bus_prefix(bus)))
            .collect()
    }

    fn send_targets(&mut self, bus: Bus) {
        let lines: Vec<String> = self
            .state(bus)
            .motors
            .iter()
            .enumerate()
            .map(|(index, entry)| format!("TARGET {index} {:.1}", entry.target))
            .collect();
        for line in lines {
            self.send_bus(bus, &line);
        }
    }

    fn heartbeat(&mut self) {
        if self.config.is_some() || self.last_heartbeat.elapsed() < HEARTBEAT_PERIOD {
            return;
        }
        self.last_heartbeat = Instant::now();
        if self.link.is_none() {
            return;
        }
        if self.arm_mode {
            self.send("PING");
            return;
        }
        let buses: Vec<Bus> = Bus::ALL
            .iter()
            .copied()
            .filter(|bus| {
                let state = self.state(*bus);
                self.enabled.contains(*bus)
                    && state.running
                    && state
                        .last_sample
                        .is_some_and(|at| at.elapsed() < HEARTBEAT_PERIOD)
            })
            .collect();
        for bus in buses {
            self.send_targets(bus);
        }
    }

    fn cancel_config(&mut self, reason: &str) {
        if let Some(config) = self.config.take() {
            for bus in config.enabled.iter() {
                self.state_mut(bus).config_dirty = true;
            }
            self.diagnostics
                .cancelled(config.start, config.diagnostic_bus(), reason);
        }
    }

    fn request_config(&mut self, start: bool) {
        if self.link.is_none() || self.arm_mode || self.sim {
            self.diagnostics.log(
                Level::Warn,
                Source::Config,
                None,
                "connect to the bench before applying a configuration",
            );
            return;
        }
        if self.enabled == BusMask::NONE {
            self.diagnostics
                .log(Level::Warn, Source::Config, None, "select at least one bus");
            return;
        }
        if start
            && self
                .enabled
                .iter()
                .all(|bus| self.state(bus).motors.is_empty())
        {
            self.diagnostics.log(
                Level::Warn,
                Source::Config,
                None,
                "add at least one motor on an enabled bus",
            );
            return;
        }
        if let Some(config) = &mut self.config {
            if start {
                config.start = true;
            }
            return;
        }
        let mut config = Config::new(self.enabled, start, Instant::now());
        for bus in self.enabled.iter() {
            let state = self.state(bus);
            if state.running {
                self.diagnostics.log(
                    Level::Warn,
                    Source::Config,
                    Some(bus),
                    "Stop before configuring",
                );
                return;
            }
            if let Err(error) = model::validate_entries(bus, &state.motors) {
                self.diagnostics.log(
                    Level::Error,
                    Source::Config,
                    Some(bus),
                    format!("Configuration rejected: {error}"),
                );
                return;
            }
            let version = if start && !state.config_dirty {
                state.confirmed_version
            } else {
                None
            };
            config.add_bus(bus, &state.motors, version);
            if version.is_none() {
                self.diagnostics.reset_motors(bus);
            }
            config.runtime.extend(self.runtime_lines(bus));
        }
        for bus in self.enabled.iter() {
            let state = self.state_mut(bus);
            state.config_dirty = false;
            state.confirmed_version = None;
            state.confirmed_motors.clear();
        }
        self.config = Some(config);
    }

    fn advance_config(&mut self) {
        let Some(config) = &self.config else { return };
        if self.link.is_none() || self.arm_mode || self.protocol_version < 2 {
            self.cancel_config("requires a connected multi-bus bench");
            return;
        }
        if config.enabled != self.enabled
            || self.enabled.iter().any(|bus| self.state(bus).config_dirty)
        {
            self.cancel_config("motor list changed");
            return;
        }
        let Some(config) = &mut self.config else {
            return;
        };
        match config.advance(Instant::now(), &mut self.check_id) {
            Err(reason) => self.cancel_config(reason),
            Ok(None) => {}
            Ok(Some(Action::Send(line))) => self.send(&line),
            Ok(Some(Action::Runtime(lines))) => {
                for bus in self.enabled.iter() {
                    let state = &mut self.buses[bus.index()];
                    if state.confirmed_version.is_none() {
                        let version = config.versions[bus.index()];
                        state.confirmed_version = Some(version);
                        state.confirmed_motors =
                            state.motors.iter().map(|m| (m.can_id, m.model)).collect();
                        self.diagnostics.log(
                            Level::Info,
                            Source::Config,
                            Some(bus),
                            format!(
                                "Configuration v{version} confirmed ({} motors)",
                                state.motors.len()
                            ),
                        );
                    }
                }
                for line in lines {
                    self.send(&line);
                    if self.config.is_none() {
                        break;
                    }
                }
            }
            Ok(Some(action @ (Action::Complete | Action::Start))) => {
                self.config = None;
                if matches!(action, Action::Start) {
                    self.send("START");
                }
            }
        }
    }

    fn stop(&mut self) {
        self.cancel_config("STOP");
        self.send("STOP");
        for state in &mut self.buses {
            state.running = false;
        }
    }

    fn zero(&mut self) {
        self.cancel_config("ZERO");
        self.send("ZERO");
        for state in &mut self.buses {
            state.running = false;
        }
    }

    fn clear_stats(&mut self) {
        self.send("CLEAR");
    }

    fn open_csv(&mut self) {
        match CsvLog::new() {
            Ok((csv, path)) => {
                self.csv = Some(csv);
                self.log(format!("logging to {}", path.display()));
                self.csv_path = Some(path);
            }
            Err(error) => self.diagnostics.csv_result(Some(&error.to_string())),
        }
    }

    fn simulate(&mut self) {
        if !self.sim || self.sim_last.elapsed() < Duration::from_millis(10) {
            return;
        }
        self.sim_last = Instant::now();
        self.sim_seq += 1;
        let t = self.sim_started.elapsed().as_secs_f32();
        let buses: Vec<Bus> = self.enabled.iter().collect();
        for (bus_index, bus) in buses.into_iter().enumerate() {
            let sample = self.sim_sample(bus, t, bus_index);
            self.on_sample(sample);
        }
    }

    fn sim_sample(&self, bus: Bus, t: f32, bus_index: usize) -> Sample {
        let mut motors = Vec::new();
        for (index, _) in self.state(bus).motors.iter().enumerate() {
            let phase = index as f32 * 0.9 + bus_index as f32 * 0.3;
            let sign = if index.is_multiple_of(2) { 1.0 } else { -0.7 };
            let target = 260.0 * sign * (0.35 * t + phase).sin();
            let actual = target + 18.0 * (2.1 * t + phase).sin();
            motors.push(MotorSample {
                target,
                actual,
                current: actual / 600.0,
                torque: actual / 900.0,
                temp: 34 + index as i16,
                age: (t as u16) % 4,
                loss: 0,
                accuracy: 997,
                mae: 1.4,
                state: 1,
            });
        }
        let count = motors.len();
        Sample {
            bus,
            seq: self.sim_seq,
            t_ms: (t * 1000.0) as u64,
            config_version: 2,
            count,
            running: true,
            load: 380 + bus_index as u16 * 40,
            attempt: 520,
            tx_ok: self.sim_seq as u32,
            tx_fail: 0,
            rx: count as u32 * 10,
            budget: 64,
            dt_max_us: 980,
            work_max_us: 190,
            overruns: 0,
            total_loss: 1,
            telemetry_drop: 0,
            total_lost: 4,
            total_expected: count as u64 * 1_000,
            tec: 0,
            rec: 0,
            lec: 0,
            bus_off: false,
            error_passive: false,
            error_warning: false,
            motors,
        }
    }

    fn poll_serial(&mut self) {
        let mut events = Vec::new();
        if let Some(link) = &self.link {
            while let Some(event) = link.try_recv() {
                events.push(event);
            }
        }
        self.handle_events(events);
    }

    fn handle_events(&mut self, events: Vec<LinkEvent>) {
        let mut closed = false;
        for event in events {
            match event {
                LinkEvent::Line(line) => self.handle_line(&line),
                LinkEvent::Closed => {
                    if !closed {
                        self.diagnostics.log(
                            Level::Error,
                            Source::Link,
                            None,
                            "the board closed the serial port",
                        );
                    }
                    closed = true;
                }
                LinkEvent::Error(error) => {
                    closed = true;
                    self.diagnostics.log(
                        Level::Error,
                        Source::Link,
                        None,
                        format!("serial error: {error}"),
                    );
                }
            }
        }
        if closed {
            self.cancel_config("serial port closed");
            self.link = None;
            self.diagnostics.reset();
            for state in &mut self.buses {
                state.running = false;
                state.confirmed_version = None;
            }
            self.status = "disconnected".into();
            self.csv = None;
        }
    }

    fn handle_line(&mut self, line: &str) {
        if line.starts_with("$S,") {
            match Sample::parse(line) {
                Ok(sample) => self.on_sample(sample),
                Err(error) => self.diagnostics.stream(false, Some(&error)),
            }
            return;
        }
        if line.starts_with("$R,pong,") {
            return;
        }
        if line.starts_with("$P,") {
            self.cancel_config("arm monitor connected");
            if !self.arm_mode {
                self.arm_mode = true;
                self.show_arm = true;
                self.log("robot-arm-test-firmware detected; opening arm analysis");
            }
            match PositionSample::parse(line) {
                Ok(position) => self.on_arm_position(position),
                Err(error) => self.diagnostics.stream(true, Some(&error)),
            }
            return;
        }
        if let Some(rest) = line.strip_prefix("$R,caps,") {
            let mut fields = rest.split(',');
            if let Some(version) = fields.next().and_then(|text| text.parse::<u32>().ok()) {
                self.protocol_version = version;
                let bus_count = fields.next().and_then(|text| text.parse::<usize>().ok());
                if version < 2 {
                    self.enabled = BusMask::only(Bus::Can1);
                    self.view_bus = Bus::Can1;
                    self.setup_bus = Bus::Can1;
                    self.log("firmware is single-bus; showing CAN1 only");
                } else if bus_count == Some(1) && !self.arm_mode {
                    self.arm_mode = true;
                    self.show_arm = true;
                    self.log("robot-arm-test-firmware detected; opening arm analysis");
                }
            }
        }
        if let Some(config) = &mut self.config
            && let Err(reason) = config.reply(line, Instant::now())
        {
            self.cancel_config(reason);
        }
        if line.starts_with("$R,check,") {
            return;
        }
        self.diagnostics.board(line, self.arm_mode);
    }

    fn on_sample(&mut self, sample: Sample) {
        let bus = sample.bus;
        self.diagnostics.stream(false, None);
        let state = &self.buses[bus.index()];
        let (version, motors) = if self.arm_mode {
            (None, Some(ARM_MODELS.as_slice()))
        } else {
            (
                state.confirmed_version,
                state
                    .confirmed_version
                    .map(|_| state.confirmed_motors.as_slice()),
            )
        };
        self.diagnostics.sample(&sample, version, motors);
        if self.csv.is_none() && !self.sim {
            self.open_csv();
        }
        if let Some(csv) = &mut self.csv {
            match csv.write(&sample) {
                Ok(()) => self.diagnostics.csv_result(None),
                Err(error) => {
                    self.diagnostics.csv_result(Some(&error.to_string()));
                    self.csv = None;
                }
            }
        }
        if self.arm_mode {
            self.arm.latest = Some(sample);
            self.arm.last_sample = Some(Instant::now());
        } else {
            let state = self.state_mut(bus);
            state.running = sample.running;
            state.history.push(&sample);
            state.latest = Some(sample);
            state.last_sample = Some(Instant::now());
        }
    }

    fn on_arm_position(&mut self, position: PositionSample) {
        self.diagnostics.stream(true, None);
        self.diagnostics
            .position_count(position.angles.len(), ARM_MODELS.len());
        self.arm.history.push(&position);
        self.arm.position = Some(position);
        self.arm.last_position = Some(Instant::now());
    }

    fn save_profile(&mut self) {
        let name = safe_name(&self.profile_name);
        if name.is_empty() {
            self.diagnostics
                .log(Level::Warn, Source::Config, None, "profile name is empty");
            return;
        }
        let snapshots: Vec<BusSnapshot<'_>> = Bus::ALL
            .iter()
            .map(|bus| {
                let state = self.state(*bus);
                BusSnapshot {
                    bus: *bus,
                    enabled: self.enabled.contains(*bus),
                    closed_loop: state.closed_loop,
                    target_all: state.target_all,
                    open_all: state.open_all,
                    motors: &state.motors,
                }
            })
            .collect();
        let profile = Profile::capture(&snapshots);
        let path = PathBuf::from("profiles").join(format!("{name}.json"));
        if let Err(error) = std::fs::create_dir_all("profiles") {
            self.diagnostics.log(
                Level::Error,
                Source::Config,
                None,
                format!("profile directory failed: {error}"),
            );
            return;
        }
        match serde_json::to_string_pretty(&profile)
            .map_err(|error| error.to_string())
            .and_then(|text| std::fs::write(&path, text).map_err(|error| error.to_string()))
        {
            Ok(()) => self.log(format!("saved {}", path.display())),
            Err(error) => self.diagnostics.log(
                Level::Error,
                Source::Config,
                None,
                format!("save failed: {error}"),
            ),
        }
    }

    fn load_profile(&mut self) {
        let name = safe_name(&self.profile_name);
        let path = PathBuf::from("profiles").join(format!("{name}.json"));
        let result = std::fs::read_to_string(&path)
            .map_err(|error| error.to_string())
            .and_then(|text| {
                serde_json::from_str::<Profile>(&text).map_err(|error| error.to_string())
            });
        match result {
            Ok(profile) => match profile.to_buses() {
                Ok(loaded) => {
                    self.cancel_config("profile loaded");
                    if self.link.is_some() {
                        self.send("STOP");
                    }
                    for state in &mut self.buses {
                        state.motors.clear();
                        state.selected = None;
                        state.running = false;
                        state.latest = None;
                        state.history.clear();
                        state.config_dirty = true;
                        state.confirmed_version = None;
                    }
                    let mut enabled = BusMask::NONE;
                    let mut total = 0;
                    for bus in loaded {
                        let state = self.state_mut(bus.bus);
                        total += bus.motors.len();
                        state.selected = (!bus.motors.is_empty()).then_some(0);
                        state.motors = bus.motors;
                        state.closed_loop = bus.closed_loop;
                        state.target_all = bus.target_all;
                        state.open_all = bus.open_all;
                        state.running = false;
                        state.latest = None;
                        state.history.clear();
                        state.history.resize(state.motors.len());
                        state.config_dirty = true;
                        state.confirmed_motors.clear();
                        if bus.enabled {
                            enabled.set(bus.bus, true);
                        }
                    }
                    if self.protocol_version < 2 || enabled == BusMask::NONE {
                        enabled = BusMask::only(Bus::Can1);
                    }
                    self.enabled = enabled;
                    self.send_bus_mask();
                    self.view_bus = self.enabled.iter().next().unwrap_or(Bus::Can1);
                    self.setup_bus = self.view_bus;
                    self.log(format!("loaded {} ({} motor(s))", path.display(), total));
                }
                Err(error) => self.diagnostics.log(
                    Level::Error,
                    Source::Config,
                    None,
                    format!("load failed: {error}"),
                ),
            },
            Err(error) => self.diagnostics.log(
                Level::Error,
                Source::Config,
                None,
                format!("load failed: {error}"),
            ),
        }
    }

    fn connection_ui(&mut self, ui: &mut egui::Ui) {
        theme::card(ui, |ui| {
            ui.horizontal(|ui| {
                theme::title_label(ui, "USB CDC connection");
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    theme::theme_selector(ui, &mut self.theme);
                });
            });
            ui.add_space(6.0);
            let palette = theme::Palette::of(ui.visuals());
            ui.horizontal_wrapped(|ui| {
                ui.label("Port");
                let previous = self.port.clone();
                egui::ComboBox::from_id_salt("port")
                    .selected_text(if self.port.is_empty() {
                        "no port"
                    } else {
                        &self.port
                    })
                    .width(260.0)
                    .show_ui(ui, |ui| {
                        for port in &self.ports {
                            ui.selectable_value(&mut self.port, port.clone(), port);
                        }
                    });
                if previous != self.port {
                    self.log(format!("port {}", self.port));
                }
                if ui.button("Refresh").clicked() {
                    self.refresh_ports();
                }
                let label = if self.link.is_some() {
                    "Disconnect"
                } else {
                    "Connect"
                };
                if ui.button(label).clicked() {
                    self.toggle_connection();
                }
                let color = if self.link.is_some() {
                    palette.success
                } else {
                    palette.muted_text
                };
                ui.colored_label(color, &self.status);
                if self.arm_mode && ui.button("Arm analysis").clicked() {
                    self.show_arm = true;
                }
                ui.label(
                    RichText::new("The board's USB-C port is the link.").color(palette.muted_text),
                );
            });
            ui.separator();
            if self.arm_mode {
                ui.label(
                    RichText::new(
                        "robot-arm-test-firmware: read-only arm analysis; PING is sent every 1 s.",
                    )
                    .color(palette.muted_text),
                );
            } else {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Buses");
                    let enabled = self.enabled;
                    for bus in Bus::ALL {
                        let mut on = enabled.contains(bus);
                        let available = self.protocol_version >= 2 || bus == Bus::Can1;
                        if ui
                            .add_enabled(available, egui::Checkbox::new(&mut on, bus.key()))
                            .changed()
                        {
                            self.set_bus_enabled(bus, on);
                        }
                    }
                });
            }
        });
    }

    fn controls_ui(&mut self, ui: &mut egui::Ui) {
        let bus = self.view_bus;
        let palette = theme::Palette::of(ui.visuals());
        let mut lines = Vec::new();
        let progress = self.config.as_ref().map(Config::label);
        let pending_start = self.config.as_ref().is_some_and(|config| config.start);
        let mut start = false;
        let mut stop = false;
        let mut zero = false;
        let mut clear = false;
        let mut show_motors = false;
        theme::section(ui, "Test control", |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(bus.key())
                        .strong()
                        .color(palette.primary_text),
                );
                ui.separator();
                let state = &mut self.buses[bus.index()];
                let mut closed = state.closed_loop;
                if ui.checkbox(&mut closed, "Closed loop").changed() {
                    state.closed_loop = closed;
                    if state.closed_loop {
                        lines.push("LOOP CLOSED".into());
                    } else {
                        lines.push(format!("LOOP OPEN {:.3}", state.open_all));
                    }
                }
                ui.label("Target all");
                ui.add(
                    egui::DragValue::new(&mut state.target_all)
                        .speed(1.0)
                        .range(-2000.0..=2000.0),
                );
                ui.label("rpm");
                ui.label("Open all");
                ui.add(
                    egui::DragValue::new(&mut state.open_all)
                        .speed(0.01)
                        .range(-30.0..=30.0),
                );
                if ui.button("Apply to all").clicked() {
                    for entry in &mut state.motors {
                        entry.target = state.target_all;
                        entry.open = state.open_all;
                    }
                    for (index, entry) in state.motors.iter().enumerate() {
                        lines.push(format!("TARGET {index} {:.1}", entry.target));
                        lines.push(format!("OPEN {index} {:.3}", entry.open));
                    }
                }
                ui.separator();
                start |= ui
                    .add_enabled(!pending_start, egui::Button::new("START"))
                    .clicked();
                stop |= ui.button("STOP").clicked();
                zero |= ui.button("ZERO").clicked();
                clear |= ui.button("Clear stats").clicked();
                show_motors |= ui.button("Motors...").clicked();
                if let Some(label) = progress {
                    ui.label(label);
                } else if state.config_dirty
                    || (self.link.is_some() && state.confirmed_version.is_none())
                {
                    ui.colored_label(palette.warning, "motor list changed; open Motors and Apply");
                }
            });
        });
        for line in lines {
            self.send_bus(bus, &line);
        }
        if start {
            self.request_config(true);
        }
        if stop {
            self.stop();
        }
        if zero {
            self.zero();
        }
        if clear {
            self.clear_stats();
        }
        if show_motors {
            self.setup_bus = self.view_bus;
            self.show_motors = true;
        }
    }

    fn metrics_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Live metrics", |ui| {
            let buses: Vec<Bus> = self.enabled.iter().collect();
            ui.horizontal_wrapped(|ui| {
                for bus in &buses {
                    if ui
                        .selectable_label(self.view_bus == *bus, bus.key())
                        .clicked()
                    {
                        self.view_bus = *bus;
                    }
                }
                if buses.is_empty() {
                    ui.label("no bus selected");
                }
            });
            ui.add_space(4.0);
            let bus = self.view_bus;
            let state = self.state(bus);
            let sample = state.latest.clone().unwrap_or_default();
            let mut values = sample_metrics(&sample);
            values.push((
                "Loop",
                if state.closed_loop { "CLOSED" } else { "OPEN" }.to_string(),
            ));
            values.push((
                "Open all",
                format!(
                    "{:.2} {}",
                    state.open_all,
                    if state.closed_loop { "" } else { "output" }
                ),
            ));
            metrics_grid(ui, "metrics", &values);
        });
    }

    fn arm_window(&mut self, ctx: &egui::Context) {
        if !self.show_arm {
            return;
        }
        let mut open = true;
        egui::Window::new("Robot arm analysis")
            .open(&mut open)
            .default_width(1180.0)
            .default_height(760.0)
            .resizable(true)
            .show(ctx, |ui| self.arm_ui(ui));
        self.show_arm = open;
    }

    fn arm_ui(&mut self, ui: &mut egui::Ui) {
        let palette = theme::Palette::of(ui.visuals());
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("robot-arm-test-firmware")
                    .strong()
                    .color(palette.primary_text),
            );
            ui.separator();
            if self.link.is_some() && self.arm_mode {
                ui.colored_label(palette.success, "connected");
            } else if self.link.is_some() {
                ui.colored_label(palette.warning, "not the arm firmware");
            } else {
                ui.colored_label(palette.muted_text, "not connected");
            }
            ui.separator();
            ui.label(
                RichText::new("3x DM6248P, 3x DM4340, DM4310, 2x DM3507 (CAN2, MIT position)")
                    .color(palette.muted_text),
            );
        });
        ui.horizontal_wrapped(|ui| {
            if let Some(at) = self.arm.last_sample {
                ui.label(
                    RichText::new(format!("$S {} ms ago", at.elapsed().as_millis()))
                        .color(palette.muted_text),
                );
            } else {
                ui.label(RichText::new("waiting for $S telemetry").color(palette.muted_text));
            }
            if let Some(at) = self.arm.last_position {
                let seq = self
                    .arm
                    .position
                    .as_ref()
                    .map_or(0, |position| position.seq);
                ui.label(
                    RichText::new(format!("$P seq {seq}, {} ms ago", at.elapsed().as_millis()))
                        .color(palette.muted_text),
                );
            } else {
                ui.label(RichText::new("waiting for $P telemetry").color(palette.muted_text));
            }
            ui.separator();
            ui.label(
                RichText::new("read-only monitor; PING is sent every 1 s")
                    .color(palette.muted_text),
            );
        });
        ui.add_space(4.0);

        let sample = self.arm.latest.clone().unwrap_or_default();
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                theme::section(ui, "CAN2 bus status (from $S)", |ui| {
                    if self.arm.latest.is_some() {
                        metrics_grid(ui, "arm_metrics", &sample_metrics(&sample));
                    } else {
                        ui.label(RichText::new("no $S sample yet").color(palette.muted_text));
                    }
                });

                theme::section(ui, "Joint state", |ui| {
                    if let Some(latest) = &self.arm.latest
                        && latest.count != ARM_MODELS.len()
                    {
                        ui.colored_label(
                            palette.warning,
                            format!(
                                "firmware reports {} motor(s); the arm table has {}",
                                latest.count,
                                ARM_MODELS.len()
                            ),
                        );
                    }
                    if let Some(position) = &self.arm.position
                        && position.angles.len() != ARM_MODELS.len()
                    {
                        ui.colored_label(
                            palette.warning,
                            format!(
                                "position telemetry has {} joint(s); expected {}",
                                position.angles.len(),
                                ARM_MODELS.len()
                            ),
                        );
                    }
                    let position = self.arm.position.as_ref();
                    egui::ScrollArea::horizontal().show(ui, |ui| {
                        egui::Grid::new("arm_joint_table")
                            .num_columns(15)
                            .striped(true)
                            .spacing([10.0, 3.0])
                            .show(ui, |ui| {
                                for heading in [
                                    "#",
                                    "CAN ID",
                                    "Model",
                                    "Target rad",
                                    "Angle rad",
                                    "Error rad",
                                    "Speed rpm",
                                    "Torque Nm",
                                    "Current A",
                                    "Temp C",
                                    "Age ms",
                                    "Loss %",
                                    "Acc %",
                                    "MAE rpm",
                                    "State",
                                ] {
                                    ui.label(
                                        RichText::new(heading)
                                            .strong()
                                            .size(12.0)
                                            .color(palette.primary_text),
                                    );
                                }
                                ui.end_row();
                                for (index, (can_id, model)) in ARM_MODELS.iter().enumerate() {
                                    let motor =
                                        sample.motors.get(index).copied().unwrap_or_default();
                                    let target = position
                                        .and_then(|position| position.targets.get(index))
                                        .copied();
                                    let angle = position
                                        .and_then(|position| position.angles.get(index))
                                        .copied();
                                    let text = |value: String| {
                                        RichText::new(value)
                                            .monospace()
                                            .size(12.0)
                                            .color(palette.secondary_text)
                                    };
                                    ui.label(text(format!("{}", index + 1)));
                                    ui.label(text(format!("{can_id}")));
                                    ui.label(text(model.info().key.to_string()));
                                    ui.label(text(format_angle(target)));
                                    ui.label(text(format_angle(angle)));
                                    let error = match (target, angle) {
                                        (Some(target), Some(angle))
                                            if target.is_finite() && angle.is_finite() =>
                                        {
                                            format!("{:+.4}", target - angle)
                                        }
                                        _ => "--".into(),
                                    };
                                    ui.label(text(error));
                                    ui.label(text(format!("{:.1}", motor.actual)));
                                    ui.label(text(format!("{:.2}", motor.torque)));
                                    ui.label(text(format!("{:.2}", motor.current)));
                                    ui.label(text(format!("{}", motor.temp)));
                                    let age =
                                        if index < sample.motors.len() && motor.age != u16::MAX {
                                            format!("{}", motor.age)
                                        } else {
                                            "--".into()
                                        };
                                    let age_color = if motor.age > 50 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    };
                                    ui.label(text(age).color(age_color));
                                    let loss = motor.loss as f32 / 10.0;
                                    ui.label(text(format!("{loss:.1}")).color(if loss > 0.0 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    }));
                                    ui.label(text(format!("{:.0}", motor.accuracy as f32 / 10.0)));
                                    ui.label(text(format!("{:.1}", motor.mae)));
                                    ui.label(text(format!("{}", motor.state)));
                                    ui.end_row();
                                }
                            });
                    });
                });

                theme::section(ui, "Joint angles (last 30 s)", |ui| {
                    let palette = theme::Palette::of(ui.visuals());
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("solid: measured angle; dashed: target")
                                .color(palette.muted_text),
                        );
                        ui.checkbox(&mut self.arm_show_targets, "Show targets");
                    });
                    let show_targets = self.arm_show_targets;
                    let history = &self.arm.history;
                    let end = history
                        .latest_time()
                        .map_or(HISTORY_SECONDS, |t| t.max(HISTORY_SECONDS));
                    let start = end - HISTORY_SECONDS;
                    Plot::new("arm_angles")
                        .legend(Legend::default())
                        .height(240.0)
                        .allow_drag([false, true])
                        .allow_zoom([false, true])
                        .allow_scroll([false, true])
                        .allow_axis_zoom_drag([false, true])
                        .allow_boxed_zoom(false)
                        .show(ui, |plot_ui| {
                            plot_ui.set_plot_bounds_x(start..=end);
                            for (index, (_, model)) in ARM_MODELS.iter().enumerate() {
                                let color = palette.series[index % palette.series.len()];
                                if let Some(series) = history.angles.get(index)
                                    && series.len() >= 2
                                {
                                    let stride = (series.len() / 1_000).max(1);
                                    let points: Vec<[f64; 2]> =
                                        series.iter().step_by(stride).copied().collect();
                                    plot_ui.line(
                                        Line::new(
                                            format!("j{} {}", index + 1, model.info().key),
                                            points,
                                        )
                                        .color(color)
                                        .width(1.5),
                                    );
                                }
                                if show_targets
                                    && let Some(series) = history.targets.get(index)
                                    && series.len() >= 2
                                {
                                    let stride = (series.len() / 1_000).max(1);
                                    let points: Vec<[f64; 2]> =
                                        series.iter().step_by(stride).copied().collect();
                                    plot_ui.line(
                                        Line::new(format!("j{} target", index + 1), points)
                                            .color(color)
                                            .style(LineStyle::dashed_dense())
                                            .width(1.0),
                                    );
                                }
                            }
                        });
                });
            });
    }

    fn plot_ui(&mut self, ui: &mut egui::Ui) {
        let bus = self.view_bus;
        theme::section(ui, &format!("Speed (last 30 s) - {}", bus.key()), |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.label(
                RichText::new("one line per motor; dashed line is the first motor's target")
                    .color(palette.muted_text),
            );
            let state = self.state(bus);
            // Fixed rolling window: it starts at 0 and slides only once the history fills,
            // so the view never pans into the part that was already dropped.
            let end = state
                .history
                .latest_time()
                .map_or(HISTORY_SECONDS, |t| t.max(HISTORY_SECONDS));
            let start = end - HISTORY_SECONDS;
            let height = ui.available_height().max(180.0);
            Plot::new(("speed", bus.number()))
                .legend(Legend::default())
                .height(height)
                .allow_drag([false, true])
                .allow_zoom([false, true])
                .allow_scroll([false, true])
                .allow_axis_zoom_drag([false, true])
                .allow_boxed_zoom(false)
                .show(ui, |plot_ui| {
                    plot_ui.set_plot_bounds_x(start..=end);
                    for (index, series) in state.history.motors.iter().enumerate() {
                        if series.len() < 2 {
                            continue;
                        }
                        let name = state
                            .motors
                            .get(index)
                            .map(|entry| format!("m{} {}", index + 1, entry.model.info().key))
                            .unwrap_or_else(|| format!("m{}", index + 1));
                        let stride = (series.len() / 1_000).max(1);
                        let points: Vec<[f64; 2]> =
                            series.iter().step_by(stride).copied().collect();
                        plot_ui.line(
                            Line::new(name, points)
                                .color(palette.series[index % palette.series.len()])
                                .width(1.5),
                        );
                    }
                    if state.history.target.len() > 1 {
                        let stride = (state.history.target.len() / 1_000).max(1);
                        let points: Vec<[f64; 2]> = state
                            .history
                            .target
                            .iter()
                            .step_by(stride)
                            .copied()
                            .collect();
                        plot_ui.line(
                            Line::new("target", points)
                                .color(palette.target_line)
                                .style(LineStyle::dashed_dense())
                                .width(1.0),
                        );
                    }
                });
        });
    }

    fn table_ui(&mut self, ui: &mut egui::Ui) {
        theme::section(ui, "Motors", |ui| {
            let palette = theme::Palette::of(ui.visuals());
            ui.set_min_height(ui.available_height());
            let buses: Vec<Bus> = self.enabled.iter().collect();
            egui::ScrollArea::both()
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    egui::Grid::new("motor_table")
                        .num_columns(11)
                        .striped(true)
                        .spacing([4.0, 3.0])
                        .show(ui, |ui| {
                            for heading in [
                                "Bus", "#", "Model", "Target", "Actual", "Error", "I", "C", "Age",
                                "Loss", "Acc",
                            ] {
                                ui.label(
                                    RichText::new(heading)
                                        .strong()
                                        .size(12.0)
                                        .color(palette.primary_text),
                                );
                            }
                            ui.end_row();
                            for bus in buses {
                                let state = self.state(bus);
                                let sample = state.latest.clone().unwrap_or_default();
                                for (index, entry) in state.motors.iter().enumerate() {
                                    let motor =
                                        sample.motors.get(index).copied().unwrap_or_default();
                                    let text = |value: String| {
                                        RichText::new(value)
                                            .monospace()
                                            .size(12.0)
                                            .color(palette.secondary_text)
                                    };
                                    ui.label(text(bus.key().to_string()));
                                    ui.label(text(format!("{}", index + 1)));
                                    ui.label(text(entry.model.info().key.to_string()));
                                    ui.label(text(format!("{:.1}", motor.target)));
                                    ui.label(text(format!("{:.1}", motor.actual)));
                                    let error = motor.target - motor.actual;
                                    ui.label(text(format!("{error:+.1}")));
                                    ui.label(text(format!("{:.2}", motor.current)));
                                    ui.label(text(format!("{}", motor.temp)));
                                    let age =
                                        if index < sample.motors.len() && motor.age != u16::MAX {
                                            format!("{}", motor.age)
                                        } else {
                                            "--".into()
                                        };
                                    let age_color = if motor.age > 50 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    };
                                    ui.label(text(age).color(age_color));
                                    let loss = motor.loss as f32 / 10.0;
                                    ui.label(text(format!("{loss:.1} %")).color(if loss > 0.0 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    }));
                                    ui.label(text(format!(
                                        "{:.0} %",
                                        motor.accuracy as f32 / 10.0
                                    )));
                                    ui.end_row();
                                }
                            }
                        });
                });
        });
    }

    fn log_panel_ui(&mut self, ui: &mut egui::Ui, expanded: bool) -> bool {
        let palette = theme::Palette::of(ui.visuals());
        let mut toggled = false;
        ui.horizontal(|ui| {
            if ui
                .button(if expanded { "Collapse" } else { "Expand" })
                .clicked()
            {
                toggled = true;
            }
            ui.label(
                RichText::new("Diagnostics")
                    .strong()
                    .color(palette.primary_text),
            );
            if expanded {
                self.diagnostics.controls(ui);
            }
            if let Some(path) = &self.csv_path {
                let text = format!("CSV: {}", path.display());
                ui.add(
                    egui::Label::new(
                        RichText::new(text.clone())
                            .size(11.0)
                            .color(palette.muted_text),
                    )
                    .truncate(),
                )
                .on_hover_text(text);
            }
        });
        if expanded {
            ui.separator();
            self.diagnostics.show(ui, &palette);
        }
        toggled
    }

    fn log_panel(&mut self, ui: &mut egui::Ui, palette: &theme::Palette) {
        let mut log_open = self.log_open;
        let toggled = egui::Panel::show_switched(
            ui,
            &mut log_open,
            egui::Panel::bottom("log_collapsed")
                .exact_size(32.0)
                .frame(theme::panel_frame(palette, 4)),
            egui::Panel::bottom("log_expanded")
                .resizable(true)
                .default_size(110.0)
                .min_size(64.0)
                .frame(theme::panel_frame(palette, 4)),
            |ui, expanded| self.log_panel_ui(ui, expanded),
        )
        .inner;
        if toggled {
            log_open = !log_open;
        }
        self.log_open = log_open;
    }

    fn motors_window(&mut self, ctx: &egui::Context) {
        if !self.show_motors {
            return;
        }
        let mut open = true;
        egui::Window::new("Motor setup")
            .open(&mut open)
            .default_width(980.0)
            .resizable(true)
            .show(ctx, |ui| self.motors_ui(ui));
        self.show_motors = open;
    }

    fn motors_ui(&mut self, ui: &mut egui::Ui) {
        let palette = theme::Palette::of(ui.visuals());
        ui.horizontal(|ui| {
            for bus in Bus::ALL {
                if ui
                    .selectable_label(self.setup_bus == bus, bus.key())
                    .clicked()
                {
                    self.setup_bus = bus;
                }
            }
        });
        ui.separator();

        let bus = self.setup_bus;
        let running = self.state(bus).running;
        let mut add = false;
        let mut duplicate = false;
        let mut remove_selected = false;
        ui.horizontal_wrapped(|ui| {
            add |= ui.button("Add").clicked();
            duplicate |= ui.button("Duplicate").clicked();
            remove_selected |= ui.button("Remove").clicked();
            ui.separator();
            if ui
                .add_enabled(self.config.is_none(), egui::Button::new("Apply config"))
                .clicked()
            {
                self.request_config(false);
            }
            if running {
                ui.colored_label(palette.warning, "Stop before applying.");
            }
            ui.separator();
            ui.label("Profile");
            ui.add(egui::TextEdit::singleline(&mut self.profile_name).desired_width(120.0));
            if ui.button("Save").clicked() {
                self.save_profile();
            }
            if ui.button("Load").clicked() {
                self.load_profile();
            }
        });
        if add {
            let state = self.state(bus);
            let preferred = state
                .selected
                .and_then(|index| state.motors.get(index))
                .map(|entry| entry.model);
            let entry = model::add_entry(bus, &state.motors, state.selected);
            match entry {
                Some(entry) => {
                    let model = entry.model;
                    let state = self.state_mut(bus);
                    state.motors.push(entry);
                    state.selected = Some(state.motors.len() - 1);
                    state.config_dirty = true;
                    if let Some(preferred) = preferred
                        && preferred != model
                    {
                        self.diagnostics.log(
                            Level::Warn,
                            Source::Config,
                            Some(bus),
                            format!(
                                "{} has no free CAN ID; added {} instead",
                                preferred.info().key,
                                model.info().key
                            ),
                        );
                    }
                }
                None => self.diagnostics.log(
                    Level::Warn,
                    Source::Config,
                    Some(bus),
                    format!("Already holds {} motors", bus.slots()),
                ),
            }
        }
        if duplicate && let Some(index) = self.state(bus).selected {
            let entry = self.state(bus).motors.get(index).cloned();
            if let Some(mut copy) = entry {
                if let Some(id) = next_id(&self.state(bus).motors, copy.model, copy.mode) {
                    copy.can_id = id;
                    let state = self.state_mut(bus);
                    state.motors.push(copy);
                    state.selected = Some(state.motors.len() - 1);
                    state.config_dirty = true;
                } else {
                    self.diagnostics.log(
                        Level::Warn,
                        Source::Config,
                        Some(bus),
                        format!("No free CAN ID for {}", copy.model.info().key),
                    );
                }
            }
        }
        if remove_selected && let Some(index) = self.state(bus).selected {
            let state = self.state_mut(bus);
            state.motors.remove(index);
            state.selected = if state.motors.is_empty() {
                None
            } else {
                Some(index.min(state.motors.len() - 1))
            };
            state.config_dirty = true;
        }
        ui.separator();

        let mut remove = None;
        let mut select = None;
        let mut open_custom = None;
        let mut changed = false;
        let mut targets = Vec::new();
        {
            let state = &mut self.buses[bus.index()];
            egui::ScrollArea::vertical()
                .max_height(360.0)
                .show(ui, |ui| {
                    egui::Grid::new(("motor_setup", bus.number()))
                        .num_columns(8)
                        .striped(true)
                        .spacing([8.0, 4.0])
                        .show(ui, |ui| {
                            for heading in
                                ["#", "CAN ID", "Model", "Mode", "Target", "Open", "", ""]
                            {
                                ui.strong(heading);
                            }
                            ui.end_row();
                            for (index, entry) in state.motors.iter_mut().enumerate() {
                                if ui
                                    .selectable_label(
                                        state.selected == Some(index),
                                        format!("{}", index + 1),
                                    )
                                    .clicked()
                                {
                                    select = Some(index);
                                }
                                changed |= ui
                                    .add(egui::DragValue::new(&mut entry.can_id).speed(1.0).range(
                                        entry.model.can_id_range(entry.mode).unwrap_or(1..=0x7FF),
                                    ))
                                    .changed();
                                let mut model = entry.model;
                                egui::ComboBox::from_id_salt(("model", bus.number(), index))
                                    .selected_text(model.info().label)
                                    .width(150.0)
                                    .show_ui(ui, |ui| {
                                        for candidate in allowed_models(bus) {
                                            ui.selectable_value(
                                                &mut model,
                                                candidate,
                                                candidate.info().label,
                                            );
                                        }
                                    });
                                if model != entry.model {
                                    entry.set_model(model);
                                    changed = true;
                                }
                                let mut mode = entry.mode;
                                egui::ComboBox::from_id_salt(("mode", bus.number(), index))
                                    .selected_text(mode.label())
                                    .width(170.0)
                                    .show_ui(ui, |ui| {
                                        for candidate in allowed_modes(entry.model, bus) {
                                            ui.selectable_value(
                                                &mut mode,
                                                *candidate,
                                                candidate.label(),
                                            );
                                        }
                                    });
                                if mode != entry.mode {
                                    entry.set_mode(mode);
                                    changed = true;
                                }
                                let target = ui.add(
                                    egui::DragValue::new(&mut entry.target)
                                        .speed(1.0)
                                        .range(-2000.0..=2000.0),
                                );
                                if target.changed() {
                                    targets.push((index, entry.target));
                                }
                                changed |= ui
                                    .add(
                                        egui::DragValue::new(&mut entry.open)
                                            .speed(0.01)
                                            .range(-30.0..=30.0),
                                    )
                                    .changed();
                                if entry.model == Model::Custom {
                                    if ui.button("Protocol").clicked() {
                                        open_custom = Some(index);
                                    }
                                } else {
                                    ui.label("");
                                }
                                if ui.button("Remove").clicked() {
                                    remove = Some(index);
                                }
                                ui.end_row();
                            }
                        });
                });
        }
        if self.link.is_some() && self.enabled.contains(bus) {
            // Target is a runtime command; send edits without re-applying the motor list.
            for (index, value) in targets {
                self.send_bus(bus, &format!("TARGET {index} {value:.1}"));
            }
        }
        {
            let state = self.state_mut(bus);
            if let Some(index) = remove {
                state.motors.remove(index);
                state.selected = if state.motors.is_empty() {
                    None
                } else {
                    Some(index.min(state.motors.len() - 1))
                };
                state.config_dirty = true;
            }
            if let Some(index) = select {
                state.selected = Some(index);
            }
            if changed {
                state.config_dirty = true;
            }
        }
        if let Some(index) = open_custom
            && bus == Bus::Can1
        {
            self.open_custom_editor(index);
        }

        ui.separator();
        let selected = self.state(bus).selected;
        if selected.is_some() && self.state(bus).config_dirty && self.config.is_none() {
            ui.colored_label(palette.warning, "motor list changed; apply again");
        }
        if let Some(index) = selected {
            if let Some(entry) = self.buses[bus.index()].motors.get_mut(index) {
                ui.strong(format!(
                    "Motor {}: {} / {} ({})",
                    index + 1,
                    entry.model.info().label,
                    entry.mode.label(),
                    entry.unit()
                ));
                let before = entry.settings();
                egui::Grid::new("advanced")
                    .num_columns(4)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Output limit");
                        ui.add(
                            egui::DragValue::new(&mut entry.limit)
                                .speed(0.01)
                                .range(0.0..=1000.0),
                        );
                        ui.label("PID kp ki kd");
                        ui.horizontal(|ui| {
                            ui.add(egui::DragValue::new(&mut entry.kp).speed(0.0001));
                            ui.add(egui::DragValue::new(&mut entry.ki).speed(0.0001));
                            ui.add(egui::DragValue::new(&mut entry.kd).speed(0.0001));
                        });
                        ui.end_row();
                        if entry.mode == ControlMode::Mit {
                            ui.label("MIT kp kd");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut entry.mit_kp).speed(0.1));
                                ui.add(egui::DragValue::new(&mut entry.mit_kd).speed(0.01));
                            });
                        } else {
                            ui.label("PID kd");
                            ui.add(egui::DragValue::new(&mut entry.kd).speed(0.0001));
                        }
                        if entry.model.info().family == Family::Dm {
                            ui.label("DM p/v/t max");
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut entry.p_max).speed(0.01));
                                ui.add(egui::DragValue::new(&mut entry.v_max).speed(0.1));
                                ui.add(egui::DragValue::new(&mut entry.t_max).speed(0.1));
                            });
                        } else {
                            ui.label("Open output");
                            ui.add(egui::DragValue::new(&mut entry.open).speed(0.01));
                        }
                        ui.end_row();
                        if entry.model.info().family == Family::Dm {
                            ui.label("Master ID");
                            ui.add(
                                egui::DragValue::new(&mut entry.master_id)
                                    .speed(1.0)
                                    .range(0..=0x7FF),
                            );
                            ui.label("Open output");
                            ui.add(egui::DragValue::new(&mut entry.open).speed(0.01));
                            ui.end_row();
                        }
                    });
                if before != entry.settings() {
                    self.state_mut(bus).config_dirty = true;
                }
            }
        } else {
            ui.label("Select a motor to edit its limits and gains.");
        }
    }

    fn open_custom_editor(&mut self, index: usize) {
        let Some(entry) = self.buses[Bus::Can1.index()].motors.get(index) else {
            return;
        };
        let spec = entry.custom;
        let enable_hex = if spec.enable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.enable.bytes[..usize::from(spec.enable.len)])
        };
        let disable_hex = if spec.disable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.disable.bytes[..usize::from(spec.disable.len)])
        };
        self.custom = Some(CustomEditor {
            index,
            spec,
            enable_hex,
            disable_hex,
            error: None,
        });
    }

    fn custom_window(&mut self, ctx: &egui::Context) {
        let Some(mut editor) = self.custom.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        egui::Window::new("Custom CAN protocol")
            .open(&mut open)
            .default_width(620.0)
            .resizable(true)
            .show(ctx, |ui| {
                let palette = theme::Palette::of(ui.visuals());
                ui.label(
                    "One command value and up to four feedback fields. Offsets are bytes in the \
                     8-byte frame; physical = raw * scale + bias.",
                );
                egui::Grid::new("custom_head")
                    .num_columns(4)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Command ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_id).range(0..=0x7FF));
                        ui.label("Feedback ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.feedback_id).range(0..=0x7FF));
                        ui.end_row();
                        ui.label("Command bytes");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_len).range(1..=8));
                        ui.label("Command quantity");
                        quantity_combo(ui, "quantity", &mut editor.spec.quantity);
                        ui.end_row();
                    });
                ui.separator();
                ui.strong("Command value");
                field_editor(ui, "value", &mut editor.spec.value);
                ui.separator();
                ui.horizontal(|ui| {
                    ui.strong("Feedback fields");
                    ui.add(egui::DragValue::new(&mut editor.spec.feedback_count).range(0..=4));
                });
                for index in 0..usize::from(editor.spec.feedback_count) {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}", index + 1));
                        let mut field = editor.spec.feedback[index];
                        field_editor(ui, &format!("feedback{index}"), &mut field);
                        editor.spec.feedback[index] = field;
                    });
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Enable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.enable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("Disable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.disable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                if let Some(error) = &editor.error {
                    ui.colored_label(palette.error, error);
                }
                if ui.button("Apply protocol").clicked() {
                    apply = true;
                }
            });
        if apply {
            match apply_custom_frames(&mut editor) {
                Ok(()) => {
                    if let Some(entry) = self.buses[Bus::Can1.index()].motors.get_mut(editor.index)
                    {
                        entry.custom = editor.spec;
                        self.buses[Bus::Can1.index()].config_dirty = true;
                        self.log(format!(
                            "custom protocol set for motor {}",
                            editor.index + 1
                        ));
                    }
                }
                Err(error) => {
                    editor.error = Some(error);
                    self.custom = Some(editor);
                }
            }
        } else if open {
            self.custom = Some(editor);
        }
    }
}

impl eframe::App for GuiApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        self.simulate();
        self.poll_serial();
        if self.link.is_some() {
            let buses = if self.arm_mode {
                BusMask::only(Bus::Can2)
            } else {
                self.enabled
            };
            self.diagnostics.watch(buses, Instant::now());
        }
        self.heartbeat();
        if self.arm_mode {
            self.cancel_config("arm monitor connected");
        } else {
            self.motors_window(&ctx);
            self.custom_window(&ctx);
        }
        self.arm_window(&ctx);

        let palette = theme::Palette::of(ui.visuals());
        egui::Panel::top("connection")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 6))
            .show(ui, |ui| self.connection_ui(ui));

        if self.arm_mode {
            self.log_panel(ui, &palette);
            let palette = theme::Palette::of(ui.visuals());
            egui::CentralPanel::default().show(ui, |ui| {
                ui.label(
                    RichText::new(if self.show_arm {
                        "Robot arm analysis is open in its own window."
                    } else {
                        "Robot arm analysis is closed; press Arm analysis to reopen it."
                    })
                    .color(palette.muted_text),
                );
            });
            ctx.request_repaint_after(Duration::from_millis(30));
            return;
        }

        egui::Panel::top("controls")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 4))
            .show(ui, |ui| self.controls_ui(ui));
        egui::Panel::top("live_metrics")
            .show_separator_line(false)
            .frame(theme::panel_frame(&palette, 4))
            .show(ui, |ui| self.metrics_ui(ui));
        self.log_panel(ui, &palette);

        let max_width = (ui.available_width() - 360.0).max(340.0);
        egui::Panel::right("live_motors")
            .resizable(true)
            .default_size(540.0)
            .min_size(340.0)
            .max_size(max_width)
            .show(ui, |ui| self.table_ui(ui));

        egui::CentralPanel::default().show(ui, |ui| self.plot_ui(ui));
        self.advance_config();
        let delay_ms = if self.config.is_some() { 5 } else { 30 };
        ctx.request_repaint_after(Duration::from_millis(delay_ms));
    }

    fn clear_color(&self, visuals: &egui::Visuals) -> [f32; 4] {
        visuals.panel_fill.to_normalized_gamma_f32()
    }
}

impl Drop for GuiApp {
    fn drop(&mut self) {
        if self.link.is_some() {
            self.send("STOP");
            self.link = None;
        }
    }
}

fn sample_metrics(sample: &Sample) -> Vec<(&'static str, String)> {
    let heard = if sample.running {
        let period = if sample.count > 16 { 20 } else { 10 };
        sample.rx / period
    } else {
        0
    };
    vec![
        ("Bus load", format!("{:.1} %", sample.load as f32 / 10.0)),
        (
            "Attempted",
            format!("{:.1} %", sample.attempt as f32 / 10.0),
        ),
        ("TX reject", sample.tx_fail.to_string()),
        (
            "Session loss",
            format!("{:.3} %", sample.total_loss as f32 / 10.0),
        ),
        ("RX budget", sample.budget.to_string()),
        ("Max period", format!("{} us", sample.dt_max_us)),
        ("Max work", format!("{} us", sample.work_max_us)),
        ("Overruns", sample.overruns.to_string()),
        ("Telemetry drops", sample.telemetry_drop.to_string()),
        ("Lost frames", sample.total_lost.to_string()),
        ("Expected", sample.total_expected.to_string()),
        ("TEC", sample.tec.to_string()),
        ("REC", sample.rec.to_string()),
        ("LEC", sample.lec.to_string()),
        (
            "Bus off",
            if sample.bus_off { "YES" } else { "no" }.to_string(),
        ),
        (
            "Error passive",
            if sample.error_passive { "YES" } else { "no" }.to_string(),
        ),
        (
            "Error warning",
            if sample.error_warning { "YES" } else { "no" }.to_string(),
        ),
        ("RX frames/window", sample.rx.to_string()),
        ("Motors heard", heard.to_string()),
        ("Configured", sample.count.to_string()),
        (
            "Running",
            if sample.running { "yes" } else { "no" }.to_string(),
        ),
        ("Config", format!("v{}", sample.config_version)),
    ]
}

fn metrics_grid(ui: &mut egui::Ui, id: &str, values: &[(&str, String)]) {
    let palette = theme::Palette::of(ui.visuals());
    let columns = if ui.available_width() >= 1100.0 { 6 } else { 4 };
    egui::Grid::new(id)
        .num_columns(columns * 2)
        .spacing([18.0, 4.0])
        .show(ui, |ui| {
            for (index, (label, value)) in values.iter().enumerate() {
                ui.label(RichText::new(*label).size(13.0).color(palette.muted_text));
                let color = if (*label == "Bus off" || *label == "Error passive")
                    && value.starts_with("YES")
                {
                    palette.error
                } else {
                    palette.primary_text
                };
                ui.label(RichText::new(value).monospace().size(13.0).color(color));
                if (index + 1).is_multiple_of(columns) {
                    ui.end_row();
                }
            }
            if !values.len().is_multiple_of(columns) {
                ui.end_row();
            }
        });
}

fn format_angle(value: Option<f32>) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.4}"),
        _ => "--".into(),
    }
}

fn preferred_port(ports: &[String]) -> String {
    let preferred = ports.iter().find(|port| {
        let lower = port.to_ascii_lowercase();
        lower.contains("usbmodem")
            || lower.contains("usbserial")
            || lower.contains("ttyacm")
            || lower.starts_with("com")
    });
    preferred
        .or_else(|| ports.first())
        .cloned()
        .unwrap_or_default()
}

fn safe_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn field_editor(
    ui: &mut egui::Ui,
    id: &str,
    field: &mut can_bus_core::protocol::custom::CustomField,
) {
    egui::Grid::new(format!("field_{id}"))
        .num_columns(2)
        .spacing([8.0, 2.0])
        .show(ui, |ui| {
            ui.label("kind");
            field_kind_combo(ui, &format!("{id}_kind"), &mut field.kind);
            ui.end_row();
            ui.label("offset");
            ui.add(egui::DragValue::new(&mut field.offset).range(0..=7));
            ui.end_row();
            ui.label("type");
            field_type_combo(ui, &format!("{id}_type"), &mut field.ty);
            ui.end_row();
            ui.label("endian");
            endian_combo(ui, &format!("{id}_endian"), &mut field.endian);
            ui.end_row();
            ui.label("scale");
            ui.add(egui::DragValue::new(&mut field.scale).speed(0.0001));
            ui.end_row();
            ui.label("bias");
            ui.add(egui::DragValue::new(&mut field.bias).speed(0.01));
            ui.end_row();
        });
}

fn apply_custom_frames(editor: &mut CustomEditor) -> Result<(), String> {
    editor.spec.enable = frame_bytes(&editor.enable_hex)?;
    editor.spec.disable = frame_bytes(&editor.disable_hex)?;
    editor.spec.validate().map_err(model::config_error)?;
    Ok(())
}

fn frame_bytes(text: &str) -> Result<can_bus_core::protocol::custom::FrameBytes, String> {
    let mut frame = can_bus_core::protocol::custom::FrameBytes::EMPTY;
    if text.trim().is_empty() {
        return Ok(frame);
    }
    let bytes = model::hex_decode(text).ok_or("frame is not hex")?;
    if bytes.len() > 8 {
        return Err("frame is longer than 8 bytes".into());
    }
    frame.len = bytes.len() as u8;
    frame.bytes[..bytes.len()].copy_from_slice(&bytes);
    Ok(frame)
}

fn field_kind_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldKind) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_kind_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldKind::Speed,
                FieldKind::Current,
                FieldKind::Torque,
                FieldKind::Temperature,
                FieldKind::Position,
            ] {
                ui.selectable_value(value, candidate, field_kind_label(candidate));
            }
        });
}

fn field_type_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldType) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_type_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldType::I8,
                FieldType::U8,
                FieldType::I16,
                FieldType::U16,
                FieldType::I32,
                FieldType::U32,
                FieldType::F32,
            ] {
                ui.selectable_value(value, candidate, field_type_label(candidate));
            }
        });
}

fn endian_combo(ui: &mut egui::Ui, id: &str, value: &mut Endian) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(endian_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [Endian::Little, Endian::Big] {
                ui.selectable_value(value, candidate, endian_label(candidate));
            }
        });
}

fn quantity_combo(ui: &mut egui::Ui, id: &str, value: &mut Quantity) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(quantity_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                Quantity::Current,
                Quantity::Voltage,
                Quantity::Torque,
                Quantity::Speed,
                Quantity::Position,
                Quantity::Power,
            ] {
                ui.selectable_value(value, candidate, quantity_label(candidate));
            }
        });
}

fn main() -> eframe::Result<()> {
    let setup = std::env::args().any(|arg| arg == "--setup");
    let sim = std::env::args().any(|arg| arg == "--sim");
    // eframe installs its own logo at runtime when no icon is set, which would override the
    // bundle icon on macOS. Ship the packaging icon inside the binary so every launch path
    // (cargo run, bare binary, .app, .exe) shows the same artwork.
    let icon = eframe::icon_data::from_png_bytes(include_bytes!("../../packaging/icon-256.png"))
        .expect("packaging/icon-256.png must be a valid PNG");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 820.0])
            .with_min_inner_size([980.0, 680.0])
            .with_title("CAN bus test platform")
            .with_icon(icon),
        ..Default::default()
    };
    eframe::run_native(
        "CAN bus test platform",
        options,
        Box::new(move |cc| Ok(Box::new(GuiApp::new(cc, setup, sim)))),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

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
}

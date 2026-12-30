use crate::app::{ARM_MODELS, ArmState, GuiApp};
use crate::diagnostics::{Level, Source};
use crate::model::{PositionSample, Sample};
use crate::serial::{LinkEvent, SerialLink, board_port, is_arm_port, list_ports};
use can_bus_core::{Bus, BusMask};
use std::time::Instant;

impl GuiApp {
    pub(super) fn refresh_ports(&mut self) {
        self.ports = list_ports();
        if let Some(port) = board_port() {
            self.port = port;
        } else if !self.ports.contains(&self.port) {
            self.port = preferred_port(&self.ports);
        }
    }

    pub(super) fn connect(&mut self) {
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
                // A local client stages a profile separately before applying it.
                if !(cfg!(unix) && std::env::args().any(|arg| arg == "--local-control")) {
                    self.send_bus_mask();
                    self.request_config(false);
                }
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

    pub(super) fn toggle_connection(&mut self) {
        if self.link.is_some() {
            self.disconnect();
        } else {
            self.connect();
        }
    }

    pub(super) fn send(&mut self, line: &str) {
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

    pub(super) fn poll_serial(&mut self) {
        let mut events = Vec::new();
        if let Some(link) = &self.link {
            while let Some(event) = link.try_recv() {
                events.push(event);
            }
        }
        self.handle_events(events);
    }

    pub(super) fn handle_events(&mut self, events: Vec<LinkEvent>) {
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

    pub(super) fn handle_line(&mut self, line: &str) {
        if line.starts_with("$S,") {
            match Sample::parse(line) {
                Ok(sample) => self.on_sample(sample),
                Err(error) => self.diagnostics.stream(false, Some(&error)),
            }
            return;
        }
        if line.starts_with("# arm MIT ") {
            self.arm.speed_profile = line.trim() == "# arm MIT speed v1";
            return;
        }
        if let Some(record) = line.strip_prefix("# test ")
            && let Some(phase) = record
                .split_whitespace()
                .find_map(|word| word.strip_prefix("next="))
        {
            self.arm.test_phase = phase.to_owned();
            self.arm.report = record.trim().to_owned();
            if let Some(path) = &self.csv_path {
                use std::io::Write;
                let result = std::fs::OpenOptions::new()
                    .append(true)
                    .create(true)
                    .open(path.with_extension("stages.log"))
                    .and_then(|mut file| writeln!(file, "{}", record.trim()));
                if let Err(e) = result {
                    self.log(format!("Stage log failed: {e}"));
                }
            }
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

    pub(super) fn on_sample(&mut self, sample: Sample) {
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
            self.arm.rates.push(&sample);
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
}
impl Drop for GuiApp {
    fn drop(&mut self) {
        if self.link.is_some() {
            self.send("STOP");
            self.link = None;
        }
    }
}

pub(super) fn preferred_port(ports: &[String]) -> String {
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

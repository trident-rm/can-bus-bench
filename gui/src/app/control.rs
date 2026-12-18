use crate::app::GuiApp;
use crate::config::{Action, Config};
use crate::diagnostics::{Level, Source};
use crate::model;
use can_bus_core::{Bus, BusMask};
use std::time::{Duration, Instant};

/// The firmware stops a running bus after 3 s without a TARGET, so refresh the setpoints once a
/// second. A bus whose telemetry has gone quiet is not refreshed, so the host cannot keep motors
/// running blind.
const HEARTBEAT_PERIOD: Duration = Duration::from_secs(1);

impl GuiApp {
    pub(super) fn send_bus(&mut self, bus: Bus, line: &str) {
        self.cancel_config("runtime settings changed");
        self.send(&format!("{}{line}", model::bus_prefix(bus)));
    }

    pub(super) fn set_bus_enabled(&mut self, bus: Bus, enabled: bool) {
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

    pub(super) fn send_bus_mask(&mut self) {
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

    pub(super) fn heartbeat(&mut self) {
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

    pub(super) fn cancel_config(&mut self, reason: &str) {
        if let Some(config) = self.config.take() {
            for bus in config.enabled.iter() {
                self.state_mut(bus).config_dirty = true;
            }
            self.diagnostics
                .cancelled(config.start, config.diagnostic_bus(), reason);
        }
    }

    pub(super) fn request_config(&mut self, start: bool) {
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

    pub(super) fn advance_config(&mut self) {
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

    pub(super) fn stop(&mut self) {
        self.cancel_config("STOP");
        self.send("STOP");
        for state in &mut self.buses {
            state.running = false;
        }
    }

    pub(super) fn zero(&mut self) {
        self.cancel_config("ZERO");
        self.send("ZERO");
        for state in &mut self.buses {
            state.running = false;
        }
    }

    pub(super) fn clear_stats(&mut self) {
        self.send("CLEAR");
    }
}

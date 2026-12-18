use crate::app::GuiApp;
use crate::diagnostics::{Level, Source};
use crate::model::{BusSnapshot, CsvLog, Profile};
use can_bus_core::{Bus, BusMask};
use std::path::PathBuf;

impl GuiApp {
    pub(super) fn open_csv(&mut self) {
        match CsvLog::new() {
            Ok((csv, path)) => {
                self.csv = Some(csv);
                self.log(format!("logging to {}", path.display()));
                self.csv_path = Some(path);
            }
            Err(error) => self.diagnostics.csv_result(Some(&error.to_string())),
        }
    }

    pub(super) fn save_profile(&mut self) {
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

    pub(super) fn load_profile(&mut self) {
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

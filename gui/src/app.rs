mod control;
mod profile;
mod session;
mod simulation;
#[cfg(test)]
mod tests;
mod views;

use crate::config::Config;
use crate::diagnostics::{Diagnostics, Level, Source};
use crate::model::{ArmHistory, CsvLog, History, MotorEntry, PositionSample, Sample};
use crate::serial::{SerialLink, board_port, list_ports};
use crate::theme;
use can_bus_core::catalog::Model;
use can_bus_core::protocol::custom::CustomSpec;
use can_bus_core::{Bus, BusMask};
use eframe::egui::{self};
use session::preferred_port;
use std::path::PathBuf;
use std::time::Instant;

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

pub(super) struct GuiApp {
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
    pub(super) fn new(cc: &eframe::CreationContext<'_>, setup: bool, sim: bool) -> Self {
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

    fn log(&mut self, text: impl AsRef<str>) {
        self.diagnostics.log(Level::Info, Source::App, None, text);
    }
}

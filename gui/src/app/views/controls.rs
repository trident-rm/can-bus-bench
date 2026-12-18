use crate::app::GuiApp;
use crate::config::Config;
use crate::theme;
use eframe::egui::{self, RichText};

impl GuiApp {
    pub(super) fn controls_ui(&mut self, ui: &mut egui::Ui) {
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
}

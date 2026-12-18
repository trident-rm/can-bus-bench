use crate::app::GuiApp;
use crate::diagnostics::{Level, Source};
use crate::model::{allowed_models, allowed_modes, next_id};
use crate::{model, theme};
use can_bus_core::Bus;
use can_bus_core::catalog::{ControlMode, Family, Model};
use eframe::egui;

impl GuiApp {
    pub(super) fn motors_window(&mut self, ctx: &egui::Context) {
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
}

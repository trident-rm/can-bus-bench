use crate::app::GuiApp;
use crate::theme;
use can_bus_core::Bus;
use eframe::egui::{self, RichText};

impl GuiApp {
    pub(super) fn connection_ui(&mut self, ui: &mut egui::Ui) {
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
}

mod arm;
mod charts;
mod connection;
mod controls;
mod custom_protocol;
mod log;
mod metrics;
mod motors;
mod table;

use crate::app::GuiApp;
use crate::theme;
use can_bus_core::{Bus, BusMask};
use eframe::egui::{self, RichText};
use std::time::{Duration, Instant};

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

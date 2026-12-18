use crate::app::GuiApp;
use crate::model::Sample;
use crate::theme;
use can_bus_core::Bus;
use eframe::egui::{self, RichText};

impl GuiApp {
    pub(super) fn metrics_ui(&mut self, ui: &mut egui::Ui) {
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
}
pub(super) fn sample_metrics(sample: &Sample) -> Vec<(&'static str, String)> {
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

pub(super) fn metrics_grid(ui: &mut egui::Ui, id: &str, values: &[(&str, String)]) {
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

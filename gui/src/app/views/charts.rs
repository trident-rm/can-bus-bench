use crate::app::GuiApp;
use crate::model::HISTORY_SECONDS;
use crate::theme;
use eframe::egui::{self, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot};

impl GuiApp {
    pub(super) fn plot_ui(&mut self, ui: &mut egui::Ui) {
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
}

use crate::app::GuiApp;
use crate::theme;
use eframe::egui::{self, RichText};

impl GuiApp {
    fn log_panel_ui(&mut self, ui: &mut egui::Ui, expanded: bool) -> bool {
        let palette = theme::Palette::of(ui.visuals());
        let mut toggled = false;
        ui.horizontal(|ui| {
            if ui
                .button(if expanded { "Collapse" } else { "Expand" })
                .clicked()
            {
                toggled = true;
            }
            ui.label(
                RichText::new("Diagnostics")
                    .strong()
                    .color(palette.primary_text),
            );
            if expanded {
                self.diagnostics.controls(ui);
            }
            if let Some(path) = &self.csv_path {
                let text = format!("CSV: {}", path.display());
                ui.add(
                    egui::Label::new(
                        RichText::new(text.clone())
                            .size(11.0)
                            .color(palette.muted_text),
                    )
                    .truncate(),
                )
                .on_hover_text(text);
            }
        });
        if expanded {
            ui.separator();
            self.diagnostics.show(ui, &palette);
        }
        toggled
    }

    pub(super) fn log_panel(&mut self, ui: &mut egui::Ui, palette: &theme::Palette) {
        let mut log_open = self.log_open;
        let toggled = egui::Panel::show_switched(
            ui,
            &mut log_open,
            egui::Panel::bottom("log_collapsed")
                .exact_size(32.0)
                .frame(theme::panel_frame(palette, 4)),
            egui::Panel::bottom("log_expanded")
                .resizable(true)
                .default_size(110.0)
                .min_size(64.0)
                .frame(theme::panel_frame(palette, 4)),
            |ui, expanded| self.log_panel_ui(ui, expanded),
        )
        .inner;
        if toggled {
            log_open = !log_open;
        }
        self.log_open = log_open;
    }
}

use super::metrics::{metrics_grid, sample_metrics};
use crate::app::{ARM_MODELS, GuiApp};
use crate::model::HISTORY_SECONDS;
use crate::theme;
use eframe::egui::{self, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot};

impl GuiApp {
    pub(super) fn arm_window(&mut self, ctx: &egui::Context) {
        if !self.show_arm {
            return;
        }
        let mut open = true;
        egui::Window::new("Robot arm analysis")
            .open(&mut open)
            .default_width(1180.0)
            .default_height(760.0)
            .resizable(true)
            .show(ctx, |ui| self.arm_ui(ui));
        self.show_arm = open;
    }

    fn arm_ui(&mut self, ui: &mut egui::Ui) {
        let palette = theme::Palette::of(ui.visuals());
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new("robot-arm-test-firmware")
                    .strong()
                    .color(palette.primary_text),
            );
            ui.separator();
            if self.link.is_some() && self.arm_mode {
                ui.colored_label(palette.success, "connected");
            } else if self.link.is_some() {
                ui.colored_label(palette.warning, "not the arm firmware");
            } else {
                ui.colored_label(palette.muted_text, "not connected");
            }
            ui.separator();
            ui.label(
                RichText::new("3x DM6248P, 3x DM4340, DM4310, 2x DM3507 (CAN2, MIT position)")
                    .color(palette.muted_text),
            );
        });
        ui.horizontal_wrapped(|ui| {
            if let Some(at) = self.arm.last_sample {
                ui.label(
                    RichText::new(format!("$S {} ms ago", at.elapsed().as_millis()))
                        .color(palette.muted_text),
                );
            } else {
                ui.label(RichText::new("waiting for $S telemetry").color(palette.muted_text));
            }
            if let Some(at) = self.arm.last_position {
                let seq = self
                    .arm
                    .position
                    .as_ref()
                    .map_or(0, |position| position.seq);
                ui.label(
                    RichText::new(format!("$P seq {seq}, {} ms ago", at.elapsed().as_millis()))
                        .color(palette.muted_text),
                );
            } else {
                ui.label(RichText::new("waiting for $P telemetry").color(palette.muted_text));
            }
            ui.separator();
            ui.label(
                RichText::new("read-only monitor; PING is sent every 1 s")
                    .color(palette.muted_text),
            );
        });
        ui.add_space(4.0);

        let sample = self.arm.latest.clone().unwrap_or_default();
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                theme::section(ui, "CAN2 bus status (from $S)", |ui| {
                    if self.arm.latest.is_some() {
                        metrics_grid(ui, "arm_metrics", &sample_metrics(&sample));
                    } else {
                        ui.label(RichText::new("no $S sample yet").color(palette.muted_text));
                    }
                });

                theme::section(ui, "Joint state", |ui| {
                    if let Some(latest) = &self.arm.latest
                        && latest.count != ARM_MODELS.len()
                    {
                        ui.colored_label(
                            palette.warning,
                            format!(
                                "firmware reports {} motor(s); the arm table has {}",
                                latest.count,
                                ARM_MODELS.len()
                            ),
                        );
                    }
                    if let Some(position) = &self.arm.position
                        && position.angles.len() != ARM_MODELS.len()
                    {
                        ui.colored_label(
                            palette.warning,
                            format!(
                                "position telemetry has {} joint(s); expected {}",
                                position.angles.len(),
                                ARM_MODELS.len()
                            ),
                        );
                    }
                    let position = self.arm.position.as_ref();
                    egui::ScrollArea::horizontal().show(ui, |ui| {
                        egui::Grid::new("arm_joint_table")
                            .num_columns(15)
                            .striped(true)
                            .spacing([10.0, 3.0])
                            .show(ui, |ui| {
                                for heading in [
                                    "#",
                                    "CAN ID",
                                    "Model",
                                    "Target rad",
                                    "Angle rad",
                                    "Error rad",
                                    "Speed rpm",
                                    "Torque Nm",
                                    "Current A",
                                    "Temp C",
                                    "Age ms",
                                    "Loss %",
                                    "Acc %",
                                    "MAE rpm",
                                    "State",
                                ] {
                                    ui.label(
                                        RichText::new(heading)
                                            .strong()
                                            .size(12.0)
                                            .color(palette.primary_text),
                                    );
                                }
                                ui.end_row();
                                for (index, (can_id, model)) in ARM_MODELS.iter().enumerate() {
                                    let motor =
                                        sample.motors.get(index).copied().unwrap_or_default();
                                    let target = position
                                        .and_then(|position| position.targets.get(index))
                                        .copied();
                                    let angle = position
                                        .and_then(|position| position.angles.get(index))
                                        .copied();
                                    let text = |value: String| {
                                        RichText::new(value)
                                            .monospace()
                                            .size(12.0)
                                            .color(palette.secondary_text)
                                    };
                                    ui.label(text(format!("{}", index + 1)));
                                    ui.label(text(format!("{can_id}")));
                                    ui.label(text(model.info().key.to_string()));
                                    ui.label(text(format_angle(target)));
                                    ui.label(text(format_angle(angle)));
                                    let error = match (target, angle) {
                                        (Some(target), Some(angle))
                                            if target.is_finite() && angle.is_finite() =>
                                        {
                                            format!("{:+.4}", target - angle)
                                        }
                                        _ => "--".into(),
                                    };
                                    ui.label(text(error));
                                    ui.label(text(format!("{:.1}", motor.actual)));
                                    ui.label(text(format!("{:.2}", motor.torque)));
                                    ui.label(text(format!("{:.2}", motor.current)));
                                    ui.label(text(format!("{}", motor.temp)));
                                    let age =
                                        if index < sample.motors.len() && motor.age != u16::MAX {
                                            format!("{}", motor.age)
                                        } else {
                                            "--".into()
                                        };
                                    let age_color = if motor.age > 50 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    };
                                    ui.label(text(age).color(age_color));
                                    let loss = motor.loss as f32 / 10.0;
                                    ui.label(text(format!("{loss:.1}")).color(if loss > 0.0 {
                                        palette.warning
                                    } else {
                                        palette.secondary_text
                                    }));
                                    ui.label(text(format!("{:.0}", motor.accuracy as f32 / 10.0)));
                                    ui.label(text(format!("{:.1}", motor.mae)));
                                    ui.label(text(format!("{}", motor.state)));
                                    ui.end_row();
                                }
                            });
                    });
                });

                theme::section(ui, "Joint angles (last 30 s)", |ui| {
                    let palette = theme::Palette::of(ui.visuals());
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new("solid: measured angle; dashed: target")
                                .color(palette.muted_text),
                        );
                        ui.checkbox(&mut self.arm_show_targets, "Show targets");
                    });
                    let show_targets = self.arm_show_targets;
                    let history = &self.arm.history;
                    let end = history
                        .latest_time()
                        .map_or(HISTORY_SECONDS, |t| t.max(HISTORY_SECONDS));
                    let start = end - HISTORY_SECONDS;
                    Plot::new("arm_angles")
                        .legend(Legend::default())
                        .height(240.0)
                        .allow_drag([false, true])
                        .allow_zoom([false, true])
                        .allow_scroll([false, true])
                        .allow_axis_zoom_drag([false, true])
                        .allow_boxed_zoom(false)
                        .show(ui, |plot_ui| {
                            plot_ui.set_plot_bounds_x(start..=end);
                            for (index, (_, model)) in ARM_MODELS.iter().enumerate() {
                                let color = palette.series[index % palette.series.len()];
                                if let Some(series) = history.angles.get(index)
                                    && series.len() >= 2
                                {
                                    let stride = (series.len() / 1_000).max(1);
                                    let points: Vec<[f64; 2]> =
                                        series.iter().step_by(stride).copied().collect();
                                    plot_ui.line(
                                        Line::new(
                                            format!("j{} {}", index + 1, model.info().key),
                                            points,
                                        )
                                        .color(color)
                                        .width(1.5),
                                    );
                                }
                                if show_targets
                                    && let Some(series) = history.targets.get(index)
                                    && series.len() >= 2
                                {
                                    let stride = (series.len() / 1_000).max(1);
                                    let points: Vec<[f64; 2]> =
                                        series.iter().step_by(stride).copied().collect();
                                    plot_ui.line(
                                        Line::new(format!("j{} target", index + 1), points)
                                            .color(color)
                                            .style(LineStyle::dashed_dense())
                                            .width(1.0),
                                    );
                                }
                            }
                        });
                });
            });
    }
}
fn format_angle(value: Option<f32>) -> String {
    match value {
        Some(value) if value.is_finite() => format!("{value:.4}"),
        _ => "--".into(),
    }
}

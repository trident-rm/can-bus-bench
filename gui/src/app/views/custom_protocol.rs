use crate::app::{CustomEditor, GuiApp};
use crate::model::{bytes_hex, endian_label, field_kind_label, field_type_label, quantity_label};
use crate::{model, theme};
use can_bus_core::Bus;
use can_bus_core::protocol::custom::{Endian, FieldKind, FieldType, Quantity};
use eframe::egui;

impl GuiApp {
    pub(super) fn open_custom_editor(&mut self, index: usize) {
        let Some(entry) = self.buses[Bus::Can1.index()].motors.get(index) else {
            return;
        };
        let spec = entry.custom;
        let enable_hex = if spec.enable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.enable.bytes[..usize::from(spec.enable.len)])
        };
        let disable_hex = if spec.disable.len == 0 {
            String::new()
        } else {
            bytes_hex(&spec.disable.bytes[..usize::from(spec.disable.len)])
        };
        self.custom = Some(CustomEditor {
            index,
            spec,
            enable_hex,
            disable_hex,
            error: None,
        });
    }

    pub(super) fn custom_window(&mut self, ctx: &egui::Context) {
        let Some(mut editor) = self.custom.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        egui::Window::new("Custom CAN protocol")
            .open(&mut open)
            .default_width(620.0)
            .resizable(true)
            .show(ctx, |ui| {
                let palette = theme::Palette::of(ui.visuals());
                ui.label(
                    "One command value and up to four feedback fields. Offsets are bytes in the \
                     8-byte frame; physical = raw * scale + bias.",
                );
                egui::Grid::new("custom_head")
                    .num_columns(4)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Command ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_id).range(0..=0x7FF));
                        ui.label("Feedback ID");
                        ui.add(egui::DragValue::new(&mut editor.spec.feedback_id).range(0..=0x7FF));
                        ui.end_row();
                        ui.label("Command bytes");
                        ui.add(egui::DragValue::new(&mut editor.spec.command_len).range(1..=8));
                        ui.label("Command quantity");
                        quantity_combo(ui, "quantity", &mut editor.spec.quantity);
                        ui.end_row();
                    });
                ui.separator();
                ui.strong("Command value");
                field_editor(ui, "value", &mut editor.spec.value);
                ui.separator();
                ui.horizontal(|ui| {
                    ui.strong("Feedback fields");
                    ui.add(egui::DragValue::new(&mut editor.spec.feedback_count).range(0..=4));
                });
                for index in 0..usize::from(editor.spec.feedback_count) {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}", index + 1));
                        let mut field = editor.spec.feedback[index];
                        field_editor(ui, &format!("feedback{index}"), &mut field);
                        editor.spec.feedback[index] = field;
                    });
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Enable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.enable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label("Disable hex");
                    ui.add(
                        egui::TextEdit::singleline(&mut editor.disable_hex)
                            .desired_width(260.0)
                            .hint_text("optional 8-byte frame"),
                    );
                });
                if let Some(error) = &editor.error {
                    ui.colored_label(palette.error, error);
                }
                if ui.button("Apply protocol").clicked() {
                    apply = true;
                }
            });
        if apply {
            match apply_custom_frames(&mut editor) {
                Ok(()) => {
                    if let Some(entry) = self.buses[Bus::Can1.index()].motors.get_mut(editor.index)
                    {
                        entry.custom = editor.spec;
                        self.buses[Bus::Can1.index()].config_dirty = true;
                        self.log(format!(
                            "custom protocol set for motor {}",
                            editor.index + 1
                        ));
                    }
                }
                Err(error) => {
                    editor.error = Some(error);
                    self.custom = Some(editor);
                }
            }
        } else if open {
            self.custom = Some(editor);
        }
    }
}
fn field_editor(
    ui: &mut egui::Ui,
    id: &str,
    field: &mut can_bus_core::protocol::custom::CustomField,
) {
    egui::Grid::new(format!("field_{id}"))
        .num_columns(2)
        .spacing([8.0, 2.0])
        .show(ui, |ui| {
            ui.label("kind");
            field_kind_combo(ui, &format!("{id}_kind"), &mut field.kind);
            ui.end_row();
            ui.label("offset");
            ui.add(egui::DragValue::new(&mut field.offset).range(0..=7));
            ui.end_row();
            ui.label("type");
            field_type_combo(ui, &format!("{id}_type"), &mut field.ty);
            ui.end_row();
            ui.label("endian");
            endian_combo(ui, &format!("{id}_endian"), &mut field.endian);
            ui.end_row();
            ui.label("scale");
            ui.add(egui::DragValue::new(&mut field.scale).speed(0.0001));
            ui.end_row();
            ui.label("bias");
            ui.add(egui::DragValue::new(&mut field.bias).speed(0.01));
            ui.end_row();
        });
}

fn apply_custom_frames(editor: &mut CustomEditor) -> Result<(), String> {
    editor.spec.enable = frame_bytes(&editor.enable_hex)?;
    editor.spec.disable = frame_bytes(&editor.disable_hex)?;
    editor.spec.validate().map_err(model::config_error)?;
    Ok(())
}

fn frame_bytes(text: &str) -> Result<can_bus_core::protocol::custom::FrameBytes, String> {
    let mut frame = can_bus_core::protocol::custom::FrameBytes::EMPTY;
    if text.trim().is_empty() {
        return Ok(frame);
    }
    let bytes = model::hex_decode(text).ok_or("frame is not hex")?;
    if bytes.len() > 8 {
        return Err("frame is longer than 8 bytes".into());
    }
    frame.len = bytes.len() as u8;
    frame.bytes[..bytes.len()].copy_from_slice(&bytes);
    Ok(frame)
}

fn field_kind_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldKind) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_kind_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldKind::Speed,
                FieldKind::Current,
                FieldKind::Torque,
                FieldKind::Temperature,
                FieldKind::Position,
            ] {
                ui.selectable_value(value, candidate, field_kind_label(candidate));
            }
        });
}

fn field_type_combo(ui: &mut egui::Ui, id: &str, value: &mut FieldType) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(field_type_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                FieldType::I8,
                FieldType::U8,
                FieldType::I16,
                FieldType::U16,
                FieldType::I32,
                FieldType::U32,
                FieldType::F32,
            ] {
                ui.selectable_value(value, candidate, field_type_label(candidate));
            }
        });
}

fn endian_combo(ui: &mut egui::Ui, id: &str, value: &mut Endian) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(endian_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [Endian::Little, Endian::Big] {
                ui.selectable_value(value, candidate, endian_label(candidate));
            }
        });
}

fn quantity_combo(ui: &mut egui::Ui, id: &str, value: &mut Quantity) {
    egui::ComboBox::from_id_salt(id)
        .selected_text(quantity_label(*value))
        .show_ui(ui, |ui| {
            for candidate in [
                Quantity::Current,
                Quantity::Voltage,
                Quantity::Torque,
                Quantity::Speed,
                Quantity::Position,
                Quantity::Power,
            ] {
                ui.selectable_value(value, candidate, quantity_label(candidate));
            }
        });
}

//! The serial test console: a motor list, the live bus counters, a speed plot and a CSV log. It
//! speaks the firmware's text protocol and knows the motor catalogue through `can-bus-core`.

// Release builds are the ones packaged for Windows. Without this attribute the linker emits a
// console-subsystem executable, so Explorer allocates a terminal window on every launch. Keeping
// the console in debug builds leaves backtraces and stderr visible under `cargo run`.
#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod config;
mod diagnostics;
mod model;
mod serial;
mod theme;

use app::GuiApp;
use eframe::egui;

fn main() -> eframe::Result<()> {
    let setup = std::env::args().any(|arg| arg == "--setup");
    let sim = std::env::args().any(|arg| arg == "--sim");
    // eframe installs its own logo at runtime when no icon is set, which would override the
    // bundle icon on macOS. Ship the packaging icon inside the binary so every launch path
    // (cargo run, bare binary, .app, .exe) shows the same artwork.
    let icon = eframe::icon_data::from_png_bytes(include_bytes!("../../packaging/icon-256.png"))
        .expect("packaging/icon-256.png must be a valid PNG");
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1280.0, 820.0])
            .with_min_inner_size([980.0, 680.0])
            .with_title("CAN bus test platform")
            .with_icon(icon),
        ..Default::default()
    };
    eframe::run_native(
        "CAN bus test platform",
        options,
        Box::new(move |cc| Ok(Box::new(GuiApp::new(cc, setup, sim)))),
    )
}

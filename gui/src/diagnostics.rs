use crate::model::Sample;
use crate::theme::Palette;
use can_bus_core::app::{FEEDBACK_TIMEOUT_MS, START_FRESH_MS};
use can_bus_core::{Bus, BusMask, Family, Model};
use eframe::egui::{self, RichText};
use std::collections::VecDeque;
use std::io::Write;
use std::path::PathBuf;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const LOG_LIMIT: usize = 600;
const STREAM_TIMEOUT: Duration = Duration::from_secs(1);

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Level {
    Info,
    Warn,
    Error,
}

impl Level {
    fn label(self) -> &'static str {
        match self {
            Self::Info => "INFO",
            Self::Warn => "WARN",
            Self::Error => "ERROR",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Source {
    App,
    Config,
    Link,
    Bus,
    Motor,
    Board,
}

impl Source {
    fn label(self) -> &'static str {
        match self {
            Self::App => "App",
            Self::Config => "Config",
            Self::Link => "Link",
            Self::Bus => "Bus",
            Self::Motor => "Motor",
            Self::Board => "Board",
        }
    }
}

struct Entry {
    level: Level,
    bus: Option<Bus>,
    line: String,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Fault {
    Silent,
    BusOff,
    Passive,
    Warning,
    Tx,
    Version,
    Count,
    Feedback(usize),
    State(usize),
    Parse,
    Position,
    PositionCount,
    Write,
    Csv,
}

impl Fault {
    fn source(self) -> Source {
        match self {
            Self::Feedback(_) | Self::State(_) => Source::Motor,
            Self::Version | Self::Count | Self::PositionCount => Source::Config,
            Self::BusOff | Self::Passive | Self::Warning | Self::Tx => Source::Bus,
            Self::Csv => Source::App,
            _ => Source::Link,
        }
    }
}

pub struct Diagnostics {
    started: Instant,
    entries: VecDeque<Entry>,
    active: Vec<(Option<Bus>, Fault, u32)>,
    last_rx: [Option<Instant>; 3],
    level: Option<Level>,
    bus: Option<Bus>,
    export_status: Option<String>,
}

impl Diagnostics {
    pub fn new() -> Self {
        Self {
            started: Instant::now(),
            entries: VecDeque::new(),
            active: Vec::new(),
            last_rx: [None; 3],
            level: None,
            bus: None,
            export_status: None,
        }
    }

    pub fn log(&mut self, level: Level, source: Source, bus: Option<Bus>, text: impl AsRef<str>) {
        let ms = self.started.elapsed().as_millis();
        let line = format!(
            "[{:02}:{:02}:{:02}.{:03}] [{}] [{}] {}{}{}",
            ms / 3_600_000,
            ms / 60_000 % 60,
            ms / 1000 % 60,
            ms % 1000,
            level.label(),
            source.label(),
            bus.map_or("", Bus::key),
            if bus.is_some() { " " } else { "" },
            text.as_ref()
        );
        if self.entries.len() == LOG_LIMIT {
            self.entries.pop_front();
        }
        self.entries.push_back(Entry { level, bus, line });
    }

    pub fn cancelled(&mut self, start: bool, bus: Option<Bus>, reason: &str) {
        let request = if start { "START" } else { "configuration" };
        let level = match reason {
            "STOP" | "ZERO" | "profile loaded" => Level::Info,
            "motor list changed" | "runtime settings changed" | "enabled buses changed" => {
                Level::Warn
            }
            _ => Level::Error,
        };
        self.log(
            level,
            Source::Config,
            bus,
            format!("{request} cancelled: {reason}"),
        );
    }

    pub fn position_count(&mut self, count: usize, expected: usize) {
        self.signal(
            Some(Bus::Can2),
            Fault::PositionCount,
            u32::from(count != expected),
            Level::Warn,
            |ok| {
                if ok {
                    "Joint count matches again".into()
                } else {
                    format!("Position telemetry expected {expected} joints, received {count}")
                }
            },
        );
    }

    pub fn reset(&mut self) {
        self.active.clear();
        self.last_rx = [None; 3];
    }

    pub fn reset_motors(&mut self, bus: Bus) {
        self.active.retain(|(scope, fault, _)| {
            *scope != Some(bus) || !matches!(fault.source(), Source::Motor | Source::Config)
        });
    }

    // A changed nonzero code replaces the previous fault without a spurious recovery.
    fn signal(
        &mut self,
        bus: Option<Bus>,
        fault: Fault,
        code: u32,
        level: Level,
        message: impl FnOnce(bool) -> String,
    ) {
        let previous = self
            .active
            .iter()
            .position(|(b, f, _)| *b == bus && *f == fault);
        match previous {
            Some(i) if self.active[i].2 == code => return,
            Some(i) if code == 0 => {
                self.active.swap_remove(i);
            }
            Some(i) => self.active[i].2 = code,
            None if code == 0 => return,
            None => self.active.push((bus, fault, code)),
        }
        let recovered = code == 0;
        self.log(
            if recovered { Level::Info } else { level },
            fault.source(),
            bus,
            message(recovered),
        );
    }

    pub fn stream(&mut self, position: bool, error: Option<&str>) {
        let fault = if position {
            Fault::Position
        } else {
            Fault::Parse
        };
        let name = if position {
            "position telemetry"
        } else {
            "telemetry"
        };
        self.signal(
            position.then_some(Bus::Can2),
            fault,
            u32::from(error.is_some()),
            Level::Warn,
            |_| match error {
                Some(error) => format!("Invalid {name}: {error}"),
                None => format!("Valid {name} resumed"),
            },
        );
    }

    pub fn write_result(&mut self, error: Option<&str>) {
        self.signal(
            None,
            Fault::Write,
            u32::from(error.is_some()),
            Level::Error,
            |_| match error {
                Some(error) => format!("Serial write failed: {error}"),
                None => "Serial writes resumed".into(),
            },
        );
    }

    pub fn csv_result(&mut self, error: Option<&str>) {
        self.signal(
            None,
            Fault::Csv,
            u32::from(error.is_some()),
            Level::Error,
            |_| match error {
                Some(error) => format!("CSV logging failed: {error}"),
                None => "CSV logging resumed".into(),
            },
        );
    }

    pub fn watch(&mut self, enabled: BusMask, now: Instant) {
        for bus in Bus::ALL {
            if !enabled.contains(bus) {
                self.last_rx[bus.index()] = None;
                self.active.retain(|(b, _, _)| *b != Some(bus));
                continue;
            }
            let last = *self.last_rx[bus.index()].get_or_insert(now);
            if now.saturating_duration_since(last) >= STREAM_TIMEOUT {
                self.signal(Some(bus), Fault::Silent, 1, Level::Error, |_| {
                    "No telemetry for 1 s".into()
                });
            }
        }
    }

    pub fn sample(
        &mut self,
        sample: &Sample,
        version: Option<u32>,
        motors: Option<&[(u16, Model)]>,
    ) {
        let bus = Some(sample.bus);
        self.last_rx[sample.bus.index()] = Some(Instant::now());
        self.signal(bus, Fault::Silent, 0, Level::Error, |_| {
            "Telemetry resumed".into()
        });
        for (fault, active, level, name) in [
            (Fault::BusOff, sample.bus_off, Level::Error, "Bus-Off"),
            (
                Fault::Passive,
                sample.error_passive,
                Level::Error,
                "Error passive",
            ),
            (
                Fault::Warning,
                sample.error_warning,
                Level::Warn,
                "CAN error warning",
            ),
        ] {
            self.signal(bus, fault, u32::from(active), level, |ok| {
                let state = if ok { "cleared" } else { "detected" };
                format!("{name} {state} (TEC {}, REC {})", sample.tec, sample.rec)
            });
        }
        if sample.tx_ok != 0 || sample.tx_fail != 0 {
            self.signal(
                bus,
                Fault::Tx,
                u32::from(sample.tx_fail != 0),
                Level::Warn,
                |ok| {
                    if ok {
                        "Transmit queue accepting frames again".into()
                    } else {
                        format!(
                            "{} transmit attempts rejected in this window",
                            sample.tx_fail
                        )
                    }
                },
            );
        }
        let Some(motors) = motors else { return };
        let mismatch = motors.len() != sample.count;
        self.signal(bus, Fault::Count, u32::from(mismatch), Level::Error, |ok| {
            if ok {
                "Motor count matches again".into()
            } else {
                format!(
                    "Motor count mismatch, expected {}, received {}",
                    motors.len(),
                    sample.count
                )
            }
        });
        if let Some(expected) = version {
            self.signal(
                bus,
                Fault::Version,
                u32::from(sample.config_version != expected),
                Level::Error,
                |ok| {
                    if ok {
                        "Configuration version matches again".into()
                    } else {
                        format!(
                            "Version mismatch, expected {expected}, received {}",
                            sample.config_version
                        )
                    }
                },
            );
            if sample.config_version != expected {
                return;
            }
        }
        if mismatch {
            return;
        }
        for (slot, (&(id, model), motor)) in motors.iter().zip(&sample.motors).enumerate() {
            let limit = if sample.running {
                FEEDBACK_TIMEOUT_MS
            } else {
                START_FRESH_MS
            };
            let age = u64::from(motor.age);
            if age > limit || age < FEEDBACK_TIMEOUT_MS {
                self.signal(
                    bus,
                    Fault::Feedback(slot),
                    u32::from(age > limit),
                    Level::Warn,
                    |ok| {
                        if ok {
                            format!("Motor ID {id} feedback recovered")
                        } else if motor.age == u16::MAX {
                            format!("Motor ID {id} feedback missing")
                        } else {
                            format!("Motor ID {id} feedback stale ({age} ms)")
                        }
                    },
                );
            }
            if age >= FEEDBACK_TIMEOUT_MS || model.info().family != Family::Dm {
                continue;
            }
            let state = motor.state;
            let code = if state > 1 { u32::from(state) } else { 0 };
            self.signal(bus, Fault::State(slot), code, Level::Error, |ok| {
                if ok {
                    return format!("Motor ID {id} fault cleared");
                }
                let reason =
                    can_bus_core::protocol::dm::fault_name(state).unwrap_or("unrecognized state");
                format!("Motor ID {id} {reason} (0x{state:X})")
            });
        }
    }

    pub fn board(&mut self, line: &str, arm: bool) {
        if line.starts_with("$R,target,") {
            return;
        }
        let bus = if arm {
            Some(Bus::Can2)
        } else if line.starts_with("$R,caps,") {
            None
        } else if line.starts_with("$R,") {
            line.split(',').nth(2).and_then(Bus::from_token)
        } else {
            line.strip_prefix("# ")
                .and_then(|s| s.split([' ', ':']).next())
                .and_then(Bus::from_token)
        };
        let level = if line.starts_with("# stopped:") {
            Level::Warn
        } else if line.starts_with('#')
            && ![
                "# ready:",
                "# stopped",
                "# statistics cleared",
                "# commands:",
                "# START holds",
            ]
            .iter()
            .any(|prefix| line.starts_with(prefix))
        {
            Level::Error
        } else {
            Level::Info
        };
        self.log(level, Source::Board, bus, line);
    }

    fn filtered(&self) -> impl Iterator<Item = &Entry> {
        self.entries.iter().filter(|entry| {
            self.level.is_none_or(|level| entry.level == level)
                && self.bus.is_none_or(|bus| entry.bus == Some(bus))
        })
    }

    fn write_log(&self, mut out: impl Write) -> std::io::Result<()> {
        for entry in self.filtered() {
            writeln!(out, "{}", entry.line)?;
        }
        out.flush()
    }

    fn export(&self) -> std::io::Result<PathBuf> {
        std::fs::create_dir_all("logs")?;
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis();
        let path = PathBuf::from(format!("logs/diagnostics_{stamp}.log"));
        self.write_log(std::fs::File::create_new(&path)?)?;
        Ok(path)
    }

    pub fn controls(&mut self, ui: &mut egui::Ui) {
        egui::ComboBox::from_id_salt("diagnostic_level")
            .selected_text(self.level.map_or("All levels", Level::label))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.level, None, "All levels");
                for level in [Level::Info, Level::Warn, Level::Error] {
                    ui.selectable_value(&mut self.level, Some(level), level.label());
                }
            });
        egui::ComboBox::from_id_salt("diagnostic_bus")
            .selected_text(self.bus.map_or("All buses", Bus::key))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut self.bus, None, "All buses");
                for bus in Bus::ALL {
                    ui.selectable_value(&mut self.bus, Some(bus), bus.key());
                }
            });
        if ui
            .button("Export log")
            .on_hover_text("Save filtered entries under logs/")
            .clicked()
        {
            let (level, status) = match self.export() {
                Ok(path) => (Level::Info, format!("Saved {}", path.display())),
                Err(error) => (Level::Error, format!("Export failed: {error}")),
            };
            self.log(level, Source::App, None, &status);
            self.export_status = Some(status);
        }
        if let Some(status) = &self.export_status {
            ui.add(egui::Label::new(status).truncate())
                .on_hover_text(status);
        }
    }

    pub fn show(&self, ui: &mut egui::Ui, palette: &Palette) {
        egui::ScrollArea::vertical()
            .stick_to_bottom(true)
            .show(ui, |ui| {
                for entry in self.filtered() {
                    let color = match entry.level {
                        Level::Info => palette.secondary_text,
                        Level::Warn => palette.warning,
                        Level::Error => palette.error,
                    };
                    ui.label(RichText::new(&entry.line).monospace().color(color));
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::MotorSample;

    fn sample() -> Sample {
        Sample {
            bus: Bus::Can2,
            count: 1,
            config_version: 9,
            motors: vec![MotorSample::default()],
            ..Sample::default()
        }
    }

    #[test]
    fn persistent_bus_faults_log_once_and_recover_independently() {
        let mut log = Diagnostics::new();
        let mut s = sample();
        s.bus_off = true;
        s.error_passive = true;
        s.error_warning = true;
        s.tx_fail = 3;
        for _ in 0..100 {
            log.sample(&s, None, None);
        }
        assert_eq!(log.entries.len(), 4);
        s.bus_off = false;
        s.tx_fail = 0;
        log.sample(&s, None, None);
        assert_eq!(log.entries.len(), 5);
        assert!(log.entries.back().unwrap().line.contains("Bus-Off cleared"));
        s.tx_ok = 2;
        log.sample(&s, None, None);
        assert_eq!(log.entries.len(), 6);
        assert_eq!(log.active.len(), 2);
    }

    #[test]
    fn stale_feedback_cannot_clear_an_arm_fault() {
        let mut log = Diagnostics::new();
        let mut s = sample();
        let motors = [(7, Model::Dm4310)];
        for state in [0xB, 0xB, 0xC] {
            s.motors[0].state = state;
            log.sample(&s, None, Some(&motors));
        }
        assert_eq!(log.entries.len(), 2);
        assert!(
            log.entries[0]
                .line
                .contains("CAN2 Motor ID 7 MOSFET overtemperature")
        );
        assert!(log.entries[1].line.contains("winding overtemperature"));
        s.motors[0].state = 0;
        s.motors[0].age = u16::MAX;
        log.sample(&s, None, Some(&motors));
        log.sample(&s, None, Some(&motors));
        assert_eq!(log.entries.len(), 3);
        assert!(log.entries[2].line.contains("feedback missing"));
        s.motors[0].age = 1;
        log.sample(&s, None, Some(&motors));
        assert_eq!(log.entries.len(), 5);
        assert!(log.entries[3].line.contains("feedback recovered"));
        assert!(log.entries[4].line.contains("fault cleared"));
    }

    #[test]
    fn mismatched_configuration_never_attributes_faults_to_local_ids() {
        let mut log = Diagnostics::new();
        let mut s = sample();
        s.motors[0].state = 8;
        log.sample(&s, Some(10), Some(&[(5, Model::Dm4310)]));
        assert!(log.entries[0].line.contains("Version mismatch"));
        log.sample(&s, Some(10), Some(&[]));
        assert!(log.entries[1].line.contains("Motor count mismatch"));
        assert_eq!(log.entries.len(), 2);
    }

    #[test]
    fn silence_is_scoped_to_enabled_buses_and_resets_on_reconnect() {
        let mut log = Diagnostics::new();
        let now = Instant::now();
        let enabled = BusMask::only(Bus::Can2);
        log.watch(enabled, now);
        log.watch(enabled, now + STREAM_TIMEOUT);
        log.watch(enabled, now + STREAM_TIMEOUT);
        assert_eq!(log.entries.len(), 1);
        log.sample(&sample(), None, None);
        assert!(log.entries[1].line.contains("Telemetry resumed"));
        log.reset();
        log.watch(enabled, now + STREAM_TIMEOUT);
        assert_eq!(log.entries.len(), 2);
    }

    #[test]
    fn export_obeys_both_filters_and_the_history_limit() {
        let mut log = Diagnostics::new();
        for _ in 0..LOG_LIMIT {
            log.board("$R,caps,2,3", false);
        }
        log.board("# CAN1 missing ID 8", false);
        log.board("# CAN2 missing ID 2", false);
        log.board("$R,status,2,0,0", false);
        assert_eq!(log.entries.len(), LOG_LIMIT);
        log.bus = Some(Bus::Can2);
        log.level = Some(Level::Error);
        let mut out = Vec::new();
        log.write_log(&mut out).unwrap();
        let text = String::from_utf8(out).unwrap();
        assert_eq!(text.lines().count(), 1);
        assert!(text.contains("[ERROR]"));
        assert!(text.contains("CAN2 missing ID 2"));
    }
}

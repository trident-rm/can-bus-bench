//! The arm's ASCII command line on the USB CDC port. It exposes only what a nine-joint position
//! test needs: start/stop, an absolute angle per joint, and the MIT gains. The joint table itself
//! is compiled into `main.rs`.

use can_bus_core::telemetry::TextBuf;
use can_bus_core::{App, StartError};
use core::fmt::Write;

const BUFFER: usize = 2048;

pub fn handle_line(app: &mut App<32>, line: &str, now_us: u64, out: &mut TextBuf<BUFFER>) {
    out.clear();
    // Any line proves the host is alive; the loop stops after three seconds without one.
    app.touch_command(now_us);
    let mut words = line.split_whitespace();
    let Some(command) = words.next() else {
        return;
    };
    if command.eq_ignore_ascii_case("HELP") {
        help(out);
    } else if command.eq_ignore_ascii_case("PING") {
        let _ = writeln!(out, "$R,pong,{}", now_us / 1000);
    } else if command.eq_ignore_ascii_case("CAPS") {
        let _ = writeln!(out, "$R,caps,2,1,2,FD,32");
    } else if command.eq_ignore_ascii_case("STATUS") {
        status(app, now_us, out);
    } else if command.eq_ignore_ascii_case("START") {
        start(app, now_us, out);
    } else if command.eq_ignore_ascii_case("STOP") {
        app.stop(now_us);
        notice(out, "stopped");
    } else if command.eq_ignore_ascii_case("HOLD") {
        hold(app, now_us, out);
    } else if command.eq_ignore_ascii_case("POS") {
        position(app, &mut words, now_us, out);
    } else if command.eq_ignore_ascii_case("MIT") {
        gains(app, &mut words, out);
    } else {
        notice(out, "unknown command; send HELP");
    }
}

fn help(out: &mut TextBuf<BUFFER>) {
    notice(
        out,
        "commands: START STOP HOLD POS <slot 0-8> <rad> MIT <slot 0-8> <kp> <kd> STATUS CAPS PING",
    );
    notice(
        out,
        "START holds every joint at its current angle; send a command at least every 3 s",
    );
}

fn start(app: &mut App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    if app.running {
        notice(out, "already running");
        return;
    }
    if app.stopping(now_us) {
        notice(out, start_error(StartError::Stopping));
        return;
    }
    let missing = app.missing_count(now_us);
    if missing > 0 {
        let mut ids = [0u16; 32];
        let count = app.missing_ids(now_us, &mut ids);
        notice(out, "no feedback from CAN ID");
        for id in &ids[..count] {
            let _ = writeln!(out, "#   {id}");
        }
        return;
    }
    if hold_all(app, now_us) != app.count() {
        notice(out, "could not read every joint angle");
        return;
    }
    match app.start(now_us) {
        Ok(()) => {
            let _ = writeln!(out, "$R,started,{}", app.count());
        }
        Err(error) => notice(out, start_error(error)),
    }
}

fn hold(app: &mut App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    let held = hold_all(app, now_us);
    if held == app.count() {
        let _ = writeln!(out, "$R,held,{held}");
    } else {
        notice(
            out,
            "some joints have no feedback; HOLD did not apply to them",
        );
    }
}

/// Holds every joint that has feedback and returns how many did.
fn hold_all(app: &mut App<32>, now_us: u64) -> usize {
    (0..app.count())
        .filter(|index| app.hold_position(*index, now_us))
        .count()
}

fn position(
    app: &mut App<32>,
    words: &mut core::str::SplitWhitespace<'_>,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let slot = words.next().and_then(|word| word.parse::<usize>().ok());
    let angle = words.next().and_then(parse_f32);
    let (Some(slot), Some(angle)) = (slot, angle) else {
        notice(out, "usage: POS <slot 0-8> <rad>");
        return;
    };
    if !app.running {
        notice(out, "start first; START holds the current angles");
        return;
    }
    if app.set_position(slot, angle, now_us) {
        let _ = writeln!(out, "$R,pos,{slot},{angle:.4}");
    } else {
        notice(out, "slot is not a MIT joint or the angle is not finite");
    }
}

fn gains(app: &mut App<32>, words: &mut core::str::SplitWhitespace<'_>, out: &mut TextBuf<BUFFER>) {
    let slot = words.next().and_then(|word| word.parse::<usize>().ok());
    let kp = words.next().and_then(parse_f32);
    let kd = words.next().and_then(parse_f32);
    let (Some(slot), Some(kp), Some(kd)) = (slot, kp, kd) else {
        notice(out, "usage: MIT <slot 0-8> <kp> <kd>");
        return;
    };
    if app.set_mit_gains(slot, kp, kd) {
        let _ = writeln!(out, "$R,mit,{slot},{kp:.3},{kd:.3}");
    } else {
        notice(out, "slot is out of range or a gain is invalid");
    }
}

fn status(app: &App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    let _ = writeln!(
        out,
        "$R,status,2,{},{},{}",
        app.count(),
        u8::from(app.running),
        app.config_version
    );
    for index in 0..app.count() {
        let Some(slot) = app.slot(index) else {
            continue;
        };
        let target = app.position_target(index).unwrap_or(f32::NAN);
        let feedback = slot.feedback(now_us);
        let actual = feedback.map_or(f32::NAN, |feedback| feedback.position_rad);
        let state = feedback.map_or(0, |feedback| feedback.state);
        let _ = writeln!(
            out,
            "$R,joint,{},{},{},{:.4},{:.4},{},{}",
            index,
            slot.config.can_id,
            slot.config.model.info().key,
            target,
            actual,
            slot.age_ms(now_us),
            state
        );
    }
}

fn start_error(error: StartError) -> &'static str {
    match error {
        StartError::Stopping => "stop in progress",
        StartError::AlreadyRunning => "already running",
        StartError::NoMotors => "no motors configured",
        StartError::MissingFeedback => "a joint has not replied yet",
    }
}

fn notice(out: &mut TextBuf<BUFFER>, text: &str) {
    let _ = writeln!(out, "# {text}");
}

fn parse_f32(text: &str) -> Option<f32> {
    text.parse::<f32>().ok().filter(|value| value.is_finite())
}

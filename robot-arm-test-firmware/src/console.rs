//! USB commands for the speed test.
use crate::sequence::Test;
use can_bus_core::App;
use can_bus_core::telemetry::TextBuf;
use core::fmt::Write;

const BUFFER: usize = 2048;

pub fn handle_line(
    pair: &mut (&mut App<32>, &mut Test),
    line: &str,
    now_us: u64,
    out: &mut TextBuf<BUFFER>,
) {
    let (app, test) = pair;
    out.clear();
    let mut words = line.split_whitespace();
    let Some(command) = words.next() else {
        return;
    };
    if command.eq_ignore_ascii_case("HELP") {
        help(out);
    } else if command.eq_ignore_ascii_case("PING") {
        app.touch_command(now_us);
        test.ping(now_us);
        let _ = writeln!(out, "$R,pong,{}", now_us / 1000);
    } else if command.eq_ignore_ascii_case("CAPS") {
        let _ = writeln!(out, "$R,caps,2,1,2,FD,32");
    } else if command.eq_ignore_ascii_case("STATUS") {
        status(app, now_us, out);
    } else if command.eq_ignore_ascii_case("START") {
        if words.next().is_none() && test.start(app, now_us) {
            notice(out, "starting disabled CAN checks");
        } else {
            notice(out, "busy or invalid START");
        }
    } else if command.eq_ignore_ascii_case("STOP") {
        test.stop(app, now_us, 0, "operator");
        notice(out, "stopped");
    } else {
        notice(out, "unknown command; send HELP");
    }
}

fn help(out: &mut TextBuf<BUFFER>) {
    notice(out, "commands: START STOP STATUS CAPS PING HELP");
    notice(
        out,
        "START scans, checks load, enables, then runs 1-9 motors at 10 rpm",
    );
}

fn status(app: &App<32>, now_us: u64, out: &mut TextBuf<BUFFER>) {
    let _ = writeln!(
        out,
        "$R,status,2,{},{},{}",
        app.count(),
        u8::from(app.running),
        app.config_version
    );
    notice(out, "arm MIT speed v1");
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

fn notice(out: &mut TextBuf<BUFFER>, text: &str) {
    let _ = writeln!(out, "# {text}");
}

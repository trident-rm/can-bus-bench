//! Board-timed test. Probe traffic is always unpowered MIT (zero gains and feedforward).
use crate::{schedule::Schedule, torque};
use can_bus_core::{App, app::rad_s_to_rpm, telemetry::TextBuf};
use core::fmt::Write;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phase {
    Idle,
    Scan(usize),
    Load(usize),
    Enable,
    Hold,
    Run(usize),
    Rest(usize),
}
use Phase::*;

pub struct Test {
    pub phase: Phase,
    since: u64,
    heartbeat: u64,
    pub report: TextBuf<1024>,
    tx: [u32; 9],
    rx: [u32; 9],
    worst: [f32; 9],
    late: u32,
    rate_ok: bool,
}

impl Test {
    pub fn new() -> Self {
        Self {
            phase: Idle,
            since: 0,
            heartbeat: 0,
            report: TextBuf::new(),
            tx: [0; 9],
            rx: [0; 9],
            worst: [0.; 9],
            late: 0,
            rate_ok: true,
        }
    }

    pub fn ping(&mut self, now: u64) {
        self.heartbeat = now;
    }

    pub fn start(&mut self, app: &App<32>, now: u64) -> bool {
        if self.phase != Idle || app.running || app.stopping(now) || app.count() != 9 {
            return false;
        }
        self.rate_ok = true;
        self.ping(now);
        self.report.clear();
        self.enter(Scan(1), now);
        true
    }

    pub fn received(&mut self, id: u16) {
        if (0x11..=0x19).contains(&id) {
            self.rx[usize::from(id - 0x11)] += 1;
        }
    }

    pub fn sent(&mut self, id: u16) {
        if (1..=9).contains(&id) {
            self.tx[usize::from(id - 1)] += 1;
        }
    }

    fn enter(&mut self, next: Phase, now: u64) {
        self.report.clear();
        let _ = write!(self.report, "# test t={} next={next:?}", now / 1000);
        if self.phase != Idle {
            let _ = write!(
                self.report,
                " prev={:?} us={} late={} tx={:?} rx={:?} max_err_rpm={:.2?}",
                self.phase,
                now - self.since,
                self.late,
                self.tx,
                self.rx,
                self.worst
            );
        }
        if let Load(_) | Hold | Run(_) | Rest(_) = self.phase {
            let count = if let Load(n) = self.phase { n } else { 9 };
            let us = (now - self.since).max(1);
            let hz = |frames: u32| (u64::from(frames) * 1_000_000 + us / 2) / us;
            let mut rates = [0u64; 9];
            let mut missing = [0u32; 9];
            let mut ok = self.late == 0;
            for i in 0..count {
                rates[i] = hz(self.rx[i]);
                missing[i] = self.tx[i].saturating_sub(self.rx[i]);
                ok &= self.rx[i] == self.tx[i] && rates[i] == 1000;
            }
            self.rate_ok &= ok;
            let _ = write!(
                self.report,
                " rx_hz={rates:?} missing={missing:?} rate_ok={ok}"
            );
        }
        self.phase = next;
        self.since = now;
        self.tx = [0; 9];
        self.rx = [0; 9];
        self.worst = [0.; 9];
        self.late = 0;
    }

    pub fn stop(&mut self, app: &mut App<32>, now: u64, id: usize, why: &str) {
        app.stop(now);
        if self.phase != Idle {
            self.enter(Idle, now);
            let _ = write!(
                self.report,
                " stop={why} id={id} all_rates_ok={}",
                self.rate_ok
            );
        }
    }

    fn advance(&mut self, app: &mut App<32>, now: u64) {
        let elapsed = now - self.since;
        if self.phase == Idle {
            return;
        }
        if now.saturating_sub(self.heartbeat) > 3_000_000 {
            return self.stop(app, now, 0, "heartbeat");
        }
        if matches!(self.phase, Scan(_) | Load(_)) {
            for i in 0..9 {
                if let Some(f) = app.slot(i).unwrap().feedback(now)
                    && (f.state != 0 || rad_s_to_rpm(f.velocity_rad_s).abs() > 1.0)
                {
                    return self.stop(app, now, i + 1, "not_disabled_or_moving");
                }
            }
            let (first, last, period) = match self.phase {
                Scan(n) => (n, n, 50_000),
                Load(n) => (1, n, 1_000_000),
                _ => unreachable!(),
            };
            for id in first..=last {
                if elapsed >= 10_000
                    && (self.rx[id - 1] == 0 || app.slot(id - 1).unwrap().age_ms(now) >= 10)
                {
                    return self.stop(app, now, id, "missing_reply");
                }
            }
            if elapsed < period {
                return;
            }
            if self.late != 0 || (first..=last).any(|id| self.tx[id - 1] == 0) {
                return self.stop(app, now, 0, "probe_tx_incomplete");
            }
            match self.phase {
                Scan(9) => self.enter(Load(1), now),
                Scan(n) => self.enter(Scan(n + 1), now),
                Load(9) => {
                    if app.start_bench(now).is_err() {
                        return self.stop(app, now, 0, "start_check");
                    }
                    self.enter(Enable, now);
                }
                Load(n) => self.enter(Load(n + 1), now),
                _ => unreachable!(),
            }
            return;
        }
        if !app.running {
            return self.stop(app, now, 0, "controller_stopped");
        }
        if let Some((id, why)) = torque::guard(app, now) {
            return self.stop(app, now, usize::from(id), why);
        }
        if self.phase == Enable {
            if app.bench_ready(now) == Ok(true) {
                self.enter(Hold, now);
            }
            return;
        }
        let (moving, duration) = match self.phase {
            Hold => (0, 5_000_000),
            Rest(_) => (0, 2_000_000),
            Run(n) => (n, if n == 9 { 30_000_000 } else { 10_000_000 }),
            _ => unreachable!(),
        };
        let ramp = 10.0 * (elapsed as f32 / 1_000_000.).min(1.);
        for i in 0..9 {
            let target = if i < moving { ramp } else { 0. };
            app.set_target(i, target, now);
            if elapsed >= if moving == 0 { 1_000_000 } else { 2_000_000 } {
                let Some(f) = app.slot(i).unwrap().feedback(now) else {
                    return self.stop(app, now, i + 1, "no_feedback");
                };
                let err = (rad_s_to_rpm(f.velocity_rad_s) - target).abs();
                self.worst[i] = self.worst[i].max(err);
            }
        }
        if elapsed < duration {
            return;
        }
        if let Some(i) = self.worst.iter().position(|e| *e > 1.) {
            return self.stop(app, now, i + 1, "speed_error");
        }
        match self.phase {
            Hold => self.enter(Run(1), now),
            Run(n) => {
                app.set_target_all(0., now);
                self.enter(Rest(n), now);
            }
            Rest(9) => self.stop(app, now, 0, "complete"),
            Rest(n) => self.enter(Run(n + 1), now),
            _ => unreachable!(),
        }
    }

    pub fn tick(&mut self, app: &mut App<32>, schedule: &mut Schedule, now: u64, dt: u32) {
        if self.phase != Idle && now > self.since && schedule.pending() {
            self.late += 1;
        }
        self.advance(app, now);
        match self.phase {
            Scan(n) => schedule.probe(app, n, n),
            Load(n) => schedule.probe(app, 1, n),
            _ => schedule.begin_tick(app, now, dt),
        }
    }
}

use super::{console, schedule::Schedule, torque};
use can_bus_core::{App, Bus, Model, telemetry::TextBuf};
use can_frame::Frame;

fn reply(app: &mut App<32>, id: u8, state: u8, speed: u8, at: u64) {
    let data = [(state << 4) | id, 0x80, 0, speed, 0x08, 0, 25, 25];
    assert!(app.receive(&Frame::from_array(0x10 + u16::from(id), data), at));
}

fn app_model(i: usize) -> Model {
    match i {
        0..=2 => Model::Dm6248P,
        3..=5 => Model::Dm4340,
        6 => Model::Dm4310P,
        _ => Model::Dm3507,
    }
}

fn started() -> App<32> {
    let mut app = App::new(0, Bus::Can2);
    torque::load_joints(&mut app, 0).unwrap();
    assert!(app.start_bench(10).is_err());
    assert!(!app.running);
    for id in 1..=9 {
        reply(&mut app, id, 0, 0x80, 1000);
    }
    app.start_bench(2000).unwrap();
    assert!(app.running && !app.closed_loop);
    assert_eq!(app.config(6).unwrap().model, Model::Dm4310P);
    for id in 1..=8 {
        reply(&mut app, id, 1, 0x80, 3000);
    }
    assert_eq!(app.bench_ready(3000), Ok(false));
    reply(&mut app, 9, 1, 0x80, 3000);
    assert_eq!(torque::guard(&mut app, 3000), None);
    app
}

#[test]
fn nine_speed_frames_and_stop() {
    let mut app = started();
    app.set_target_all(10.0, 3000);
    let mut schedule = Schedule::new();
    schedule.begin_tick(&mut app, 4000, 1000);
    let mut count = 0;
    for first in [true, false] {
        schedule.send_batch(&mut app, first, |frame| {
            let data = frame.data();
            let raw_v = u16::from(data[2]) * 16 + u16::from(data[3] >> 4);
            let raw_kd = u16::from(data[5]) * 16 + u16::from(data[6] >> 4);
            assert_eq!((data[3] & 15, data[4]), (0, 0));
            assert_eq!((data[6] & 15, data[7]), (8, 0));
            let info = app_model(count).info();
            let v = (f32::from(raw_v) / 4095.0 * 2.0 - 1.0) * info.default_v_max_rad_s;
            assert!((v - core::f32::consts::TAU / 6.0).abs() < 0.013);
            let kd = f32::from(raw_kd) * 5.0 / 4095.0;
            let limit = [8., 8., 8., 8., 8., 8., 3.5, 0.8, 0.8][count];
            assert!(kd > 0. && kd * (info.default_v_max_rad_s + 1.06) < limit);
            count += 1;
            true
        });
    }
    assert_eq!(count, 9);
    assert!(!schedule.pending());
    console::handle_line(
        &mut (&mut app, &mut super::sequence::Test::new()),
        "STOP",
        5000,
        &mut TextBuf::new(),
    );
    assert!(!app.running);
}

#[test]
fn overspeed_or_missing_feedback_stops_all() {
    let mut app = started();
    reply(&mut app, 6, 1, 0xff, 4000);
    assert_eq!(torque::guard(&mut app, 4000), Some((6, "overspeed")));
    assert!(!app.running);
    let mut app = started();
    assert!(torque::guard(&mut app, 13000).is_some());
    assert!(!app.running);
}

#[test]
fn sustained_batches_cover_all_ids_once_and_stop_discards_backlog() {
    let mut app = started();
    let mut schedule = Schedule::new();
    for tick in 4..1004 {
        let now = tick * 1000;
        for id in 1..=9 {
            reply(&mut app, id, 1, 0x80, now);
        }
        assert_eq!(torque::guard(&mut app, now), None);
        schedule.begin_tick(&mut app, now, 1000);
        let mut seen = [0; 9];
        for offset in super::schedule::BATCH_OFFSETS_US {
            schedule.send_batch(&mut app, offset == 0, |frame| {
                seen[usize::from(frame.id()) - 1] += 1;
                true
            });
        }
        assert_eq!(seen, [1; 9]);
    }
    schedule.begin_tick(&mut app, 1_004_000, 1000);
    schedule.send_batch(&mut app, true, |_| false);
    assert!(schedule.pending());
    app.stop(1_005_000);
    schedule.begin_tick(&mut app, 1_005_000, 1000);
    let mut disabled = 0;
    for offset in super::schedule::BATCH_OFFSETS_US {
        schedule.send_batch(&mut app, offset == 0, |frame| {
            if frame.data()[7] == 0xfd {
                disabled += 1;
            } else {
                assert_eq!(frame.data()[6] & 0xf, 8);
                assert_eq!(frame.data()[7], 0);
            }
            true
        });
    }
    assert_eq!(disabled, 9);
}

use super::sequence::{Phase, Test};

fn run_simulation(fail_speed: bool) {
    let mut app = App::new(0, Bus::Can2);
    torque::load_joints(&mut app, 0).unwrap();
    let mut test = Test::new();
    let mut sched = Schedule::new();
    console::handle_line(&mut (&mut app, &mut test), "START", 0, &mut TextBuf::new());
    let mut seen = [false; 9];
    let mut prev = [false; 9];
    for ms in 0..145_000u64 {
        let now = ms * 1000;
        if ms % 1000 == 0 {
            test.ping(now);
            app.touch_command(now);
        }
        for (i, &sent) in prev.iter().enumerate() {
            if !sent {
                continue;
            }
            let id = i as u8 + 1;
            let vmax = app_model(i).info().default_v_max_rad_s;
            let rpm = if fail_speed {
                0.
            } else {
                app.slot(i).unwrap().target_rpm
            };
            let v = ((rpm * core::f32::consts::TAU / 60. / vmax + 1.) * 2047.5 + 0.5) as u16;
            let state = if app.running { 0x10 } else { 0 };
            let data = [
                state | id,
                128,
                0,
                (v >> 4) as u8,
                (v << 4) as u8 | 8,
                0,
                24,
                24,
            ];
            let master = 0x10 + u16::from(id);
            assert!(app.receive(&Frame::from_array(master, data), now));
            test.received(master);
        }
        test.tick(&mut app, &mut sched, now, 1000);
        if test.phase == Phase::Idle {
            assert!(!app.running);
            let report = test.report.as_str().unwrap();
            if fail_speed {
                assert!(report.contains("speed_error id=1"), "{report}");
            } else {
                assert!(report.contains("stop=complete"), "{report}");
                assert!(seen.iter().all(|v| *v));
                assert!(report.contains("all_rates_ok=true"), "{report}");
            }
            return;
        }
        prev = [false; 9];
        for offset in super::schedule::BATCH_OFFSETS_US {
            sched.send_batch(&mut app, offset == 0, |f| {
                let i = usize::from(f.id()) - 1;
                assert!(!prev[i]);
                prev[i] = true;
                test.sent(f.id());
                if matches!(test.phase, Phase::Scan(_) | Phase::Load(_)) {
                    assert_eq!(&f.data()[4..], &[0, 0, 8, 0]);
                }
                true
            });
        }
        for (i, &sent) in prev.iter().enumerate() {
            match test.phase {
                Phase::Scan(n) => assert_eq!(sent, i + 1 == n),
                Phase::Load(n) => assert_eq!(sent, i < n),
                Phase::Run(n) => {
                    assert!(sent);
                    let rpm = app.slot(i).unwrap().target_rpm;
                    if i >= n {
                        assert_eq!(rpm, 0.);
                    } else if rpm == 10. {
                        seen[n - 1] = true;
                    }
                }
                _ => assert_eq!(app.slot(i).unwrap().target_rpm, 0.),
            }
        }
    }
    panic!("test did not stop");
}

#[test]
fn full_sequence_and_tracking_failure() {
    run_simulation(false);
    run_simulation(true);
}

#[test]
fn probe_loss_stop_and_heartbeat_cancel_before_enable() {
    for cause in 0..3 {
        let mut app = App::new(0, Bus::Can2);
        torque::load_joints(&mut app, 0).unwrap();
        let mut test = Test::new();
        assert!(test.start(&app, 0));
        assert!(!test.start(&app, 1));
        let mut sched = Schedule::new();
        test.tick(&mut app, &mut sched, 1, 1000);
        if cause == 0 {
            console::handle_line(&mut (&mut app, &mut test), "STOP", 2, &mut TextBuf::new());
        }
        test.tick(
            &mut app,
            &mut sched,
            if cause == 1 { 3_100_000 } else { 11_000 },
            1000,
        );
        assert_eq!(test.phase, Phase::Idle);
        assert!(!app.running);
        assert!(
            test.report
                .as_str()
                .unwrap()
                .contains(["operator", "heartbeat", "missing_reply"][cause])
        );
    }
}

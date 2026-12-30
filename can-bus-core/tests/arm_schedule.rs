#[path = "../../robot-arm-test-firmware/src/schedule.rs"]
mod schedule;

use can_bus_core::{App, Bus, ControlMode, Model, SlotConfig};
use can_frame::Frame;
use schedule::{BATCH_OFFSETS_US, JOINT_COUNT, Schedule};

fn arm() -> App<32> {
    let mut app = App::new(0, Bus::Can2);
    for id in 1..=JOINT_COUNT as u16 {
        let mut config = SlotConfig::new(Model::Dm6248P, ControlMode::Mit, id);
        config.master_id = id;
        config.mit_kp = 40.0;
        app.add_motor(config, 0).unwrap();
    }
    app
}

fn feedback(app: &mut App<32>, now_us: u64) {
    for id in 1..=JOINT_COUNT as u16 {
        app.receive(
            &Frame::from_array(id, [0x11, 0x7F, 0xFF, 0x80, 8, 0, 30, 30]),
            now_us,
        );
    }
}

fn running() -> App<32> {
    let mut app = arm();
    feedback(&mut app, 100_000);
    app.start(100_000).unwrap();
    for index in 0..JOINT_COUNT {
        assert!(app.set_position(index, 0.4, 100_000));
    }
    app
}

fn tick(schedule: &mut Schedule, app: &mut App<32>, now_us: u64, capacity: usize) -> Vec<Frame> {
    let mut frames = Vec::new();
    schedule.begin_tick(app, now_us, 1_000);
    for offset in BATCH_OFFSETS_US {
        if !schedule.pending() {
            break;
        }
        let mut attempts = 0;
        schedule.send_batch(app, offset == 0, |frame| {
            attempts += 1;
            assert!(attempts <= 8);
            if frames.len() == capacity {
                return false;
            }
            frames.push(*frame);
            true
        });
    }
    frames
}

fn special(frame: &Frame) -> Option<u8> {
    (frame.data()[..7] == [0xFF; 7]).then(|| frame.data()[7])
}

#[test]
fn all_joints_get_one_command_per_millisecond_with_an_eight_frame_queue() {
    let mut app = running();
    let mut schedule = Schedule::new();
    let mut commands = [0; JOINT_COUNT];
    let mut startup = [0; JOINT_COUNT];
    let mut queued = 0_usize;
    let mut last_us = 0;
    for ms in 0..1000 {
        let now = 100_000 + ms * 1_000;
        feedback(&mut app, now);
        schedule.begin_tick(&mut app, now, 1_000);
        let mut frames = Vec::new();
        for offset in BATCH_OFFSETS_US {
            if !schedule.pending() {
                break;
            }
            assert!(offset < 1_000);
            // One command leaves the eight-frame queue every 100 us, including reply time.
            queued = queued.saturating_sub(((now + offset - last_us) / 100) as usize);
            last_us = now + offset;
            schedule.send_batch(&mut app, offset == 0, |frame| {
                if queued == 8 {
                    return false;
                }
                queued += 1;
                frames.push(*frame);
                true
            });
        }
        assert!(!schedule.pending());
        let mut regular = 0;
        for frame in frames {
            let index = usize::from(frame.id() - 1);
            match special(&frame) {
                Some(tail) => {
                    assert_eq!(tail, if startup[index] % 2 == 0 { 0xFB } else { 0xFC });
                    startup[index] += 1;
                }
                None => {
                    regular += 1;
                    commands[index] += 1;
                }
            }
        }
        assert_eq!(regular, JOINT_COUNT);
        assert_eq!(commands, [ms + 1; JOINT_COUNT]);
    }
    assert_eq!(startup, [40; JOINT_COUNT]);
    assert_eq!(app.stats.total_tx_fail, 0);
    for index in 0..JOINT_COUNT {
        assert_eq!(app.slot(index).unwrap().stats.expected_window, 1_000);
    }
}

#[test]
fn stop_preempts_startup_and_retries_the_first_rejected_disable() {
    let mut app = running();
    let mut schedule = Schedule::new();
    tick(&mut schedule, &mut app, 100_000, 10);
    app.stop(101_000);
    let mut frames = tick(&mut schedule, &mut app, 101_000, 3);
    assert_eq!(frames.len(), 3);
    assert_eq!(app.stats.total_tx_fail, 3);
    for ms in 102..106 {
        frames.extend(tick(&mut schedule, &mut app, ms * 1_000, 8));
    }
    assert_eq!(frames.len(), 18);
    for (index, frame) in frames.iter().enumerate() {
        assert_eq!(usize::from(frame.id()), index % JOINT_COUNT + 1);
        assert_eq!(special(frame), (index < JOINT_COUNT).then_some(0xFD));
    }
}

#[test]
fn a_partly_full_queue_does_not_starve_the_last_joint() {
    let mut app = running();
    let mut schedule = Schedule::new();
    let mut commands = [0; JOINT_COUNT];
    for ms in 100..130 {
        let frames = tick(&mut schedule, &mut app, ms * 1_000, 3);
        for frame in frames {
            if special(&frame).is_none() {
                commands[usize::from(frame.id() - 1)] += 1;
            }
        }
    }
    assert_eq!(commands, [8; JOINT_COUNT]);
    assert!(app.stats.total_tx_fail > 0);
}

#[test]
fn idle_probes_reach_all_joints_and_timeout_preempts_startup() {
    let mut app = arm();
    let mut schedule = Schedule::new();
    let frames = tick(&mut schedule, &mut app, 20_000, 9);
    assert_eq!(
        frames.iter().map(Frame::id).collect::<Vec<_>>(),
        (1..=9).collect::<Vec<_>>()
    );

    let mut app = running();
    tick(&mut schedule, &mut app, 200_000, 8);
    let frames = tick(&mut schedule, &mut app, 201_000, 8);
    assert!(!app.running);
    assert_eq!(frames.len(), 8);
    assert!(frames.iter().all(|frame| special(frame) == Some(0xFD)));
}

#[test]
fn probe_selection_replaces_pending_queries_and_only_sends_zero_gain() {
    let mut app = arm();
    let mut schedule = Schedule::new();
    schedule.probe(&app, 1, 9);
    schedule.send_batch(&mut app, true, |_| false);
    schedule.probe(&app, 7, 7);
    let mut ids = Vec::new();
    schedule.send_batch(&mut app, true, |frame| {
        ids.push(frame.id());
        assert_eq!(&frame.data()[4..], &[0, 0, 8, 0]);
        true
    });
    assert_eq!(ids, [7]);
    assert!(!schedule.pending());
}

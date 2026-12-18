use crate::app::GuiApp;
use crate::model::{MotorSample, Sample};
use can_bus_core::Bus;
use std::time::{Duration, Instant};

impl GuiApp {
    pub(super) fn simulate(&mut self) {
        if !self.sim || self.sim_last.elapsed() < Duration::from_millis(10) {
            return;
        }
        self.sim_last = Instant::now();
        self.sim_seq += 1;
        let t = self.sim_started.elapsed().as_secs_f32();
        let buses: Vec<Bus> = self.enabled.iter().collect();
        for (bus_index, bus) in buses.into_iter().enumerate() {
            let sample = self.sim_sample(bus, t, bus_index);
            self.on_sample(sample);
        }
    }

    fn sim_sample(&self, bus: Bus, t: f32, bus_index: usize) -> Sample {
        let mut motors = Vec::new();
        for (index, _) in self.state(bus).motors.iter().enumerate() {
            let phase = index as f32 * 0.9 + bus_index as f32 * 0.3;
            let sign = if index.is_multiple_of(2) { 1.0 } else { -0.7 };
            let target = 260.0 * sign * (0.35 * t + phase).sin();
            let actual = target + 18.0 * (2.1 * t + phase).sin();
            motors.push(MotorSample {
                target,
                actual,
                current: actual / 600.0,
                torque: actual / 900.0,
                temp: 34 + index as i16,
                age: (t as u16) % 4,
                loss: 0,
                accuracy: 997,
                mae: 1.4,
                state: 1,
            });
        }
        let count = motors.len();
        Sample {
            bus,
            seq: self.sim_seq,
            t_ms: (t * 1000.0) as u64,
            config_version: 2,
            count,
            running: true,
            load: 380 + bus_index as u16 * 40,
            attempt: 520,
            tx_ok: self.sim_seq as u32,
            tx_fail: 0,
            rx: count as u32 * 10,
            budget: 64,
            dt_max_us: 980,
            work_max_us: 190,
            overruns: 0,
            total_loss: 1,
            telemetry_drop: 0,
            total_lost: 4,
            total_expected: count as u64 * 1_000,
            tec: 0,
            rec: 0,
            lec: 0,
            bus_off: false,
            error_passive: false,
            error_warning: false,
            motors,
        }
    }
}

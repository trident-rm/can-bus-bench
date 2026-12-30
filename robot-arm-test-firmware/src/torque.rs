//! Joint limits are output Nm, independent of the DAMIAO wire scaling.
use can_bus_core::{App, ConfigError, ControlMode, Model, SlotConfig};

const JOINTS: [(Model, f32, f32); 9] = [
    (Model::Dm6248P, 8.0, 0.9),
    (Model::Dm6248P, 8.0, 0.9),
    (Model::Dm6248P, 8.0, 0.9),
    (Model::Dm4340, 8.0, 0.65),
    (Model::Dm4340, 8.0, 0.65),
    (Model::Dm4340, 8.0, 0.65),
    (Model::Dm4310P, 3.5, 0.1),
    (Model::Dm3507, 0.8, 0.014),
    (Model::Dm3507, 0.8, 0.014),
];

pub fn load_joints(app: &mut App<32>, now_us: u64) -> Result<(), ConfigError> {
    app.set_loop(false, 0.0);
    for (i, (model, limit, kd)) in JOINTS.into_iter().enumerate() {
        let mut config = SlotConfig::new(model, ControlMode::Mit, i as u16 + 1);
        config.master_id = config.can_id + 0x10;
        config.limit = limit;
        config.mit_kp = 0.0;
        // Bound the nominal damping term even at the opposite full-scale speed.
        config.mit_kd = kd;
        app.add_motor(config, now_us)?;
        app.set_open(i, 0.0);
    }
    Ok(())
}

/// Called after RX and before building any new command batch.
pub fn guard(app: &mut App<32>, now_us: u64) -> Option<(u16, &'static str)> {
    if !app.running {
        return None;
    }
    let reason = match app.bench_ready(now_us) {
        Err(error) => (error.id, error.reason),
        Ok(ready) => {
            for i in 0..app.count() {
                let slot = app.slot(i).expect("configured joint");
                let limit = 0.8 * slot.config.model.info().default_v_max_rad_s;
                if slot.feedback(now_us).is_some_and(|f| {
                    !f.velocity_rad_s.is_finite() || f.velocity_rad_s.abs() >= limit
                }) {
                    app.stop(now_us);
                    return Some((i as u16 + 1, "overspeed"));
                }
                if ready && slot.age_ms(now_us) >= 10 {
                    app.stop(now_us);
                    return Some((i as u16 + 1, "stale feedback"));
                }
            }
            if ready {
                app.release_bench(now_us);
            }
            return None;
        }
    };
    app.stop(now_us);
    Some(reason)
}

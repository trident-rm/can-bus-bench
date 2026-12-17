use crate::model::{MotorEntry, bus_prefix};
use can_bus_core::{Bus, BusMask};
use std::collections::VecDeque;
use std::time::{Duration, Instant};

const REPLY_TIMEOUT: Duration = Duration::from_secs(2);
const FEEDBACK_TIMEOUT: Duration = Duration::from_secs(5);
const CHECK_PERIOD: Duration = Duration::from_millis(100);

enum Reply {
    Clear(Bus),
    Add(Bus, usize, &'static str),
    End(Bus),
}

enum Phase {
    Upload,
    Runtime,
    Feedback,
    Checking(u32, Instant),
    Ready,
}

pub enum Action {
    Send(String),
    Runtime(Vec<String>),
    Complete,
    Start,
}

pub struct Config {
    pub enabled: BusMask,
    unready_bus: Option<Bus>,
    pub versions: [u32; 3],
    pub start: bool,
    pub runtime: VecDeque<String>,
    counts: [usize; 3],
    commands: VecDeque<(String, Reply)>,
    phase: Phase,
    deadline: Instant,
    waiting: bool,
    next_check: Instant,
}

impl Config {
    pub fn new(enabled: BusMask, start: bool, now: Instant) -> Self {
        Self {
            enabled,
            unready_bus: None,
            versions: [0; 3],
            start,
            runtime: VecDeque::new(),
            counts: [0; 3],
            commands: VecDeque::new(),
            phase: Phase::Runtime,
            deadline: now + REPLY_TIMEOUT,
            waiting: false,
            next_check: now,
        }
    }

    pub fn add_bus(&mut self, bus: Bus, motors: &[MotorEntry], confirmed: Option<u32>) {
        self.counts[bus.index()] = motors.len();
        if let Some(version) = confirmed {
            self.versions[bus.index()] = version;
            return;
        }
        self.phase = Phase::Upload;
        let prefix = bus_prefix(bus);
        self.commands
            .push_back((format!("{prefix}CFG CLEAR"), Reply::Clear(bus)));
        for (slot, motor) in motors.iter().enumerate() {
            self.commands.push_back((
                motor.wire_line(bus),
                Reply::Add(bus, slot, motor.model.info().key),
            ));
        }
        self.commands
            .push_back((format!("{prefix}CFG END"), Reply::End(bus)));
    }

    pub fn diagnostic_bus(&self) -> Option<Bus> {
        match self.commands.front() {
            Some((_, Reply::Clear(bus) | Reply::Add(bus, ..) | Reply::End(bus))) => Some(*bus),
            None => self.unready_bus,
        }
    }

    pub fn label(&self) -> &'static str {
        match self.phase {
            Phase::Upload if self.start => "Configuring before START…",
            Phase::Upload => "Waiting for configuration replies…",
            Phase::Runtime => "Applying runtime settings…",
            Phase::Feedback | Phase::Checking(..) => "Waiting for motor feedback…",
            Phase::Ready => "Feedback confirmed",
        }
    }

    fn check_deadline(&self, now: Instant) -> Result<(), &'static str> {
        if now < self.deadline {
            Ok(())
        } else if matches!(self.phase, Phase::Upload | Phase::Runtime) {
            Err("configuration reply timed out")
        } else {
            Err("motor feedback check timed out")
        }
    }

    pub fn advance(
        &mut self,
        now: Instant,
        request: &mut u32,
    ) -> Result<Option<Action>, &'static str> {
        self.check_deadline(now)?;
        match self.phase {
            Phase::Upload if !self.waiting => {
                self.waiting = true;
                self.deadline = now + REPLY_TIMEOUT;
                Ok(Some(Action::Send(self.commands[0].0.clone())))
            }
            Phase::Runtime => {
                self.unready_bus = None;
                let count = self.runtime.len().min(8);
                let lines = self.runtime.drain(..count).collect();
                if self.runtime.is_empty() {
                    self.phase = Phase::Feedback;
                    self.deadline = now + FEEDBACK_TIMEOUT;
                } else {
                    self.deadline = now + REPLY_TIMEOUT;
                }
                Ok(Some(Action::Runtime(lines)))
            }
            Phase::Feedback if !self.start => Ok(Some(Action::Complete)),
            Phase::Feedback if now >= self.next_check => {
                *request = request.wrapping_add(1);
                self.phase = Phase::Checking(*request, now);
                self.next_check = now + CHECK_PERIOD;
                Ok(Some(Action::Send(format!("CHECK {request}"))))
            }
            Phase::Ready => Ok(Some(Action::Start)),
            _ => Ok(None),
        }
    }

    pub fn reply(&mut self, line: &str, now: Instant) -> Result<(), &'static str> {
        self.check_deadline(now)?;
        if line.starts_with('#') {
            if line.starts_with("# ready:") || line == "# stopped" {
                return Ok(());
            }
            if line.starts_with("# unknown command") && matches!(self.phase, Phase::Checking(..)) {
                return Err("CHECK unsupported; update the bench firmware");
            }
            return Err("firmware rejected a command");
        }
        if let Some(rest) = line.strip_prefix("$R,check,") {
            let Phase::Checking(id, sent) = self.phase else {
                return Ok(());
            };
            let mut fields = rest.split(',');
            if fields.next().and_then(|v| v.parse::<u32>().ok()) != Some(id) {
                return Ok(());
            }
            if fields.next().and_then(|v| v.parse::<u8>().ok()) != Some(self.enabled.bits()) {
                return Err("enabled buses changed");
            }
            let mut ready = true;
            self.unready_bus = None;
            for bus in self.enabled.iter() {
                if fields.next().and_then(|v| v.parse().ok()) != Some(self.versions[bus.index()]) {
                    self.unready_bus = Some(bus);
                    return Err("configuration version changed before START");
                }
                if fields.next().and_then(|v| v.parse().ok()) != Some(self.counts[bus.index()]) {
                    self.unready_bus = Some(bus);
                    return Err("motor count changed before START");
                }
                match fields.next() {
                    Some("1") => {}
                    Some("0") => {
                        ready = false;
                        self.unready_bus.get_or_insert(bus);
                    }
                    _ => return Err("invalid feedback check"),
                }
            }
            if fields.next().is_some() {
                return Err("invalid feedback check");
            }
            let fresh =
                now.duration_since(sent) < Duration::from_millis(can_bus_core::app::START_FRESH_MS);
            self.phase = if ready && fresh {
                Phase::Ready
            } else {
                Phase::Feedback
            };
            return Ok(());
        }
        if !line.starts_with("$R,cfg,") && !line.starts_with("$R,add,") {
            return Ok(());
        }
        if !self.waiting {
            return Err("unexpected configuration reply");
        }
        let mut fields = line.split(',').skip(1);
        let kind = fields.next();
        let bus = fields
            .next()
            .and_then(Bus::from_token)
            .ok_or("invalid configuration bus")?;
        let value = fields
            .next()
            .and_then(|v| v.parse::<u32>().ok())
            .ok_or("invalid configuration reply")?;
        let extra = fields.next();
        if self.diagnostic_bus() != Some(bus) {
            return Err("unexpected configuration bus");
        }
        let version = &mut self.versions[bus.index()];
        match self.commands[0].1 {
            Reply::Clear(_) if kind == Some("cfg") && extra.is_none() => *version = value,
            Reply::Add(_, slot, key) if kind == Some("add") => {
                if value as usize != slot {
                    return Err("configuration slot mismatch");
                }
                if extra != Some(key) {
                    return Err("motor model mismatch");
                }
                *version = version.wrapping_add(1);
            }
            Reply::End(_) if kind == Some("cfg") => {
                if value != *version {
                    return Err("configuration version mismatch");
                }
                if extra.and_then(|v| v.parse().ok()) != Some(self.counts[bus.index()]) {
                    return Err("configured motor count mismatch");
                }
            }
            _ => return Err("unexpected configuration reply"),
        }
        if fields.next().is_some() {
            return Err("unexpected configuration fields");
        }
        self.commands.pop_front();
        self.waiting = false;
        if self.commands.is_empty() {
            self.phase = Phase::Runtime;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use can_bus_core::Model;

    fn motor() -> MotorEntry {
        MotorEntry::new(Model::Gm6020, 1)
    }

    fn send(config: &mut Config, now: Instant, id: &mut u32) -> String {
        let Some(Action::Send(line)) = config.advance(now, id).unwrap() else {
            panic!("expected a command");
        };
        line
    }

    fn upload(now: Instant) -> Config {
        let mut config = Config::new(BusMask::only(Bus::Can1), true, now);
        config.add_bus(Bus::Can1, &[motor()], None);
        let mut id = 0;
        assert_eq!(send(&mut config, now, &mut id), "CFG CLEAR");
        assert!(config.advance(now, &mut id).unwrap().is_none());
        config.reply("$R,cfg,1,41", now).unwrap();
        assert_eq!(
            send(&mut config, now, &mut id),
            motor().wire_line(Bus::Can1)
        );
        config
            .reply(&format!("$R,add,1,0,{}", motor().model.info().key), now)
            .unwrap();
        assert_eq!(send(&mut config, now, &mut id), "CFG END");
        config
    }

    #[test]
    fn start_waits_for_a_matching_check_on_every_enabled_bus() {
        let now = Instant::now();
        let mut config = Config::new(BusMask::ALL, true, now);
        config.add_bus(Bus::Can1, &[motor()], Some(42));
        config.add_bus(Bus::Can2, &[MotorEntry::new(Model::Dm6248P, 2)], Some(8));
        config.add_bus(Bus::Can3, &[], Some(1));
        let mut id = 0;
        assert!(matches!(
            config.advance(now, &mut id),
            Ok(Some(Action::Runtime(_)))
        ));
        assert_eq!(send(&mut config, now, &mut id), "CHECK 1");
        config
            .reply("$R,check,1,7,42,1,1,8,1,0,1,0,1", now)
            .unwrap();
        assert!(config.advance(now, &mut id).unwrap().is_none());
        let now = now + CHECK_PERIOD;
        assert_eq!(send(&mut config, now, &mut id), "CHECK 2");
        config
            .reply("$R,check,1,7,42,1,1,8,1,1,1,0,1", now)
            .unwrap();
        assert!(config.advance(now, &mut id).unwrap().is_none());
        config
            .reply("$R,check,2,7,42,1,1,8,1,1,1,0,1", now)
            .unwrap();
        assert!(matches!(
            config.advance(now, &mut id),
            Ok(Some(Action::Start))
        ));
    }

    #[test]
    fn apply_alone_never_requests_start() {
        let now = Instant::now();
        let mut config = upload(now);
        config.start = false;
        config.reply("$R,cfg,1,42,1", now).unwrap();
        assert_eq!(config.versions[0], 42);
        let mut id = 0;
        assert!(matches!(
            config.advance(now, &mut id),
            Ok(Some(Action::Runtime(_)))
        ));
        assert!(matches!(
            config.advance(now, &mut id),
            Ok(Some(Action::Complete))
        ));
    }

    #[test]
    fn reject_bad_replies_and_late_confirmations() {
        let now = Instant::now();
        for line in [
            "$R,cfg,1,41,1",
            "$R,cfg,1,42,0",
            "$R,cfg,2,42,1",
            "$R,cfg,1,bad,1",
            "# invalid motor",
        ] {
            assert!(upload(now).reply(line, now).is_err(), "{line}");
        }
        let mut config = upload(now);
        assert!(config.advance(now + REPLY_TIMEOUT, &mut 0).is_err());
        assert!(config.reply("$R,cfg,1,42,1", now + REPLY_TIMEOUT).is_err());
    }

    #[test]
    fn feedback_timeout_and_configuration_drift_block_start() {
        let now = Instant::now();
        for line in [
            "$R,check,1,1,43,1,1",
            "$R,check,1,1,42,0,1",
            "$R,check,1,3,42,1,1",
            "# unknown command; send HELP",
        ] {
            let mut config = upload(now);
            config.reply("$R,cfg,1,42,1", now).unwrap();
            let mut id = 0;
            config.advance(now, &mut id).unwrap();
            assert_eq!(send(&mut config, now, &mut id), "CHECK 1");
            assert!(config.reply(line, now).is_err(), "{line}");
            assert!(config.advance(now + FEEDBACK_TIMEOUT, &mut id).is_err());
        }
    }
}

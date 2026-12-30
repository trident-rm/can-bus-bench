use can_bus_core::app::FrameBuffer;
use can_bus_core::{App, FrameQueue};
use can_frame::Frame;

pub const JOINT_COUNT: usize = 9;
const TX_CAPACITY: usize = 8;
const FIRST_BATCH: usize = JOINT_COUNT.div_ceil(2);
const _: () = assert!(FIRST_BATCH < TX_CAPACITY);
pub const BATCH_OFFSETS_US: [u64; 3] = [0, 400, 700];

pub struct Schedule {
    queue: FrameQueue,
    special: FrameBuffer<{ JOINT_COUNT * 2 }>,
    special_index: usize,
    commands: FrameBuffer<JOINT_COUNT>,
    next: usize,
    remaining: usize,
    running: bool,
    probing: bool,
    special_budget: usize,
}

impl Schedule {
    pub fn new() -> Self {
        Self {
            queue: FrameQueue::new(),
            special: FrameBuffer::new(),
            special_index: 0,
            commands: FrameBuffer::new(),
            next: 0,
            remaining: 0,
            running: false,
            probing: false,
            special_budget: 0,
        }
    }

    /// Disabled motors only. IDs are one-based and contiguous on this bench.
    pub fn probe(&mut self, app: &App<32>, first: usize, last: usize) {
        self.special.clear();
        self.special_index = 0;
        self.special_budget = 0;
        self.running = false;
        self.probing = true;
        app.idle_mit_queries(&mut self.queue);
        self.commands.clear();
        for frame in self.queue.as_slice() {
            if (first..=last).contains(&usize::from(frame.id())) {
                self.commands.push(*frame);
            }
        }
        self.remaining = self.commands.as_slice().len();
        self.next = 0;
    }

    pub fn begin_tick(&mut self, app: &mut App<32>, now_us: u64, dt_us: u32) {
        // Discard any unsent probes, including on a preflight STOP.
        if self.probing {
            self.probing = false;
            self.remaining = 0;
        }
        let split = app.step_split(now_us, dt_us, &mut self.queue);
        if self.running != app.running {
            self.running = app.running;
            self.special.clear();
            self.special_index = 0;
            self.remaining = 0;
            self.next = 0;
        }

        let (special, commands) = self.queue.as_slice().split_at(split);
        if !special.is_empty() && self.special_index == self.special.as_slice().len() {
            self.special.clear();
            self.special_index = 0;
            for frame in special {
                self.special.push(*frame);
            }
        }
        if !commands.is_empty() {
            // Replace stale setpoints but resume at the first joint the queue missed.
            self.commands.clear();
            for frame in commands {
                self.commands.push(*frame);
            }
            // A gate tick can have eight commands and one enable instead of nine.
            // A previous full queue may have left the cursor on slot eight.
            self.next %= commands.len();
            self.remaining = commands.len();
        }
        self.special_budget = if self.running { 1 } else { JOINT_COUNT };
    }

    pub fn pending(&self) -> bool {
        self.remaining != 0
            || (self.special_budget != 0 && self.special_index < self.special.as_slice().len())
    }

    pub fn send_batch(
        &mut self,
        app: &mut App<32>,
        first: bool,
        mut send: impl FnMut(&Frame) -> bool,
    ) {
        let mut sent = 0;
        while sent < TX_CAPACITY
            && self.special_budget != 0
            && self.special_index < self.special.as_slice().len()
        {
            let accepted = send(&self.special.as_slice()[self.special_index]);
            app.note_tx(accepted);
            if !accepted {
                return;
            }
            self.special_index += 1;
            self.special_budget -= 1;
            sent += 1;
        }

        let limit = if first { FIRST_BATCH } else { TX_CAPACITY };
        let count = self.remaining.min(limit).min(TX_CAPACITY - sent);
        for _ in 0..count {
            let accepted = send(&self.commands.as_slice()[self.next]);
            app.note_tx(accepted);
            if !accepted {
                break;
            }
            self.next = (self.next + 1) % self.commands.as_slice().len();
            self.remaining -= 1;
        }
    }
}

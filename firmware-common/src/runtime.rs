use embassy_time::{Duration, Instant, Ticker};

pub fn init_board(name: &'static str) -> dm_mc02::Board {
    let channels = rtt_target::rtt_init! {
        up: {
            0: { size: 1024, name: "defmt" }
        }
    };
    rtt_target::set_defmt_channel(channels.up.0);
    defmt::info!("{} starting", name);
    let board = dm_mc02::init();
    defmt::info!("last reset: {}", defmt::Debug2Format(&board.reset_cause));
    dm_mc02::log_last_fault();

    board
}

pub struct ControlLoop {
    ticker: Ticker,
    last_tick: Instant,
}

impl ControlLoop {
    pub fn new(hz: u64) -> Self {
        Self {
            ticker: Ticker::every(Duration::from_hz(hz)),
            last_tick: Instant::now(),
        }
    }

    pub async fn tick(&mut self) -> (Instant, u32) {
        self.ticker.next().await;
        let start = Instant::now();
        let dt_us = start
            .saturating_duration_since(self.last_tick)
            .as_micros()
            .min(u64::from(u32::MAX)) as u32;
        self.last_tick = start;
        (start, dt_us)
    }
}

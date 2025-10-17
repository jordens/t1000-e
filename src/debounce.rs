use embassy_nrf::gpio::Input;
use embassy_time::{Duration, Instant, Timer, with_deadline};

/// Debounced and deglitched input
///
/// Suppresses multiple triggers due to bouncing within duration
/// Suppresses false triggers due to pulses that don't meet minimum duration
/// Design note: wait_for_*edge are no good due to race conditions
pub struct Debounce<'a> {
    input: Input<'a>,
    debounce: Duration,
}

impl<'a> Debounce<'a> {
    pub fn new(input: Input<'a>, debounce: Duration) -> Self {
        Self { input, debounce }
    }
}

impl<'a> Debounce<'a> {
    pub async fn wait_for_high(&mut self) {
        loop {
            self.input.wait_for_high().await;
            Timer::after(self.debounce).await;
            if self.input.is_high() {
                return;
            }
        }
    }

    pub async fn wait_for_low(&mut self) {
        loop {
            self.input.wait_for_low().await;
            Timer::after(self.debounce).await;
            if self.input.is_low() {
                return;
            }
        }
    }

    pub async fn start(&mut self) {
        self.wait_for_low().await;
        self.wait_for_high().await;
    }

    pub async fn high(&mut self, timeout: Duration) -> Option<Duration> {
        let start = Instant::now();
        with_deadline(start + timeout, self.wait_for_low())
            .await
            .map(|_| start.elapsed())
            .ok()
    }

    pub async fn low(&mut self, timeout: Duration) -> Option<Duration> {
        let start = Instant::now();
        with_deadline(start + timeout, self.wait_for_high())
            .await
            .map(|_| start.elapsed())
            .ok()
    }
}

#[derive(defmt::Format)]
pub enum Press {
    Short(usize),
    Long,
    VeryLong,
}

pub struct Classify<'a> {
    input: Debounce<'a>,
    long: Duration,
    very_long: Duration,
}

impl<'a> Classify<'a> {
    pub fn new(input: Debounce<'a>, long: Duration, very_long: Duration) -> Self {
        Self {
            input,
            long,
            very_long,
        }
    }

    pub async fn next(&mut self) -> Press {
        self.input.start().await;
        let mut short = 0;
        loop {
            if let Some(h) = self.input.high(self.very_long).await {
                if h < self.long {
                    short += 1;
                } else {
                    break Press::Long;
                }
            } else {
                break Press::VeryLong;
            }
            if let Some(_l) = self.input.low(self.long).await {
                continue;
            } else {
                break Press::Short(short);
            }
        }
    }
}

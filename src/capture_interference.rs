//! Counters for time the MCU spent on work that can disturb a gain-floor capture.

use core::sync::atomic::{AtomicU32, Ordering};

/// Point-in-time copy of the interference counters.
///
/// All fields are free-running and wrap; compare two snapshots with [`Self::delta_since`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, defmt::Format)]
pub struct InterferenceSnapshot {
    /// Analog ticks completed; only ticks that read a channel are counted.
    pub analog_spans: u32,
    /// Microseconds spent in sampled analog ticks, excluding USB time that preempted them.
    pub analog_busy_us: u32,
    /// USB spans completed; a span is one synchronous stretch of a pump drain quantum that moved
    /// data.
    pub usb_spans: u32,
    /// Microseconds summed over USB spans.
    pub usb_busy_us: u32,
}

impl InterferenceSnapshot {
    /// Returns the activity between `earlier` and `self`, field by field with wrapping
    /// subtraction.
    #[must_use]
    pub fn delta_since(self, earlier: Self) -> Self {
        Self {
            analog_spans: self.analog_spans.wrapping_sub(earlier.analog_spans),
            analog_busy_us: self.analog_busy_us.wrapping_sub(earlier.analog_busy_us),
            usb_spans: self.usb_spans.wrapping_sub(earlier.usb_spans),
            usb_busy_us: self.usb_busy_us.wrapping_sub(earlier.usb_busy_us),
        }
    }
}

/// An analog tick in progress, returned by [`InterferenceCounters::begin_analog_span`].
#[must_use]
pub struct AnalogSpan {
    start_us: u64,
    usb_busy_at_start_us: u32,
}

/// Lock-free counters shared between the USB pump and the analog tick.
///
/// Deltas are exact only when snapshots are taken from the lowest-priority task and every
/// accounted span is synchronous (no `.await` inside).
pub struct InterferenceCounters {
    analog_spans: AtomicU32,
    analog_busy_us: AtomicU32,
    usb_spans: AtomicU32,
    usb_busy_us: AtomicU32,
    analog_defer_deadline_us: AtomicU32,
}

/// Longest deferral window accepted; a deadline further ahead is wrap or garbage and is ignored.
const MAX_DEFER_AHEAD_US: u32 = 10_000;

impl InterferenceCounters {
    /// Creates zeroed counters; `const` so the counters can live in a `static`.
    pub const fn new() -> Self {
        Self {
            analog_spans: AtomicU32::new(0),
            analog_busy_us: AtomicU32::new(0),
            usb_spans: AtomicU32::new(0),
            usb_busy_us: AtomicU32::new(0),
            analog_defer_deadline_us: AtomicU32::new(0),
        }
    }

    /// Defers analog sampling until `deadline_us` (monotonic microseconds), so a capture's
    /// timed slots are not overrun by blocking ADC reads; the deadline expires on its own if
    /// the capture is dropped before it can clear it.
    pub fn defer_analog_until(&self, deadline_us: u64) {
        // Zero means "never armed", so a deadline that truncates to zero is nudged to one.
        let low = (deadline_us as u32).max(1);
        self.analog_defer_deadline_us.store(low, Ordering::Relaxed);
    }

    /// True while `now_us` is before an armed deadline at most 10 ms ahead; anything else is a
    /// stale or garbage deadline and must not suppress thermistor sampling.
    pub fn analog_deferred(&self, now_us: u64) -> bool {
        let deadline = self.analog_defer_deadline_us.load(Ordering::Relaxed);
        if deadline == 0 {
            return false;
        }
        let remaining = deadline.wrapping_sub(now_us as u32);
        remaining != 0 && remaining <= MAX_DEFER_AHEAD_US
    }

    /// Reads all counters. The USB pair is retried until no USB span lands between its reads;
    /// the analog fields change only at the lowest priority and need no retry.
    pub fn snapshot(&self) -> InterferenceSnapshot {
        loop {
            let usb_spans = self.usb_spans.load(Ordering::Relaxed);
            let usb_busy_us = self.usb_busy_us.load(Ordering::Relaxed);
            if usb_spans == self.usb_spans.load(Ordering::Relaxed) {
                return InterferenceSnapshot {
                    analog_spans: self.analog_spans.load(Ordering::Relaxed),
                    analog_busy_us: self.analog_busy_us.load(Ordering::Relaxed),
                    usb_spans,
                    usb_busy_us,
                };
            }
        }
    }

    /// Reads `now_us` and the USB total such that no USB span was recorded in between.
    fn clock_with_usb_busy(&self, now_us: &impl Fn() -> u64) -> (u64, u32) {
        loop {
            let before = self.usb_busy_us.load(Ordering::Relaxed);
            let now = now_us();
            if before == self.usb_busy_us.load(Ordering::Relaxed) {
                return (now, before);
            }
        }
    }

    /// Records one USB pump span from `start_us` to `end_us` (monotonic microseconds).
    pub fn record_usb_span(&self, start_us: u64, end_us: u64) {
        self.usb_spans.fetch_add(1, Ordering::Relaxed);
        self.usb_busy_us
            .fetch_add(duration_us(start_us, end_us), Ordering::Relaxed);
    }

    /// Marks the start of an analog tick. The clock is read through the USB-total retry so the
    /// total and the timestamp agree.
    pub fn begin_analog_span(&self, now_us: impl Fn() -> u64) -> AnalogSpan {
        let (start_us, usb_busy_at_start_us) = self.clock_with_usb_busy(&now_us);
        AnalogSpan {
            start_us,
            usb_busy_at_start_us,
        }
    }

    /// Ends an analog tick. Only `sampled` ticks are counted. USB time recorded since
    /// [`Self::begin_analog_span`] is subtracted, because the USB pump preempts the tick.
    #[expect(clippy::needless_pass_by_value, reason = "consuming the span ends it")]
    pub fn finish_analog_span(&self, span: AnalogSpan, now_us: impl Fn() -> u64, sampled: bool) {
        if !sampled {
            return;
        }
        let (end_us, usb_busy_now_us) = self.clock_with_usb_busy(&now_us);
        let usb_during = usb_busy_now_us.wrapping_sub(span.usb_busy_at_start_us);
        let busy = duration_us(span.start_us, end_us).saturating_sub(usb_during);
        self.analog_spans.fetch_add(1, Ordering::Relaxed);
        self.analog_busy_us.fetch_add(busy, Ordering::Relaxed);
    }
}

impl Default for InterferenceCounters {
    fn default() -> Self {
        Self::new()
    }
}

/// Process-wide counters: the USB pump and the boards' analog task feed them, and the
/// gain-floor capture reads them.
pub static CAPTURE_INTERFERENCE: InterferenceCounters = InterferenceCounters::new();

fn duration_us(start_us: u64, end_us: u64) -> u32 {
    u32::try_from(end_us.saturating_sub(start_us)).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analog_is_deferred_before_the_deadline_and_not_at_or_after_it() {
        let counters = InterferenceCounters::new();
        counters.defer_analog_until(6_000);
        assert!(counters.analog_deferred(1_000));
        assert!(counters.analog_deferred(5_999));
        assert!(!counters.analog_deferred(6_000));
        assert!(!counters.analog_deferred(6_001));
    }

    #[test]
    fn analog_is_not_deferred_when_never_armed() {
        let counters = InterferenceCounters::new();
        assert!(!counters.analog_deferred(0));
        assert!(!counters.analog_deferred(123_456));
    }

    #[test]
    fn analog_deferral_is_correct_across_the_u32_wrap() {
        let counters = InterferenceCounters::new();
        let start = u64::from(u32::MAX) - 2_000;
        counters.defer_analog_until(start + 6_000);
        assert!(counters.analog_deferred(start));
        assert!(counters.analog_deferred(u64::from(u32::MAX) + 1_000));
        assert!(!counters.analog_deferred(start + 6_000));
        assert!(!counters.analog_deferred(start + 7_000));
    }

    #[test]
    fn stale_deadline_after_a_long_time_is_not_deferred() {
        let counters = InterferenceCounters::new();
        counters.defer_analog_until(6_000);
        assert!(!counters.analog_deferred(6_000 + 3_000_000_000));
        assert!(!counters.analog_deferred(6_000 + 1_000_000));
    }

    #[test]
    fn usb_span_adds_one_span_and_its_duration() {
        let counters = InterferenceCounters::new();
        counters.record_usb_span(100, 145);
        let snap = counters.snapshot();
        assert_eq!(snap.usb_spans, 1);
        assert_eq!(snap.usb_busy_us, 45);
    }

    #[test]
    fn analog_span_excludes_usb_time_that_preempted_it() {
        let counters = InterferenceCounters::new();
        let span = counters.begin_analog_span(|| 0);
        counters.record_usb_span(10, 40);
        counters.finish_analog_span(span, || 100, true);
        let snap = counters.snapshot();
        assert_eq!(snap.analog_spans, 1);
        assert_eq!(snap.analog_busy_us, 70);
        assert_eq!(snap.usb_busy_us, 30);
    }

    #[test]
    fn unsampled_analog_tick_is_not_counted() {
        let counters = InterferenceCounters::new();
        let span = counters.begin_analog_span(|| 0);
        counters.finish_analog_span(span, || 50, false);
        let snap = counters.snapshot();
        assert_eq!(snap.analog_spans, 0);
        assert_eq!(snap.analog_busy_us, 0);
    }

    #[test]
    fn snapshot_delta_counts_only_spans_inside_the_window() {
        let counters = InterferenceCounters::new();
        counters.record_usb_span(0, 10);
        let first = counters.snapshot();
        counters.record_usb_span(20, 25);
        let span = counters.begin_analog_span(|| 30);
        counters.finish_analog_span(span, || 38, true);
        let second = counters.snapshot();
        counters.record_usb_span(50, 90);
        let delta = second.delta_since(first);
        assert_eq!(
            delta,
            InterferenceSnapshot {
                analog_spans: 1,
                analog_busy_us: 8,
                usb_spans: 1,
                usb_busy_us: 5,
            }
        );
    }

    #[test]
    fn usb_span_recorded_while_reading_the_clock_is_not_booked_as_analog_time() {
        let counters = InterferenceCounters::new();
        let span = counters.begin_analog_span(|| 0);
        let preempted = core::cell::Cell::new(false);
        counters.finish_analog_span(
            span,
            || {
                if !preempted.replace(true) {
                    counters.record_usb_span(10, 40);
                    return 50;
                }
                100
            },
            true,
        );
        let snap = counters.snapshot();
        assert_eq!(snap.analog_busy_us, 70);
        assert_eq!(snap.usb_busy_us, 30);
    }

    #[test]
    fn delta_since_wraps() {
        let earlier = InterferenceSnapshot {
            usb_busy_us: u32::MAX - 5,
            ..Default::default()
        };
        let later = InterferenceSnapshot {
            usb_busy_us: 10,
            ..Default::default()
        };
        assert_eq!(later.delta_since(earlier).usb_busy_us, 16);
    }
}

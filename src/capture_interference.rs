//! Counters for time the MCU spent on work that can disturb a gain-floor capture.

use core::sync::atomic::{AtomicU32, Ordering};

/// Point-in-time copy of the interference counters.
///
/// All fields are free-running and wrap; compare two snapshots with [`Self::delta_since`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, defmt::Format)]
pub struct InterferenceSnapshot {
    /// Sampled analog ticks completed.
    pub analog_spans: u32,
    /// Microseconds spent in sampled analog ticks, excluding USB time that preempted them.
    pub analog_busy_us: u32,
    /// USB pump spans completed.
    pub usb_spans: u32,
    /// Microseconds spent in USB pump spans.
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
pub struct InterferenceCounters {
    analog_spans: AtomicU32,
    analog_busy_us: AtomicU32,
    usb_spans: AtomicU32,
    usb_busy_us: AtomicU32,
}

impl InterferenceCounters {
    /// Creates zeroed counters.
    pub const fn new() -> Self {
        Self {
            analog_spans: AtomicU32::new(0),
            analog_busy_us: AtomicU32::new(0),
            usb_spans: AtomicU32::new(0),
            usb_busy_us: AtomicU32::new(0),
        }
    }

    /// Reads all counters. The fields are not read as one atomic unit.
    pub fn snapshot(&self) -> InterferenceSnapshot {
        InterferenceSnapshot {
            analog_spans: self.analog_spans.load(Ordering::Relaxed),
            analog_busy_us: self.analog_busy_us.load(Ordering::Relaxed),
            usb_spans: self.usb_spans.load(Ordering::Relaxed),
            usb_busy_us: self.usb_busy_us.load(Ordering::Relaxed),
        }
    }

    /// Records one USB pump span from `start_us` to `end_us` (monotonic microseconds).
    pub fn record_usb_span(&self, start_us: u64, end_us: u64) {
        self.usb_spans.fetch_add(1, Ordering::Relaxed);
        self.usb_busy_us
            .fetch_add(duration_us(start_us, end_us), Ordering::Relaxed);
    }

    /// Marks the start of an analog tick at `now_us`.
    pub fn begin_analog_span(&self, now_us: u64) -> AnalogSpan {
        AnalogSpan {
            start_us: now_us,
            usb_busy_at_start_us: self.usb_busy_us.load(Ordering::Relaxed),
        }
    }

    /// Ends an analog tick. Only `sampled` ticks are counted. USB time recorded since
    /// [`Self::begin_analog_span`] is subtracted, because the USB pump preempts the tick.
    #[expect(clippy::needless_pass_by_value, reason = "consuming the span ends it")]
    pub fn finish_analog_span(&self, span: AnalogSpan, now_us: u64, sampled: bool) {
        if !sampled {
            return;
        }
        let usb_during = self
            .usb_busy_us
            .load(Ordering::Relaxed)
            .wrapping_sub(span.usb_busy_at_start_us);
        let busy = duration_us(span.start_us, now_us).saturating_sub(usb_during);
        self.analog_spans.fetch_add(1, Ordering::Relaxed);
        self.analog_busy_us.fetch_add(busy, Ordering::Relaxed);
    }
}

impl Default for InterferenceCounters {
    fn default() -> Self {
        Self::new()
    }
}

/// Process-wide interference counters.
pub static CAPTURE_INTERFERENCE: InterferenceCounters = InterferenceCounters::new();

fn duration_us(start_us: u64, end_us: u64) -> u32 {
    u32::try_from(end_us.saturating_sub(start_us)).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let span = counters.begin_analog_span(0);
        counters.record_usb_span(10, 40);
        counters.finish_analog_span(span, 100, true);
        let snap = counters.snapshot();
        assert_eq!(snap.analog_spans, 1);
        assert_eq!(snap.analog_busy_us, 70);
        assert_eq!(snap.usb_busy_us, 30);
    }

    #[test]
    fn unsampled_analog_tick_is_not_counted() {
        let counters = InterferenceCounters::new();
        let span = counters.begin_analog_span(0);
        counters.finish_analog_span(span, 50, false);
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
        let span = counters.begin_analog_span(30);
        counters.finish_analog_span(span, 38, true);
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

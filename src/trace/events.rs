//! Shared trace event contract.

use crate::commissioning::types::EngineKind;

pub use super::vocabulary_generated::*;

/// Transport-neutral commissioning trace event emitted by shared engine code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct CommissionTraceEvent {
    /// Event severity level.
    pub level: TraceEventLevel,
    /// Stable USB event ID from this module.
    pub event_id: u16,
    /// Engine kind associated with this event.
    pub engine_kind: EngineKind,
    /// Two transport-neutral payload slots appended after source and engine kind by boards.
    pub payload: [i32; 2],
    /// Number of populated payload slots, from 0 to 2.
    pub payload_count: u8,
}

/// Return the stable USB trace wire code for an engine kind.
pub fn engine_kind_wire_code(kind: EngineKind) -> u8 {
    match kind {
        EngineKind::Commission => 1,
        EngineKind::Calibrate => 2,
        EngineKind::Selftest => 3,
    }
}

/// Convert an unsigned value into a positive i32 trace argument with saturation.
pub fn u32_arg(value: u32) -> i32 {
    value.min(i32::MAX as u32).cast_signed()
}

/// Extend a wrapping 32-bit hardware clock into the u64 trace timestamp domain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct TraceClockExt {
    last_low: u32,
    high: u64,
}

impl TraceClockExt {
    /// Create a zero-initialized trace clock extension state.
    pub const fn new() -> Self {
        Self {
            last_low: 0,
            high: 0,
        }
    }

    /// Extend one sampled low word into the current u64 timestamp epoch.
    pub fn extend_low(&mut self, low: u32) -> u64 {
        const WRAP_THRESHOLD: u32 = 1 << 31;
        let last_low = self.last_low;
        if low < last_low && last_low.wrapping_sub(low) > WRAP_THRESHOLD {
            self.high = self.high.wrapping_add(1u64 << 32);
            self.last_low = low;
        } else if low >= last_low {
            self.last_low = low;
        }
        self.high | u64::from(low)
    }
}

impl Default for TraceClockExt {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commissioning::types::EngineKind;

    #[test]
    fn commissioning_event_ids_are_stable() {
        assert_eq!(EVENT_COMMISSION_ENGINE_START, 100);
        assert_eq!(EVENT_COMMISSION_PHASE_START, 101);
        assert_eq!(EVENT_COMMISSION_PHASE_END, 102);
        assert_eq!(EVENT_COMMISSION_ENGINE_TERMINAL, 103);
    }

    #[test]
    fn trace_event_level_has_wire_repr() {
        assert_eq!(EVENT_LEVEL_INFO, 1);
        assert_eq!(EVENT_LEVEL_WARN, 2);
        assert_eq!(EVENT_LEVEL_ERROR, 3);
        assert_eq!(TraceEventLevel::Info as u8, EVENT_LEVEL_INFO);
        assert_eq!(TraceEventLevel::Warn as u8, EVENT_LEVEL_WARN);
        assert_eq!(TraceEventLevel::Error as u8, EVENT_LEVEL_ERROR);
    }

    #[test]
    fn trace_subsystem_ids_are_stable() {
        assert_eq!(SUBSYSTEM_TMC_CONTROL, 1);
        assert_eq!(SUBSYSTEM_STEP_TIMER, 2);
        assert_eq!(SUBSYSTEM_USB_TRACE, 3);
        assert_eq!(SUBSYSTEM_SAFETY_SHUTDOWN, 6);
        assert_eq!(SUBSYSTEM_COMMISSIONING, 7);
        assert_eq!(EVENT_SPI_SAMPLE_DURATION, 11);
        assert_eq!(EVENT_PHASE_BOUNDARY, 12);
    }

    #[test]
    fn engine_kind_wire_code_does_not_use_enum_discriminants() {
        assert_eq!(engine_kind_wire_code(EngineKind::Commission), 1);
        assert_eq!(engine_kind_wire_code(EngineKind::Calibrate), 2);
        assert_eq!(engine_kind_wire_code(EngineKind::Selftest), 3);
    }

    #[test]
    fn unsigned_to_i32_saturates() {
        assert_eq!(u32_arg(7), 7);
        assert_eq!(u32_arg(i32::MAX as u32), i32::MAX);
        assert_eq!(u32_arg(u32::MAX), i32::MAX);
    }

    #[test]
    fn trace_clock_extension_handles_interleaved_contexts() {
        let mut ext = TraceClockExt::new();

        assert_eq!(ext.extend_low(0xffff_ff00), 0xffff_ff00);
        assert_eq!(ext.extend_low(0xffff_ff80), 0xffff_ff80);
        assert_eq!(ext.extend_low(0x0000_0040), 0x1_0000_0040);
        assert_eq!(ext.extend_low(0x0000_0080), 0x1_0000_0080);
    }
}

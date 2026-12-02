//! Commissioning-run flags and the cached `ADC_VM` offset for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

/// Cached `ADC_VM` mode-5 offset evidence for one TMC channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct AdcVmOffsetSnapshot {
    /// Averaged raw `ADC_VM` count captured in mode 5 (`VDD/2`).
    pub offset_raw: u16,
    /// Number of mode-5 samples averaged into `offset_raw`.
    pub sample_count: u8,
}

/// Commissioning-run flags, encoder direction, the cached `ADC_VM` startup offset and the
/// critical `STATUS_FLAGS` the boot bootstrap cleared.
pub struct CommissioningState {
    adc_vm_offset_raw: AtomicU16,
    adc_vm_offset_sample_count: AtomicU8,
    bootstrap_cleared_flags: AtomicU32,
    /// Encoder direction last written to `ABN_DECODER_MODE`.
    pub encoder_reversed: AtomicBool,
    /// Set while a commissioning run is in progress on this channel.
    pub commission_in_flight: AtomicBool,
    /// Operator-requested cancel of this channel's in-flight commissioning run. Set by
    /// `foci_commission_cancel` (P2); reset to `false` at every run start so a stale write cannot
    /// cancel the next run.
    pub cancel_requested: AtomicBool,
    /// Host-controlled gate for raw-enable auto-calibration.
    pub auto_calibrate_on_enable_allowed: AtomicBool,
}

impl CommissioningState {
    /// Create commissioning state with no run in flight and no cached `ADC_VM` offset.
    pub const fn new() -> Self {
        Self {
            adc_vm_offset_raw: AtomicU16::new(0),
            adc_vm_offset_sample_count: AtomicU8::new(0),
            bootstrap_cleared_flags: AtomicU32::new(0),
            encoder_reversed: AtomicBool::new(false),
            commission_in_flight: AtomicBool::new(false),
            cancel_requested: AtomicBool::new(false),
            auto_calibrate_on_enable_allowed: AtomicBool::new(false),
        }
    }

    /// Restore the run flags to their defaults; the `ADC_VM` offset cache and the cleared boot
    /// flags are left untouched.
    pub fn reset(&self) {
        self.encoder_reversed.store(false, Ordering::Relaxed);
        self.commission_in_flight.store(false, Ordering::Relaxed);
        self.cancel_requested.store(false, Ordering::Relaxed);
        self.auto_calibrate_on_enable_allowed
            .store(false, Ordering::Relaxed);
    }

    /// Store the `ADC_VM` mode-5 startup offset captured for this channel.
    pub fn store_adc_vm_offset(&self, offset_raw: u16, sample_count: u8) {
        self.adc_vm_offset_raw.store(offset_raw, Ordering::Relaxed);
        self.adc_vm_offset_sample_count
            .store(sample_count, Ordering::Relaxed);
    }

    /// Record the critical `STATUS_FLAGS` the boot bootstrap found latched and cleared.
    pub fn store_bootstrap_cleared_flags(&self, flags: u32) {
        self.bootstrap_cleared_flags.store(flags, Ordering::Relaxed);
    }

    /// Take the cleared boot flags so they are reported to the host once.
    pub fn take_bootstrap_cleared_flags(&self) -> Option<u32> {
        match self.bootstrap_cleared_flags.swap(0, Ordering::Relaxed) {
            0 => None,
            flags => Some(flags),
        }
    }

    /// Return the cached `ADC_VM` startup offset when one has been captured.
    pub fn adc_vm_offset_snapshot(&self) -> Option<AdcVmOffsetSnapshot> {
        let sample_count = self.adc_vm_offset_sample_count.load(Ordering::Relaxed);
        if sample_count == 0 {
            return None;
        }
        Some(AdcVmOffsetSnapshot {
            offset_raw: self.adc_vm_offset_raw.load(Ordering::Relaxed),
            sample_count,
        })
    }
}

impl Default for CommissioningState {
    fn default() -> Self {
        Self::new()
    }
}

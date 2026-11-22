//! Host-requested configuration state for one TMC4671 channel.

use core::sync::atomic::{AtomicU8, AtomicU16, AtomicU32, Ordering};

use foci_tmc4671::pid::{PidGainOutOfRange, PidIGain, PidPGain};

use super::DEFAULT_OPERATIONAL_PIDOUT_UQ_UD_LIMIT;
use super::optional::{AtomicOptionalFilterHz, AtomicOptionalInvert};
use crate::pid::{InnerLoopGains, OuterLoopGains};

/// Host-requested gains, filter cutoffs and configured limits for the TMC task to apply, plus the
/// pending-apply and touched-filter bitmasks that tell it what changed.
pub struct HostConfigState {
    pending_inner_gain_flux_p: AtomicU16,
    pending_inner_gain_flux_i: AtomicU16,
    pending_inner_gain_torque_p: AtomicU16,
    pending_inner_gain_torque_i: AtomicU16,
    pending_outer_gain_position_p: AtomicU16,
    pending_outer_gain_position_i: AtomicU16,
    pending_outer_gain_velocity_p: AtomicU16,
    pending_outer_gain_velocity_i: AtomicU16,
    position_p_value: AtomicU16,
    position_i_value: AtomicU16,
    velocity_p_value: AtomicU16,
    velocity_i_value: AtomicU16,
    /// Host-requested velocity biquad cutoff in Hz.
    pub velocity_filter_hz: AtomicOptionalFilterHz,
    /// Host-requested torque biquad cutoff in Hz.
    pub torque_filter_hz: AtomicOptionalFilterHz,
    /// Host-requested position biquad cutoff in Hz.
    pub position_filter_hz: AtomicOptionalFilterHz,
    /// Host-requested flux biquad cutoff in Hz.
    pub flux_filter_hz: AtomicOptionalFilterHz,
    /// `FILTER_TOUCHED_*` bits for the filters a host request changed since the last applied
    /// `PENDING_FILTERS` drain; the drain records one application per bit.
    pub filters_touched: AtomicU8,
    /// Bitmask of `PENDING_*` configuration items the TMC task must apply on its next control tick.
    ///
    /// Config-time setters record state here instead of enqueueing requests, keeping the
    /// connect-time burst off the bounded TMC request channel (a dropped `#[klipper_command]` is
    /// an MCU shutdown).
    config_apply_pending: AtomicU8,
    /// PID velocity limit that caps the position PID output; set by `tmc_set_velocity_limit`.
    pub velocity_limit_cfg: AtomicU32,
    /// Operational `PIDOUT_UQ_UD_LIMITS` value, recorded once the live diagnostic write succeeds.
    pub voltage_limit_cfg: AtomicU32,
    /// Requested RMS run current in milliamps, applied on the control tick.
    pub run_current_ma_cfg: AtomicU32,
    /// Requested RMS standing flux hold in milliamps, written to `PID_TORQUE_FLUX_TARGET` when the
    /// motor is armed. Zero disables the hold.
    pub idle_flux_ma_cfg: AtomicU32,
    /// Requested encoder-direction invert flag, applied on the control tick.
    pub encoder_invert_cfg: AtomicOptionalInvert,
}

impl HostConfigState {
    /// Create host-config state with zero pending gains and the placeholder outer gains.
    pub const fn new() -> Self {
        Self {
            pending_inner_gain_flux_p: AtomicU16::new(0),
            pending_inner_gain_flux_i: AtomicU16::new(0),
            pending_inner_gain_torque_p: AtomicU16::new(0),
            pending_inner_gain_torque_i: AtomicU16::new(0),
            pending_outer_gain_position_p: AtomicU16::new(0),
            pending_outer_gain_position_i: AtomicU16::new(0),
            pending_outer_gain_velocity_p: AtomicU16::new(0),
            pending_outer_gain_velocity_i: AtomicU16::new(0),
            position_p_value: AtomicU16::new(
                crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS.position_p.raw(),
            ),
            position_i_value: AtomicU16::new(
                crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS.position_i.raw(),
            ),
            velocity_p_value: AtomicU16::new(
                crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS.velocity_p.raw(),
            ),
            velocity_i_value: AtomicU16::new(
                crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS.velocity_i.raw(),
            ),
            velocity_filter_hz: AtomicOptionalFilterHz::new(None),
            torque_filter_hz: AtomicOptionalFilterHz::new(None),
            position_filter_hz: AtomicOptionalFilterHz::new(None),
            flux_filter_hz: AtomicOptionalFilterHz::new(None),
            filters_touched: AtomicU8::new(0),
            config_apply_pending: AtomicU8::new(0),
            velocity_limit_cfg: AtomicU32::new(500_000),
            voltage_limit_cfg: AtomicU32::new(DEFAULT_OPERATIONAL_PIDOUT_UQ_UD_LIMIT),
            run_current_ma_cfg: AtomicU32::new(0),
            idle_flux_ma_cfg: AtomicU32::new(0),
            encoder_invert_cfg: AtomicOptionalInvert::new(None),
        }
    }

    /// Restore the defaults set by [`HostConfigState::new`].
    pub fn reset(&self) {
        self.pending_inner_gain_flux_p.store(0, Ordering::Relaxed);
        self.pending_inner_gain_flux_i.store(0, Ordering::Relaxed);
        self.pending_inner_gain_torque_p.store(0, Ordering::Relaxed);
        self.pending_inner_gain_torque_i.store(0, Ordering::Relaxed);
        self.pending_outer_gain_position_p
            .store(0, Ordering::Relaxed);
        self.pending_outer_gain_position_i
            .store(0, Ordering::Relaxed);
        self.pending_outer_gain_velocity_p
            .store(0, Ordering::Relaxed);
        self.pending_outer_gain_velocity_i
            .store(0, Ordering::Relaxed);
        self.store_outer_gains(
            crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS,
            Ordering::Relaxed,
        );
        self.velocity_filter_hz.store(None, Ordering::Relaxed);
        self.torque_filter_hz.store(None, Ordering::Relaxed);
        self.position_filter_hz.store(None, Ordering::Relaxed);
        self.flux_filter_hz.store(None, Ordering::Relaxed);
        self.filters_touched.store(0, Ordering::Relaxed);
        self.velocity_limit_cfg.store(500_000, Ordering::Relaxed);
        self.voltage_limit_cfg
            .store(DEFAULT_OPERATIONAL_PIDOUT_UQ_UD_LIMIT, Ordering::Relaxed);
        self.run_current_ma_cfg.store(0, Ordering::Relaxed);
        self.idle_flux_ma_cfg.store(0, Ordering::Relaxed);
        self.encoder_invert_cfg.store(None, Ordering::Relaxed);
        self.config_apply_pending.store(0, Ordering::Relaxed);
    }

    /// Record `PENDING_*` bits for the TMC task to apply on its next control tick.
    ///
    /// Uses `Release` so the Relaxed stores of the values the bits point at are visible to the
    /// task that observes the bits. Config handlers must raise bits through this method.
    pub fn raise_pending(&self, bits: u8) {
        self.config_apply_pending.fetch_or(bits, Ordering::Release);
    }

    /// The `PENDING_*` bits currently recorded.
    pub fn pending_bits(&self) -> u8 {
        self.config_apply_pending.load(Ordering::Relaxed)
    }

    /// Clear `bits` before applying the items they name, so a handler that raises one of them
    /// again while the drain runs is not lost.
    pub(crate) fn claim_pending(&self, bits: u8) {
        self.config_apply_pending.fetch_and(!bits, Ordering::AcqRel);
    }

    /// Put `bits` back after the item they name failed to apply, so the next drain retries it.
    pub(crate) fn restore_pending(&self, bits: u8) {
        self.config_apply_pending.fetch_or(bits, Ordering::Relaxed);
    }

    /// Replace the recorded `PENDING_*` bits, for tests that set up or reset drain state.
    #[cfg(test)]
    pub(crate) fn set_pending_for_test(&self, bits: u8) {
        self.config_apply_pending.store(bits, Ordering::Relaxed);
    }

    /// Load and validate the retained outer-loop gains.
    pub fn load_outer_gains(
        &self,
        ordering: Ordering,
    ) -> Result<OuterLoopGains, PidGainOutOfRange> {
        Ok(OuterLoopGains {
            position_p: PidPGain::new(self.position_p_value.load(ordering))?,
            position_i: PidIGain::new(self.position_i_value.load(ordering))?,
            velocity_p: PidPGain::new(self.velocity_p_value.load(ordering))?,
            velocity_i: PidIGain::new(self.velocity_i_value.load(ordering))?,
        })
    }

    /// Publish one complete validated outer-loop gain set.
    pub fn store_outer_gains(&self, gains: OuterLoopGains, ordering: Ordering) {
        self.position_p_value
            .store(gains.position_p.raw(), ordering);
        self.position_i_value
            .store(gains.position_i.raw(), ordering);
        self.velocity_p_value
            .store(gains.velocity_p.raw(), ordering);
        self.velocity_i_value
            .store(gains.velocity_i.raw(), ordering);
    }

    /// Record requested inner-loop gains for the TMC task to apply.
    pub fn store_pending_inner_gains(&self, gains: InnerLoopGains, ordering: Ordering) {
        self.pending_inner_gain_flux_p
            .store(gains.flux_p.raw(), ordering);
        self.pending_inner_gain_flux_i
            .store(gains.flux_i.raw(), ordering);
        self.pending_inner_gain_torque_p
            .store(gains.torque_p.raw(), ordering);
        self.pending_inner_gain_torque_i
            .store(gains.torque_i.raw(), ordering);
    }

    /// Load and validate the recorded pending inner-loop gains.
    pub fn load_pending_inner_gains(
        &self,
        ordering: Ordering,
    ) -> Result<InnerLoopGains, PidGainOutOfRange> {
        Ok(InnerLoopGains {
            flux_p: PidPGain::new(self.pending_inner_gain_flux_p.load(ordering))?,
            flux_i: PidIGain::new(self.pending_inner_gain_flux_i.load(ordering))?,
            torque_p: PidPGain::new(self.pending_inner_gain_torque_p.load(ordering))?,
            torque_i: PidIGain::new(self.pending_inner_gain_torque_i.load(ordering))?,
        })
    }

    /// Record requested outer-loop gains for the TMC task to apply.
    pub fn store_pending_outer_gains(&self, gains: OuterLoopGains, ordering: Ordering) {
        self.pending_outer_gain_position_p
            .store(gains.position_p.raw(), ordering);
        self.pending_outer_gain_position_i
            .store(gains.position_i.raw(), ordering);
        self.pending_outer_gain_velocity_p
            .store(gains.velocity_p.raw(), ordering);
        self.pending_outer_gain_velocity_i
            .store(gains.velocity_i.raw(), ordering);
    }

    /// Load and validate the recorded pending outer-loop gains.
    pub fn load_pending_outer_gains(
        &self,
        ordering: Ordering,
    ) -> Result<OuterLoopGains, PidGainOutOfRange> {
        Ok(OuterLoopGains {
            position_p: PidPGain::new(self.pending_outer_gain_position_p.load(ordering))?,
            position_i: PidIGain::new(self.pending_outer_gain_position_i.load(ordering))?,
            velocity_p: PidPGain::new(self.pending_outer_gain_velocity_p.load(ordering))?,
            velocity_i: PidIGain::new(self.pending_outer_gain_velocity_i.load(ordering))?,
        })
    }

    #[cfg(test)]
    pub(crate) fn corrupt_outer_gain_for_test(&self, raw: u16) {
        self.position_p_value.store(raw, Ordering::Relaxed);
    }
}

impl Default for HostConfigState {
    fn default() -> Self {
        Self::new()
    }
}

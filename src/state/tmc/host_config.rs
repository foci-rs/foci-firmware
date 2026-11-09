//! Host-requested configuration state for one TMC4671 channel.

use core::sync::atomic::{AtomicU8, AtomicU16, Ordering};

use foci_tmc4671::pid::{PidGainOutOfRange, PidIGain, PidPGain};

use super::optional::AtomicOptionalFilterHz;
use crate::pid::{InnerLoopGains, OuterLoopGains};

/// Retained outer-loop gains and gains recorded for the TMC task to apply.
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
    pub velocity_filter_hz: AtomicOptionalFilterHz,
    pub torque_filter_hz: AtomicOptionalFilterHz,
    pub position_filter_hz: AtomicOptionalFilterHz,
    pub flux_filter_hz: AtomicOptionalFilterHz,
    /// `FILTER_TOUCHED_*` bits for the filters a host request changed since the last applied
    /// `PENDING_FILTERS` drain; the drain records one application per bit.
    pub filters_touched: AtomicU8,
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
        }
    }

    /// Restore the defaults set by [`HostConfigState::new`].
    pub fn reset(&self) {
        use core::sync::atomic::Ordering::Relaxed;

        self.pending_inner_gain_flux_p.store(0, Relaxed);
        self.pending_inner_gain_flux_i.store(0, Relaxed);
        self.pending_inner_gain_torque_p.store(0, Relaxed);
        self.pending_inner_gain_torque_i.store(0, Relaxed);
        self.pending_outer_gain_position_p.store(0, Relaxed);
        self.pending_outer_gain_position_i.store(0, Relaxed);
        self.pending_outer_gain_velocity_p.store(0, Relaxed);
        self.pending_outer_gain_velocity_i.store(0, Relaxed);
        self.store_outer_gains(crate::pid::CONFIG_RESET_PLACEHOLDER_GAINS, Relaxed);
        self.velocity_filter_hz.store(None, Relaxed);
        self.torque_filter_hz.store(None, Relaxed);
        self.position_filter_hz.store(None, Relaxed);
        self.flux_filter_hz.store(None, Relaxed);
        self.filters_touched.store(0, Relaxed);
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

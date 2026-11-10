//! Types shared between the commissioning backend and the pending-config drain.

use crate::pid::InnerLoopGains;

/// Where the pending-config drain publishes state that must only be updated
/// after a confirmed successful write.
pub struct PendingConfigSink<'a> {
    /// Where confirmed inner gains are published after a successful write.
    pub stored_inner_gains: &'a mut Option<InnerLoopGains>,
}

/// Which recorded configuration item the pending-config drain failed on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum PendingConfigItem {
    /// `PIDOUT_UQ_UD_LIMITS`.
    VoltageLimit,
    /// `PID_TORQUE_FLUX_LIMITS`.
    Current,
    /// `ABN_DECODER_MODE`.
    EncoderDir,
    /// Flux and torque PI gains.
    InnerGains,
    /// Velocity and position PI gains.
    OuterGains,
    /// Biquad feedback filters.
    Filters,
}

//! Test-only constructors and accessors for [`CommissioningEngine`].

use super::{
    CommissionProfile, CommissioningEngine, InnerLoopGains, InnerPhase, InnerSequence, inner,
};
use crate::state::tmc::{TmcChannelState, tmc_channel0};

#[bon::bon]
impl CommissioningEngine {
    /// Calibration engine; `tmc` defaults to channel 0 and `inner_gains` to none.
    #[builder(finish_fn = build)]
    pub(crate) fn test_calibrate(
        #[builder(start_fn)] oid: u8,
        #[builder(default = tmc_channel0())] tmc: &'static TmcChannelState,
        #[builder(default)] trace_seq: u32,
        inner_gains: Option<InnerLoopGains>,
    ) -> Self {
        Self::new_calibrate_for_tmc_with_gains_and_trace_seq(oid, tmc, inner_gains, 0, trace_seq)
    }

    /// Selftest engine; `tmc` defaults to channel 0.
    #[builder(finish_fn = build)]
    pub(crate) fn test_selftest(
        #[builder(start_fn)] oid: u8,
        #[builder(default = tmc_channel0())] tmc: &'static TmcChannelState,
        #[builder(default)] trace_seq: u32,
    ) -> Self {
        Self::new_selftest_for_tmc_with_trace_seq(oid, tmc, trace_seq)
    }

    /// Current-loop commissioning engine; `tmc` defaults to channel 0.
    #[builder(finish_fn = build)]
    pub(crate) fn test_commission(
        #[builder(start_fn)] oid: u8,
        #[builder(start_fn)] profile: CommissionProfile,
        #[builder(default = tmc_channel0())] tmc: &'static TmcChannelState,
        #[builder(default)] trace_seq: u32,
    ) -> Self {
        Self::new_commission_for_tmc_with_trace_seq(oid, tmc, profile, trace_seq)
    }
}

impl CommissioningEngine {
    /// Inner-loop gains snapshotted at calibrate entry, if this is a calibrate engine.
    pub(crate) fn calibrate_entry_inner_gains(&self) -> Option<InnerLoopGains> {
        match self.run.sequence {
            InnerSequence::Calibrate => self.run.calibrate_entry_gains.map(|gains| gains.inner),
            _ => None,
        }
    }

    /// Jump straight into the inductance-sample electrical-identification phase.
    pub(crate) fn enter_inductance_capture(&mut self, capture: inner::InductanceCaptureState) {
        self.run.phase = InnerPhase::ElectricalIdentification {
            state: inner::ElectricalIdentificationState::InductanceSample { capture },
            data: inner::ElectricalIdentificationData::new(
                1_024,
                crate::commission_dispatch::test_support::current_limit(2816),
            ),
        };
    }

    /// Mutable access to the collected selftest diagnostics.
    pub(crate) fn diagnostics_mut(&mut self) -> &mut crate::selftest::CommissionDiagnostics {
        &mut self.diagnostics
    }

    /// Mutable access to the per-capture gain-floor timing log.
    pub(crate) fn gain_floor_timing_mut(
        &mut self,
    ) -> &mut crate::commissioning::types::GainFloorTimingLog {
        &mut self.gain_floor_timing
    }
}

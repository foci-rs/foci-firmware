//! Cooperative commissioning state machine.

pub mod analysis;
pub mod backend;
pub mod capture_timing;
pub(crate) mod encoder_domain;
pub mod helpers;
pub mod inner;
pub mod run_types;
pub mod schedule;
pub mod transient_buffer;
pub mod types;

#[cfg(test)]
#[path = "phase_emission_tests.rs"]
mod phase_emission_tests;

// Generated; its outer-only enums lost their users and are pruned when the vocabulary is regenerated.
#[allow(dead_code)]
pub(crate) mod vocabulary_generated;

use crate::commissioning::inner::InnerPhase;
use crate::commissioning::run_types::{
    CommissionError, CommissionPhase, CommissionProfile, CommissionStatus, InnerSequence,
};
use crate::commissioning::transient_buffer::TransientBuffer;
use crate::commissioning::types::{AdcCalResult, EngineKind, StepResult};
use crate::pid::InnerLoopGains;
use crate::state::tmc::TmcChannelState;
use crate::trace::events::{
    CommissionTraceEvent, EVENT_COMMISSION_ENGINE_START, EVENT_COMMISSION_ENGINE_TERMINAL,
    EVENT_COMMISSION_PHASE_END, EVENT_COMMISSION_PHASE_START, TraceEventLevel, u32_arg,
};

pub use crate::commissioning::backend::{
    CommissionBoardConfig, CommissionEncoderRead, CommissionMotorControl, CommissionRegisterIo,
    CommissionTiming, CommissionTrace, CommissioningBackend, CommissioningBackend as Backend,
};
pub use crate::commissioning::types::{
    AdcCalResult as AdcCalResultExport, CommissionResult, InnerResult, StepResult as Step,
};

const PHASE_END_OK: u8 = 0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub(crate) struct CalibrateEntryGains {
    pub inner: InnerLoopGains,
    /// Validated outer-loop gains, or `None` when retained storage was corrupt.
    pub outer: Option<crate::pid::OuterLoopGains>,
    pub velocity_limit: u32,
    pub velocity_filter_hz: u16,
    pub torque_filter_hz: u16,
    pub position_filter_hz: u16,
    pub flux_filter_hz: u16,
}

impl CalibrateEntryGains {
    fn from_tmc_state(
        tmc_state: &'static TmcChannelState,
        inner: Option<InnerLoopGains>,
        current_filter_default_hz: u16,
    ) -> Self {
        use core::sync::atomic::Ordering::Relaxed;

        Self {
            inner: inner.unwrap_or(crate::pid::DEFAULT_INNER_GAINS),
            outer: tmc_state.load_outer_gains(Relaxed).ok(),
            velocity_limit: tmc_state.velocity_limit_cfg.load(Relaxed),
            velocity_filter_hz: tmc_state.velocity_filter_hz.load_or_zero(Relaxed),
            torque_filter_hz: tmc_state
                .torque_filter_hz
                .load(Relaxed)
                .unwrap_or(current_filter_default_hz),
            position_filter_hz: tmc_state.position_filter_hz.load_or_zero(Relaxed),
            flux_filter_hz: tmc_state
                .flux_filter_hz
                .load(Relaxed)
                .unwrap_or(current_filter_default_hz),
        }
    }
}

#[derive(Debug, defmt::Format)]
#[allow(clippy::large_enum_variant)]
pub(crate) enum EngineMode {
    Inner {
        phase: InnerPhase,
        profile: CommissionProfile,
        sequence: InnerSequence,
        adc_cal: Option<AdcCalResult>,
        calibrate_entry_gains: Option<CalibrateEntryGains>,
    },
}

#[derive(Debug, Clone, Copy, defmt::Format)]
struct TraceRunState {
    engine_seq: u32,
    phase_seq: u32,
    started: bool,
    terminal: bool,
    current_phase: Option<CommissionPhase>,
}

impl TraceRunState {
    const fn new(engine_seq: u32) -> Self {
        Self {
            engine_seq,
            phase_seq: 0,
            started: false,
            terminal: false,
            current_phase: None,
        }
    }
}

/// Cooperative commissioning state machine.
pub struct CommissioningEngine {
    oid: u8,
    tmc_state: &'static TmcChannelState,
    engine_mode: EngineMode,
    buf: TransientBuffer,
    selftest_results: crate::selftest::SelftestResults,
    diagnostics: crate::selftest::CommissionDiagnostics,
    trace_run: TraceRunState,
}

impl CommissioningEngine {
    #[cfg(test)]
    pub(crate) fn new_calibrate(oid: u8) -> Self {
        Self::new_calibrate_with_trace_seq(oid, 0)
    }

    #[cfg(test)]
    pub(crate) fn new_calibrate_with_trace_seq(oid: u8, trace_engine_seq: u32) -> Self {
        Self::new_calibrate_for_tmc_with_trace_seq(
            oid,
            crate::state::tmc::tmc_channel0(),
            trace_engine_seq,
        )
    }

    #[cfg(test)]
    pub(crate) fn new_calibrate_for_tmc_with_trace_seq(
        oid: u8,
        tmc_state: &'static TmcChannelState,
        trace_engine_seq: u32,
    ) -> Self {
        Self::new_calibrate_for_tmc_with_gains_and_trace_seq(
            oid,
            tmc_state,
            None,
            0,
            trace_engine_seq,
        )
    }

    #[cfg(test)]
    pub(crate) fn new_calibrate_for_tmc_with_gains(
        oid: u8,
        tmc_state: &'static TmcChannelState,
        inner_gains: Option<InnerLoopGains>,
    ) -> Self {
        Self::new_calibrate_for_tmc_with_gains_and_trace_seq(oid, tmc_state, inner_gains, 0, 0)
    }

    /// Create a calibration engine (re-enable path) bound to a TMC channel state, stored gains,
    /// and trace sequence.
    ///
    /// Returns `StepResult::CalibrateDone` on success.
    pub fn new_calibrate_for_tmc_with_gains_and_trace_seq(
        oid: u8,
        tmc_state: &'static TmcChannelState,
        inner_gains: Option<InnerLoopGains>,
        current_filter_default_hz: u16,
        trace_engine_seq: u32,
    ) -> Self {
        let calibrate_entry_gains = Some(CalibrateEntryGains::from_tmc_state(
            tmc_state,
            inner_gains,
            current_filter_default_hz,
        ));
        Self {
            oid,
            tmc_state,
            engine_mode: EngineMode::Inner {
                phase: InnerPhase::AdcCalibrate(inner::AdcCalState::Setup),
                profile: CommissionProfile::Balanced,
                sequence: InnerSequence::Calibrate,
                adc_cal: None,
                calibrate_entry_gains,
            },
            buf: TransientBuffer::new(),
            selftest_results: crate::selftest::SelftestResults::default(),
            diagnostics: crate::selftest::CommissionDiagnostics::default(),
            trace_run: TraceRunState::new(trace_engine_seq),
        }
    }

    #[cfg(test)]
    pub(crate) fn new_selftest(oid: u8) -> Self {
        Self::new_selftest_with_trace_seq(oid, 0)
    }

    #[cfg(test)]
    pub(crate) fn new_selftest_with_trace_seq(oid: u8, trace_engine_seq: u32) -> Self {
        Self::new_selftest_for_tmc_with_trace_seq(
            oid,
            crate::state::tmc::tmc_channel0(),
            trace_engine_seq,
        )
    }

    #[cfg(test)]
    pub(crate) fn new_selftest_for_tmc(oid: u8, tmc_state: &'static TmcChannelState) -> Self {
        Self::new_selftest_for_tmc_with_trace_seq(oid, tmc_state, 0)
    }

    /// Create a selftest engine (diagnostics + electrical ID) bound to a TMC channel state with a
    /// trace sequence.
    ///
    /// Stops with `StepResult::SelftestDone` after restoring safe state.
    pub fn new_selftest_for_tmc_with_trace_seq(
        oid: u8,
        tmc_state: &'static TmcChannelState,
        trace_engine_seq: u32,
    ) -> Self {
        Self {
            oid,
            tmc_state,
            engine_mode: EngineMode::Inner {
                phase: InnerPhase::AdcCalibrate(inner::AdcCalState::Setup),
                profile: CommissionProfile::Balanced,
                sequence: InnerSequence::Selftest,
                adc_cal: None,
                calibrate_entry_gains: None,
            },
            buf: TransientBuffer::new(),
            selftest_results: crate::selftest::SelftestResults::default(),
            diagnostics: crate::selftest::CommissionDiagnostics::default(),
            trace_run: TraceRunState::new(trace_engine_seq),
        }
    }

    #[cfg(test)]
    pub(crate) fn new_commission(oid: u8, profile: CommissionProfile) -> Self {
        Self::new_commission_with_trace_seq(oid, profile, 0)
    }

    #[cfg(test)]
    pub(crate) fn new_commission_with_trace_seq(
        oid: u8,
        profile: CommissionProfile,
        trace_engine_seq: u32,
    ) -> Self {
        Self::new_commission_for_tmc_with_trace_seq(
            oid,
            crate::state::tmc::tmc_channel0(),
            profile,
            trace_engine_seq,
        )
    }

    /// Create a current-loop commissioning engine bound to a TMC channel state and trace sequence.
    ///
    /// Returns `StepResult::CommissionDone` on success.
    pub fn new_commission_for_tmc_with_trace_seq(
        oid: u8,
        tmc_state: &'static TmcChannelState,
        profile: CommissionProfile,
        trace_engine_seq: u32,
    ) -> Self {
        Self {
            oid,
            tmc_state,
            engine_mode: EngineMode::Inner {
                phase: InnerPhase::AdcCalibrate(inner::AdcCalState::Setup),
                profile,
                sequence: InnerSequence::Commission,
                adc_cal: None,
                calibrate_entry_gains: None,
            },
            buf: TransientBuffer::new(),
            selftest_results: crate::selftest::SelftestResults::default(),
            diagnostics: crate::selftest::CommissionDiagnostics::default(),
            trace_run: TraceRunState::new(trace_engine_seq),
        }
    }

    /// The OID this engine was started for.
    pub fn oid(&self) -> u8 {
        self.oid
    }

    /// Identify which constructor produced this engine.
    pub fn kind(&self) -> EngineKind {
        match &self.engine_mode {
            EngineMode::Inner {
                sequence: InnerSequence::Commission,
                ..
            } => EngineKind::Commission,
            EngineMode::Inner {
                sequence: InnerSequence::Calibrate,
                ..
            } => EngineKind::Calibrate,
            EngineMode::Inner {
                sequence: InnerSequence::Selftest,
                ..
            } => EngineKind::Selftest,
        }
    }

    #[cfg(test)]
    pub(crate) fn calibrate_entry_inner_gains_for_test(
        &self,
    ) -> Option<crate::pid::InnerLoopGains> {
        match &self.engine_mode {
            EngineMode::Inner {
                sequence: InnerSequence::Calibrate,
                calibrate_entry_gains,
                ..
            } => calibrate_entry_gains.map(|gains| gains.inner),
            _ => None,
        }
    }

    #[cfg(test)]
    pub(crate) fn set_inductance_capture_for_test(
        &mut self,
        capture: inner::InductanceCaptureState,
    ) {
        let EngineMode::Inner { phase, .. } = &mut self.engine_mode;
        *phase = InnerPhase::ElectricalIdentification {
            state: inner::ElectricalIdentificationState::InductanceSample { capture },
            data: inner::ElectricalIdentificationData::new(
                1_024,
                crate::commission_dispatch::test_support::current_limit(2816),
            ),
        };
    }

    /// Consume the engine's collected selftest results.
    ///
    /// Caller should only invoke this when the most recent `step()`
    /// returned `StepResult::SelftestDone`.
    pub fn take_selftest_results(&mut self) -> crate::selftest::SelftestResults {
        core::mem::take(&mut self.selftest_results)
    }

    #[cfg(test)]
    pub(crate) fn diagnostics_mut(&mut self) -> &mut crate::selftest::CommissionDiagnostics {
        &mut self.diagnostics
    }

    /// Consume diagnostics collected during this run.
    pub fn take_diagnostics(&mut self) -> crate::selftest::CommissionDiagnostics {
        core::mem::take(&mut self.diagnostics)
    }

    pub(crate) fn current_phase_id(&self) -> Option<CommissionPhase> {
        match &self.engine_mode {
            EngineMode::Inner { phase, .. } => phase.current_phase_id(),
        }
    }

    fn trace_profile_or_mode(&self) -> i32 {
        match &self.engine_mode {
            EngineMode::Inner {
                profile,
                sequence: InnerSequence::Commission,
                ..
            } => i32::from(profile.to_u8()),
            EngineMode::Inner { .. } => 0,
        }
    }

    fn trace_event(
        &self,
        level: TraceEventLevel,
        event_id: u16,
        payload: [i32; 2],
        payload_count: u8,
    ) -> CommissionTraceEvent {
        CommissionTraceEvent {
            level,
            event_id,
            engine_kind: self.kind(),
            payload,
            payload_count,
        }
    }

    fn emit_trace_start<B: CommissioningBackend>(&mut self, backend: &mut B) {
        if self.trace_run.started {
            return;
        }

        self.trace_run.started = true;
        backend.record_commission_trace_event(self.trace_event(
            TraceEventLevel::Info,
            EVENT_COMMISSION_ENGINE_START,
            [
                self.trace_profile_or_mode(),
                u32_arg(self.trace_run.engine_seq),
            ],
            2,
        ));

        if let Some(phase) = self.current_phase_id() {
            self.trace_run.current_phase = Some(phase);
            backend.record_commission_trace_event(self.trace_event(
                TraceEventLevel::Info,
                EVENT_COMMISSION_PHASE_START,
                [i32::from(phase.to_u8()), u32_arg(self.trace_run.phase_seq)],
                2,
            ));
        }
    }

    fn emit_trace_phase_end<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        status_code: u8,
        level: TraceEventLevel,
    ) {
        if let Some(phase) = self.trace_run.current_phase.take() {
            backend.record_commission_trace_event(self.trace_event(
                level,
                EVENT_COMMISSION_PHASE_END,
                [i32::from(phase.to_u8()), i32::from(status_code)],
                2,
            ));
        }
    }

    fn emit_trace_phase_start<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        phase: CommissionPhase,
    ) {
        self.trace_run.current_phase = Some(phase);
        backend.record_commission_trace_event(self.trace_event(
            TraceEventLevel::Info,
            EVENT_COMMISSION_PHASE_START,
            [i32::from(phase.to_u8()), u32_arg(self.trace_run.phase_seq)],
            2,
        ));
    }

    fn emit_trace_terminal<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        status_code: u8,
        level: TraceEventLevel,
    ) {
        if self.trace_run.terminal {
            return;
        }
        self.trace_run.terminal = true;
        backend.record_commission_trace_event(self.trace_event(
            level,
            EVENT_COMMISSION_ENGINE_TERMINAL,
            [i32::from(status_code), u32_arg(self.trace_run.engine_seq)],
            2,
        ));
    }

    fn status_level(status: CommissionStatus) -> TraceEventLevel {
        match status {
            CommissionStatus::Accepted => TraceEventLevel::Info,
            CommissionStatus::AcceptedWithWarnings | CommissionStatus::InnerOnly => {
                TraceEventLevel::Warn
            }
            CommissionStatus::Failed(_) => TraceEventLevel::Error,
        }
    }

    fn emit_trace_after_step<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        result: &StepResult,
    ) {
        match result {
            StepResult::ReadyNow | StepResult::At(_) => {}
            StepResult::PhaseChanged(phase) => {
                if self.trace_run.current_phase != Some(*phase) {
                    self.emit_trace_phase_end(backend, PHASE_END_OK, TraceEventLevel::Info);
                    self.trace_run.phase_seq = self.trace_run.phase_seq.wrapping_add(1);
                    self.emit_trace_phase_start(backend, *phase);
                }
            }
            StepResult::CommissionDone(result) => {
                self.emit_trace_phase_end(backend, PHASE_END_OK, TraceEventLevel::Info);
                let level = Self::status_level(result.inner.status);
                self.emit_trace_terminal(backend, result.inner.status.to_u8(), level);
            }
            StepResult::CalibrateDone(_) | StepResult::SelftestDone => {
                self.emit_trace_phase_end(backend, PHASE_END_OK, TraceEventLevel::Info);
                self.emit_trace_terminal(backend, PHASE_END_OK, TraceEventLevel::Info);
            }
            StepResult::InnerFailed(err) => {
                let status = err.status_code();
                self.emit_trace_phase_end(backend, status, TraceEventLevel::Error);
                self.emit_trace_terminal(backend, status, TraceEventLevel::Error);
            }
        }
    }

    /// Advance the state machine by one tick (max 1ms).
    ///
    /// Returns a [`StepResult`] indicating whether to continue, report
    /// a phase transition, or finalize.
    pub async fn step<B: CommissioningBackend>(&mut self, backend: &mut B) -> StepResult {
        if backend.is_shutdown_requested() {
            let EngineMode::Inner { phase, .. } = &self.engine_mode;
            inner::electrical_identification::push_active_electrical_diagnostics(
                phase,
                &mut self.diagnostics,
            );
            self.tmc_state
                .motor_armed
                .store(false, core::sync::atomic::Ordering::Relaxed);
            crate::tmc_safe_state::restore_safe_state_via_backend(backend).await;
            return self.abort(CommissionError::Shutdown);
        }

        self.emit_trace_start(backend);

        let selftest_results = &mut self.selftest_results;
        let diagnostics = &mut self.diagnostics;
        let EngineMode::Inner {
            phase,
            profile,
            sequence,
            adc_cal,
            calibrate_entry_gains,
        } = &mut self.engine_mode;
        let result = inner::step_inner(
            phase,
            *profile,
            *sequence,
            inner::InnerStepContext {
                buf: &mut self.buf,
                adc_cal,
                calibrate_entry_gains: *calibrate_entry_gains,
                selftest_results,
                diagnostics,
            },
            backend,
        )
        .await;
        self.emit_trace_after_step(backend, &result);
        result
    }

    fn deadline_capture_active(&self) -> bool {
        matches!(
            &self.engine_mode,
            EngineMode::Inner {
                phase: InnerPhase::ElectricalIdentification {
                    state: inner::ElectricalIdentificationState::InductanceSample { .. },
                    ..
                },
                ..
            }
        )
    }

    pub(crate) async fn step_scheduled<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
    ) -> StepResult {
        loop {
            let EngineMode::Inner { phase, .. } = &mut self.engine_mode;
            let capture_result = inner::electrical_identification::drive_deadline_capture(
                phase,
                &mut self.diagnostics,
                backend,
            )
            .await;
            if let Some(result) = capture_result {
                self.emit_trace_after_step(backend, &result);
                return result;
            }

            let result = self.step(backend).await;
            let StepResult::At(_) = result else {
                return result;
            };
            if !self.deadline_capture_active() {
                return result;
            }
        }
    }

    fn abort(&mut self, error: CommissionError) -> StepResult {
        StepResult::InnerFailed(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::{SpiOp, current_limit};
    use crate::commissioning::types::EngineKind;
    use foci_firmware_macros::fixture_test;

    #[test]
    fn size_regression_gates() {
        use core::mem::{size_of, size_of_val};

        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();

        let mut engine = CommissioningEngine::new_commission(
            0,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        );
        let engine_step = size_of_val(&engine.step(&mut backend));

        let mut engine = CommissioningEngine::new_commission(
            0,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        );
        let EngineMode::Inner {
            phase,
            profile,
            sequence,
            adc_cal,
            calibrate_entry_gains,
        } = &mut engine.engine_mode;
        let step_inner = size_of_val(&inner::step_inner(
            phase,
            *profile,
            *sequence,
            inner::InnerStepContext {
                buf: &mut engine.buf,
                adc_cal,
                calibrate_entry_gains: *calibrate_entry_gains,
                selftest_results: &mut engine.selftest_results,
                diagnostics: &mut engine.diagnostics,
            },
            &mut backend,
        ));

        let mut phase = inner::InnerPhase::ElectricalIdentification {
            state: inner::ElectricalIdentificationState::ResistanceStart,
            data: inner::ElectricalIdentificationData::new(
                1024,
                crate::commission_dispatch::test_support::current_limit(2816),
            ),
        };
        let mut selftest_results = crate::selftest::SelftestResults::default();
        let mut diagnostics = crate::selftest::CommissionDiagnostics::default();
        let electrical_id = size_of_val(
            &inner::electrical_identification::step_electrical_identification(
                &mut phase,
                crate::commissioning::run_types::InnerSequence::Commission,
                &mut selftest_results,
                &mut diagnostics,
                &mut backend,
            ),
        );

        let mut runtime = crate::tmc_control::TmcControlRuntime::new_for_channel(0);
        let scheduled_step = size_of_val(&runtime.step_commissioning_scheduled(&mut backend));

        assert_eq!(size_of::<TraceRunState>(), 12);
        assert_eq!(size_of::<crate::commissioning::types::StepResult>(), 920);
        assert_eq!(
            size_of::<inner::InnerPhase>(),
            3_392,
            "the gain-floor capture buffer must stay inside the existing variant slack"
        );
        assert_eq!(size_of::<CommissioningEngine>(), 4_928);
        assert!(size_of::<CommissioningEngine>() <= 4_928);
        assert!(size_of::<CommissioningEngine>() <= 6_144);
        assert!(size_of::<capture_timing::CaptureTiming>() <= 64);
        assert!(size_of::<capture_timing::CaptureTimingEvidence>() <= 32);
        assert_eq!(
            size_of::<[u16; crate::commissioning::transient_buffer::TRANSIENT_LEN]>(),
            512
        );
        assert_eq!(
            size_of::<crate::commissioning::transient_buffer::DelayTimestampOffsets>(),
            514
        );
        assert_eq!(engine_step, 4_400);
        assert!(engine_step <= 4_400);
        assert_eq!(step_inner, 4_352);
        assert!(step_inner <= 4_352);
        assert_eq!(electrical_id, 640);
        assert!(electrical_id <= 640);
        assert!(electrical_id <= 720);
        assert_eq!(scheduled_step, 4_480);
        assert!(scheduled_step <= 4_480);
    }

    fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
        crate::state::tmc::tmc_channel0()
    }

    fn sample_inner_result(
        status: crate::commissioning::run_types::CommissionStatus,
    ) -> InnerResult {
        InnerResult {
            status,
            r_count_milli: 1706,
            l_count_micro: 1245,
            flux_p: 100,
            flux_i: 10,
            torque_p: 200,
            torque_i: 20,
            candidate_gains_source: crate::commissioning::analysis::CURRENT_GAINS_SOURCE_MEASURED,
            candidate_axis_split_source: crate::commissioning::analysis::AXIS_SPLIT_SOURCE_NONE,
            candidate_gains_tier:
                crate::commissioning::analysis::CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
            candidate_measured_axis_split_permille: 1000,
            candidate_applied_axis_split_permille: 1000,
            candidate_axis_split_clamped: 0,
            candidate_flux_p: 100,
            candidate_flux_i: 10,
            candidate_torque_p: 200,
            candidate_torque_i: 20,
            candidate_attempt: 0,
            lambda_us: 100,
            theta_e_us: 50,
            theta_source: 0,
            bandwidth_hz: 1000,
            inductance: crate::commissioning::types::InductanceEvidence::EMPTY,
            inner_warning_flags: 0,
            timing: [crate::commissioning::types::CommissionTimingSummary::NOT_RUN; 3],
            timing_summary: 0,
            resistance_selected_count_slope_milli: 1706,
            resistance_gain_path_count_slope_milli: 1706,
            resistance_axis0_count_slope_milli: 1700,
            resistance_axis1_count_slope_milli: 1712,
            resistance_axis0_intercept_count: 0,
            resistance_axis1_intercept_count: 0,
            resistance_axis0_rmse_permille: 0,
            resistance_axis1_rmse_permille: 0,
            resistance_selected_mask_axis0: 0b1111_1000,
            resistance_selected_mask_axis1: 0b1111_1000,
            resistance_axis0_signed_count_slope_milli: 1702,
            resistance_axis1_signed_count_slope_milli: 1710,
            resistance_axis0_signed_asymmetry_permille: 0,
            resistance_axis1_signed_asymmetry_permille: 0,
            resistance_axis0_drift_permille: 0,
            resistance_axis1_drift_permille: 0,
            resistance_status_flags_or: 0,
            resistance_warning_flags: 0,
            resistance_peak_abs_current_count: 1_440,
            resistance_max_abs_steady_mean_current_count: 1_280,
            resistance_current_ceiling_count: 1_600,
            resistance_power_stage_tripped: false,
            encoder_alignment_count: 0,
            encoder_alignment_electrical_residual_counts: 0,
            encoder_alignment_stability_counts: 0,
            encoder_alignment_movement_counts: 0,
            encoder_alignment_min_movement_counts: 0,
            encoder_alignment_counts_per_electrical_rev: 0,
            adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
            adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
            current_gains_source: crate::commissioning::analysis::CURRENT_GAINS_SOURCE_MEASURED,
            axis_split_source: crate::commissioning::analysis::AXIS_SPLIT_SOURCE_NONE,
            gains_tier: crate::commissioning::analysis::CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
            measured_axis_split_permille: 1000,
            applied_axis_split_permille: 1000,
            axis_split_clamped: 0,
            current_validation_axes: crate::commissioning::analysis::CURRENT_VALIDATION_AXIS_TORQUE,
            retry_budget_exhausted: 0,
            current_loop_failure_reason: crate::commissioning::analysis::CURRENT_LOOP_FAILURE_NONE,
            closed_loop_activation_status:
                crate::commissioning::run_types::CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN,
            closed_loop_activation_position_1: 0,
            closed_loop_activation_position_2: 0,
            closed_loop_activation_drift_count: 0,
            closed_loop_activation_threshold_count: 0,
            closed_loop_activation_runaway: 0,
            current_hold_status: crate::commissioning::analysis::HOLD_GATE_STATUS_NOT_RUN,
            current_hold_warning_flags: 0,
            current_hold_elapsed_us: 0,
            current_hold_requested_sample_period_us:
                crate::commissioning::analysis::HOLD_GATE_SAMPLE_PERIOD_US as u16,
            current_hold_sample_count: 0,
            current_hold_position_span_count: 0,
            current_hold_position_drift_count: 0,
            current_hold_torque_mean_count: 0,
            current_hold_torque_rms_count: 0,
            current_hold_torque_peak_to_peak_count: 0,
            current_hold_torque_crossing_count: 0,
            current_hold_flux_mean_count: 0,
            current_hold_flux_rms_count: 0,
            current_hold_flux_peak_to_peak_count: 0,
            current_hold_flux_crossing_count: 0,
            current_hold_status_flags_or: 0,
            current_hold_actionable_status_count: 0,
            current_validation_step_amplitude: 128,
            current_validation_flux_step_amplitude: 128,
            current_validation_torque_step_amplitude: 128,
            current_validation_pidout_limit: 2400,
            current_validation_current_limited: 422,
            current_validation_voltage_limited: 128,
            current_validation_max_p: 3474,
            current_settled_validation_count: 0,
            current_settled_validation:
                [crate::commissioning::types::CurrentValidationSettledSampleEvidence::EMPTY;
                    crate::commissioning::analysis::CURRENT_VALIDATION_SETTLED_MAX_SAMPLES],
            current_flux_validation_count: 0,
            current_flux_validation:
                [crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY;
                    crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
            current_torque_validation_count: 0,
            current_torque_validation:
                [crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY;
                    crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
        }
    }

    fn sample_commission_result(
        status: crate::commissioning::run_types::CommissionStatus,
    ) -> CommissionResult {
        CommissionResult {
            inner: sample_inner_result(status),
            velocity_p: 1152,
            velocity_i: 0,
            position_p: 640,
            position_i: 0,
            velocity_limit: 500_000,
            velocity_filter_hz: 0,
            torque_filter_hz: 0,
            position_filter_hz: 0,
            flux_filter_hz: 0,
        }
    }

    #[test]
    fn current_loop_terminal_path_uses_only_explicit_scheduling() {
        pollster::block_on(async {
            use foci_tmc4671::registers::{
                ABN_DECODER_PPR, ADC_I_SELECT, MOTOR_TYPE_N_POLE_PAIRS, PID_TORQUE_FLUX_LIMITS,
                PWM_SV_CHOP,
            };

            let mut engine = CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            );
            let EngineMode::Inner { phase, .. } = &mut engine.engine_mode;
            *phase = InnerPhase::ClosedLoopActivation {
                state: crate::commissioning::run_types::ClosedLoopActivationState::WriteGains,
                flux_p: crate::pid::p_gain(100),
                flux_i: crate::pid::i_gain(10),
                torque_p: crate::pid::p_gain(200),
                torque_i: crate::pid::i_gain(20),
                velocity_p: crate::pid::p_gain(1_152),
                velocity_i: crate::pid::i_gain(0),
                position_p: crate::pid::p_gain(640),
                position_i: crate::pid::i_gain(0),
                velocity_limit: 500_000,
                velocity_filter_hz: 0,
                torque_filter_hz: 0,
                position_filter_hz: 0,
                flux_filter_hz: 0,
                inner_result: Some(sample_inner_result(
                    crate::commissioning::run_types::CommissionStatus::Accepted,
                )),
                attempt: 0,
            };

            let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
            backend.current_limit_value = current_limit(2_816);
            backend.configured_physical_width = Some(16);
            let required_registers = [
                (PWM_SV_CHOP.addr(), 7),
                (MOTOR_TYPE_N_POLE_PAIRS.addr(), (2 << 16) | 50),
                (
                    ABN_DECODER_PPR.addr(),
                    backend.mechanical_encoder_quadrature_counts_per_rev_value,
                ),
                (ADC_I_SELECT.addr(), backend.tmc_config.adc_i_select),
                (
                    PID_TORQUE_FLUX_LIMITS.addr(),
                    backend.current_limit_value.register_value(),
                ),
            ];
            for (address, value) in required_registers {
                backend.registers.insert(address, value).ok();
            }

            for _ in 0..512 {
                match engine.step_scheduled(&mut backend).await {
                    StepResult::ReadyNow => {}
                    StepResult::At(deadline_us) => backend.elapsed_us_value = deadline_us,
                    StepResult::CommissionDone(result) => {
                        assert_eq!(
                            result.inner.status,
                            crate::commissioning::run_types::CommissionStatus::Accepted
                        );
                        return;
                    }
                    other => panic!("unexpected current-loop terminal result: {other:?}"),
                }
            }
            panic!("current-loop terminal path exceeded its explicit schedule bound");
        });
    }

    fn sample_adc_cal_result() -> AdcCalResult {
        AdcCalResult {
            adc_i0: 11,
            adc_i1: 13,
            encoder_count: 17,
            encoder_alignment_electrical_residual_counts: 0,
            encoder_alignment_stability_counts: 0,
            encoder_alignment_movement_counts: 0,
            encoder_alignment_min_movement_counts: 0,
            encoder_alignment_counts_per_electrical_rev: 0,
            adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
            adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        }
    }

    fn assert_trace_event(
        event: &CommissionTraceEvent,
        event_id: u16,
        engine_kind: EngineKind,
        level: TraceEventLevel,
        payload: [i32; 2],
    ) {
        assert_eq!(event.event_id, event_id);
        assert_eq!(event.engine_kind, engine_kind);
        assert_eq!(event.level, level);
        assert_eq!(event.payload, payload);
        assert_eq!(event.payload_count, 2);
    }

    fn assert_terminal_trace(
        mut engine: CommissioningEngine,
        result: StepResult,
        engine_kind: EngineKind,
        phase_id: CommissionPhase,
        terminal_status_code: u8,
        phase_level: TraceEventLevel,
        terminal_level: TraceEventLevel,
    ) {
        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
        engine.emit_trace_start(&mut backend);
        engine.emit_trace_after_step(&mut backend, &result);

        let events = &backend.trace_events;
        assert_eq!(events.len(), 4);
        assert_trace_event(
            &events[2],
            crate::trace::events::EVENT_COMMISSION_PHASE_END,
            engine_kind,
            phase_level,
            [i32::from(phase_id.to_u8()), i32::from(PHASE_END_OK)],
        );
        assert_trace_event(
            &events[3],
            crate::trace::events::EVENT_COMMISSION_ENGINE_TERMINAL,
            engine_kind,
            terminal_level,
            [i32::from(terminal_status_code), 0],
        );
    }

    #[fixture_test]
    async fn calibrate_constructor_uses_stored_gains_for_closed_loop_activation() {
        use core::sync::atomic::Ordering::Relaxed;

        let tmc_state = tmc_state();
        let outer = crate::pid::test_outer_gains(627, 1, 1434, 2);
        tmc_state.store_outer_gains(outer, Relaxed);
        tmc_state.velocity_limit_cfg.store(500_000, Relaxed);
        tmc_state.velocity_filter_hz.store(Some(11), Relaxed);
        tmc_state.torque_filter_hz.store(Some(13), Relaxed);
        tmc_state.position_filter_hz.store(Some(17), Relaxed);
        tmc_state.flux_filter_hz.store(Some(19), Relaxed);

        let inner = crate::pid::InnerLoopGains {
            flux_p: crate::pid::p_gain(711),
            flux_i: crate::pid::i_gain(2_544),
            torque_p: crate::pid::p_gain(711),
            torque_i: crate::pid::i_gain(2_544),
        };

        let engine =
            CommissioningEngine::new_calibrate_for_tmc_with_gains(0, tmc_state, Some(inner));

        let EngineMode::Inner {
            calibrate_entry_gains: Some(gains),
            ..
        } = engine.engine_mode
        else {
            panic!("calibrate constructor should snapshot entry gains");
        };

        assert_eq!(gains.inner, inner);
        assert_eq!(gains.outer, Some(outer));
        assert_eq!(gains.velocity_limit, 500_000);
        assert_eq!(gains.velocity_filter_hz, 11);
        assert_eq!(gains.torque_filter_hz, 13);
        assert_eq!(gains.position_filter_hz, 17);
        assert_eq!(gains.flux_filter_hz, 19);
    }

    #[test]
    fn engine_kind_matches_constructor() {
        assert_eq!(
            CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced
            )
            .kind(),
            EngineKind::Commission,
        );
        assert_eq!(
            CommissioningEngine::new_calibrate(0).kind(),
            EngineKind::Calibrate
        );
        assert_eq!(
            CommissioningEngine::new_selftest(0).kind(),
            EngineKind::Selftest
        );
    }

    #[test]
    fn commission_step_emits_engine_start_and_initial_phase_start() {
        pollster::block_on(async {
            let mut engine = CommissioningEngine::new_commission_with_trace_seq(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
                42,
            );
            let mut backend = crate::commission_dispatch::test_support::MockBackend::new();

            let _ = engine.step(&mut backend).await;

            let events = &backend.trace_events;
            assert_eq!(
                events[0].event_id,
                crate::trace::events::EVENT_COMMISSION_ENGINE_START
            );
            assert_eq!(events[0].engine_kind, EngineKind::Commission);
            assert_eq!(
                events[0].payload,
                [
                    crate::commissioning::run_types::CommissionProfile::Balanced.to_u8() as i32,
                    42,
                ]
            );
            assert_eq!(
                events[1].event_id,
                crate::trace::events::EVENT_COMMISSION_PHASE_START
            );
            assert_eq!(
                events[1].payload[0],
                crate::commissioning::run_types::CommissionPhase::AdcCalibrate.to_u8() as i32
            );
            assert_eq!(events[1].payload[1], 0);
        });
    }

    #[test]
    fn phase_changed_trace_ends_previous_phase_and_starts_next_sequence() {
        let mut engine = CommissioningEngine::new_commission_with_trace_seq(
            0,
            crate::commissioning::run_types::CommissionProfile::Balanced,
            12,
        );
        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();

        engine.emit_trace_start(&mut backend);
        engine.emit_trace_after_step(
            &mut backend,
            &StepResult::PhaseChanged(crate::commissioning::run_types::CommissionPhase::CoilCheck),
        );

        let events = &backend.trace_events;
        assert_eq!(events.len(), 4);
        assert_trace_event(
            &events[2],
            crate::trace::events::EVENT_COMMISSION_PHASE_END,
            EngineKind::Commission,
            TraceEventLevel::Info,
            [
                crate::commissioning::run_types::CommissionPhase::AdcCalibrate.to_u8() as i32,
                0,
            ],
        );
        assert_trace_event(
            &events[3],
            crate::trace::events::EVENT_COMMISSION_PHASE_START,
            EngineKind::Commission,
            TraceEventLevel::Info,
            [
                crate::commissioning::run_types::CommissionPhase::CoilCheck.to_u8() as i32,
                1,
            ],
        );
    }

    #[test]
    fn terminal_success_trace_covers_all_engine_paths() {
        assert_terminal_trace(
            CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            ),
            StepResult::CommissionDone(sample_commission_result(
                crate::commissioning::run_types::CommissionStatus::Accepted,
            )),
            EngineKind::Commission,
            crate::commissioning::run_types::CommissionPhase::AdcCalibrate,
            0,
            TraceEventLevel::Info,
            TraceEventLevel::Info,
        );
        assert_terminal_trace(
            CommissioningEngine::new_calibrate(0),
            StepResult::CalibrateDone(sample_adc_cal_result()),
            EngineKind::Calibrate,
            crate::commissioning::run_types::CommissionPhase::AdcCalibrate,
            0,
            TraceEventLevel::Info,
            TraceEventLevel::Info,
        );
        assert_terminal_trace(
            CommissioningEngine::new_selftest(0),
            StepResult::SelftestDone,
            EngineKind::Selftest,
            crate::commissioning::run_types::CommissionPhase::AdcCalibrate,
            0,
            TraceEventLevel::Info,
            TraceEventLevel::Info,
        );
    }

    #[test]
    fn failure_trace_ends_active_inner_phase_and_is_idempotent() {
        let mut engine = CommissioningEngine::new_commission_with_trace_seq(
            0,
            crate::commissioning::run_types::CommissionProfile::Balanced,
            21,
        );
        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
        let err = crate::commissioning::run_types::CommissionError::ChipResetDetected;

        engine.emit_trace_start(&mut backend);
        engine.emit_trace_after_step(&mut backend, &StepResult::InnerFailed(err));

        let status = err.status_code();
        let events = &backend.trace_events;
        assert_eq!(events.len(), 4);
        assert_trace_event(
            &events[2],
            crate::trace::events::EVENT_COMMISSION_PHASE_END,
            EngineKind::Commission,
            TraceEventLevel::Error,
            [
                crate::commissioning::run_types::CommissionPhase::AdcCalibrate.to_u8() as i32,
                i32::from(status),
            ],
        );
        assert_trace_event(
            &events[3],
            crate::trace::events::EVENT_COMMISSION_ENGINE_TERMINAL,
            EngineKind::Commission,
            TraceEventLevel::Error,
            [i32::from(status), 21],
        );

        engine.emit_trace_after_step(&mut backend, &StepResult::InnerFailed(err));
        assert_eq!(backend.trace_events.len(), 4);
    }

    #[test]
    fn calibrate_and_selftest_trace_start_use_zero_profile_or_mode() {
        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
        let mut calibrate = CommissioningEngine::new_calibrate_with_trace_seq(0, 31);
        calibrate.emit_trace_start(&mut backend);
        assert_trace_event(
            &backend.trace_events[0],
            crate::trace::events::EVENT_COMMISSION_ENGINE_START,
            EngineKind::Calibrate,
            TraceEventLevel::Info,
            [0, 31],
        );

        backend.trace_events.clear();
        let mut selftest = CommissioningEngine::new_selftest_with_trace_seq(0, 32);
        selftest.emit_trace_start(&mut backend);
        assert_trace_event(
            &backend.trace_events[0],
            crate::trace::events::EVENT_COMMISSION_ENGINE_START,
            EngineKind::Selftest,
            TraceEventLevel::Info,
            [0, 32],
        );
    }

    #[test]
    fn warning_terminal_statuses_emit_warn_level() {
        assert_terminal_trace(
            CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            ),
            StepResult::CommissionDone(sample_commission_result(
                crate::commissioning::run_types::CommissionStatus::AcceptedWithWarnings,
            )),
            EngineKind::Commission,
            crate::commissioning::run_types::CommissionPhase::AdcCalibrate,
            crate::commissioning::run_types::CommissionStatus::AcceptedWithWarnings.to_u8(),
            TraceEventLevel::Info,
            TraceEventLevel::Warn,
        );
    }

    #[fixture_test]
    async fn step_restores_safe_state_when_shutdown_requested_mid_inner() {
        use core::sync::atomic::Ordering;
        let mut engine = CommissioningEngine::new_commission(
            0,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        );
        {
            let EngineMode::Inner { phase, .. } = &mut engine.engine_mode;
            let data = inner::ElectricalIdentificationData::new(
                512,
                crate::commission_dispatch::test_support::current_limit(2816),
            );
            *phase = InnerPhase::ElectricalIdentification {
                state: inner::ElectricalIdentificationState::InductanceDisable { deadline_us: 20 },
                data,
            };
        }
        let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
        backend.shutdown_requested = true;
        backend.enable_pin = true;
        tmc_state().motor_armed.store(true, Ordering::Relaxed);

        let result = engine.step(&mut backend).await;

        assert!(matches!(
            result,
            crate::commissioning::types::StepResult::InnerFailed(
                crate::commissioning::run_types::CommissionError::Shutdown,
            )
        ));
        assert!(!backend.enable_pin, "shutdown abort must lower enable pin");
        assert!(
            !tmc_state().motor_armed.load(Ordering::Relaxed),
            "shutdown abort must gate step processing before reporting failure"
        );
    }

    #[test]
    fn shutdown_during_resistance_emits_current_evidence() {
        pollster::block_on(async {
            let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
                .lock()
                .await;
            let mut engine = CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            );
            let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
            backend.tmc_config.resistance_max_expected_current_count = 321;
            let profile = backend
                .tmc_config
                .resistance_profile(backend.tmc_config.resistance_scale_metadata_validated);
            {
                let EngineMode::Inner { phase, .. } = &mut engine.engine_mode;
                *phase = InnerPhase::ElectricalIdentification {
                    state: inner::ElectricalIdentificationState::ResistanceIdentify {
                        runner: crate::resistance_identification::ResistanceRunner::new(
                            crate::resistance_identification::ResistanceRunMode::CommissioningManagedEnable,
                            profile,
                            0,
                        )
                        .unwrap(),
                    },
                    data: inner::ElectricalIdentificationData::new(
                        512,
                        crate::commission_dispatch::test_support::current_limit(2816),
                    ),
                };
            }
            backend.shutdown_requested = true;
            backend.enable_pin = true;

            let result = engine.step(&mut backend).await;

            assert!(matches!(
                result,
                crate::commissioning::types::StepResult::InnerFailed(
                    crate::commissioning::run_types::CommissionError::Shutdown,
                )
            ));
            let diagnostics = engine.take_diagnostics();
            let current = diagnostics
                .iter()
                .find(|event| event.code == 40)
                .expect("shutdown resistance current diagnostic");
            assert_eq!(current.value0, 0);
            assert_eq!(current.value1, 0);
            assert_eq!(current.value2, 321);
            assert_eq!(current.status, 0);
        });
    }

    #[test]
    fn shutdown_during_inductance_restore_retains_completed_timing() {
        pollster::block_on(async {
            let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
                .lock()
                .await;
            let mut engine = CommissioningEngine::new_commission(
                0,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            );
            let timing = capture_timing::CaptureTimingEvidence {
                requested_period_us: 100,
                valid_samples: 7,
                missed_samples: 0,
                max_consecutive_misses: 0,
                max_lateness_us: 10,
                max_interval_us: 110,
                max_poll_wall_us: 15,
                max_spi_wall_us: 8,
            };
            {
                let EngineMode::Inner { phase, .. } = &mut engine.engine_mode;
                let mut data = inner::ElectricalIdentificationData::new(
                    512,
                    crate::commission_dispatch::test_support::current_limit(2816),
                );
                data.timing_states = crate::commissioning::types::COMMISSION_TIMING_REJECTED << 2;
                *phase = InnerPhase::ElectricalIdentification {
                    state: inner::ElectricalIdentificationState::InductanceRestore {
                        operation: inner::InductanceRestoreOperation::RetainedUqUdExt,
                        primary_error: None,
                        evidence: Some(crate::commissioning::types::InductanceEvidence::EMPTY),
                        timing: Some(timing),
                        timing_accepted: true,
                    },
                    data,
                };
            }
            let mut backend = crate::commission_dispatch::test_support::MockBackend::new();
            backend.shutdown_requested = true;
            backend.enable_pin = true;

            let result = engine.step(&mut backend).await;

            assert!(matches!(
                result,
                crate::commissioning::types::StepResult::InnerFailed(
                    crate::commissioning::run_types::CommissionError::Shutdown,
                )
            ));
            assert!(!backend.enable_pin);
            assert!(matches!(
                backend.spi_log.first(),
                Some(SpiOp::EnablePin(false))
            ));
            assert!(
                backend.delay_us_log.is_empty(),
                "shutdown snapshot must not delay before GPIO-first restore"
            );
            let diagnostics = engine.take_diagnostics();
            let header = diagnostics
                .iter()
                .find(|event| event.code == 36)
                .expect("inductance restore timing diagnostic");
            assert_eq!(header.value0 >> 16, 7);
            assert_eq!((header.value1 >> 24) & 0x03, 2);
        });
    }
}

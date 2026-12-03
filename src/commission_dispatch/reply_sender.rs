//! Commissioning-family reply emitters that write through an ankyra reply sender.
//!
//! Each board's generated `_ankyra_config::Sender` implements [`SendReply`] for every reply
//! payload, so the emitters are generic over it and the boards only name their own sender.

use ::ankyra::SendReply;

use crate::ankyra::replies;
use crate::commission_dispatch::{CommissionReplySink, ReplyPayload};
use crate::commissioning::run_types::CommissionPhase;
use crate::commissioning::types::GainFloorCaptureTiming;
use crate::trace::sampling::TraceMode;

/// A reply sender that can emit every commissioning-family reply payload.
pub trait CommissionReplySender:
    SendReply<replies::FociCalibrateResult>
    + SendReply<replies::FociClosedLoopActivation>
    + SendReply<replies::FociCommissionDetail>
    + SendReply<replies::FociCommissionDone>
    + SendReply<replies::FociCommissionPhase>
    + SendReply<replies::FociCommissionPlantGain>
    + SendReply<replies::FociCommissionTiming>
    + SendReply<replies::FociCurrentLoopFilters>
    + SendReply<replies::FociCurrentLoopHold>
    + SendReply<replies::FociCurrentLoopRun>
    + SendReply<replies::FociCurrentValidationAxis>
    + SendReply<replies::FociGainFloorTiming>
    + SendReply<replies::FociInductanceEstimate>
    + SendReply<replies::FociInductanceFrame>
    + SendReply<replies::FociInductanceRun>
    + SendReply<replies::FociResistanceAxis>
    + SendReply<replies::FociResistanceRun>
    + SendReply<replies::FociSelftestDone>
    + SendReply<replies::FociSelftestResult>
    + SendReply<replies::FociTraceModeState>
{
}

impl<S> CommissionReplySender for S where
    S: SendReply<replies::FociCalibrateResult>
        + SendReply<replies::FociClosedLoopActivation>
        + SendReply<replies::FociCommissionDetail>
        + SendReply<replies::FociCommissionDone>
        + SendReply<replies::FociCommissionPhase>
        + SendReply<replies::FociCommissionPlantGain>
        + SendReply<replies::FociCommissionTiming>
        + SendReply<replies::FociCurrentLoopFilters>
        + SendReply<replies::FociCurrentLoopHold>
        + SendReply<replies::FociCurrentLoopRun>
        + SendReply<replies::FociCurrentValidationAxis>
        + SendReply<replies::FociGainFloorTiming>
        + SendReply<replies::FociInductanceEstimate>
        + SendReply<replies::FociInductanceFrame>
        + SendReply<replies::FociInductanceRun>
        + SendReply<replies::FociResistanceAxis>
        + SendReply<replies::FociResistanceRun>
        + SendReply<replies::FociSelftestDone>
        + SendReply<replies::FociSelftestResult>
        + SendReply<replies::FociTraceModeState>
{
}

/// Commissioning reply sink backed by an ankyra reply sender.
pub struct SenderReplySink<'a, S> {
    sender: &'a mut S,
}

impl<'a, S> SenderReplySink<'a, S> {
    /// Wrap a reply sender.
    pub fn new(sender: &'a mut S) -> Self {
        Self { sender }
    }
}

impl<S: CommissionReplySender> CommissionReplySink for SenderReplySink<'_, S> {
    fn foci_commission_timing(&mut self, report: crate::tmc_diagnostics::CommissionTimingReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCommissionTiming,
            oid: u8 = report.oid,
            method: u8 = report.method,
            status: u8 = report.status,
            requested_period_us: u16 = report.requested_period_us,
            valid_samples: u16 = report.valid_samples,
            missed_samples: u16 = report.missed_samples,
            max_consecutive_misses: u8 = report.max_consecutive_misses,
            max_lateness_us: u32 = report.max_lateness_us,
            max_interval_us: u32 = report.max_interval_us,
            max_poll_wall_us: u32 = report.max_poll_wall_us,
            max_spi_wall_us: u32 = report.max_spi_wall_us,
        );
    }

    fn foci_commission_plant_gain(&mut self, oid: u8, plant_gain_milli: u32) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCommissionPlantGain,
            oid: u8 = oid,
            plant_gain_milli: u32 = plant_gain_milli,
        );
    }

    fn foci_gain_floor_timing(&mut self, oid: u8, timing: GainFloorCaptureTiming) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociGainFloorTiming,
            oid: u8 = oid,
            capture: u8 = timing.capture_index,
            result: u8 = timing.result,
            dropped_slots: u8 = timing.dropped_slots,
            valid_samples: u8 = timing.valid_samples,
            first_dropped_slot: u8 = timing.first_dropped_slot,
            max_lateness_us: u32 = timing.max_lateness_us,
            max_service_us: u32 = timing.max_service_us,
            max_spi_wall_us: u32 = timing.max_spi_wall_us,
            analog_spans: u32 = timing.interference.analog_spans,
            analog_busy_us: u32 = timing.interference.analog_busy_us,
            usb_spans: u32 = timing.interference.usb_spans,
            usb_busy_us: u32 = timing.interference.usb_busy_us,
        );
    }

    fn foci_commission_done(&mut self, report: replies::FociCommissionDone) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCommissionDone,
            oid: u8 = report.oid,
            status: u8 = report.status,
            r_count_milli: u32 = report.r_count_milli,
            l_count_micro: u32 = report.l_count_micro,
            flux_p: u16 = report.flux_p,
            flux_i: u16 = report.flux_i,
            torque_p: u16 = report.torque_p,
            torque_i: u16 = report.torque_i,
            lambda_us: u32 = report.lambda_us,
            theta_e_us: u32 = report.theta_e_us,
            theta_source: u8 = report.theta_source,
            bandwidth_hz: u16 = report.bandwidth_hz,
            velocity_p: u16 = report.velocity_p,
            velocity_i: u16 = report.velocity_i,
            position_p: u16 = report.position_p,
            inner_warning_flags: u8 = report.inner_warning_flags,
            timing_summary: u32 = report.timing_summary,
        );
    }

    fn foci_commission_detail(&mut self, oid: u8, event: crate::selftest::CommissionDiagnostic) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCommissionDetail,
            oid: u8 = oid,
            phase: u8 = event.phase,
            code: u8 = event.code,
            status: u8 = event.status,
            value0: u32 = event.value0,
            value1: u32 = event.value1,
            value2: u32 = event.value2,
        );
    }

    fn foci_commission_phase(&mut self, oid: u8, phase: u8, status: u8) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCommissionPhase,
            oid: u8 = oid,
            phase: u8 = phase,
            status: u8 = status,
        );
    }

    fn foci_resistance_run(&mut self, report: crate::tmc_diagnostics::ResistanceRunReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociResistanceRun,
            oid: u8 = report.oid,
            status: u8 = report.status,
            selected_r_count_slope_milli: i32 = report.selected_r_count_slope_milli,
            gain_path_count_slope_milli: i32 = report.gain_path_count_slope_milli,
            warning_flags: u32 = report.warning_flags,
            status_flags_or: u32 = report.status_flags_or,
            peak_abs_current_count: u16 = report.peak_abs_current_count,
            max_abs_steady_mean_current_count: u16 = report.max_abs_steady_mean_current_count,
            current_ceiling_count: u16 = report.current_ceiling_count,
            power_stage_tripped: u8 = u8::from(report.power_stage_tripped),
            pwm_maxcnt_readback: u16 = report.pwm_maxcnt_readback,
            bbm_readback: u16 = report.bbm_readback,
            dsadc_mdec_readback: u32 = report.dsadc_mdec_readback,
            pwm_sv_chop_readback: u32 = report.pwm_sv_chop_readback,
        );
    }

    fn foci_resistance_axis(&mut self, report: crate::tmc_diagnostics::ResistanceAxisReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociResistanceAxis,
            oid: u8 = report.oid,
            electrical_axis: u8 = report.electrical_axis,
            phi_e_ext: u16 = report.phi_e_ext,
            r_count_slope_milli: i32 = report.r_count_slope_milli,
            intercept_count: i32 = report.intercept_count,
            rmse_permille: u16 = report.rmse_permille,
            selected_mask: u16 = report.selected_mask,
            excluded_point_mask: u16 = report.excluded_point_mask,
            selected_count: u8 = report.selected_count,
            signed_count_slope_milli: i32 = report.signed_count_slope_milli,
            signed_asymmetry_permille: u16 = report.signed_asymmetry_permille,
            drift_permille: u16 = report.drift_permille,
            warning_flags: u32 = report.warning_flags,
        );
    }

    fn foci_inductance_run(&mut self, report: crate::tmc_diagnostics::InductanceRunReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociInductanceRun,
            oid: u8 = report.oid,
            source: u8 = report.source,
            status: u8 = report.status,
            warning_flags: u16 = report.warning_flags,
            ud_count: i16 = report.ud_count,
            realized_frequency_millihz: u32 = report.realized_frequency_millihz,
            elapsed_us: u32 = report.elapsed_us,
            openloop_phi_delta_counts: u32 = report.openloop_phi_delta_counts,
            sample_count: u16 = report.sample_count,
            encoder_delta_counts: i32 = report.encoder_delta_counts,
            status_flags_or: u32 = report.status_flags_or,
            ramp_entry_velocity: i32 = report.ramp_entry_velocity,
            ramp_wait_us: u32 = report.ramp_wait_us,
            ramp_polls: u16 = report.ramp_polls,
        );
    }

    fn foci_inductance_frame(&mut self, report: crate::tmc_diagnostics::InductanceFrameReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociInductanceFrame,
            oid: u8 = report.oid,
            id_mean_milli_count: i32 = report.id_mean_milli_count,
            iq_mean_milli_count: i32 = report.iq_mean_milli_count,
            id_rms_milli_count: u32 = report.id_rms_milli_count,
            iq_rms_milli_count: u32 = report.iq_rms_milli_count,
            drift_permille: u16 = report.drift_permille,
            zero_id_mean_milli_count: i32 = report.zero_id_mean_milli_count,
            zero_iq_mean_milli_count: i32 = report.zero_iq_mean_milli_count,
        );
    }

    fn foci_inductance_estimate(
        &mut self,
        report: crate::tmc_diagnostics::InductanceEstimateReport,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociInductanceEstimate,
            oid: u8 = report.oid,
            x_average_count_ratio_milli: u32 = report.x_average_count_ratio_milli,
            x_d_count_ratio_milli: u32 = report.x_d_count_ratio_milli,
            x_q_count_ratio_milli: u32 = report.x_q_count_ratio_milli,
            saliency_status: u8 = report.saliency_status,
            saliency_permille: u16 = report.saliency_permille,
            x_mag_nominal_count_ratio_milli: u32 = report.x_mag_nominal_count_ratio_milli,
            x_mag_shift_minus_permille: u16 = report.x_mag_shift_minus_permille,
            x_mag_shift_plus_permille: u16 = report.x_mag_shift_plus_permille,
            x_mag_vs_quad_permille: u16 = report.x_mag_vs_quad_permille,
        );
    }

    fn foci_current_loop_hold(&mut self, report: crate::tmc_diagnostics::CurrentLoopHoldReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCurrentLoopHold,
            oid: u8 = report.oid,
            hold_status: u8 = report.hold_status,
            warning_flags: u16 = report.warning_flags,
            elapsed_us: u32 = report.elapsed_us,
            requested_sample_period_us: u16 = report.requested_sample_period_us,
            sample_count: u8 = report.sample_count,
            position_span_count: u16 = report.position_span_count,
            position_drift_count: u16 = report.position_drift_count,
            torque_mean_count: i16 = report.torque_mean_count,
            torque_rms_count: u16 = report.torque_rms_count,
            torque_peak_to_peak_count: u16 = report.torque_peak_to_peak_count,
            torque_crossing_count: u8 = report.torque_crossing_count,
            flux_mean_count: i16 = report.flux_mean_count,
            flux_rms_count: u16 = report.flux_rms_count,
            flux_peak_to_peak_count: u16 = report.flux_peak_to_peak_count,
            flux_crossing_count: u8 = report.flux_crossing_count,
            status_flags_or: u32 = report.status_flags_or,
            actionable_status_count: u8 = report.actionable_status_count,
        );
    }

    fn foci_closed_loop_activation(
        &mut self,
        report: crate::tmc_diagnostics::ClosedLoopActivationReport,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociClosedLoopActivation,
            oid: u8 = report.oid,
            entry_status: u8 = report.entry_status,
            position_1: i32 = report.position_1,
            position_2: i32 = report.position_2,
            drift_count: u16 = report.drift_count,
            threshold_count: u16 = report.threshold_count,
            runaway: u8 = report.runaway,
        );
    }

    fn foci_current_loop_filters(
        &mut self,
        report: crate::tmc_diagnostics::CurrentLoopFiltersReport,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCurrentLoopFilters,
            oid: u8 = report.oid,
            velocity_filter_hz: u16 = report.velocity_filter_hz,
            torque_filter_hz: u16 = report.torque_filter_hz,
            position_filter_hz: u16 = report.position_filter_hz,
            flux_filter_hz: u16 = report.flux_filter_hz,
        );
    }

    fn foci_current_loop_run(&mut self, report: crate::tmc_diagnostics::CurrentLoopRunReport) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCurrentLoopRun,
            oid: u8 = report.oid,
            status: u8 = report.status,
            gains_source: u8 = report.gains_source,
            candidate_gains_source: u8 = report.candidate_gains_source,
            axis_split_source: u8 = report.axis_split_source,
            candidate_axis_split_source: u8 = report.candidate_axis_split_source,
            gains_tier: u8 = report.gains_tier,
            candidate_gains_tier: u8 = report.candidate_gains_tier,
            measured_axis_split_permille: u16 = report.measured_axis_split_permille,
            candidate_measured_axis_split_permille: u16 =
                report.candidate_measured_axis_split_permille,
            applied_axis_split_permille: u16 = report.applied_axis_split_permille,
            candidate_applied_axis_split_permille: u16 =
                report.candidate_applied_axis_split_permille,
            axis_split_clamped: u8 = report.axis_split_clamped,
            candidate_axis_split_clamped: u8 = report.candidate_axis_split_clamped,
            candidate_flux_p: u16 = report.candidate_flux_p,
            candidate_flux_i: u16 = report.candidate_flux_i,
            candidate_torque_p: u16 = report.candidate_torque_p,
            candidate_torque_i: u16 = report.candidate_torque_i,
            candidate_attempt: u8 = report.candidate_attempt,
            current_validation_axes: u8 = report.current_validation_axes,
            flux_validation_sample_count: u8 = report.flux_validation_sample_count,
            torque_validation_sample_count: u8 = report.torque_validation_sample_count,
            retry_budget_exhausted: u8 = report.retry_budget_exhausted,
            failure_reason: u8 = report.failure_reason,
        );
    }

    fn foci_current_validation_axis(
        &mut self,
        report: crate::tmc_diagnostics::CurrentValidationAxisReport,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCurrentValidationAxis,
            oid: u8 = report.oid,
            axis: u8 = report.axis,
            sample_index: u8 = report.sample_index,
            status: u8 = report.status,
            attempt: u8 = report.attempt,
            target: i16 = report.target,
            sample_delay_ms: u16 = report.sample_delay_ms,
            positive_response_permille: u16 = report.positive_response_permille,
            negative_response_permille: u16 = report.negative_response_permille,
            cross_axis_permille: u16 = report.cross_axis_permille,
            cross_axis_peak_permille: u16 = report.cross_axis_peak_permille,
            voltage_output_permille: u16 = report.voltage_output_permille,
            encoder_delta_counts: u16 = report.encoder_delta_counts,
            positive_encoder_delta_counts: i32 = report.positive_encoder_delta_counts,
            negative_encoder_delta_counts: i32 = report.negative_encoder_delta_counts,
            status_flags_or: u32 = report.status_flags_or,
        );
    }

    fn foci_calibrate_result(
        &mut self,
        oid: u8,
        status: u8,
        result: &crate::commissioning::types::AdcCalResult,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociCalibrateResult,
            oid: u8 = oid,
            status: u8 = status,
            adc_i0: u16 = result.adc_i0,
            adc_i1: u16 = result.adc_i1,
            encoder_count: u32 = result.encoder_count,
        );
    }

    fn foci_selftest_result(
        &mut self,
        oid: u8,
        stage: u8,
        value: crate::selftest::SelftestStageValue,
    ) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociSelftestResult,
            oid: u8 = oid,
            stage: u8 = stage,
            status: u8 = value.status,
            value: u32 = value.value,
        );
    }

    fn foci_selftest_done(&mut self, oid: u8, status: u8) {
        ::ankyra::klipper_reply_from!(
            &mut *self.sender,
            replies::FociSelftestDone,
            oid: u8 = oid,
            status: u8 = status,
        );
    }
}

/// Emit terminal commissioning-family replies through `sender`.
pub fn emit_terminal_reply<S: CommissionReplySender>(
    sender: &mut S,
    channel: u8,
    payload: ReplyPayload,
) {
    let mut sink = SenderReplySink::new(sender);
    crate::commission_dispatch::emit_terminal_reply(&mut sink, channel, payload);
}

/// Emit a `FociCommissionPhase` reply for a phase transition through `sender`.
pub fn emit_phase_reply<S: CommissionReplySender>(
    sender: &mut S,
    oid: u8,
    phase_id: CommissionPhase,
) {
    let mut sink = SenderReplySink::new(sender);
    crate::commission_dispatch::emit_phase_reply(&mut sink, oid, phase_id);
}

/// Emit the live trace mode after the control task applied a `foci_set_trace_mode` request.
pub fn emit_trace_mode_state<S: SendReply<replies::FociTraceModeState>>(
    sender: &mut S,
    oid: u8,
    mode: TraceMode,
) {
    ::ankyra::klipper_reply_from!(
        sender,
        replies::FociTraceModeState,
        oid: u8 = oid,
        mode: u8 = mode as u8,
    );
}

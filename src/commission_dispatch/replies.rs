//! Shared commissioning reply emission.

use crate::ankyra::replies::FociCommissionDone;
use crate::commission_dispatch::ReplyPayload;
use crate::commissioning::analysis::{CURRENT_AXIS_FLUX, CURRENT_AXIS_TORQUE};
use crate::commissioning::run_types::CommissionPhase;
use crate::commissioning::types::{
    AdcCalResult, CommissionResult, CurrentValidationAxisEvidence, GainFloorCaptureTiming,
    GainFloorTimingLog, INDUCTANCE_SOURCE_NONE, InnerResult,
};
use crate::selftest::{CommissionDiagnostic, CommissionDiagnostics, SelftestStageValue};
use crate::tmc_diagnostics::{
    ClosedLoopActivationReport, CommissionTimingReport, CurrentLoopFiltersReport,
    CurrentLoopHoldReport, CurrentLoopRunReport, CurrentValidationAxisReport,
    InductanceEstimateReport, InductanceFrameReport, InductanceRunReport, ResistanceAxisReport,
    ResistanceRunReport,
};

const RESISTANCE_AXIS0_PHI_E_EXT: u16 = 0;

const RESISTANCE_AXIS1_PHI_E_EXT: u16 = 16_384;

/// Board-local sink for commissioning-family Klipper replies.
pub trait CommissionReplySink {
    fn foci_commission_detail(&mut self, oid: u8, event: CommissionDiagnostic);

    fn foci_commission_phase(&mut self, oid: u8, phase: u8, status: u8);

    /// Emit timing-quality evidence for one commissioning electrical method.
    fn foci_commission_timing(&mut self, report: CommissionTimingReport);

    /// Emit the slot timing and interference counters for one gain-floor capture.
    fn foci_gain_floor_timing(&mut self, oid: u8, timing: GainFloorCaptureTiming);

    /// Emit the identified plant gain in milli-units; 0 means not measured.
    fn foci_commission_plant_gain(&mut self, oid: u8, plant_gain_milli: u32);

    /// Emit the terminal commissioning result with the gains `FOCI_SETUP` persists.
    fn foci_commission_done(&mut self, report: FociCommissionDone);

    /// Emit resistance-identification per-run evidence.
    fn foci_resistance_run(&mut self, report: ResistanceRunReport);

    /// Emit one resistance-identification per-axis fit result.
    fn foci_resistance_axis(&mut self, report: ResistanceAxisReport);

    fn foci_inductance_run(&mut self, report: InductanceRunReport);

    fn foci_inductance_frame(&mut self, report: InductanceFrameReport);

    fn foci_inductance_estimate(&mut self, report: InductanceEstimateReport);

    fn foci_current_loop_hold(&mut self, report: CurrentLoopHoldReport);

    fn foci_closed_loop_activation(&mut self, report: ClosedLoopActivationReport);

    fn foci_current_loop_filters(&mut self, report: CurrentLoopFiltersReport);

    fn foci_current_loop_run(&mut self, report: CurrentLoopRunReport);

    fn foci_current_validation_axis(&mut self, report: CurrentValidationAxisReport);

    fn foci_calibrate_result(&mut self, oid: u8, status: u8, result: &AdcCalResult);

    fn foci_selftest_result(&mut self, oid: u8, stage: u8, value: SelftestStageValue);

    fn foci_selftest_done(&mut self, oid: u8, status: u8);
}

/// Emit all Klipper replies represented by one terminal commissioning payload.
pub fn emit_terminal_reply<S: CommissionReplySink>(
    sink: &mut S,
    _channel: u8,
    payload: ReplyPayload,
) {
    match payload {
        ReplyPayload::CommissionPhase {
            oid,
            phase,
            status,
            diagnostics,
            gain_floor_timing,
        } => {
            emit_commission_diagnostics(sink, oid, &diagnostics);
            emit_gain_floor_timing(sink, oid, &gain_floor_timing);
            sink.foci_commission_phase(oid, phase, status);
        }
        ReplyPayload::CalibrateResult {
            oid,
            status,
            result,
            diagnostics,
        } => {
            emit_commission_diagnostics(sink, oid, &diagnostics);
            sink.foci_calibrate_result(oid, status, &result);
        }
        ReplyPayload::CommissionResult {
            oid,
            status,
            result,
            gain_floor_timing,
        } => {
            let inner = &result.inner;
            sink.foci_resistance_axis(commission_resistance_axis_report(
                oid,
                0,
                RESISTANCE_AXIS0_PHI_E_EXT,
                inner,
            ));
            sink.foci_resistance_axis(commission_resistance_axis_report(
                oid,
                1,
                RESISTANCE_AXIS1_PHI_E_EXT,
                inner,
            ));
            sink.foci_resistance_run(commission_resistance_run_report(oid, inner));
            emit_inductance_evidence(sink, oid, inner);
            emit_current_loop_evidence(sink, oid, status, &result);
            for (method, summary) in inner.inductance_run.timing.iter().copied().enumerate() {
                sink.foci_commission_timing(commission_timing_report(oid, method as u8, summary));
            }
            emit_gain_floor_timing(sink, oid, &gain_floor_timing);
            sink.foci_commission_plant_gain(oid, result.plant_gain_milli);
            sink.foci_commission_done(commission_done_reply(oid, status, &result));
        }
        ReplyPayload::Selftest {
            oid,
            results,
            diagnostics,
            done_status,
        } => {
            emit_commission_diagnostics(sink, oid, &diagnostics);
            for (stage, value) in results.iter() {
                sink.foci_selftest_result(oid, stage, value);
            }
            sink.foci_selftest_done(oid, done_status);
        }
    }
}

fn emit_gain_floor_timing<S: CommissionReplySink>(sink: &mut S, oid: u8, log: &GainFloorTimingLog) {
    for timing in log {
        sink.foci_gain_floor_timing(oid, *timing);
    }
}

fn commission_timing_report(
    oid: u8,
    method: u8,
    summary: crate::commissioning::types::CommissionTimingSummary,
) -> CommissionTimingReport {
    let evidence = summary.evidence;
    CommissionTimingReport {
        oid,
        method,
        status: summary.status,
        requested_period_us: evidence.requested_period_us,
        valid_samples: evidence.valid_samples,
        missed_samples: evidence.missed_samples,
        max_consecutive_misses: evidence.max_consecutive_misses,
        max_lateness_us: evidence.max_lateness_us,
        max_interval_us: evidence.max_interval_us,
        max_poll_wall_us: evidence.max_poll_wall_us,
        max_spi_wall_us: evidence.max_spi_wall_us,
    }
}

/// Emit a phase-transition reply with success status.
pub fn emit_phase_reply<S: CommissionReplySink>(sink: &mut S, oid: u8, phase_id: CommissionPhase) {
    sink.foci_commission_phase(oid, phase_id.to_u8(), 0);
}

fn emit_commission_diagnostics<S: CommissionReplySink>(
    sink: &mut S,
    oid: u8,
    diagnostics: &CommissionDiagnostics,
) {
    for priority in [true, false] {
        for event in diagnostics.iter() {
            let is_electrical_timing = event.phase
                == CommissionPhase::ElectricalIdentification.to_u8()
                && matches!(event.code, 34..=41);
            if is_electrical_timing == priority {
                sink.foci_commission_detail(oid, event);
            }
        }
    }
}

fn commission_resistance_run_report(oid: u8, inner: &InnerResult) -> ResistanceRunReport {
    ResistanceRunReport {
        oid,
        status: 0,
        selected_r_count_slope_milli: inner.resistance.selected_count_slope_milli,
        gain_path_count_slope_milli: inner.resistance.gain_path_count_slope_milli,
        warning_flags: inner.resistance.warning_flags,
        status_flags_or: inner.resistance.status_flags_or,
        peak_abs_current_count: inner.resistance.peak_abs_current_count,
        max_abs_steady_mean_current_count: inner.resistance.max_abs_steady_mean_current_count,
        current_ceiling_count: inner.resistance.current_ceiling_count,
        power_stage_tripped: inner.resistance.power_stage_tripped,
        pwm_maxcnt_readback: 0,
        bbm_readback: 0,
        dsadc_mdec_readback: 0,
        pwm_sv_chop_readback: 0,
    }
}

fn commission_resistance_axis_report(
    oid: u8,
    electrical_axis: u8,
    phi_e_ext: u16,
    inner: &InnerResult,
) -> ResistanceAxisReport {
    let (r_count_slope_milli, intercept_count, rmse_permille, selected_mask) = match electrical_axis
    {
        0 => (
            inner.resistance.axis0_count_slope_milli,
            inner.resistance.axis0_intercept_count,
            inner.resistance.axis0_rmse_permille,
            inner.resistance.selected_mask_axis0,
        ),
        _ => (
            inner.resistance.axis1_count_slope_milli,
            inner.resistance.axis1_intercept_count,
            inner.resistance.axis1_rmse_permille,
            inner.resistance.selected_mask_axis1,
        ),
    };
    let (signed_count_slope_milli, signed_asymmetry_permille, drift_permille) =
        match electrical_axis {
            0 => (
                inner.resistance.axis0_signed_count_slope_milli,
                inner.resistance.axis0_signed_asymmetry_permille,
                inner.resistance.axis0_drift_permille,
            ),
            _ => (
                inner.resistance.axis1_signed_count_slope_milli,
                inner.resistance.axis1_signed_asymmetry_permille,
                inner.resistance.axis1_drift_permille,
            ),
        };

    ResistanceAxisReport {
        oid,
        electrical_axis,
        phi_e_ext,
        r_count_slope_milli,
        intercept_count,
        rmse_permille,
        selected_mask,
        excluded_point_mask: 0,
        selected_count: 0,
        signed_count_slope_milli,
        signed_asymmetry_permille,
        drift_permille,
        warning_flags: 0,
    }
}

fn emit_inductance_evidence<S: CommissionReplySink>(sink: &mut S, oid: u8, inner: &InnerResult) {
    let evidence = inner.inductance_run.inductance;
    if evidence.run.source == INDUCTANCE_SOURCE_NONE || evidence.run.sample_count == 0 {
        return;
    }

    sink.foci_inductance_run(InductanceRunReport {
        oid,
        source: evidence.run.source,
        status: evidence.run.status,
        warning_flags: evidence.run.warning_flags,
        ud_count: evidence.run.ud_count,
        realized_frequency_millihz: evidence.run.realized_frequency_millihz,
        elapsed_us: evidence.run.elapsed_us,
        openloop_phi_delta_counts: evidence.run.openloop_phi_delta_counts,
        sample_count: evidence.run.sample_count,
        encoder_delta_counts: evidence.run.encoder_delta_counts,
        status_flags_or: evidence.run.status_flags_or,
        ramp_entry_velocity: evidence.run.ramp.entry_velocity,
        ramp_wait_us: evidence.run.ramp.wait_us,
        ramp_polls: evidence.run.ramp.polls,
    });
    sink.foci_inductance_frame(InductanceFrameReport {
        oid,
        id_mean_milli_count: evidence.frame.id_mean_milli_count,
        iq_mean_milli_count: evidence.frame.iq_mean_milli_count,
        id_rms_milli_count: evidence.frame.id_rms_milli_count,
        iq_rms_milli_count: evidence.frame.iq_rms_milli_count,
        drift_permille: evidence.frame.drift_permille,
        zero_id_mean_milli_count: evidence.frame.zero_id_mean_milli_count,
        zero_iq_mean_milli_count: evidence.frame.zero_iq_mean_milli_count,
    });
    sink.foci_inductance_estimate(InductanceEstimateReport {
        oid,
        x_average_count_ratio_milli: evidence.estimate.x_average_count_ratio_milli,
        x_d_count_ratio_milli: evidence.estimate.x_d_count_ratio_milli,
        x_q_count_ratio_milli: evidence.estimate.x_q_count_ratio_milli,
        saliency_status: evidence.estimate.saliency_status,
        saliency_permille: evidence.estimate.saliency_permille,
        x_mag_nominal_count_ratio_milli: evidence.estimate.x_mag_nominal_count_ratio_milli,
        x_mag_shift_minus_permille: evidence.estimate.x_mag_shift_minus_permille,
        x_mag_shift_plus_permille: evidence.estimate.x_mag_shift_plus_permille,
        x_mag_vs_quad_permille: evidence.estimate.x_mag_vs_quad_permille,
    });
}

fn emit_current_loop_evidence<S: CommissionReplySink>(
    sink: &mut S,
    oid: u8,
    status: u8,
    result: &CommissionResult,
) {
    let inner = &result.inner;
    for (sample_index, evidence) in inner
        .validation
        .flux_samples
        .iter()
        .take(inner.validation.flux_sample_count as usize)
        .enumerate()
    {
        sink.foci_current_validation_axis(current_validation_axis_report(
            oid,
            CURRENT_AXIS_FLUX,
            sample_index as u8,
            evidence,
        ));
    }
    for (sample_index, evidence) in inner
        .validation
        .torque_samples
        .iter()
        .take(inner.validation.torque_sample_count as usize)
        .enumerate()
    {
        sink.foci_current_validation_axis(current_validation_axis_report(
            oid,
            CURRENT_AXIS_TORQUE,
            sample_index as u8,
            evidence,
        ));
    }
    sink.foci_current_loop_hold(commission_current_loop_hold_report(oid, inner));
    sink.foci_closed_loop_activation(commission_closed_loop_activation_report(oid, inner));
    sink.foci_current_loop_filters(commission_current_loop_filters_report(oid, result));
    sink.foci_current_loop_run(commission_current_loop_run_report(oid, status, inner));
}

fn current_validation_axis_report(
    oid: u8,
    axis: u8,
    sample_index: u8,
    evidence: &CurrentValidationAxisEvidence,
) -> CurrentValidationAxisReport {
    CurrentValidationAxisReport {
        oid,
        axis,
        sample_index,
        status: evidence.status,
        attempt: evidence.attempt,
        target: evidence.target,
        sample_delay_ms: evidence.sample_delay_ms,
        positive_response_permille: evidence.positive_response_permille,
        negative_response_permille: evidence.negative_response_permille,
        cross_axis_permille: evidence.cross_axis_permille,
        cross_axis_peak_permille: evidence.cross_axis_peak_permille,
        voltage_output_permille: evidence.voltage_output_permille,
        encoder_delta_counts: evidence.encoder_delta_counts,
        positive_encoder_delta_counts: evidence.positive_encoder_delta_counts,
        negative_encoder_delta_counts: evidence.negative_encoder_delta_counts,
        status_flags_or: evidence.status_flags_or,
    }
}

fn commission_current_loop_run_report(
    oid: u8,
    status: u8,
    inner: &InnerResult,
) -> CurrentLoopRunReport {
    CurrentLoopRunReport {
        oid,
        status,
        gains_source: inner.gains.gains_source,
        candidate_gains_source: inner.candidate.gains_source,
        axis_split_source: inner.gains.axis_split_source,
        candidate_axis_split_source: inner.candidate.axis_split_source,
        gains_tier: inner.gains.gains_tier,
        candidate_gains_tier: inner.candidate.gains_tier,
        measured_axis_split_permille: inner.gains.measured_axis_split_permille,
        candidate_measured_axis_split_permille: inner.candidate.measured_axis_split_permille,
        applied_axis_split_permille: inner.gains.applied_axis_split_permille,
        candidate_applied_axis_split_permille: inner.candidate.applied_axis_split_permille,
        axis_split_clamped: inner.gains.axis_split_clamped,
        candidate_axis_split_clamped: inner.candidate.axis_split_clamped,
        candidate_flux_p: inner.candidate.flux_p,
        candidate_flux_i: inner.candidate.flux_i,
        candidate_torque_p: inner.candidate.torque_p,
        candidate_torque_i: inner.candidate.torque_i,
        candidate_attempt: inner.candidate.attempt,
        current_validation_axes: inner.validation.axes,
        flux_validation_sample_count: inner.validation.flux_sample_count,
        torque_validation_sample_count: inner.validation.torque_sample_count,
        retry_budget_exhausted: inner.gains.retry_budget_exhausted,
        failure_reason: inner.gains.failure_reason,
    }
}

fn commission_current_loop_filters_report(
    oid: u8,
    result: &CommissionResult,
) -> CurrentLoopFiltersReport {
    CurrentLoopFiltersReport {
        oid,
        velocity_filter_hz: result.velocity_filter_hz,
        torque_filter_hz: result.torque_filter_hz,
        position_filter_hz: result.position_filter_hz,
        flux_filter_hz: result.flux_filter_hz,
    }
}

fn commission_current_loop_hold_report(oid: u8, inner: &InnerResult) -> CurrentLoopHoldReport {
    CurrentLoopHoldReport {
        oid,
        hold_status: inner.hold.status,
        warning_flags: inner.hold.warning_flags,
        elapsed_us: inner.hold.elapsed_us,
        requested_sample_period_us: inner.hold.requested_sample_period_us,
        sample_count: inner.hold.sample_count,
        position_span_count: inner.hold.position_span_count,
        position_drift_count: inner.hold.position_drift_count,
        torque_mean_count: inner.hold.torque_mean_count,
        torque_rms_count: inner.hold.torque_rms_count,
        torque_peak_to_peak_count: inner.hold.torque_peak_to_peak_count,
        torque_crossing_count: inner.hold.torque_crossing_count,
        flux_mean_count: inner.hold.flux_mean_count,
        flux_rms_count: inner.hold.flux_rms_count,
        flux_peak_to_peak_count: inner.hold.flux_peak_to_peak_count,
        flux_crossing_count: inner.hold.flux_crossing_count,
        status_flags_or: inner.hold.status_flags_or,
        actionable_status_count: inner.hold.actionable_status_count,
    }
}

fn commission_closed_loop_activation_report(
    oid: u8,
    inner: &InnerResult,
) -> ClosedLoopActivationReport {
    ClosedLoopActivationReport {
        oid,
        entry_status: inner.closed_loop_activation.status,
        position_1: inner.closed_loop_activation.position_1,
        position_2: inner.closed_loop_activation.position_2,
        drift_count: inner.closed_loop_activation.drift_count,
        threshold_count: inner.closed_loop_activation.threshold_count,
        runaway: inner.closed_loop_activation.runaway,
    }
}

fn commission_done_reply(oid: u8, status: u8, result: &CommissionResult) -> FociCommissionDone {
    let inner = &result.inner;
    FociCommissionDone {
        oid,
        status,
        r_count_milli: inner.r_count_milli,
        l_count_micro: inner.l_count_micro,
        flux_p: inner.flux_p,
        flux_i: inner.flux_i,
        torque_p: inner.torque_p,
        torque_i: inner.torque_i,
        lambda_us: inner.inductance_run.lambda_us,
        theta_e_us: inner.inductance_run.theta_e_us,
        theta_source: inner.inductance_run.theta_source,
        bandwidth_hz: u16::try_from(inner.inductance_run.bandwidth_hz).unwrap_or(u16::MAX),
        velocity_p: result.velocity_p,
        velocity_i: result.velocity_i,
        position_p: result.position_p,
        inner_warning_flags: inner.inductance_run.inner_warning_flags,
        timing_summary: inner.inductance_run.timing_summary,
    }
}

#[cfg(test)]
mod tests {
    use std::vec;
    use std::vec::Vec;

    use foci_firmware_macros::fixture_test;

    use super::*;
    use crate::commission_dispatch::ReplyPayload;
    use crate::commissioning::analysis::{
        AXIS_SPLIT_SOURCE_NONE, CURRENT_AXIS_FLUX, CURRENT_AXIS_TORQUE,
        CURRENT_GAINS_SOURCE_FAILED, CURRENT_GAINS_SOURCE_MEASURED,
        CURRENT_GAINS_TIER_MEASURED_SYMMETRIC, CURRENT_GAINS_TIER_NONE, CURRENT_LOOP_FAILURE_NONE,
        CURRENT_LOOP_FAILURE_SATURATION, CURRENT_VALIDATION_AXIS_FLUX,
        CURRENT_VALIDATION_AXIS_TORQUE,
    };
    use crate::commissioning::run_types::{CommissionError, CommissionPhase, CommissionStatus};
    use crate::commissioning::types::{
        AdcCalResult, CommissionResult, CurrentValidationAxisEvidence, InductanceEvidence,
        InnerResult,
    };
    use crate::selftest::{
        COMMISSION_DIAGNOSTIC_CAPACITY, CommissionDiagnostic, CommissionDiagnostics,
        SelftestResults, SelftestStage, SelftestStageValue,
    };

    #[derive(Debug, Clone, PartialEq, Eq)]
    enum Event {
        GainFloorTiming {
            oid: u8,
            capture: u8,
            result: u8,
        },
        Detail {
            oid: u8,
            phase: u8,
            code: u8,
            status: u8,
            value0: u32,
            value1: u32,
            value2: u32,
        },
        Phase {
            oid: u8,
            phase: u8,
            status: u8,
        },
        Calibrate {
            oid: u8,
            status: u8,
            adc_i0: u16,
            adc_i1: u16,
            encoder_count: u32,
        },
        PlantGain {
            oid: u8,
            plant_gain_milli: u32,
        },
        Commission {
            oid: u8,
            status: u8,
            r_count_milli: u32,
            l_count_micro: u32,
            velocity_p: u16,
            velocity_i: u16,
            position_p: u16,
        },
        CommissionTiming {
            oid: u8,
            method: u8,
            status: u8,
        },
        ResistanceRun {
            oid: u8,
            status: u8,
            selected_r_count_slope_milli: i32,
            gain_path_count_slope_milli: i32,
            warning_flags: u32,
            status_flags_or: u32,
            peak_abs_current_count: u16,
            max_abs_steady_mean_current_count: u16,
            current_ceiling_count: u16,
            power_stage_tripped: bool,
        },
        ResistanceAxis {
            oid: u8,
            electrical_axis: u8,
            phi_e_ext: u16,
            r_count_slope_milli: i32,
            intercept_count: i32,
            rmse_permille: u16,
            selected_mask: u16,
            signed_count_slope_milli: i32,
            signed_asymmetry_permille: u16,
            drift_permille: u16,
        },
        InductanceRun {
            oid: u8,
            source: u8,
            status: u8,
            warning_flags: u16,
            ud_count: i16,
            realized_frequency_millihz: u32,
            elapsed_us: u32,
            openloop_phi_delta_counts: u32,
            sample_count: u16,
            encoder_delta_counts: i32,
            status_flags_or: u32,
            ramp_entry_velocity: i32,
            ramp_wait_us: u32,
            ramp_polls: u16,
        },
        InductanceFrame {
            oid: u8,
            id_mean_milli_count: i32,
            iq_mean_milli_count: i32,
            id_rms_milli_count: u32,
            iq_rms_milli_count: u32,
            drift_permille: u16,
            zero_id_mean_milli_count: i32,
            zero_iq_mean_milli_count: i32,
        },
        InductanceEstimate {
            oid: u8,
            x_average_count_ratio_milli: u32,
            x_d_count_ratio_milli: u32,
            x_q_count_ratio_milli: u32,
            saliency_status: u8,
            saliency_permille: u16,
            x_mag_nominal_count_ratio_milli: u32,
            x_mag_shift_minus_permille: u16,
            x_mag_shift_plus_permille: u16,
            x_mag_vs_quad_permille: u16,
        },
        CurrentValidationAxis {
            oid: u8,
            axis: u8,
            sample_index: u8,
            status: u8,
            attempt: u8,
            target: i16,
            sample_delay_ms: u16,
            positive_response_permille: u16,
            negative_response_permille: u16,
            cross_axis_permille: u16,
            cross_axis_peak_permille: u16,
            voltage_output_permille: u16,
            encoder_delta_counts: u16,
            positive_encoder_delta_counts: i32,
            negative_encoder_delta_counts: i32,
            status_flags_or: u32,
        },
        CurrentLoopHold {
            oid: u8,
            hold_status: u8,
            sample_count: u8,
            torque_rms_count: u16,
            flux_rms_count: u16,
        },
        ClosedLoopActivation {
            oid: u8,
            entry_status: u8,
            position_1: i32,
            position_2: i32,
            drift_count: u16,
            threshold_count: u16,
            runaway: u8,
        },
        CurrentLoopFilters {
            oid: u8,
            velocity_filter_hz: u16,
            torque_filter_hz: u16,
            position_filter_hz: u16,
            flux_filter_hz: u16,
        },
        CurrentLoopRun {
            oid: u8,
            status: u8,
            gains_source: u8,
            candidate_gains_source: u8,
            axis_split_source: u8,
            candidate_axis_split_source: u8,
            gains_tier: u8,
            candidate_gains_tier: u8,
            measured_axis_split_permille: u16,
            candidate_measured_axis_split_permille: u16,
            applied_axis_split_permille: u16,
            candidate_applied_axis_split_permille: u16,
            axis_split_clamped: u8,
            candidate_axis_split_clamped: u8,
            candidate_flux_p: u16,
            candidate_flux_i: u16,
            candidate_torque_p: u16,
            candidate_torque_i: u16,
            candidate_attempt: u8,
            current_validation_axes: u8,
            flux_validation_sample_count: u8,
            torque_validation_sample_count: u8,
            retry_budget_exhausted: u8,
            failure_reason: u8,
        },
        SelftestResult {
            oid: u8,
            stage: u8,
            status: u8,
            value: u32,
        },
        SelftestDone {
            oid: u8,
            status: u8,
        },
    }

    #[derive(Default)]
    struct RecordingSink {
        events: Vec<Event>,
    }

    impl CommissionReplySink for RecordingSink {
        fn foci_commission_detail(&mut self, oid: u8, event: CommissionDiagnostic) {
            self.events.push(Event::Detail {
                oid,
                phase: event.phase,
                code: event.code,
                status: event.status,
                value0: event.value0,
                value1: event.value1,
                value2: event.value2,
            });
        }

        fn foci_commission_phase(&mut self, oid: u8, phase: u8, status: u8) {
            self.events.push(Event::Phase { oid, phase, status });
        }

        fn foci_gain_floor_timing(&mut self, oid: u8, timing: GainFloorCaptureTiming) {
            self.events.push(Event::GainFloorTiming {
                oid,
                capture: timing.capture_index,
                result: timing.result,
            });
        }

        fn foci_commission_plant_gain(&mut self, oid: u8, plant_gain_milli: u32) {
            self.events.push(Event::PlantGain {
                oid,
                plant_gain_milli,
            });
        }

        fn foci_commission_done(&mut self, report: FociCommissionDone) {
            self.events.push(Event::Commission {
                oid: report.oid,
                status: report.status,
                r_count_milli: report.r_count_milli,
                l_count_micro: report.l_count_micro,
                velocity_p: report.velocity_p,
                velocity_i: report.velocity_i,
                position_p: report.position_p,
            });
        }

        fn foci_commission_timing(&mut self, report: CommissionTimingReport) {
            self.events.push(Event::CommissionTiming {
                oid: report.oid,
                method: report.method,
                status: report.status,
            });
        }

        fn foci_resistance_run(&mut self, report: crate::tmc_diagnostics::ResistanceRunReport) {
            self.events.push(Event::ResistanceRun {
                oid: report.oid,
                status: report.status,
                selected_r_count_slope_milli: report.selected_r_count_slope_milli,
                gain_path_count_slope_milli: report.gain_path_count_slope_milli,
                warning_flags: report.warning_flags,
                status_flags_or: report.status_flags_or,
                peak_abs_current_count: report.peak_abs_current_count,
                max_abs_steady_mean_current_count: report.max_abs_steady_mean_current_count,
                current_ceiling_count: report.current_ceiling_count,
                power_stage_tripped: report.power_stage_tripped,
            });
        }

        fn foci_resistance_axis(&mut self, report: crate::tmc_diagnostics::ResistanceAxisReport) {
            self.events.push(Event::ResistanceAxis {
                oid: report.oid,
                electrical_axis: report.electrical_axis,
                phi_e_ext: report.phi_e_ext,
                r_count_slope_milli: report.r_count_slope_milli,
                intercept_count: report.intercept_count,
                rmse_permille: report.rmse_permille,
                selected_mask: report.selected_mask,
                signed_count_slope_milli: report.signed_count_slope_milli,
                signed_asymmetry_permille: report.signed_asymmetry_permille,
                drift_permille: report.drift_permille,
            });
        }

        fn foci_inductance_run(&mut self, report: crate::tmc_diagnostics::InductanceRunReport) {
            self.events.push(Event::InductanceRun {
                oid: report.oid,
                source: report.source,
                status: report.status,
                warning_flags: report.warning_flags,
                ud_count: report.ud_count,
                realized_frequency_millihz: report.realized_frequency_millihz,
                elapsed_us: report.elapsed_us,
                openloop_phi_delta_counts: report.openloop_phi_delta_counts,
                sample_count: report.sample_count,
                encoder_delta_counts: report.encoder_delta_counts,
                status_flags_or: report.status_flags_or,
                ramp_entry_velocity: report.ramp_entry_velocity,
                ramp_wait_us: report.ramp_wait_us,
                ramp_polls: report.ramp_polls,
            });
        }

        fn foci_inductance_frame(&mut self, report: crate::tmc_diagnostics::InductanceFrameReport) {
            self.events.push(Event::InductanceFrame {
                oid: report.oid,
                id_mean_milli_count: report.id_mean_milli_count,
                iq_mean_milli_count: report.iq_mean_milli_count,
                id_rms_milli_count: report.id_rms_milli_count,
                iq_rms_milli_count: report.iq_rms_milli_count,
                drift_permille: report.drift_permille,
                zero_id_mean_milli_count: report.zero_id_mean_milli_count,
                zero_iq_mean_milli_count: report.zero_iq_mean_milli_count,
            });
        }

        fn foci_inductance_estimate(
            &mut self,
            report: crate::tmc_diagnostics::InductanceEstimateReport,
        ) {
            self.events.push(Event::InductanceEstimate {
                oid: report.oid,
                x_average_count_ratio_milli: report.x_average_count_ratio_milli,
                x_d_count_ratio_milli: report.x_d_count_ratio_milli,
                x_q_count_ratio_milli: report.x_q_count_ratio_milli,
                saliency_status: report.saliency_status,
                saliency_permille: report.saliency_permille,
                x_mag_nominal_count_ratio_milli: report.x_mag_nominal_count_ratio_milli,
                x_mag_shift_minus_permille: report.x_mag_shift_minus_permille,
                x_mag_shift_plus_permille: report.x_mag_shift_plus_permille,
                x_mag_vs_quad_permille: report.x_mag_vs_quad_permille,
            });
        }

        fn foci_current_loop_hold(
            &mut self,
            report: crate::tmc_diagnostics::CurrentLoopHoldReport,
        ) {
            self.events.push(Event::CurrentLoopHold {
                oid: report.oid,
                hold_status: report.hold_status,
                sample_count: report.sample_count,
                torque_rms_count: report.torque_rms_count,
                flux_rms_count: report.flux_rms_count,
            });
        }

        fn foci_closed_loop_activation(
            &mut self,
            report: crate::tmc_diagnostics::ClosedLoopActivationReport,
        ) {
            self.events.push(Event::ClosedLoopActivation {
                oid: report.oid,
                entry_status: report.entry_status,
                position_1: report.position_1,
                position_2: report.position_2,
                drift_count: report.drift_count,
                threshold_count: report.threshold_count,
                runaway: report.runaway,
            });
        }

        fn foci_current_loop_filters(
            &mut self,
            report: crate::tmc_diagnostics::CurrentLoopFiltersReport,
        ) {
            self.events.push(Event::CurrentLoopFilters {
                oid: report.oid,
                velocity_filter_hz: report.velocity_filter_hz,
                torque_filter_hz: report.torque_filter_hz,
                position_filter_hz: report.position_filter_hz,
                flux_filter_hz: report.flux_filter_hz,
            });
        }

        fn foci_current_loop_run(&mut self, report: crate::tmc_diagnostics::CurrentLoopRunReport) {
            self.events.push(Event::CurrentLoopRun {
                oid: report.oid,
                status: report.status,
                gains_source: report.gains_source,
                candidate_gains_source: report.candidate_gains_source,
                axis_split_source: report.axis_split_source,
                candidate_axis_split_source: report.candidate_axis_split_source,
                gains_tier: report.gains_tier,
                candidate_gains_tier: report.candidate_gains_tier,
                measured_axis_split_permille: report.measured_axis_split_permille,
                candidate_measured_axis_split_permille: report
                    .candidate_measured_axis_split_permille,
                applied_axis_split_permille: report.applied_axis_split_permille,
                candidate_applied_axis_split_permille: report.candidate_applied_axis_split_permille,
                axis_split_clamped: report.axis_split_clamped,
                candidate_axis_split_clamped: report.candidate_axis_split_clamped,
                candidate_flux_p: report.candidate_flux_p,
                candidate_flux_i: report.candidate_flux_i,
                candidate_torque_p: report.candidate_torque_p,
                candidate_torque_i: report.candidate_torque_i,
                candidate_attempt: report.candidate_attempt,
                current_validation_axes: report.current_validation_axes,
                flux_validation_sample_count: report.flux_validation_sample_count,
                torque_validation_sample_count: report.torque_validation_sample_count,
                retry_budget_exhausted: report.retry_budget_exhausted,
                failure_reason: report.failure_reason,
            });
        }

        fn foci_current_validation_axis(
            &mut self,
            report: crate::tmc_diagnostics::CurrentValidationAxisReport,
        ) {
            self.events.push(Event::CurrentValidationAxis {
                oid: report.oid,
                axis: report.axis,
                sample_index: report.sample_index,
                status: report.status,
                attempt: report.attempt,
                target: report.target,
                sample_delay_ms: report.sample_delay_ms,
                positive_response_permille: report.positive_response_permille,
                negative_response_permille: report.negative_response_permille,
                cross_axis_permille: report.cross_axis_permille,
                cross_axis_peak_permille: report.cross_axis_peak_permille,
                voltage_output_permille: report.voltage_output_permille,
                encoder_delta_counts: report.encoder_delta_counts,
                positive_encoder_delta_counts: report.positive_encoder_delta_counts,
                negative_encoder_delta_counts: report.negative_encoder_delta_counts,
                status_flags_or: report.status_flags_or,
            });
        }

        fn foci_calibrate_result(&mut self, oid: u8, status: u8, result: &AdcCalResult) {
            self.events.push(Event::Calibrate {
                oid,
                status,
                adc_i0: result.adc_i0,
                adc_i1: result.adc_i1,
                encoder_count: result.encoder_count,
            });
        }

        fn foci_selftest_result(&mut self, oid: u8, stage: u8, value: SelftestStageValue) {
            self.events.push(Event::SelftestResult {
                oid,
                stage,
                status: value.status,
                value: value.value,
            });
        }

        fn foci_selftest_done(&mut self, oid: u8, status: u8) {
            self.events.push(Event::SelftestDone { oid, status });
        }
    }

    fn diagnostic(phase: u8, code: u8) -> CommissionDiagnostic {
        CommissionDiagnostic {
            phase,
            code,
            status: code % 3,
            value0: 100 + u32::from(code),
            value1: 200 + u32::from(code),
            value2: 300 + u32::from(code),
        }
    }

    fn diagnostics<const N: usize>(items: [CommissionDiagnostic; N]) -> CommissionDiagnostics {
        let mut diagnostics = CommissionDiagnostics::default();
        for item in items {
            diagnostics.push(item);
        }
        diagnostics
    }

    fn commission_result() -> CommissionResult {
        let mut flux_validation = [CurrentValidationAxisEvidence::EMPTY;
            crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS];
        flux_validation[0] = CurrentValidationAxisEvidence {
            status: 0,
            attempt: 0,
            target: 250,
            sample_delay_ms: 2,
            positive_response_permille: 960,
            negative_response_permille: 940,
            cross_axis_permille: 32,
            cross_axis_peak_permille: 32,
            voltage_output_permille: 250,
            encoder_delta_counts: 1,
            positive_encoder_delta_counts: 1,
            negative_encoder_delta_counts: -1,
            status_flags_or: 0,
        };
        let mut torque_validation = [CurrentValidationAxisEvidence::EMPTY;
            crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS];
        torque_validation[0] = CurrentValidationAxisEvidence {
            status: 0,
            attempt: 0,
            target: 250,
            sample_delay_ms: 1,
            positive_response_permille: 900,
            negative_response_permille: 880,
            cross_axis_permille: 24,
            cross_axis_peak_permille: 24,
            voltage_output_permille: 280,
            encoder_delta_counts: 2,
            positive_encoder_delta_counts: 2,
            negative_encoder_delta_counts: -2,
            status_flags_or: 4,
        };

        CommissionResult {
            inner: InnerResult {
                status: CommissionStatus::Accepted,
                r_count_milli: 11,
                l_count_micro: 12,
                flux_p: 15,
                flux_i: 16,
                torque_p: 17,
                torque_i: 18,
                candidate: crate::commissioning::types::CandidateGains {
                    gains_source: CURRENT_GAINS_SOURCE_MEASURED,
                    axis_split_source: AXIS_SPLIT_SOURCE_NONE,
                    gains_tier: CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                    measured_axis_split_permille: 1000,
                    applied_axis_split_permille: 1000,
                    axis_split_clamped: 0,
                    flux_p: 15,
                    flux_i: 16,
                    torque_p: 17,
                    torque_i: 18,
                    attempt: 0,
                },
                inductance_run: crate::commissioning::types::InductanceIdentificationEvidence {
                    lambda_us: 19,
                    theta_e_us: 20,
                    theta_source: 0,
                    bandwidth_hz: 22,
                    inductance: InductanceEvidence::test_fixture(),
                    inner_warning_flags: 26,
                    timing: [crate::commissioning::types::CommissionTimingSummary::NOT_RUN; 3],
                    timing_summary: 0,
                },
                resistance: crate::commissioning::types::ResistanceEvidence {
                    selected_count_slope_milli: 1050,
                    gain_path_count_slope_milli: 16,
                    axis0_count_slope_milli: 1040,
                    axis1_count_slope_milli: 1060,
                    axis0_intercept_count: 5,
                    axis1_intercept_count: 6,
                    axis0_rmse_permille: 7,
                    axis1_rmse_permille: 8,
                    selected_mask_axis0: 0b1111_1000,
                    selected_mask_axis1: 0b0111_1100,
                    axis0_signed_count_slope_milli: 1045,
                    axis1_signed_count_slope_milli: 1055,
                    axis0_signed_asymmetry_permille: 9,
                    axis1_signed_asymmetry_permille: 10,
                    axis0_drift_permille: 11,
                    axis1_drift_permille: 12,
                    status_flags_or: 0,
                    warning_flags: 0,
                    peak_abs_current_count: 1_440,
                    max_abs_steady_mean_current_count: 1_280,
                    current_ceiling_count: 1_600,
                    power_stage_tripped: false,
                },
                encoder_alignment_count: 163,
                gains: crate::commissioning::types::GainsVerdict {
                    gains_source: CURRENT_GAINS_SOURCE_MEASURED,
                    axis_split_source: AXIS_SPLIT_SOURCE_NONE,
                    gains_tier: CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                    measured_axis_split_permille: 1000,
                    applied_axis_split_permille: 1000,
                    axis_split_clamped: 0,
                    retry_budget_exhausted: 0,
                    failure_reason: CURRENT_LOOP_FAILURE_NONE,
                },
                validation: crate::commissioning::types::CurrentValidationEvidence {
                    axes: CURRENT_VALIDATION_AXIS_FLUX | CURRENT_VALIDATION_AXIS_TORQUE,
                    flux_sample_count: 1,
                    flux_samples: flux_validation,
                    torque_sample_count: 1,
                    torque_samples: torque_validation,
                },
                closed_loop_activation: crate::commissioning::types::ClosedLoopActivationEvidence {
                    status: crate::commissioning::run_types::CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN,
                    position_1: 0,
                    position_2: 0,
                    drift_count: 0,
                    threshold_count: 0,
                    runaway: 0,
                },
                hold: crate::commissioning::types::CurrentHoldEvidence {
                    status: crate::commissioning::analysis::HOLD_GATE_STATUS_NOT_RUN,
                    warning_flags: 0,
                    elapsed_us: 0,
                    requested_sample_period_us:
                        crate::commissioning::analysis::HOLD_GATE_SAMPLE_PERIOD_US as u16,
                    sample_count: 0,
                    position_span_count: 0,
                    position_drift_count: 0,
                    torque_mean_count: 0,
                    torque_rms_count: 0,
                    torque_peak_to_peak_count: 0,
                    torque_crossing_count: 0,
                    flux_mean_count: 0,
                    flux_rms_count: 0,
                    flux_peak_to_peak_count: 0,
                    flux_crossing_count: 0,
                    status_flags_or: 0,
                    actionable_status_count: 0,
                },
            },
            velocity_p: 31,
            velocity_i: 32,
            position_p: 33,
            position_i: 34,
            velocity_limit: 35,
            velocity_filter_hz: 0,
            torque_filter_hz: 3000,
            position_filter_hz: 0,
            flux_filter_hz: 3000,
            plant_gain_milli: 16_700,
        }
    }

    fn current_validation_event(
        oid: u8,
        axis: u8,
        sample_index: u8,
        evidence: CurrentValidationAxisEvidence,
    ) -> Event {
        Event::CurrentValidationAxis {
            oid,
            axis,
            sample_index,
            status: evidence.status,
            attempt: evidence.attempt,
            target: evidence.target,
            sample_delay_ms: evidence.sample_delay_ms,
            positive_response_permille: evidence.positive_response_permille,
            negative_response_permille: evidence.negative_response_permille,
            cross_axis_permille: evidence.cross_axis_permille,
            cross_axis_peak_permille: evidence.cross_axis_peak_permille,
            voltage_output_permille: evidence.voltage_output_permille,
            encoder_delta_counts: evidence.encoder_delta_counts,
            positive_encoder_delta_counts: evidence.positive_encoder_delta_counts,
            negative_encoder_delta_counts: evidence.negative_encoder_delta_counts,
            status_flags_or: evidence.status_flags_or,
        }
    }

    fn current_loop_events(oid: u8, status: u8) -> Vec<Event> {
        vec![
            current_validation_event(
                oid,
                CURRENT_AXIS_FLUX,
                0,
                CurrentValidationAxisEvidence {
                    status: 0,
                    attempt: 0,
                    target: 250,
                    sample_delay_ms: 2,
                    positive_response_permille: 960,
                    negative_response_permille: 940,
                    cross_axis_permille: 32,
                    cross_axis_peak_permille: 32,
                    voltage_output_permille: 250,
                    encoder_delta_counts: 1,
                    positive_encoder_delta_counts: 1,
                    negative_encoder_delta_counts: -1,
                    status_flags_or: 0,
                },
            ),
            current_validation_event(
                oid,
                CURRENT_AXIS_TORQUE,
                0,
                CurrentValidationAxisEvidence {
                    status: 0,
                    attempt: 0,
                    target: 250,
                    sample_delay_ms: 1,
                    positive_response_permille: 900,
                    negative_response_permille: 880,
                    cross_axis_permille: 24,
                    cross_axis_peak_permille: 24,
                    voltage_output_permille: 280,
                    encoder_delta_counts: 2,
                    positive_encoder_delta_counts: 2,
                    negative_encoder_delta_counts: -2,
                    status_flags_or: 4,
                },
            ),
            Event::CurrentLoopHold {
                oid,
                hold_status: crate::commissioning::analysis::HOLD_GATE_STATUS_NOT_RUN,
                sample_count: 0,
                torque_rms_count: 0,
                flux_rms_count: 0,
            },
            Event::ClosedLoopActivation {
                oid,
                entry_status:
                    crate::commissioning::run_types::CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN,
                position_1: 0,
                position_2: 0,
                drift_count: 0,
                threshold_count: 0,
                runaway: 0,
            },
            Event::CurrentLoopFilters {
                oid,
                velocity_filter_hz: 0,
                torque_filter_hz: 3000,
                position_filter_hz: 0,
                flux_filter_hz: 3000,
            },
            Event::CurrentLoopRun {
                oid,
                status,
                gains_source: CURRENT_GAINS_SOURCE_MEASURED,
                candidate_gains_source: CURRENT_GAINS_SOURCE_MEASURED,
                axis_split_source: AXIS_SPLIT_SOURCE_NONE,
                candidate_axis_split_source: AXIS_SPLIT_SOURCE_NONE,
                gains_tier: CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                candidate_gains_tier: CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                measured_axis_split_permille: 1000,
                candidate_measured_axis_split_permille: 1000,
                applied_axis_split_permille: 1000,
                candidate_applied_axis_split_permille: 1000,
                axis_split_clamped: 0,
                candidate_axis_split_clamped: 0,
                candidate_flux_p: 15,
                candidate_flux_i: 16,
                candidate_torque_p: 17,
                candidate_torque_i: 18,
                candidate_attempt: 0,
                current_validation_axes: CURRENT_VALIDATION_AXIS_FLUX
                    | CURRENT_VALIDATION_AXIS_TORQUE,
                flux_validation_sample_count: 1,
                torque_validation_sample_count: 1,
                retry_budget_exhausted: 0,
                failure_reason: CURRENT_LOOP_FAILURE_NONE,
            },
        ]
    }

    fn inductance_events(oid: u8) -> Vec<Event> {
        let evidence = InductanceEvidence::test_fixture();
        std::vec![
            Event::InductanceRun {
                oid,
                source: evidence.run.source,
                status: evidence.run.status,
                warning_flags: evidence.run.warning_flags,
                ud_count: evidence.run.ud_count,
                realized_frequency_millihz: evidence.run.realized_frequency_millihz,
                elapsed_us: evidence.run.elapsed_us,
                openloop_phi_delta_counts: evidence.run.openloop_phi_delta_counts,
                sample_count: evidence.run.sample_count,
                encoder_delta_counts: evidence.run.encoder_delta_counts,
                status_flags_or: evidence.run.status_flags_or,
                ramp_entry_velocity: -3,
                ramp_wait_us: 1_150,
                ramp_polls: 6,
            },
            Event::InductanceFrame {
                oid,
                id_mean_milli_count: evidence.frame.id_mean_milli_count,
                iq_mean_milli_count: evidence.frame.iq_mean_milli_count,
                id_rms_milli_count: evidence.frame.id_rms_milli_count,
                iq_rms_milli_count: evidence.frame.iq_rms_milli_count,
                drift_permille: evidence.frame.drift_permille,
                zero_id_mean_milli_count: evidence.frame.zero_id_mean_milli_count,
                zero_iq_mean_milli_count: evidence.frame.zero_iq_mean_milli_count,
            },
            Event::InductanceEstimate {
                oid,
                x_average_count_ratio_milli: evidence.estimate.x_average_count_ratio_milli,
                x_d_count_ratio_milli: evidence.estimate.x_d_count_ratio_milli,
                x_q_count_ratio_milli: evidence.estimate.x_q_count_ratio_milli,
                saliency_status: evidence.estimate.saliency_status,
                saliency_permille: evidence.estimate.saliency_permille,
                x_mag_nominal_count_ratio_milli: evidence.estimate.x_mag_nominal_count_ratio_milli,
                x_mag_shift_minus_permille: evidence.estimate.x_mag_shift_minus_permille,
                x_mag_shift_plus_permille: evidence.estimate.x_mag_shift_plus_permille,
                x_mag_vs_quad_permille: evidence.estimate.x_mag_vs_quad_permille,
            },
        ]
    }

    #[test]
    fn commission_done_reply_carries_the_gains_firmware_publishes() {
        let mut result = commission_result();
        result.inner.inductance_run.bandwidth_hz = u32::from(u16::MAX) + 1;

        let reply = commission_done_reply(6, 7, &result);

        assert_eq!(
            (reply.velocity_p, reply.velocity_i, reply.position_p),
            (31, 32, 33)
        );
        assert_eq!(reply.bandwidth_hz, u16::MAX);
        assert_eq!(
            (reply.oid, reply.status, reply.flux_p, reply.torque_i),
            (6, 7, result.inner.flux_p, result.inner.torque_i)
        );
    }

    #[test]
    fn commission_result_emits_current_loop_evidence_before_terminal_result() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 6,
                status: 7,
                result: commission_result(),
            },
        );

        let mut expected = std::vec![
            Event::ResistanceAxis {
                oid: 6,
                electrical_axis: 0,
                phi_e_ext: 0,
                r_count_slope_milli: 1040,
                intercept_count: 5,
                rmse_permille: 7,
                selected_mask: 0b1111_1000,
                signed_count_slope_milli: 1045,
                signed_asymmetry_permille: 9,
                drift_permille: 11,
            },
            Event::ResistanceAxis {
                oid: 6,
                electrical_axis: 1,
                phi_e_ext: 16_384,
                r_count_slope_milli: 1060,
                intercept_count: 6,
                rmse_permille: 8,
                selected_mask: 0b0111_1100,
                signed_count_slope_milli: 1055,
                signed_asymmetry_permille: 10,
                drift_permille: 12,
            },
            Event::ResistanceRun {
                oid: 6,
                status: 0,
                selected_r_count_slope_milli: 1050,
                gain_path_count_slope_milli: 16,
                warning_flags: 0,
                status_flags_or: 0,
                peak_abs_current_count: 1_440,
                max_abs_steady_mean_current_count: 1_280,
                current_ceiling_count: 1_600,
                power_stage_tripped: false,
            },
        ];
        expected.extend(inductance_events(6));
        expected.extend(current_loop_events(6, 7));
        expected.extend([
            Event::CommissionTiming {
                oid: 6,
                method: 0,
                status: 0,
            },
            Event::CommissionTiming {
                oid: 6,
                method: 1,
                status: 0,
            },
            Event::CommissionTiming {
                oid: 6,
                method: 2,
                status: 0,
            },
        ]);
        expected.push(Event::PlantGain {
            oid: 6,
            plant_gain_milli: 16_700,
        });
        expected.push(Event::Commission {
            oid: 6,
            status: 7,
            r_count_milli: 11,
            l_count_micro: 12,
            velocity_p: 31,
            velocity_i: 32,
            position_p: 33,
        });

        assert_eq!(sink.events, expected);
    }

    #[test]
    fn current_loop_hold_emits_before_current_loop_run() {
        let mut sink = RecordingSink::default();
        let mut result = commission_result();
        result.inner.hold.status = crate::commissioning::analysis::HOLD_GATE_STATUS_PASS;
        result.inner.hold.sample_count = 250;
        result.inner.hold.torque_rms_count = 12;
        result.inner.hold.flux_rms_count = 9;

        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 6,
                status: 0,
                result,
            },
        );

        let hold_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::CurrentLoopHold { .. }))
            .expect("current loop hold event");
        let run_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::CurrentLoopRun { .. }))
            .expect("current loop run event");
        assert!(hold_index < run_index);
    }

    #[test]
    fn current_loop_filters_emit_before_current_loop_run() {
        let mut sink = RecordingSink::default();
        let mut result = commission_result();
        result.velocity_filter_hz = 0;
        result.torque_filter_hz = 3000;
        result.position_filter_hz = 0;
        result.flux_filter_hz = 3000;

        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 6,
                status: 0,
                result,
            },
        );

        let filters_index = sink
            .events
            .iter()
            .position(|e| {
                matches!(
                    e,
                    Event::CurrentLoopFilters {
                        oid: 6,
                        velocity_filter_hz: 0,
                        torque_filter_hz: 3000,
                        position_filter_hz: 0,
                        flux_filter_hz: 3000,
                    }
                )
            })
            .expect("current loop filters event");
        let run_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::CurrentLoopRun { .. }))
            .expect("current loop run event");
        assert!(filters_index < run_index);
    }

    #[test]
    fn commission_result_emits_inductance_evidence_before_terminal_result() {
        let mut sink = RecordingSink::default();
        let mut result = commission_result();
        result.inner.inductance_run.inductance =
            crate::commissioning::types::InductanceEvidence::test_fixture();

        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 7,
                status: 0,
                result,
            },
        );

        let run_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::InductanceRun { .. }))
            .expect("inductance run event");
        let frame_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::InductanceFrame { .. }))
            .expect("inductance frame event");
        let estimate_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::InductanceEstimate { .. }))
            .expect("inductance estimate event");
        let current_loop_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::CurrentLoopRun { .. }))
            .expect("current loop run event");
        let terminal_index = sink
            .events
            .iter()
            .position(|e| matches!(e, Event::Commission { .. }))
            .expect("terminal commission event");
        assert!(run_index < frame_index);
        assert!(frame_index < estimate_index);
        assert!(estimate_index < current_loop_index);
        assert!(current_loop_index < terminal_index);
    }

    #[test]
    fn commission_result_skips_empty_inductance_evidence() {
        let mut sink = RecordingSink::default();
        let mut result = commission_result();
        result.inner.inductance_run.inductance = InductanceEvidence::EMPTY;

        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 7,
                status: 0,
                result,
            },
        );

        assert!(
            !sink
                .events
                .iter()
                .any(|e| matches!(e, Event::InductanceRun { .. }))
        );
        assert!(
            !sink
                .events
                .iter()
                .any(|e| matches!(e, Event::InductanceFrame { .. }))
        );
        assert!(
            !sink
                .events
                .iter()
                .any(|e| matches!(e, Event::InductanceEstimate { .. }))
        );
    }

    #[test]
    fn failed_commission_result_emits_current_loop_failure_before_terminal_result() {
        let mut result = commission_result();
        result.inner.status = CommissionStatus::Failed(CommissionError::CurrentValidationFailed);
        result.inner.gains.gains_source = CURRENT_GAINS_SOURCE_FAILED;
        result.inner.gains.gains_tier = CURRENT_GAINS_TIER_NONE;
        result.inner.candidate.gains_source = CURRENT_GAINS_SOURCE_MEASURED;
        result.inner.candidate.axis_split_source = AXIS_SPLIT_SOURCE_NONE;
        result.inner.candidate.gains_tier = CURRENT_GAINS_TIER_MEASURED_SYMMETRIC;
        result.inner.candidate.flux_p = 711;
        result.inner.candidate.flux_i = 26;
        result.inner.candidate.torque_p = 711;
        result.inner.candidate.torque_i = 26;
        result.inner.candidate.attempt = 1;
        result.inner.validation.axes = CURRENT_VALIDATION_AXIS_FLUX;
        result.inner.gains.retry_budget_exhausted = 1;
        result.inner.gains.failure_reason = CURRENT_LOOP_FAILURE_SATURATION;
        let mut sink = RecordingSink::default();

        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 6,
                status: CommissionError::CurrentValidationFailed.status_code(),
                result,
            },
        );

        let current_loop_index = sink.events.iter().position(|event| {
            matches!(
                event,
                Event::CurrentLoopRun {
                    status: 9,
                    gains_source: CURRENT_GAINS_SOURCE_FAILED,
                    candidate_gains_source: CURRENT_GAINS_SOURCE_MEASURED,
                    candidate_axis_split_source: AXIS_SPLIT_SOURCE_NONE,
                    gains_tier: CURRENT_GAINS_TIER_NONE,
                    candidate_gains_tier: CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                    candidate_flux_p: 711,
                    candidate_flux_i: 26,
                    candidate_torque_p: 711,
                    candidate_torque_i: 26,
                    candidate_attempt: 1,
                    current_validation_axes: CURRENT_VALIDATION_AXIS_FLUX,
                    retry_budget_exhausted: 1,
                    failure_reason: CURRENT_LOOP_FAILURE_SATURATION,
                    ..
                }
            )
        });
        let terminal_index = sink
            .events
            .iter()
            .position(|event| matches!(event, Event::Commission { status: 9, .. }));

        assert!(current_loop_index.is_some());
        assert!(terminal_index.is_some());
        assert!(current_loop_index < terminal_index);
    }

    #[test]
    fn commission_phase_emits_details_before_phase_reply() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionPhase {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 7,
                phase: 9,
                status: 3,
                diagnostics: diagnostics([diagnostic(4, 1), diagnostic(5, 2)]),
            },
        );

        assert_eq!(
            sink.events,
            std::vec![
                Event::Detail {
                    oid: 7,
                    phase: 4,
                    code: 1,
                    status: 1,
                    value0: 101,
                    value1: 201,
                    value2: 301,
                },
                Event::Detail {
                    oid: 7,
                    phase: 5,
                    code: 2,
                    status: 2,
                    value0: 102,
                    value1: 202,
                    value2: 302,
                },
                Event::Phase {
                    oid: 7,
                    phase: 9,
                    status: 3,
                },
            ]
        );
    }

    fn gain_floor_log() -> GainFloorTimingLog {
        let mut log = GainFloorTimingLog::new();
        for (capture_index, result) in [(0, 5), (1, 6)] {
            log.push(GainFloorCaptureTiming {
                capture_index,
                result,
                ..GainFloorCaptureTiming::default()
            })
            .expect("log has room");
        }
        log
    }

    #[test]
    fn commission_failure_emits_gain_floor_timing_before_the_phase_reply() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionPhase {
                oid: 7,
                phase: 9,
                status: 3,
                diagnostics: diagnostics([diagnostic(4, 1)]),
                gain_floor_timing: gain_floor_log(),
            },
        );

        let order: Vec<&str> = sink
            .events
            .iter()
            .map(|event| match event {
                Event::Detail { .. } => "detail",
                Event::GainFloorTiming { capture: 0, .. } => "timing0",
                Event::GainFloorTiming { capture: 1, .. } => "timing1",
                Event::Phase { .. } => "phase",
                _ => "other",
            })
            .collect();
        assert_eq!(order, ["detail", "timing0", "timing1", "phase"]);
        assert!(sink.events.contains(&Event::GainFloorTiming {
            oid: 7,
            capture: 1,
            result: 6,
        }));
    }

    #[test]
    fn commission_result_emits_gain_floor_timing_before_done() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                oid: 6,
                status: 0,
                result: commission_result(),
                gain_floor_timing: gain_floor_log(),
            },
        );

        let tail: Vec<&Event> = sink.events.iter().rev().take(4).rev().collect();
        assert_eq!(
            tail[..2],
            [
                &Event::GainFloorTiming {
                    oid: 6,
                    capture: 0,
                    result: 5,
                },
                &Event::GainFloorTiming {
                    oid: 6,
                    capture: 1,
                    result: 6,
                },
            ]
        );
        assert!(matches!(tail[2], Event::PlantGain { .. }));
        assert!(matches!(tail[3], Event::Commission { .. }));
        let last_timing = sink
            .events
            .iter()
            .rposition(|event| matches!(event, Event::CommissionTiming { .. }))
            .expect("commission timing replies are emitted");
        let first_gain_floor = sink
            .events
            .iter()
            .position(|event| matches!(event, Event::GainFloorTiming { .. }))
            .expect("gain-floor timing replies are emitted");
        assert!(last_timing < first_gain_floor);
    }

    #[test]
    fn commission_result_emits_plant_gain_immediately_before_done() {
        for gain in [16_700, 0] {
            let mut result = commission_result();
            result.plant_gain_milli = gain;
            let mut sink = RecordingSink::default();
            emit_terminal_reply(
                &mut sink,
                0,
                ReplyPayload::CommissionResult {
                    oid: 6,
                    status: 0,
                    result,
                    gain_floor_timing: gain_floor_log(),
                },
            );

            let tail: Vec<&Event> = sink.events.iter().rev().take(2).rev().collect();
            assert_eq!(
                tail[0],
                &Event::PlantGain {
                    oid: 6,
                    plant_gain_milli: gain,
                }
            );
            assert!(matches!(tail[1], Event::Commission { .. }));
        }
    }

    #[test]
    fn commission_phase_prioritizes_electrical_timing_details() {
        let electrical_id = CommissionPhase::ElectricalIdentification.to_u8();
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionPhase {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 7,
                phase: electrical_id,
                status: 3,
                diagnostics: diagnostics([
                    diagnostic(electrical_id, 2),
                    diagnostic(electrical_id, 34),
                    diagnostic(electrical_id, 35),
                    diagnostic(electrical_id, 3),
                    diagnostic(electrical_id, 36),
                    diagnostic(electrical_id, 37),
                    diagnostic(electrical_id, 38),
                    diagnostic(electrical_id, 39),
                    diagnostic(electrical_id, 40),
                    diagnostic(electrical_id, 41),
                ]),
            },
        );

        let detail_keys: Vec<(u8, u8)> = sink
            .events
            .iter()
            .filter_map(|event| match event {
                Event::Detail { phase, code, .. } => Some((*phase, *code)),
                _ => None,
            })
            .collect();
        assert_eq!(
            detail_keys,
            [
                (electrical_id, 34),
                (electrical_id, 35),
                (electrical_id, 36),
                (electrical_id, 37),
                (electrical_id, 38),
                (electrical_id, 39),
                (electrical_id, 40),
                (electrical_id, 41),
                (electrical_id, 2),
                (electrical_id, 3),
            ]
        );
    }

    #[test]
    fn selftest_emits_details_results_then_done() {
        let mut results = SelftestResults::default();
        results.set(
            SelftestStage::AdcCalibration,
            SelftestStageValue {
                status: 0,
                value: 111,
            },
        );
        results.set(
            SelftestStage::CoilB,
            SelftestStageValue {
                status: 2,
                value: 333,
            },
        );

        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::Selftest {
                oid: 8,
                results,
                diagnostics: diagnostics([diagnostic(6, 3)]),
                done_status: 5,
            },
        );

        assert_eq!(
            sink.events,
            std::vec![
                Event::Detail {
                    oid: 8,
                    phase: 6,
                    code: 3,
                    status: 0,
                    value0: 103,
                    value1: 203,
                    value2: 303,
                },
                Event::SelftestResult {
                    oid: 8,
                    stage: 1,
                    status: 0,
                    value: 111,
                },
                Event::SelftestResult {
                    oid: 8,
                    stage: 3,
                    status: 2,
                    value: 333,
                },
                Event::SelftestDone { oid: 8, status: 5 },
            ]
        );
    }

    #[test]
    fn diagnostics_emit_only_retained_capacity() {
        let mut diagnostics = CommissionDiagnostics::default();
        for code in 0..(COMMISSION_DIAGNOSTIC_CAPACITY as u8 + 2) {
            diagnostics.push(diagnostic(2, code));
        }

        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionPhase {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 9,
                phase: 2,
                status: 0,
                diagnostics,
            },
        );

        let detail_codes: Vec<u8> = sink
            .events
            .iter()
            .filter_map(|event| match event {
                Event::Detail { code, .. } => Some(*code),
                _ => None,
            })
            .collect();
        assert_eq!(detail_codes.len(), COMMISSION_DIAGNOSTIC_CAPACITY);
        assert_eq!(detail_codes[COMMISSION_DIAGNOSTIC_CAPACITY - 1], 15);
    }

    #[test]
    fn calibrate_result_emits_diagnostics_before_terminal_reply() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CalibrateResult {
                oid: 1,
                status: 8,
                result: AdcCalResult {
                    adc_i0: 0,
                    adc_i1: 0,
                    encoder_count: 0,
                },
                diagnostics: diagnostics([CommissionDiagnostic {
                    phase: CommissionPhase::EncoderCheck.to_u8(),
                    code: 2,
                    status: 1,
                    value0: 12,
                    value1: 12,
                    value2: 0,
                }]),
            },
        );

        assert_eq!(
            sink.events,
            std::vec![
                Event::Detail {
                    oid: 1,
                    phase: CommissionPhase::EncoderCheck.to_u8(),
                    code: 2,
                    status: 1,
                    value0: 12,
                    value1: 12,
                    value2: 0,
                },
                Event::Calibrate {
                    oid: 1,
                    status: 8,
                    adc_i0: 0,
                    adc_i1: 0,
                    encoder_count: 0,
                },
            ]
        );
    }

    #[test]
    fn empty_diagnostics_still_emit_terminal_replies() {
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::Selftest {
                oid: 10,
                results: SelftestResults::default(),
                diagnostics: CommissionDiagnostics::default(),
                done_status: 0,
            },
        );

        assert_eq!(
            sink.events,
            std::vec![Event::SelftestDone { oid: 10, status: 0 }]
        );
    }

    #[fixture_test]
    fn result_variants_emit_single_result_events() {
        crate::state::report_seq::reset_report_seq();
        let mut sink = RecordingSink::default();
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CalibrateResult {
                oid: 1,
                status: 2,
                result: AdcCalResult {
                    adc_i0: 3,
                    adc_i1: 4,
                    encoder_count: 5,
                },
                diagnostics: CommissionDiagnostics::default(),
            },
        );
        emit_terminal_reply(
            &mut sink,
            0,
            ReplyPayload::CommissionResult {
                gain_floor_timing: GainFloorTimingLog::new(),
                oid: 6,
                status: 7,
                result: commission_result(),
            },
        );

        let mut expected = std::vec![
            Event::Calibrate {
                oid: 1,
                status: 2,
                adc_i0: 3,
                adc_i1: 4,
                encoder_count: 5,
            },
            Event::ResistanceAxis {
                oid: 6,
                electrical_axis: 0,
                phi_e_ext: 0,
                r_count_slope_milli: 1040,
                intercept_count: 5,
                rmse_permille: 7,
                selected_mask: 0b1111_1000,
                signed_count_slope_milli: 1045,
                signed_asymmetry_permille: 9,
                drift_permille: 11,
            },
            Event::ResistanceAxis {
                oid: 6,
                electrical_axis: 1,
                phi_e_ext: 16_384,
                r_count_slope_milli: 1060,
                intercept_count: 6,
                rmse_permille: 8,
                selected_mask: 0b0111_1100,
                signed_count_slope_milli: 1055,
                signed_asymmetry_permille: 10,
                drift_permille: 12,
            },
            Event::ResistanceRun {
                oid: 6,
                status: 0,
                selected_r_count_slope_milli: 1050,
                gain_path_count_slope_milli: 16,
                warning_flags: 0,
                status_flags_or: 0,
                peak_abs_current_count: 1_440,
                max_abs_steady_mean_current_count: 1_280,
                current_ceiling_count: 1_600,
                power_stage_tripped: false,
            },
        ];
        expected.extend(inductance_events(6));
        expected.extend(current_loop_events(6, 7));
        expected.extend([
            Event::CommissionTiming {
                oid: 6,
                method: 0,
                status: 0,
            },
            Event::CommissionTiming {
                oid: 6,
                method: 1,
                status: 0,
            },
            Event::CommissionTiming {
                oid: 6,
                method: 2,
                status: 0,
            },
            Event::PlantGain {
                oid: 6,
                plant_gain_milli: 16_700,
            },
            Event::Commission {
                oid: 6,
                status: 7,
                r_count_milli: 11,
                l_count_micro: 12,
                velocity_p: 31,
                velocity_i: 32,
                position_p: 33,
            },
        ]);

        assert_eq!(sink.events, expected);
    }

    #[test]
    fn phase_helper_emits_zero_status_phase_reply() {
        let mut sink = RecordingSink::default();
        emit_phase_reply(&mut sink, 12, CommissionPhase::ClosedLoopActivation);

        assert_eq!(
            sink.events,
            std::vec![Event::Phase {
                oid: 12,
                phase: 10,
                status: 0,
            }]
        );
    }
}

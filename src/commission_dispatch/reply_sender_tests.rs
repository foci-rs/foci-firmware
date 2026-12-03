use ::ankyra::SendReply;

use super::reply_sender::{
    SenderReplySink, emit_phase_reply, emit_terminal_reply, emit_trace_mode_state,
};
use super::{CommissionReplySink, ReplyPayload};
use crate::ankyra::replies::{
    FociCalibrateResult, FociClosedLoopActivation, FociCommissionDetail, FociCommissionDone,
    FociCommissionPhase, FociCommissionPlantGain, FociCommissionTiming, FociCurrentLoopFilters,
    FociCurrentLoopHold, FociCurrentLoopRun, FociCurrentValidationAxis, FociGainFloorTiming,
    FociInductanceEstimate, FociInductanceFrame, FociInductanceRun, FociResistanceAxis,
    FociResistanceRun, FociSelftestDone, FociSelftestResult, FociTraceModeState,
};
use crate::capture_interference::InterferenceSnapshot;
use crate::commissioning::run_types::CommissionPhase;
use crate::commissioning::types::{AdcCalResult, GainFloorCaptureTiming};
use crate::selftest::{CommissionDiagnostic, SelftestStageValue};
use crate::tmc_diagnostics::{
    ClosedLoopActivationReport, CommissionTimingReport, CurrentLoopFiltersReport,
    CurrentLoopHoldReport, CurrentLoopRunReport, CurrentValidationAxisReport,
    InductanceEstimateReport, InductanceFrameReport, InductanceRunReport, ResistanceAxisReport,
    ResistanceRunReport,
};
use crate::trace::sampling::TraceMode;

#[derive(Default)]
struct RecordingSender {
    timing: Option<FociCommissionTiming>,
    gain_floor_timing: Option<FociGainFloorTiming>,
    plant_gain: Option<FociCommissionPlantGain>,
    done: Option<FociCommissionDone>,
    detail: Option<FociCommissionDetail>,
    phase: Option<FociCommissionPhase>,
    trace_mode: Option<FociTraceModeState>,
    resistance_run: Option<FociResistanceRun>,
    resistance_axis: Option<FociResistanceAxis>,
    inductance_run: Option<FociInductanceRun>,
    inductance_frame: Option<FociInductanceFrame>,
    inductance_estimate: Option<FociInductanceEstimate>,
    current_loop_hold: Option<FociCurrentLoopHold>,
    closed_loop_activation: Option<FociClosedLoopActivation>,
    current_loop_filters: Option<FociCurrentLoopFilters>,
    current_loop_run: Option<FociCurrentLoopRun>,
    current_validation_axis: Option<FociCurrentValidationAxis>,
    calibrate_result: Option<FociCalibrateResult>,
    selftest_result: Option<FociSelftestResult>,
    selftest_done: Option<FociSelftestDone>,
    order: std::vec::Vec<&'static str>,
}

macro_rules! record {
    ($($reply:ident => $field:ident),* $(,)?) => {$(
        impl SendReply<$reply> for RecordingSender {
            fn send(&mut self, payload: $reply) {
                self.order.push(stringify!($field));
                self.$field = Some(payload);
            }
        }
    )*};
}

record! {
    FociCommissionTiming => timing,
    FociGainFloorTiming => gain_floor_timing,
    FociCommissionPlantGain => plant_gain,
    FociCommissionDone => done,
    FociCommissionDetail => detail,
    FociCommissionPhase => phase,
    FociTraceModeState => trace_mode,
    FociResistanceRun => resistance_run,
    FociResistanceAxis => resistance_axis,
    FociInductanceRun => inductance_run,
    FociInductanceFrame => inductance_frame,
    FociInductanceEstimate => inductance_estimate,
    FociCurrentLoopHold => current_loop_hold,
    FociClosedLoopActivation => closed_loop_activation,
    FociCurrentLoopFilters => current_loop_filters,
    FociCurrentLoopRun => current_loop_run,
    FociCurrentValidationAxis => current_validation_axis,
    FociCalibrateResult => calibrate_result,
    FociSelftestResult => selftest_result,
    FociSelftestDone => selftest_done,
}

#[test]
fn timing_report_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_commission_timing(CommissionTimingReport {
        oid: 1,
        method: 2,
        status: 3,
        requested_period_us: 4,
        valid_samples: 5,
        missed_samples: 6,
        max_consecutive_misses: 7,
        max_lateness_us: 8,
        max_interval_us: 9,
        max_poll_wall_us: 10,
        max_spi_wall_us: 11,
    });

    let sent = sender.timing.expect("timing reply was not sent");
    assert_eq!(
        [
            u32::from(sent.oid),
            u32::from(sent.method),
            u32::from(sent.status),
            u32::from(sent.requested_period_us),
            u32::from(sent.valid_samples),
            u32::from(sent.missed_samples),
            u32::from(sent.max_consecutive_misses),
            sent.max_lateness_us,
            sent.max_interval_us,
            sent.max_poll_wall_us,
            sent.max_spi_wall_us,
        ],
        [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]
    );
    assert_eq!(sender.order, ["timing"]);
}

#[test]
fn plant_gain_reply_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_commission_plant_gain(3, 16_700);

    let sent = sender.plant_gain.expect("plant gain reply was not sent");
    assert_eq!((sent.oid, sent.plant_gain_milli), (3, 16_700));
    assert_eq!(sender.order, ["plant_gain"]);
}

#[test]
fn gain_floor_timing_reply_carries_every_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_gain_floor_timing(
        1,
        GainFloorCaptureTiming {
            capture_index: 2,
            result: 3,
            dropped_slots: 4,
            valid_samples: 5,
            first_dropped_slot: 6,
            max_lateness_us: 7,
            max_service_us: 8,
            max_spi_wall_us: 9,
            interference: InterferenceSnapshot {
                analog_spans: 10,
                analog_busy_us: 11,
                usb_spans: 12,
                usb_busy_us: 13,
            },
        },
    );

    let sent = sender
        .gain_floor_timing
        .expect("gain-floor timing reply was not sent");
    assert_eq!(
        [
            u32::from(sent.oid),
            u32::from(sent.capture),
            u32::from(sent.result),
            u32::from(sent.dropped_slots),
            u32::from(sent.valid_samples),
            u32::from(sent.first_dropped_slot),
            sent.max_lateness_us,
            sent.max_service_us,
            sent.max_spi_wall_us,
            sent.analog_spans,
            sent.analog_busy_us,
            sent.usb_spans,
            sent.usb_busy_us,
        ],
        [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
    );
    assert_eq!(sender.order, ["gain_floor_timing"]);
}

#[test]
fn done_report_reaches_the_sender_field_for_field() {
    let report = FociCommissionDone {
        oid: 1,
        status: 2,
        r_count_milli: 3,
        l_count_micro: 4,
        flux_p: 5,
        flux_i: 6,
        torque_p: 7,
        torque_i: 8,
        lambda_us: 9,
        theta_e_us: 10,
        theta_source: 11,
        bandwidth_hz: 12,
        velocity_p: 13,
        velocity_i: 14,
        position_p: 15,
        inner_warning_flags: 16,
        timing_summary: 17,
    };
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_commission_done(report);

    let sent = sender.done.expect("done reply was not sent");
    assert_eq!(
        [
            u32::from(sent.oid),
            u32::from(sent.status),
            sent.r_count_milli,
            sent.l_count_micro,
            u32::from(sent.flux_p),
            u32::from(sent.flux_i),
            u32::from(sent.torque_p),
            u32::from(sent.torque_i),
            sent.lambda_us,
            sent.theta_e_us,
            u32::from(sent.theta_source),
            u32::from(sent.bandwidth_hz),
            u32::from(sent.velocity_p),
            u32::from(sent.velocity_i),
            u32::from(sent.position_p),
            u32::from(sent.inner_warning_flags),
            sent.timing_summary,
        ],
        [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17]
    );
}

#[test]
fn detail_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_commission_detail(
        9,
        CommissionDiagnostic {
            phase: 1,
            code: 2,
            status: 3,
            value0: 4,
            value1: 5,
            value2: 6,
        },
    );

    let sent = sender.detail.expect("detail reply was not sent");
    assert_eq!(
        [
            u32::from(sent.oid),
            u32::from(sent.phase),
            u32::from(sent.code),
            u32::from(sent.status),
            sent.value0,
            sent.value1,
            sent.value2,
        ],
        [9, 1, 2, 3, 4, 5, 6]
    );
}

#[test]
fn phase_reply_carries_the_wire_code_for_the_phase() {
    let mut sender = RecordingSender::default();
    emit_phase_reply(&mut sender, 4, CommissionPhase::CurrentTune);

    let sent = sender.phase.expect("phase reply was not sent");
    assert_eq!(sent.oid, 4);
    assert_eq!(sent.phase, CommissionPhase::CurrentTune.to_u8());
    assert_eq!(sent.status, 0);
}

#[test]
fn terminal_phase_payload_sends_its_diagnostics_before_the_phase_reply() {
    let mut diagnostics = crate::selftest::CommissionDiagnostics::default();
    diagnostics.push(CommissionDiagnostic {
        phase: 7,
        code: 1,
        status: 0,
        value0: 0,
        value1: 0,
        value2: 0,
    });
    let mut sender = RecordingSender::default();
    emit_terminal_reply(
        &mut sender,
        0,
        ReplyPayload::CommissionPhase {
            gain_floor_timing: crate::commissioning::types::GainFloorTimingLog::new(),
            oid: 3,
            phase: 7,
            status: 12,
            diagnostics,
        },
    );

    assert_eq!(sender.order, ["detail", "phase"]);
    assert_eq!(sender.detail.expect("diagnostic was not sent").phase, 7);
    let phase = sender.phase.expect("phase reply was not sent");
    assert_eq!((phase.oid, phase.phase, phase.status), (3, 7, 12));
}

#[test]
fn trace_mode_state_reports_the_mode_wire_value() {
    let mut sender = RecordingSender::default();
    emit_trace_mode_state(&mut sender, 2, TraceMode::Diagnostic);

    let sent = sender.trace_mode.expect("trace mode reply was not sent");
    assert_eq!(sent.oid, 2);
    assert_eq!(sent.mode, TraceMode::Diagnostic as u8);
}

#[test]
fn resistance_run_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_resistance_run(ResistanceRunReport {
        oid: 101,
        status: 102,
        selected_r_count_slope_milli: -103,
        gain_path_count_slope_milli: -104,
        warning_flags: 105,
        status_flags_or: 106,
        peak_abs_current_count: 107,
        max_abs_steady_mean_current_count: 108,
        current_ceiling_count: 109,
        power_stage_tripped: true,
        pwm_maxcnt_readback: 111,
        bbm_readback: 112,
        dsadc_mdec_readback: 113,
        pwm_sv_chop_readback: 114,
    });

    let sent = sender
        .resistance_run
        .expect("resistance run reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.status),
            i64::from(sent.selected_r_count_slope_milli),
            i64::from(sent.gain_path_count_slope_milli),
            i64::from(sent.warning_flags),
            i64::from(sent.status_flags_or),
            i64::from(sent.peak_abs_current_count),
            i64::from(sent.max_abs_steady_mean_current_count),
            i64::from(sent.current_ceiling_count),
            i64::from(sent.power_stage_tripped),
            i64::from(sent.pwm_maxcnt_readback),
            i64::from(sent.bbm_readback),
            i64::from(sent.dsadc_mdec_readback),
            i64::from(sent.pwm_sv_chop_readback),
        ],
        [
            101, 102, -103, -104, 105, 106, 107, 108, 109, 1, 111, 112, 113, 114
        ]
    );
    assert_eq!(sender.order, ["resistance_run"]);
}

#[test]
fn resistance_axis_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_resistance_axis(ResistanceAxisReport {
        oid: 101,
        electrical_axis: 102,
        phi_e_ext: 103,
        r_count_slope_milli: -104,
        intercept_count: -105,
        rmse_permille: 106,
        selected_mask: 107,
        excluded_point_mask: 108,
        selected_count: 109,
        signed_count_slope_milli: -110,
        signed_asymmetry_permille: 111,
        drift_permille: 112,
        warning_flags: 113,
    });

    let sent = sender
        .resistance_axis
        .expect("resistance axis reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.electrical_axis),
            i64::from(sent.phi_e_ext),
            i64::from(sent.r_count_slope_milli),
            i64::from(sent.intercept_count),
            i64::from(sent.rmse_permille),
            i64::from(sent.selected_mask),
            i64::from(sent.excluded_point_mask),
            i64::from(sent.selected_count),
            i64::from(sent.signed_count_slope_milli),
            i64::from(sent.signed_asymmetry_permille),
            i64::from(sent.drift_permille),
            i64::from(sent.warning_flags),
        ],
        [
            101, 102, 103, -104, -105, 106, 107, 108, 109, -110, 111, 112, 113
        ]
    );
    assert_eq!(sender.order, ["resistance_axis"]);
}

#[test]
fn inductance_run_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_inductance_run(InductanceRunReport {
        oid: 101,
        source: 102,
        status: 103,
        warning_flags: 104,
        ud_count: -105,
        realized_frequency_millihz: 106,
        elapsed_us: 107,
        openloop_phi_delta_counts: 108,
        sample_count: 109,
        encoder_delta_counts: -110,
        status_flags_or: 111,
        ramp_entry_velocity: -112,
        ramp_wait_us: 113,
        ramp_polls: 114,
    });

    let sent = sender
        .inductance_run
        .expect("inductance run reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.source),
            i64::from(sent.status),
            i64::from(sent.warning_flags),
            i64::from(sent.ud_count),
            i64::from(sent.realized_frequency_millihz),
            i64::from(sent.elapsed_us),
            i64::from(sent.openloop_phi_delta_counts),
            i64::from(sent.sample_count),
            i64::from(sent.encoder_delta_counts),
            i64::from(sent.status_flags_or),
            i64::from(sent.ramp_entry_velocity),
            i64::from(sent.ramp_wait_us),
            i64::from(sent.ramp_polls),
        ],
        [
            101, 102, 103, 104, -105, 106, 107, 108, 109, -110, 111, -112, 113, 114
        ]
    );
    assert_eq!(sender.order, ["inductance_run"]);
}

#[test]
fn inductance_frame_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_inductance_frame(InductanceFrameReport {
        oid: 101,
        id_mean_milli_count: -102,
        iq_mean_milli_count: -103,
        id_rms_milli_count: 104,
        iq_rms_milli_count: 105,
        drift_permille: 106,
        zero_id_mean_milli_count: -107,
        zero_iq_mean_milli_count: -108,
    });

    let sent = sender
        .inductance_frame
        .expect("inductance frame reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.id_mean_milli_count),
            i64::from(sent.iq_mean_milli_count),
            i64::from(sent.id_rms_milli_count),
            i64::from(sent.iq_rms_milli_count),
            i64::from(sent.drift_permille),
            i64::from(sent.zero_id_mean_milli_count),
            i64::from(sent.zero_iq_mean_milli_count),
        ],
        [101, -102, -103, 104, 105, 106, -107, -108]
    );
    assert_eq!(sender.order, ["inductance_frame"]);
}

#[test]
fn inductance_estimate_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_inductance_estimate(InductanceEstimateReport {
        oid: 101,
        x_average_count_ratio_milli: 102,
        x_d_count_ratio_milli: 103,
        x_q_count_ratio_milli: 104,
        saliency_status: 105,
        saliency_permille: 106,
        x_mag_nominal_count_ratio_milli: 107,
        x_mag_shift_minus_permille: 108,
        x_mag_shift_plus_permille: 109,
        x_mag_vs_quad_permille: 110,
    });

    let sent = sender
        .inductance_estimate
        .expect("inductance estimate reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.x_average_count_ratio_milli),
            i64::from(sent.x_d_count_ratio_milli),
            i64::from(sent.x_q_count_ratio_milli),
            i64::from(sent.saliency_status),
            i64::from(sent.saliency_permille),
            i64::from(sent.x_mag_nominal_count_ratio_milli),
            i64::from(sent.x_mag_shift_minus_permille),
            i64::from(sent.x_mag_shift_plus_permille),
            i64::from(sent.x_mag_vs_quad_permille),
        ],
        [101, 102, 103, 104, 105, 106, 107, 108, 109, 110]
    );
    assert_eq!(sender.order, ["inductance_estimate"]);
}

#[test]
fn current_loop_hold_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_current_loop_hold(CurrentLoopHoldReport {
        oid: 101,
        hold_status: 102,
        warning_flags: 103,
        elapsed_us: 104,
        requested_sample_period_us: 105,
        sample_count: 106,
        position_span_count: 107,
        position_drift_count: 108,
        torque_mean_count: -109,
        torque_rms_count: 110,
        torque_peak_to_peak_count: 111,
        torque_crossing_count: 112,
        flux_mean_count: -113,
        flux_rms_count: 114,
        flux_peak_to_peak_count: 115,
        flux_crossing_count: 116,
        status_flags_or: 117,
        actionable_status_count: 118,
    });

    let sent = sender
        .current_loop_hold
        .expect("current-loop hold reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.hold_status),
            i64::from(sent.warning_flags),
            i64::from(sent.elapsed_us),
            i64::from(sent.requested_sample_period_us),
            i64::from(sent.sample_count),
            i64::from(sent.position_span_count),
            i64::from(sent.position_drift_count),
            i64::from(sent.torque_mean_count),
            i64::from(sent.torque_rms_count),
            i64::from(sent.torque_peak_to_peak_count),
            i64::from(sent.torque_crossing_count),
            i64::from(sent.flux_mean_count),
            i64::from(sent.flux_rms_count),
            i64::from(sent.flux_peak_to_peak_count),
            i64::from(sent.flux_crossing_count),
            i64::from(sent.status_flags_or),
            i64::from(sent.actionable_status_count),
        ],
        [
            101, 102, 103, 104, 105, 106, 107, 108, -109, 110, 111, 112, -113, 114, 115, 116, 117,
            118
        ]
    );
    assert_eq!(sender.order, ["current_loop_hold"]);
}

#[test]
fn closed_loop_activation_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_closed_loop_activation(ClosedLoopActivationReport {
        oid: 101,
        entry_status: 102,
        position_1: -103,
        position_2: -104,
        drift_count: 105,
        threshold_count: 106,
        runaway: 107,
    });

    let sent = sender
        .closed_loop_activation
        .expect("closed-loop activation reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.entry_status),
            i64::from(sent.position_1),
            i64::from(sent.position_2),
            i64::from(sent.drift_count),
            i64::from(sent.threshold_count),
            i64::from(sent.runaway),
        ],
        [101, 102, -103, -104, 105, 106, 107]
    );
    assert_eq!(sender.order, ["closed_loop_activation"]);
}

#[test]
fn current_loop_filters_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_current_loop_filters(CurrentLoopFiltersReport {
        oid: 101,
        velocity_filter_hz: 102,
        torque_filter_hz: 103,
        position_filter_hz: 104,
        flux_filter_hz: 105,
    });

    let sent = sender
        .current_loop_filters
        .expect("current-loop filters reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.velocity_filter_hz),
            i64::from(sent.torque_filter_hz),
            i64::from(sent.position_filter_hz),
            i64::from(sent.flux_filter_hz),
        ],
        [101, 102, 103, 104, 105]
    );
    assert_eq!(sender.order, ["current_loop_filters"]);
}

#[test]
fn current_loop_run_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_current_loop_run(CurrentLoopRunReport {
        oid: 101,
        status: 102,
        gains_source: 103,
        candidate_gains_source: 104,
        axis_split_source: 105,
        candidate_axis_split_source: 106,
        gains_tier: 107,
        candidate_gains_tier: 108,
        measured_axis_split_permille: 109,
        candidate_measured_axis_split_permille: 110,
        applied_axis_split_permille: 111,
        candidate_applied_axis_split_permille: 112,
        axis_split_clamped: 113,
        candidate_axis_split_clamped: 114,
        candidate_flux_p: 115,
        candidate_flux_i: 116,
        candidate_torque_p: 117,
        candidate_torque_i: 118,
        candidate_attempt: 119,
        current_validation_axes: 120,
        flux_validation_sample_count: 121,
        torque_validation_sample_count: 122,
        retry_budget_exhausted: 123,
        failure_reason: 124,
    });

    let sent = sender
        .current_loop_run
        .expect("current-loop run reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.status),
            i64::from(sent.gains_source),
            i64::from(sent.candidate_gains_source),
            i64::from(sent.axis_split_source),
            i64::from(sent.candidate_axis_split_source),
            i64::from(sent.gains_tier),
            i64::from(sent.candidate_gains_tier),
            i64::from(sent.measured_axis_split_permille),
            i64::from(sent.candidate_measured_axis_split_permille),
            i64::from(sent.applied_axis_split_permille),
            i64::from(sent.candidate_applied_axis_split_permille),
            i64::from(sent.axis_split_clamped),
            i64::from(sent.candidate_axis_split_clamped),
            i64::from(sent.candidate_flux_p),
            i64::from(sent.candidate_flux_i),
            i64::from(sent.candidate_torque_p),
            i64::from(sent.candidate_torque_i),
            i64::from(sent.candidate_attempt),
            i64::from(sent.current_validation_axes),
            i64::from(sent.flux_validation_sample_count),
            i64::from(sent.torque_validation_sample_count),
            i64::from(sent.retry_budget_exhausted),
            i64::from(sent.failure_reason),
        ],
        [
            101, 102, 103, 104, 105, 106, 107, 108, 109, 110, 111, 112, 113, 114, 115, 116, 117,
            118, 119, 120, 121, 122, 123, 124
        ]
    );
    assert_eq!(sender.order, ["current_loop_run"]);
}

#[test]
fn current_validation_axis_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_current_validation_axis(CurrentValidationAxisReport {
        oid: 101,
        axis: 102,
        sample_index: 103,
        status: 104,
        attempt: 105,
        target: -106,
        sample_delay_ms: 107,
        positive_response_permille: 108,
        negative_response_permille: 109,
        cross_axis_permille: 110,
        cross_axis_peak_permille: 111,
        voltage_output_permille: 112,
        encoder_delta_counts: 113,
        positive_encoder_delta_counts: -114,
        negative_encoder_delta_counts: -115,
        status_flags_or: 116,
    });

    let sent = sender
        .current_validation_axis
        .expect("current-validation axis reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.axis),
            i64::from(sent.sample_index),
            i64::from(sent.status),
            i64::from(sent.attempt),
            i64::from(sent.target),
            i64::from(sent.sample_delay_ms),
            i64::from(sent.positive_response_permille),
            i64::from(sent.negative_response_permille),
            i64::from(sent.cross_axis_permille),
            i64::from(sent.cross_axis_peak_permille),
            i64::from(sent.voltage_output_permille),
            i64::from(sent.encoder_delta_counts),
            i64::from(sent.positive_encoder_delta_counts),
            i64::from(sent.negative_encoder_delta_counts),
            i64::from(sent.status_flags_or),
        ],
        [
            101, 102, 103, 104, 105, -106, 107, 108, 109, 110, 111, 112, 113, -114, -115, 116
        ]
    );
    assert_eq!(sender.order, ["current_validation_axis"]);
}

#[test]
fn calibrate_result_reaches_the_sender_field_for_field() {
    let result = AdcCalResult {
        adc_i0: 103,
        adc_i1: 104,
        encoder_count: 105,
    };
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_calibrate_result(101, 102, &result);

    let sent = sender
        .calibrate_result
        .expect("calibrate result reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.status),
            i64::from(sent.adc_i0),
            i64::from(sent.adc_i1),
            i64::from(sent.encoder_count),
        ],
        [101, 102, 103, 104, 105]
    );
    assert_eq!(sender.order, ["calibrate_result"]);
}

#[test]
fn selftest_result_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_selftest_result(
        101,
        102,
        SelftestStageValue {
            status: 103,
            value: 104,
        },
    );

    let sent = sender
        .selftest_result
        .expect("selftest result reply was not sent");
    assert_eq!(
        [
            i64::from(sent.oid),
            i64::from(sent.stage),
            i64::from(sent.status),
            i64::from(sent.value),
        ],
        [101, 102, 103, 104]
    );
    assert_eq!(sender.order, ["selftest_result"]);
}

#[test]
fn selftest_done_reaches_the_sender_field_for_field() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_selftest_done(101, 102);

    let sent = sender
        .selftest_done
        .expect("selftest done reply was not sent");
    assert_eq!([i64::from(sent.oid), i64::from(sent.status)], [101, 102]);
    assert_eq!(sender.order, ["selftest_done"]);
}

#[test]
fn resistance_run_reports_a_power_stage_that_did_not_trip_as_zero() {
    let mut sender = RecordingSender::default();
    SenderReplySink::new(&mut sender).foci_resistance_run(ResistanceRunReport {
        oid: 101,
        status: 102,
        selected_r_count_slope_milli: 103,
        gain_path_count_slope_milli: 104,
        warning_flags: 105,
        status_flags_or: 106,
        peak_abs_current_count: 107,
        max_abs_steady_mean_current_count: 108,
        current_ceiling_count: 109,
        power_stage_tripped: false,
        pwm_maxcnt_readback: 111,
        bbm_readback: 112,
        dsadc_mdec_readback: 113,
        pwm_sv_chop_readback: 114,
    });

    let sent = sender
        .resistance_run
        .expect("resistance run reply was not sent");
    assert_eq!(sent.power_stage_tripped, 0);
}

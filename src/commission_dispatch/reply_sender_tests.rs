use ::ankyra::SendReply;

use super::reply_sender::{
    SenderReplySink, emit_phase_reply, emit_terminal_reply, emit_trace_mode_state,
};
use super::{CommissionReplySink, ReplyPayload};
use crate::ankyra::replies::{
    FociCalibrateResult, FociClosedLoopActivation, FociCommissionDetail, FociCommissionDone,
    FociCommissionPhase, FociCommissionTiming, FociCurrentLoopFilters, FociCurrentLoopHold,
    FociCurrentLoopRun, FociCurrentValidationAxis, FociInductanceEstimate, FociInductanceFrame,
    FociInductanceRun, FociResistanceAxis, FociResistanceRun, FociSelftestDone, FociSelftestResult,
    FociTraceModeState,
};
use crate::commissioning::run_types::CommissionPhase;
use crate::selftest::CommissionDiagnostic;
use crate::tmc_diagnostics::CommissionTimingReport;
use crate::trace::sampling::TraceMode;

#[derive(Default)]
struct RecordingSender {
    timing: Option<FociCommissionTiming>,
    done: Option<FociCommissionDone>,
    detail: Option<FociCommissionDetail>,
    phase: Option<FociCommissionPhase>,
    trace_mode: Option<FociTraceModeState>,
    order: std::vec::Vec<&'static str>,
    others: usize,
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

macro_rules! count_only {
    ($($reply:ident),* $(,)?) => {$(
        impl SendReply<$reply> for RecordingSender {
            fn send(&mut self, _payload: $reply) {
                self.others += 1;
            }
        }
    )*};
}

record! {
    FociCommissionTiming => timing,
    FociCommissionDone => done,
    FociCommissionDetail => detail,
    FociCommissionPhase => phase,
    FociTraceModeState => trace_mode,
}

count_only! {
    FociCalibrateResult, FociClosedLoopActivation, FociCurrentLoopFilters, FociCurrentLoopHold,
    FociCurrentLoopRun, FociCurrentValidationAxis, FociInductanceEstimate, FociInductanceFrame,
    FociInductanceRun, FociResistanceAxis, FociResistanceRun, FociSelftestDone,
    FociSelftestResult,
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
    assert_eq!(sender.others, 0);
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

use super::test_support::{
    MockBackend, SpiOp, accepted_commission_result, dispatch_state, fresh_state_locals,
};
use super::*;
use crate::autotune::CommissionProfile;
use crate::commissioning::backend::CommissionMotorControl;
use crate::tmc_control::lifecycle::LifecycleFlag;
use foci_firmware_macros::fixture_test;

const TEST_MOTOR_SENTINEL: u32 = 0x0002_0032;
const TEST_RUN_CURRENT_LIMIT: u16 = 0x1234;

fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
    crate::state::tmc::tmc_channel0()
}

async fn seed_motor_sentinel(backend: &mut MockBackend) {
    tmc_state()
        .motor_sentinel
        .store(TEST_MOTOR_SENTINEL, core::sync::atomic::Ordering::Relaxed);
    tmc_state().store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::new(u32::from(TEST_RUN_CURRENT_LIMIT))
            .unwrap(),
        core::sync::atomic::Ordering::Relaxed,
    );
    backend
        .write_register(
            foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
            TEST_MOTOR_SENTINEL,
        )
        .await
        .expect("test MOTOR_TYPE sentinel write should succeed");
}

fn sample_outer_result() -> crate::commissioning::types::OuterResult {
    crate::commissioning::types::OuterResult {
        status: crate::autotune::CommissionStatus::Accepted,
        velocity_p: 1152,
        velocity_i: 0,
        velocity_limit: 500_000,
        position_p: 640,
        position_i: 0,
        velocity_filter_hz: 0,
        position_filter_hz: 0,
        flux_filter_hz: 0,
        torque_filter_hz: 0,
        warning_code: 0,
        provenance: crate::commissioning::types::TuneProvenance::default(),
        position_tune: crate::commissioning::types::PositionTuneProvenance::default(),
        position_tune_outcome_code: 0,
        motor_disarmed: false,
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OutcomeTag {
    Continue,
    PhaseChanged,
    Evidence,
    Terminal {
        stop_trace: bool,
        stepper: StepperPostAction,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct OpTrace {
    events: std::vec::Vec<SpiOp>,
    outcome_tag: OutcomeTag,
    terminal_cause: Option<u16>,
    engine_consumed: bool,
}

fn terminal_shape(reply: &ReplyPayload) -> Option<u16> {
    match reply {
        ReplyPayload::CommissionPhase { status, .. }
        | ReplyPayload::CommissionResult { status, .. }
        | ReplyPayload::CalibrateResult { status, .. } => Some(u16::from(*status)),
        ReplyPayload::Selftest { done_status, .. } => Some(u16::from(*done_status)),
    }
}

async fn drive_and_trace(
    result: StepResult,
    engine: &mut Option<CommissioningEngine>,
    backend: &mut MockBackend,
    state: &mut DispatchState<'_>,
) -> (CommissionOutcome, OpTrace) {
    let outcome = drive_commission_result(result, engine, backend, state, 4095).await;

    let (outcome_tag, terminal_cause) = match &outcome {
        CommissionOutcome::Continue => (OutcomeTag::Continue, None),
        CommissionOutcome::PhaseChanged { .. } => (OutcomeTag::PhaseChanged, None),
        CommissionOutcome::Evidence { .. } => (OutcomeTag::Evidence, None),
        CommissionOutcome::Terminal { reply, actions } => {
            let cause = terminal_shape(reply);
            (
                OutcomeTag::Terminal {
                    stop_trace: actions.stop_trace,
                    stepper: actions.stepper,
                },
                cause,
            )
        }
    };

    if let CommissionOutcome::Terminal { actions, .. } = &outcome {
        let _ = apply_stepper_post_action_state(actions.stepper, state);
        if actions.stepper == StepperPostAction::ArmPreservePosition {
            backend.record_lifecycle(LifecycleFlag::MotorArmed, true);
        }
    }

    let trace = OpTrace {
        events: backend.spi_log.clone(),
        outcome_tag,
        terminal_cause,
        engine_consumed: engine.is_none(),
    };
    (outcome, trace)
}

async fn run_variant(
    result: StepResult,
    engine: &mut Option<CommissioningEngine>,
    backend: &mut MockBackend,
    state: &mut DispatchState<'_>,
) -> OpTrace {
    drive_and_trace(result, engine, backend, state).await.1
}

fn index_of(events: &[SpiOp], target: SpiOp) -> Option<usize> {
    events.iter().position(|op| *op == target)
}

fn contains(events: &[SpiOp], target: SpiOp) -> bool {
    index_of(events, target).is_some()
}

#[fixture_test]
async fn calibrate_done_success_arms_electrical_before_steps() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(0));
    seed_motor_sentinel(&mut backend).await;
    let cal_result = crate::commissioning::types::AdcCalResult {
        adc_i0: 0,
        adc_i1: 0,
        encoder_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
    };

    let trace = run_variant(
        StepResult::CalibrateDone(cal_result),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: false,
            stepper: StepperPostAction::ArmPreservePosition,
        }
    );
    assert_eq!(trace.terminal_cause, Some(0));

    let enabled_index = index_of(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: true,
        },
    )
    .expect("arm_motor_electrical must record MotorEnabled(true)");
    let armed_index = index_of(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorArmed,
            value: true,
        },
    )
    .expect("apply_stepper_post_action_state must record MotorArmed(true)");
    assert!(
        enabled_index < armed_index,
        "arm_motor_electrical must complete before arm_motor_for_steps runs"
    );
    assert!(contains(&trace.events, SpiOp::EnablePin(true)));
}

#[fixture_test]
async fn calibrate_done_gain_restore_failure_disarms_without_arming() {
    let mut backend = MockBackend::new();
    backend.fail_writes_remaining = Some((foci_tmc4671::registers::PID_FLUX_P_FLUX_I.addr(), 1));
    let (mut cal, mut en, _) = fresh_state_locals();
    let mut gains = Some(crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    });
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(0));
    seed_motor_sentinel(&mut backend).await;
    let cal_result = crate::commissioning::types::AdcCalResult {
        adc_i0: 0,
        adc_i1: 0,
        encoder_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
    };

    let trace = run_variant(
        StepResult::CalibrateDone(cal_result),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: false,
            stepper: StepperPostAction::Stop,
        }
    );
    assert_eq!(
        trace.terminal_cause,
        Some(u16::from(
            crate::calibration::CalibrationError::SpiError.status_code()
        ))
    );
    assert!(
        !contains(
            &trace.events,
            SpiOp::Lifecycle {
                flag: LifecycleFlag::MotorEnabled,
                value: true,
            },
        ),
        "a mid-restore failure must never reach arm_motor_electrical"
    );
    assert!(!backend.enable_pin);
}

#[fixture_test]
async fn calibrate_arm_pending_config_drain_failure_takes_the_existing_error_path() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(0));
    seed_motor_sentinel(&mut backend).await;
    tmc_state().config_apply_pending.store(
        crate::state::tmc::PENDING_CURRENT,
        core::sync::atomic::Ordering::Relaxed,
    );
    backend.pending_config_result =
        Err(crate::tmc_control::pending_config::PendingConfigItem::Current);
    let cal_result = crate::commissioning::types::AdcCalResult {
        adc_i0: 0,
        adc_i1: 0,
        encoder_count: 0,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
    };

    let trace = run_variant(
        StepResult::CalibrateDone(cal_result),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: false,
            stepper: StepperPostAction::Stop,
        },
        "a refused arm must land in CalibrateDisarm, not panic or arm anyway"
    );
    assert_eq!(
        trace.terminal_cause,
        Some(u16::from(
            crate::calibration::CalibrationError::SpiError.status_code()
        ))
    );
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: true,
        },
    ));
    assert!(!backend.enable_pin);
}

#[fixture_test]
async fn inner_failed_calibrate_uses_safe_state_restore_not_disarm_motor() {
    let mut backend = MockBackend::new();
    let (_, _, mut gains) = fresh_state_locals();
    let mut cal = true;
    let mut en = true;
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(2));

    let trace = run_variant(
        StepResult::InnerFailed(crate::autotune::CommissionError::EncoderFault),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: true,
            stepper: StepperPostAction::None,
        }
    );
    assert_eq!(
        trace.terminal_cause,
        Some(u16::from(
            crate::calibration::CalibrationError::EncoderFault.status_code()
        ))
    );
    assert!(!backend.enable_pin);
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: false,
        },
    ));
    assert!(*state.calibrated);
    assert!(*state.motor_enabled);
}

#[fixture_test]
async fn selftest_done_restores_gains_without_lifecycle_events() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, _) = fresh_state_locals();
    let mut gains = Some(crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    });
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_selftest(3));

    let (outcome, trace) = drive_and_trace(
        StepResult::SelftestDone,
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: false,
            stepper: StepperPostAction::None,
        }
    );
    assert_eq!(trace.terminal_cause, Some(0));
    match outcome {
        CommissionOutcome::Terminal {
            reply: ReplyPayload::Selftest { oid, .. },
            ..
        } => assert_eq!(oid, 3),
        _ => panic!("expected Selftest"),
    }
    assert!(trace.events.iter().any(|op| matches!(
        op,
        SpiOp::Write(addr, _) if *addr == foci_tmc4671::registers::PID_FLUX_P_FLUX_I.addr()
    )));
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: true,
        },
    ));
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorArmed,
            value: true,
        },
    ));
}

#[fixture_test]
async fn commission_done_success_arms_electrical_before_preserve_position_arm() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_commission(
        0,
        CommissionProfile::Balanced,
    ));
    seed_motor_sentinel(&mut backend).await;

    let trace = run_variant(
        StepResult::CommissionDone(accepted_commission_result()),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: true,
            stepper: StepperPostAction::ArmPreservePosition,
        }
    );
    let enabled_index = index_of(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: true,
        },
    )
    .expect("must record MotorEnabled(true)");
    let armed_index = index_of(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorArmed,
            value: true,
        },
    )
    .expect("must record MotorArmed(true)");
    assert!(enabled_index < armed_index);
}

#[fixture_test]
async fn commission_done_failed_status_skips_disarm_motor_and_lifecycle_events() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_commission(
        0,
        CommissionProfile::Balanced,
    ));
    let mut commission_result = accepted_commission_result();
    commission_result.inner.status = crate::autotune::CommissionStatus::Failed(
        crate::autotune::CommissionError::CurrentValidationFailed,
    );

    let trace = run_variant(
        StepResult::CommissionDone(commission_result),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: true,
            stepper: StepperPostAction::Stop,
        }
    );
    assert_eq!(
        trace.terminal_cause,
        Some(u16::from(
            crate::autotune::CommissionError::CurrentValidationFailed.status_code()
        ))
    );
    assert!(trace.events.is_empty());
    assert!(!*state.calibrated);
    assert!(!*state.motor_enabled);
}

#[fixture_test]
async fn commission_done_arm_failure_disarms_without_reaching_arm_for_steps() {
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_commission(
        0,
        CommissionProfile::Balanced,
    ));

    let trace = run_variant(
        StepResult::CommissionDone(accepted_commission_result()),
        &mut engine,
        &mut backend,
        &mut state,
    )
    .await;

    assert!(trace.engine_consumed);
    assert_eq!(
        trace.outcome_tag,
        OutcomeTag::Terminal {
            stop_trace: true,
            stepper: StepperPostAction::Stop,
        }
    );
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: true,
        },
    ));
    assert!(!contains(
        &trace.events,
        SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorArmed,
            value: true,
        },
    ));
    assert!(!backend.enable_pin);
}

struct TerminalVariant {
    name: &'static str,
    result: fn() -> StepResult,
    engine: fn() -> CommissioningEngine,
    prepare: fn(&mut MockBackend),
    seed_sentinel: bool,
    entry_calibrated: bool,
    entry_motor_enabled: bool,
    stored_gains: fn() -> Option<crate::pid::InnerLoopGains>,
    reaches_single_op_arm: bool,
}

fn no_gains() -> Option<crate::pid::InnerLoopGains> {
    None
}

fn saved_gains() -> Option<crate::pid::InnerLoopGains> {
    Some(crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    })
}

fn no_prepare(_: &mut MockBackend) {}

fn sample_adc_cal_result() -> crate::commissioning::types::AdcCalResult {
    zero_adc_cal_result()
}

fn calibrate_engine() -> CommissioningEngine {
    CommissioningEngine::new_calibrate(0)
}

fn selftest_engine() -> CommissioningEngine {
    CommissioningEngine::new_selftest(3)
}

fn commission_engine() -> CommissioningEngine {
    CommissioningEngine::new_commission(0, CommissionProfile::Balanced)
}

fn failed_commission_result() -> StepResult {
    let mut result = accepted_commission_result();
    result.inner.status = crate::autotune::CommissionStatus::Failed(
        crate::autotune::CommissionError::CurrentValidationFailed,
    );
    StepResult::CommissionDone(result)
}

fn fail_flux_gain_write(backend: &mut MockBackend) {
    backend.fail_writes_remaining = Some((foci_tmc4671::registers::PID_FLUX_P_FLUX_I.addr(), 1));
}

fn all_terminal_variants() -> [TerminalVariant; 11] {
    const BASE: TerminalVariant = TerminalVariant {
        name: "",
        result: || StepResult::SelftestDone,
        engine: selftest_engine,
        prepare: no_prepare,
        seed_sentinel: false,
        entry_calibrated: false,
        entry_motor_enabled: false,
        stored_gains: no_gains,
        reaches_single_op_arm: false,
    };
    [
        TerminalVariant {
            name: "calibrate_done_success",
            result: || StepResult::CalibrateDone(sample_adc_cal_result()),
            engine: calibrate_engine,
            seed_sentinel: true,
            reaches_single_op_arm: true,
            ..BASE
        },
        TerminalVariant {
            name: "calibrate_done_gain_restore_failure",
            result: || StepResult::CalibrateDone(sample_adc_cal_result()),
            engine: calibrate_engine,
            prepare: fail_flux_gain_write,
            seed_sentinel: true,
            stored_gains: saved_gains,
            ..BASE
        },
        TerminalVariant {
            name: "calibrate_done_arm_failure",
            result: || StepResult::CalibrateDone(sample_adc_cal_result()),
            engine: calibrate_engine,
            ..BASE
        },
        TerminalVariant {
            name: "inner_failed_calibrate",
            result: || StepResult::InnerFailed(crate::autotune::CommissionError::EncoderFault),
            engine: || CommissioningEngine::new_calibrate(2),
            entry_calibrated: true,
            entry_motor_enabled: true,
            ..BASE
        },
        TerminalVariant {
            name: "inner_failed_selftest",
            result: || StepResult::InnerFailed(crate::autotune::CommissionError::Spi),
            engine: selftest_engine,
            stored_gains: saved_gains,
            ..BASE
        },
        TerminalVariant {
            name: "inner_failed_commission",
            result: || StepResult::InnerFailed(crate::autotune::CommissionError::NoCurrent),
            engine: commission_engine,
            ..BASE
        },
        TerminalVariant {
            name: "selftest_done",
            result: || StepResult::SelftestDone,
            engine: selftest_engine,
            stored_gains: saved_gains,
            ..BASE
        },
        TerminalVariant {
            name: "selftest_done_gain_restore_failure",
            result: || StepResult::SelftestDone,
            engine: selftest_engine,
            prepare: fail_flux_gain_write,
            stored_gains: saved_gains,
            ..BASE
        },
        TerminalVariant {
            name: "commission_done_success",
            result: || StepResult::CommissionDone(accepted_commission_result()),
            engine: commission_engine,
            seed_sentinel: true,
            reaches_single_op_arm: true,
            ..BASE
        },
        TerminalVariant {
            name: "commission_done_failed_status",
            result: failed_commission_result,
            engine: commission_engine,
            ..BASE
        },
        TerminalVariant {
            name: "commission_done_arm_failure",
            result: || StepResult::CommissionDone(accepted_commission_result()),
            engine: commission_engine,
            ..BASE
        },
    ]
}

fn reset_channel0() {
    crate::state::tmc::tmc_channel0().reset();
    crate::state::stepper::stepper_channel0().reset();
}

async fn prepare_backend(variant: &TerminalVariant, backend: &mut MockBackend) {
    reset_channel0();
    (variant.prepare)(backend);
    if variant.seed_sentinel {
        seed_motor_sentinel(backend).await;
    }
}

#[derive(Debug, PartialEq, Eq)]
struct TraceSummary {
    events: std::vec::Vec<SpiOp>,
    outcome_tag: OutcomeTag,
    terminal_cause: Option<u16>,
    engine_consumed: bool,
}

fn trace_of(
    outcome: &CommissionOutcome,
    backend: &MockBackend,
    engine: &Option<CommissioningEngine>,
) -> TraceSummary {
    let (outcome_tag, terminal_cause) = match outcome {
        CommissionOutcome::Continue => (OutcomeTag::Continue, None),
        CommissionOutcome::PhaseChanged { .. } => (OutcomeTag::PhaseChanged, None),
        CommissionOutcome::Evidence { .. } => (OutcomeTag::Evidence, None),
        CommissionOutcome::Terminal { reply, actions } => {
            let cause = terminal_shape(reply);
            (
                OutcomeTag::Terminal {
                    stop_trace: actions.stop_trace,
                    stepper: actions.stepper,
                },
                cause,
            )
        }
    };
    TraceSummary {
        events: backend.spi_log.to_vec(),
        outcome_tag,
        terminal_cause,
        engine_consumed: engine.is_none(),
    }
}

fn apply_post_actions(
    outcome: &CommissionOutcome,
    backend: &mut MockBackend,
    state: &mut DispatchState<'_>,
) {
    if let CommissionOutcome::Terminal { actions, .. } = outcome {
        let _ = apply_stepper_post_action_state(actions.stepper, state);
        if actions.stepper == StepperPostAction::ArmPreservePosition {
            backend.record_lifecycle(LifecycleFlag::MotorArmed, true);
        }
    }
}

async fn run_variant_via_driver(variant: &TerminalVariant) -> TraceSummary {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());

    let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
    let outcome = drive_commission_result(
        (variant.result)(),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    apply_post_actions(&outcome, &mut backend, &mut state);
    trace_of(&outcome, &backend, &engine)
}

async fn run_variant_via_machine(variant: &TerminalVariant) -> TraceSummary {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());

    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut polls = 0usize;
    let outcome = loop {
        polls += 1;
        assert!(
            polls < 64,
            "{}: restore machine did not terminate",
            variant.name
        );
        assert!(
            machine.is_pending(),
            "{}: machine stopped early",
            variant.name
        );
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        match machine
            .poll_step(&mut engine, &mut backend, &mut state, None)
            .await
        {
            RestoreStep::Pending => {}
            RestoreStep::Done(outcome) => break outcome,
        }
    };
    assert!(
        !machine.is_pending(),
        "{}: machine still pending after Done",
        variant.name
    );
    let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
    apply_post_actions(&outcome, &mut backend, &mut state);
    trace_of(&outcome, &backend, &engine)
}

async fn assert_disarm_phase_one_op_per_poll(variant: &TerminalVariant) {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());
    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut previous_len = backend.spi_log.len();
    let mut previous_verified = backend.verified_write_calls;
    let mut previous_attributed = backend.raw_ops_attributed_to_verified_calls;
    let mut disarm_phase = false;
    let mut poll_index = 0usize;
    loop {
        poll_index += 1;
        assert!(
            poll_index < 128,
            "{}: machine did not terminate",
            variant.name
        );
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let outcome = machine
            .poll_step(&mut engine, &mut backend, &mut state, None)
            .await;
        let delta = &backend.spi_log[previous_len..];
        if !disarm_phase && delta.iter().any(|op| matches!(op, SpiOp::EnablePin(false))) {
            disarm_phase = true;
        }
        if disarm_phase {
            let verified_delta = backend.verified_write_calls - previous_verified;
            let attributed_delta =
                backend.raw_ops_attributed_to_verified_calls - previous_attributed;
            let total_raw = delta
                .iter()
                .filter(|op| matches!(op, SpiOp::Write(_, _) | SpiOp::Read))
                .count();
            let outside_delta = total_raw.saturating_sub(attributed_delta);
            let ok = match verified_delta {
                0 => outside_delta <= 1,
                1 => outside_delta == 0,
                _ => false,
            };
            assert!(
                ok,
                "{}: poll {} in the disarm phase: {} verified-write call(s), {} raw register \
                 op(s) unattributed to any verified call (of {} total) -- expected at most \
                 one logical register operation",
                variant.name, poll_index, verified_delta, outside_delta, total_raw
            );
        }
        previous_verified = backend.verified_write_calls;
        previous_attributed = backend.raw_ops_attributed_to_verified_calls;
        previous_len = backend.spi_log.len();
        if matches!(outcome, RestoreStep::Done(_)) {
            assert!(
                disarm_phase,
                "{}: run finished without ever entering a disarm phase",
                variant.name
            );
            break;
        }
    }
}

async fn assert_single_op_arm_budget(variant: &TerminalVariant) {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());
    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut previous_len = backend.spi_log.len();
    let mut poll_index = 0usize;
    let mut saw_target_arm = false;
    loop {
        poll_index += 1;
        assert!(
            poll_index < 256,
            "{}: machine did not terminate",
            variant.name
        );
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let outcome = machine
            .poll_step(&mut engine, &mut backend, &mut state, None)
            .await;
        if machine.entered_single_op_arm_this_poll() {
            saw_target_arm = true;
            let raw = backend.spi_log[previous_len..]
                .iter()
                .filter(|op| matches!(op, SpiOp::Write(_, _) | SpiOp::Read))
                .count();
            assert!(
                raw <= 1,
                "{}: poll {} entered a Plan A target arm and issued {} plain \
                 register op(s), expected at most 1",
                variant.name,
                poll_index,
                raw
            );
        }
        previous_len = backend.spi_log.len();
        if matches!(outcome, RestoreStep::Done(_)) {
            break;
        }
    }
    if variant.reaches_single_op_arm {
        assert!(
            saw_target_arm,
            "{}: expected to reach a Plan A target arm but never did",
            variant.name
        );
    }
}

#[fixture_test]
async fn calibrate_done_reaches_apply_filters_one_op_per_poll() {
    for variant in all_terminal_variants()
        .iter()
        .filter(|v| v.name.starts_with("calibrate_done") && v.reaches_single_op_arm)
    {
        assert_single_op_arm_budget(variant).await;
    }
}

#[fixture_test]
async fn commission_done_reaches_arm_one_op_per_poll() {
    for variant in all_terminal_variants()
        .iter()
        .filter(|v| v.name.starts_with("commission_done") && v.reaches_single_op_arm)
    {
        assert_single_op_arm_budget(variant).await;
    }
}

#[fixture_test]
async fn retired_outer_terminals_restore_as_failed_inner_terminals() {
    use crate::autotune::CommissionError;

    for (result, expected_status) in [
        (
            StepResult::OuterFailed(CommissionError::NoCurrent),
            CommissionError::NoCurrent.status_code(),
        ),
        (
            StepResult::OuterDone(sample_outer_result()),
            CommissionError::InvalidSchedule.status_code(),
        ),
    ] {
        reset_channel0();
        let mut backend = MockBackend::new();
        let mut calibrated = true;
        let mut motor_enabled = true;
        let mut gains = None;
        let mut engine = Some(commission_engine());
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);

        let outcome =
            drive_commission_result(result, &mut engine, &mut backend, &mut state, 4095).await;

        assert!(
            contains(&backend.spi_log, SpiOp::EnablePin(false)),
            "a retired outer terminal must still disarm the motor"
        );
        assert!(engine.is_none(), "the engine slot must be consumed");
        match outcome {
            CommissionOutcome::Terminal {
                reply: ReplyPayload::CommissionPhase { status, .. },
                actions,
            } => {
                assert_eq!(status, expected_status);
                assert!(actions.stop_trace);
                assert_eq!(actions.stepper, StepperPostAction::None);
            }
            _ => panic!("expected a failed commission phase terminal"),
        }
    }
}

#[fixture_test]
async fn machine_matches_async_trace_for_every_variant() {
    for variant in &all_terminal_variants() {
        let golden = run_variant_via_driver(variant).await;
        let via_machine = run_variant_via_machine(variant).await;
        assert_eq!(golden, via_machine, "variant {} diverged", variant.name);
    }
}

#[fixture_test]
async fn inner_failed_commission_disarm_phase_is_one_op_per_poll() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "inner_failed_commission")
        .expect("inner_failed_commission variant must exist");
    assert_disarm_phase_one_op_per_poll(&variant).await;
}

#[fixture_test]
async fn calibrate_done_arm_failure_disarm_phase_is_one_op_per_poll() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "calibrate_done_arm_failure")
        .expect("calibrate_done_arm_failure variant must exist");
    assert_disarm_phase_one_op_per_poll(&variant).await;
}

#[fixture_test]
async fn commission_done_arm_failure_disarm_phase_is_one_op_per_poll() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "commission_done_arm_failure")
        .expect("commission_done_arm_failure variant must exist");
    assert_disarm_phase_one_op_per_poll(&variant).await;
}

async fn assert_gain_restore_phase_one_op_per_poll(variant: &TerminalVariant) {
    let mut backend = MockBackend::new();
    prepare_backend(variant, &mut backend).await;
    let mut calibrated = variant.entry_calibrated;
    let mut motor_enabled = variant.entry_motor_enabled;
    let mut gains = (variant.stored_gains)();
    let mut engine = Some((variant.engine)());
    let mut machine = TerminalRestoreMachine::start((variant.result)(), 0, 4095);
    let mut previous_len = backend.spi_log.len();
    let mut gain_phase = false;
    let mut gain_phase_ended = false;
    let pi_addr = foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
        .addr
        .addr();
    let mut poll_index = 0usize;
    loop {
        poll_index += 1;
        assert!(
            poll_index < 128,
            "{}: machine did not terminate",
            variant.name
        );
        let mut state = dispatch_state(&mut calibrated, &mut motor_enabled, &mut gains);
        let outcome = machine
            .poll_step(&mut engine, &mut backend, &mut state, None)
            .await;
        let delta = &backend.spi_log[previous_len..];
        if !gain_phase
            && delta
                .iter()
                .any(|op| matches!(op, SpiOp::Write(addr, _) if *addr == pi_addr))
        {
            gain_phase = true;
        }
        if gain_phase && !gain_phase_ended {
            if delta.iter().any(|op| matches!(op, SpiOp::EnablePin(false))) {
                gain_phase_ended = true;
            } else {
                let raw_ops = delta
                    .iter()
                    .filter(|op| matches!(op, SpiOp::Write(_, _) | SpiOp::Read))
                    .count();
                assert!(
                    raw_ops <= 1,
                    "{}: poll {} in the gain-restore phase logged {} raw ops, expected at most 1",
                    variant.name,
                    poll_index,
                    raw_ops
                );
            }
        }
        previous_len = backend.spi_log.len();
        if matches!(outcome, RestoreStep::Done(_)) {
            break;
        }
    }
    assert!(
        gain_phase,
        "{}: run finished without ever entering the gain-restore phase",
        variant.name
    );
}

#[fixture_test]
async fn selftest_done_gain_restore_polls_are_one_op_each() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "selftest_done_gain_restore_failure")
        .expect("selftest_done_gain_restore_failure variant must exist");
    assert_gain_restore_phase_one_op_per_poll(&variant).await;
}

#[fixture_test]
async fn inner_failed_calibrate_gain_restore_polls_are_one_op_each() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "inner_failed_calibrate")
        .expect("inner_failed_calibrate variant must exist");
    assert_gain_restore_phase_one_op_per_poll(&variant).await;
}

#[fixture_test]
async fn calibrate_done_gain_restore_failure_polls_are_one_op_each() {
    let variant = all_terminal_variants()
        .into_iter()
        .find(|v| v.name == "calibrate_done_gain_restore_failure")
        .expect("calibrate_done_gain_restore_failure variant must exist");
    assert_gain_restore_phase_one_op_per_poll(&variant).await;
}

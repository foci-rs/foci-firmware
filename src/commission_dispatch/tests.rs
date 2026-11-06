use super::test_support::{
    MockBackend, SpiOp, accepted_commission_result as sample_commission_result, fresh_state_locals,
};
use super::*;
use crate::autotune::CommissionProfile;
use foci_firmware_macros::fixture_test;

fn dispatch_state<'a>(
    calibrated: &'a mut bool,
    motor_enabled: &'a mut bool,
    stored_gains: &'a mut Option<crate::pid::InnerLoopGains>,
) -> DispatchState<'a> {
    crate::state::tmc::tmc_channel0().mark_pi_representation_established();
    DispatchState::new(
        0,
        crate::state::tmc::tmc_channel0(),
        crate::state::stepper::stepper_channel0(),
        calibrated,
        motor_enabled,
        stored_gains,
    )
}

fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
    let state = crate::state::tmc::tmc_channel0();
    state.mark_pi_representation_established();
    state
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PublishedControllerCache {
    stored_gains: Option<crate::pid::InnerLoopGains>,
    position_p: u16,
    position_i: u16,
    velocity_p: u16,
    velocity_i: u16,
    velocity_limit: u32,
    velocity_filter_hz: Option<u16>,
    torque_filter_hz: Option<u16>,
    position_filter_hz: Option<u16>,
    flux_filter_hz: Option<u16>,
}

fn load_published_controller_cache(state: &DispatchState<'_>) -> PublishedControllerCache {
    use core::sync::atomic::Ordering::Relaxed;
    let outer = state.tmc.load_outer_gains(Relaxed).unwrap();

    PublishedControllerCache {
        stored_gains: *state.stored_gains,
        position_p: outer.position_p.raw(),
        position_i: outer.position_i.raw(),
        velocity_p: outer.velocity_p.raw(),
        velocity_i: outer.velocity_i.raw(),
        velocity_limit: state.tmc.velocity_limit_cfg.load(Relaxed),
        velocity_filter_hz: state.tmc.velocity_filter_hz.load(Relaxed),
        torque_filter_hz: state.tmc.torque_filter_hz.load(Relaxed),
        position_filter_hz: state.tmc.position_filter_hz.load(Relaxed),
        flux_filter_hz: state.tmc.flux_filter_hz.load(Relaxed),
    }
}

fn store_published_controller_cache(
    state: &mut DispatchState<'_>,
    cache: PublishedControllerCache,
) {
    use core::sync::atomic::Ordering::Relaxed;

    *state.stored_gains = cache.stored_gains;
    state.tmc.store_outer_gains(
        crate::pid::test_outer_gains(
            cache.position_p,
            cache.position_i,
            cache.velocity_p,
            cache.velocity_i,
        ),
        Relaxed,
    );
    state
        .tmc
        .velocity_limit_cfg
        .store(cache.velocity_limit, Relaxed);
    state
        .tmc
        .velocity_filter_hz
        .store(cache.velocity_filter_hz, Relaxed);
    state
        .tmc
        .torque_filter_hz
        .store(cache.torque_filter_hz, Relaxed);
    state
        .tmc
        .position_filter_hz
        .store(cache.position_filter_hz, Relaxed);
    state
        .tmc
        .flux_filter_hz
        .store(cache.flux_filter_hz, Relaxed);
}

const PREVIOUS_CONTROLLER_CACHE: PublishedControllerCache = PublishedControllerCache {
    stored_gains: Some(crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(11),
        flux_i: crate::pid::i_gain(12),
        torque_p: crate::pid::p_gain(13),
        torque_i: crate::pid::i_gain(14),
    }),
    position_p: 21,
    position_i: 22,
    velocity_p: 23,
    velocity_i: 24,
    velocity_limit: 25_000,
    velocity_filter_hz: Some(31),
    torque_filter_hz: Some(32),
    position_filter_hz: Some(33),
    flux_filter_hz: Some(34),
};

fn stepper_state() -> &'static crate::state::stepper::StepperChannelState {
    crate::state::stepper::stepper_channel0()
}

const TEST_MOTOR_SENTINEL: u32 = 0x0002_0032;
const TEST_RUN_CURRENT_LIMIT: u16 = 0x1234;

#[derive(Debug, PartialEq, Eq)]
enum ReplyEvent {
    Commission {
        oid: u8,
        status: u8,
    },
    ResistanceRun,
    ResistanceAxis {
        electrical_axis: u8,
    },
    CurrentValidationAxis {
        axis: u8,
        sample_index: u8,
        sample_delay_ms: u16,
        positive_response_permille: u16,
        positive_encoder_delta_counts: i32,
        negative_encoder_delta_counts: i32,
    },
    CurrentLoopRun {
        measured_axis_split_permille: u16,
        applied_axis_split_permille: u16,
        axis_split_clamped: u8,
    },
    CurrentLoopHold {
        hold_status: u8,
        sample_count: u8,
    },
    ClosedLoopActivation {
        entry_status: u8,
        drift_count: u16,
    },
    BreakawayProbePlan {
        plan_digest_low: u32,
        plan_digest_high: u32,
        motion_threshold_counts: u32,
    },
    BreakawayProbeResult {
        rung_index: u8,
        breakaway_p_raw: u16,
        motion_threshold_counts: u32,
        observation_count: u8,
    },
    BreakawayDiscoveryPlanIdentity {
        plan_digest_low: u32,
        plan_digest_high: u32,
        prior_plan_digest_low: u32,
        prior_plan_digest_high: u32,
    },
    BreakawayDiscoveryPlanGeometry {
        floor_p_raw: u16,
        breakaway_p_raw: u16,
        ceiling_p_raw: u16,
        maximum_workflow_ms: u32,
    },
    BreakawayConfirmationTerminalIdentity {
        plan_digest_low: u32,
        plan_digest_high: u32,
        prior_plan_digest_low: u32,
        prior_plan_digest_high: u32,
        terminal_cause: u8,
    },
    BreakawayConfirmationTerminalMasks {
        forward_collected_mask: u8,
        reverse_included_mask: u8,
        accepted: u8,
        confirmed_p_raw: u16,
    },
    BreakawayCampaignTerminal {
        phase: u8,
        terminal_cause: u8,
        accepted: u8,
        integral_plan_digest_low: u32,
        integral_plan_digest_high: u32,
        error_code: u8,
        nominated_step_peak_permille: u16,
        overshoot_excluded_rungs: u8,
    },
}

#[derive(Default)]
struct ReplyRecorder {
    events: std::vec::Vec<ReplyEvent>,
}

impl CommissionReplySink for ReplyRecorder {
    fn foci_commission_detail(&mut self, _oid: u8, _event: crate::selftest::CommissionDiagnostic) {}

    fn foci_commission_phase(&mut self, _oid: u8, _phase: u8, _status: u8) {}

    fn foci_commission_result(
        &mut self,
        oid: u8,
        status: u8,
        _result: &crate::commissioning::types::CommissionResult,
    ) {
        self.events.push(ReplyEvent::Commission { oid, status });
    }

    fn foci_resistance_run(&mut self, _report: crate::tmc_diagnostics::ResistanceRunReport) {
        self.events.push(ReplyEvent::ResistanceRun);
    }

    fn foci_resistance_axis(&mut self, report: crate::tmc_diagnostics::ResistanceAxisReport) {
        self.events.push(ReplyEvent::ResistanceAxis {
            electrical_axis: report.electrical_axis,
        });
    }

    fn foci_inductance_run(&mut self, _report: crate::tmc_diagnostics::InductanceRunReport) {}

    fn foci_inductance_frame(&mut self, _report: crate::tmc_diagnostics::InductanceFrameReport) {}

    fn foci_inductance_estimate(
        &mut self,
        _report: crate::tmc_diagnostics::InductanceEstimateReport,
    ) {
    }

    fn foci_current_loop_run(&mut self, report: crate::tmc_diagnostics::CurrentLoopRunReport) {
        self.events.push(ReplyEvent::CurrentLoopRun {
            measured_axis_split_permille: report.measured_axis_split_permille,
            applied_axis_split_permille: report.applied_axis_split_permille,
            axis_split_clamped: report.axis_split_clamped,
        });
    }

    fn foci_current_loop_hold(&mut self, report: crate::tmc_diagnostics::CurrentLoopHoldReport) {
        self.events.push(ReplyEvent::CurrentLoopHold {
            hold_status: report.hold_status,
            sample_count: report.sample_count,
        });
    }

    fn foci_closed_loop_activation(
        &mut self,
        report: crate::tmc_diagnostics::ClosedLoopActivationReport,
    ) {
        self.events.push(ReplyEvent::ClosedLoopActivation {
            entry_status: report.entry_status,
            drift_count: report.drift_count,
        });
    }

    fn foci_current_loop_filters(
        &mut self,
        _report: crate::tmc_diagnostics::CurrentLoopFiltersReport,
    ) {
    }

    fn foci_current_validation_axis(
        &mut self,
        report: crate::tmc_diagnostics::CurrentValidationAxisReport,
    ) {
        self.events.push(ReplyEvent::CurrentValidationAxis {
            axis: report.axis,
            sample_index: report.sample_index,
            sample_delay_ms: report.sample_delay_ms,
            positive_response_permille: report.positive_response_permille,
            positive_encoder_delta_counts: report.positive_encoder_delta_counts,
            negative_encoder_delta_counts: report.negative_encoder_delta_counts,
        });
    }

    fn foci_tune_result(
        &mut self,
        _oid: u8,
        _report_seq: u8,
        _status: u8,
        _result: &crate::commissioning::types::OuterResult,
    ) {
    }

    fn foci_tune_position_evidence(
        &mut self,
        _oid: u8,
        _report_seq: u8,
        _position_tune: &crate::commissioning::types::PositionTuneProvenance,
    ) {
    }

    fn foci_outer_safety_fault(
        &mut self,
        _oid: u8,
        _fault: crate::commissioning::types::OuterSafetyFault,
    ) {
    }

    fn foci_robustness_cycle_evidence(
        &mut self,
        _report: crate::ankyra::replies::FociRobustnessCycleEvidence<'_>,
    ) {
    }

    fn foci_robustness_late_tracking_evidence(
        &mut self,
        _report: crate::ankyra::replies::FociRobustnessLateTrackingEvidence<'_>,
    ) {
    }

    fn foci_calibrate_result(
        &mut self,
        _oid: u8,
        _status: u8,
        _result: &crate::commissioning::types::AdcCalResult,
    ) {
    }

    fn foci_selftest_result(
        &mut self,
        _oid: u8,
        _stage: u8,
        _value: crate::selftest::SelftestStageValue,
    ) {
    }

    fn foci_selftest_done(&mut self, _oid: u8, _status: u8) {}

    fn foci_breakaway_probe_plan(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayProbePlan,
    ) {
        self.events.push(ReplyEvent::BreakawayProbePlan {
            plan_digest_low: report.plan_digest_low,
            plan_digest_high: report.plan_digest_high,
            motion_threshold_counts: report.motion_threshold_counts,
        });
    }

    fn foci_breakaway_probe_result(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayProbeResult,
    ) {
        self.events.push(ReplyEvent::BreakawayProbeResult {
            rung_index: report.rung_index,
            breakaway_p_raw: report.breakaway_p_raw,
            motion_threshold_counts: report.motion_threshold_counts,
            observation_count: report.observation_count,
        });
    }

    fn foci_breakaway_discovery_plan_identity(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayDiscoveryPlanIdentity,
    ) {
        self.events
            .push(ReplyEvent::BreakawayDiscoveryPlanIdentity {
                plan_digest_low: report.plan_digest_low,
                plan_digest_high: report.plan_digest_high,
                prior_plan_digest_low: report.prior_plan_digest_low,
                prior_plan_digest_high: report.prior_plan_digest_high,
            });
    }

    fn foci_breakaway_discovery_plan_geometry(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayDiscoveryPlanGeometry,
    ) {
        self.events
            .push(ReplyEvent::BreakawayDiscoveryPlanGeometry {
                floor_p_raw: report.floor_p_raw,
                breakaway_p_raw: report.breakaway_p_raw,
                ceiling_p_raw: report.ceiling_p_raw,
                maximum_workflow_ms: report.maximum_workflow_ms,
            });
    }

    fn foci_breakaway_confirmation_terminal_identity(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayConfirmationTerminalIdentity,
    ) {
        self.events
            .push(ReplyEvent::BreakawayConfirmationTerminalIdentity {
                plan_digest_low: report.plan_digest_low,
                plan_digest_high: report.plan_digest_high,
                prior_plan_digest_low: report.prior_plan_digest_low,
                prior_plan_digest_high: report.prior_plan_digest_high,
                terminal_cause: report.terminal_cause,
            });
    }

    fn foci_breakaway_confirmation_terminal_masks(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayConfirmationTerminalMasks,
    ) {
        self.events
            .push(ReplyEvent::BreakawayConfirmationTerminalMasks {
                forward_collected_mask: report.forward_collected_mask,
                reverse_included_mask: report.reverse_included_mask,
                accepted: report.accepted,
                confirmed_p_raw: report.confirmed_p_raw,
            });
    }

    fn foci_breakaway_campaign_terminal(
        &mut self,
        report: crate::ankyra::replies::FociBreakawayCampaignTerminal,
    ) {
        self.events.push(ReplyEvent::BreakawayCampaignTerminal {
            phase: report.phase,
            terminal_cause: report.terminal_cause,
            accepted: report.accepted,
            integral_plan_digest_low: report.integral_plan_digest_low,
            integral_plan_digest_high: report.integral_plan_digest_high,
            error_code: report.error_code,
            nominated_step_peak_permille: report.nominated_step_peak_permille,
            overshoot_excluded_rungs: report.overshoot_excluded_rungs,
        });
    }
}

#[test]
fn emit_breakaway_probe_plan_splits_the_digest_into_low_and_high_words() {
    use crate::commission_dispatch::replies::emit_breakaway_probe_plan;
    use crate::commissioning::types::BreakawayProbePlanned;

    let mut sink = ReplyRecorder::default();
    emit_breakaway_probe_plan(
        &mut sink,
        3,
        BreakawayProbePlanned {
            run_sequence: 1,
            evidence_sequence: 2,
            plan_digest: 0x1122_3344_5566_7788,
            max_observations: 128,
            search_count: 20,
            p_start_raw: 1,
            p_top_raw: 1024,
            workflow_digest: 0,
            target_velocity_rpm: 0,
            hard_torque_limit: 0,
            usable_torque_limit: 0,
            pwm_hz: 0,
            encoder_counts_per_rev: 0,
            motion_threshold_counts: 63,
            max_capture_interval_us: 2_000,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![ReplyEvent::BreakawayProbePlan {
            plan_digest_low: 0x5566_7788,
            plan_digest_high: 0x1122_3344,
            motion_threshold_counts: 63,
        }]
    );
}

#[test]
fn emit_breakaway_probe_result_forwards_resolved_rung() {
    use crate::commission_dispatch::replies::emit_breakaway_probe_result;
    use crate::commissioning::types::BreakawayProbeResolved;

    let mut sink = ReplyRecorder::default();
    emit_breakaway_probe_result(
        &mut sink,
        3,
        BreakawayProbeResolved {
            run_sequence: 1,
            evidence_sequence: 2,
            plan_digest: 9,
            rung_index: 7,
            breakaway_p_raw: 128,
            motion_threshold_counts: 63,
            observation_count: 19,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![ReplyEvent::BreakawayProbeResult {
            rung_index: 7,
            breakaway_p_raw: 128,
            motion_threshold_counts: 63,
            observation_count: 19,
        }]
    );
}

#[test]
fn emit_breakaway_discovery_plan_emits_identity_then_geometry_fragments() {
    use crate::commission_dispatch::replies::emit_breakaway_discovery_plan;
    use crate::commissioning::types::AdditiveDiscoveryPlanned;

    let mut sink = ReplyRecorder::default();
    emit_breakaway_discovery_plan(
        &mut sink,
        3,
        AdditiveDiscoveryPlanned {
            run_sequence: 1,
            evidence_sequence: 2,
            plan_digest: 0x0000_0002_0000_0001,
            prior_plan_digest: 0x0000_0004_0000_0003,
            schema_revision: 15,
            family_size: 16,
            rung_count: 9,
            observations_per_direction: 4,
            floor_p_raw: 64,
            floor_origin: 0,
            breakaway_p_raw: 91,
            ceiling_p_raw: 1024,
            first_additive_step_raw: 130,
            maximum_workflow_ms: 300_000,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![
            ReplyEvent::BreakawayDiscoveryPlanIdentity {
                plan_digest_low: 1,
                plan_digest_high: 2,
                prior_plan_digest_low: 3,
                prior_plan_digest_high: 4,
            },
            ReplyEvent::BreakawayDiscoveryPlanGeometry {
                floor_p_raw: 64,
                breakaway_p_raw: 91,
                ceiling_p_raw: 1024,
                maximum_workflow_ms: 300_000,
            },
        ]
    );
}

#[test]
fn emit_breakaway_confirmation_terminal_emits_identity_then_masks_fragments() {
    use crate::commission_dispatch::replies::emit_breakaway_confirmation_terminal;
    use crate::commissioning::types::BandConfirmationTerminal;

    let mut sink = ReplyRecorder::default();
    emit_breakaway_confirmation_terminal(
        &mut sink,
        3,
        BandConfirmationTerminal {
            run_sequence: 1,
            evidence_sequence: 2,
            plan_digest: 0x0000_0002_0000_0001,
            prior_plan_digest: 0x0000_0004_0000_0003,
            family_size: 8,
            terminal_cause: 21,
            forward_collected_mask: 0b1111,
            forward_eligible_mask: 0b1111,
            forward_included_mask: 0b1111,
            reverse_collected_mask: 0b1111,
            reverse_eligible_mask: 0b1111,
            reverse_included_mask: 0b1111,
            accepted: 1,
            confirmed_p_raw: 724,
            max_relative_se_permille: 20,
            required_relative_se_permille: 21,
            has_safety_fault: 0,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![
            ReplyEvent::BreakawayConfirmationTerminalIdentity {
                plan_digest_low: 1,
                plan_digest_high: 2,
                prior_plan_digest_low: 3,
                prior_plan_digest_high: 4,
                terminal_cause: 21,
            },
            ReplyEvent::BreakawayConfirmationTerminalMasks {
                forward_collected_mask: 0b1111,
                reverse_included_mask: 0b1111,
                accepted: 1,
                confirmed_p_raw: 724,
            },
        ]
    );
}

#[test]
fn emit_breakaway_campaign_terminal_splits_the_integral_digest() {
    use crate::commission_dispatch::replies::emit_breakaway_campaign_terminal;
    use crate::commissioning::types::BreakawayCampaignTerminal;

    let mut sink = ReplyRecorder::default();
    emit_breakaway_campaign_terminal(
        &mut sink,
        3,
        BreakawayCampaignTerminal {
            run_sequence: 1,
            evidence_sequence: 2,
            phase: 2,
            terminal_cause: 21,
            accepted: 1,
            integral_plan_digest: 0x0000_0006_0000_0005,
            error_code: 65,
            nominated_step_peak_permille: 1_390,
            overshoot_excluded_rungs: 2,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![ReplyEvent::BreakawayCampaignTerminal {
            phase: 2,
            terminal_cause: 21,
            accepted: 1,
            integral_plan_digest_low: 5,
            integral_plan_digest_high: 6,
            error_code: 65,
            nominated_step_peak_permille: 1_390,
            overshoot_excluded_rungs: 2,
        }]
    );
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

fn clear_motor_sentinel() {
    tmc_state()
        .motor_sentinel
        .store(0, core::sync::atomic::Ordering::Relaxed);
}

#[fixture_test]
async fn selftest_done_zero_stages_emits_done_only() {
    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_selftest(3));
    let outcome = drive_commission_result(
        crate::commissioning::types::StepResult::SelftestDone,
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    match outcome {
        CommissionOutcome::Terminal { reply, actions } => {
            assert!(!actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::None);
            match reply {
                ReplyPayload::Selftest {
                    oid, done_status, ..
                } => {
                    assert_eq!(oid, 3);
                    assert_eq!(done_status, 0);
                }
                _ => panic!("expected Selftest reply"),
            }
        }
        _ => panic!("expected Terminal"),
    }
    assert!(engine.is_none());
    assert!(
        !tmc_state()
            .commission_in_flight
            .load(core::sync::atomic::Ordering::Relaxed)
    );
}

#[fixture_test]
async fn inner_failed_commission_emits_phase_reply() {
    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_commission(
        5,
        CommissionProfile::Balanced,
    ));
    engine.as_mut().expect("engine").diagnostics_mut().push(
        crate::selftest::CommissionDiagnostic {
            phase: crate::autotune::CommissionPhase::ElectricalIdentification.to_u8(),
            code: 28,
            status: 1,
            value0: 820,
            value1: 500,
            value2: 0,
        },
    );
    let err = crate::autotune::CommissionError::NoCurrent;
    let outcome = drive_commission_result(
        crate::commissioning::types::StepResult::InnerFailed(err),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    match outcome {
        CommissionOutcome::Terminal { reply, actions } => {
            assert!(actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::None);
            match reply {
                ReplyPayload::CommissionPhase {
                    oid,
                    phase,
                    status,
                    diagnostics,
                } => {
                    assert_eq!(oid, 5);
                    assert_eq!(phase, 0);
                    assert_eq!(status, err.status_code());
                    let items: heapless::Vec<_, 4> = diagnostics.iter().collect();
                    assert_eq!(items.len(), 1);
                    assert_eq!(items[0].code, 28);
                    assert_eq!(items[0].value0, 820);
                }
                _ => panic!("expected CommissionPhase"),
            }
        }
        _ => panic!("expected Terminal"),
    }
    assert!(!backend.enable_pin);
    assert!(engine.is_none());
    assert!(
        !tmc_state()
            .commission_in_flight
            .load(core::sync::atomic::Ordering::Relaxed)
    );
}

#[test]
fn calibrate_inner_failure_preserves_encoder_fault_status() {
    let status =
        calibration_status_from_commission_error(crate::autotune::CommissionError::EncoderFault);

    assert_eq!(status, 8);
    assert_ne!(
        status,
        crate::calibration::CalibrationError::InternalError.status_code()
    );
}

#[test]
fn safe_state_incomplete_maps_onto_its_own_calibration_status() {
    assert_eq!(
        super::calibration_status_from_commission_error(
            crate::autotune::CommissionError::SafeStateIncomplete
        ),
        crate::calibration::CalibrationError::SafeStateIncomplete.status_code()
    );
}

#[fixture_test]
async fn inner_failed_calibrate_emits_calibrate_reply() {
    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(2));
    engine.as_mut().expect("engine").diagnostics_mut().push(
        crate::selftest::CommissionDiagnostic {
            phase: crate::autotune::CommissionPhase::EncoderCheck.to_u8(),
            code: 2,
            status: 1,
            value0: 123,
            value1: 123,
            value2: 0,
        },
    );
    let err = crate::autotune::CommissionError::Spi;
    let outcome = drive_commission_result(
        crate::commissioning::types::StepResult::InnerFailed(err),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    match outcome {
        CommissionOutcome::Terminal {
            reply:
                ReplyPayload::CalibrateResult {
                    oid,
                    status,
                    diagnostics,
                    ..
                },
            ..
        } => {
            assert_eq!(oid, 2);
            assert_eq!(
                status,
                crate::calibration::CalibrationError::SpiError.status_code()
            );
            let items: heapless::Vec<_, 4> = diagnostics.iter().collect();
            assert_eq!(items.len(), 1);
            assert_eq!(
                items[0].phase,
                crate::autotune::CommissionPhase::EncoderCheck.to_u8()
            );
            assert_eq!(items[0].code, 2);
            assert_eq!(items[0].value0, 123);
        }
        _ => panic!("expected CalibrateResult"),
    }
    assert!(engine.is_none());
    assert!(
        !tmc_state()
            .commission_in_flight
            .load(core::sync::atomic::Ordering::Relaxed)
    );
}

#[fixture_test]
async fn inner_failed_selftest_emits_selftest_pair() {
    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_selftest(8));
    engine.as_mut().expect("engine").diagnostics_mut().push(
        crate::selftest::CommissionDiagnostic {
            phase: crate::autotune::CommissionPhase::ElectricalIdentification.to_u8(),
            code: 27,
            status: 1,
            value0: 0,
            value1: 0,
            value2: 0,
        },
    );
    let err = crate::autotune::CommissionError::Spi;
    let outcome = drive_commission_result(
        crate::commissioning::types::StepResult::InnerFailed(err),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    match outcome {
        CommissionOutcome::Terminal {
            reply:
                ReplyPayload::Selftest {
                    oid,
                    done_status,
                    diagnostics,
                    ..
                },
            ..
        } => {
            assert_eq!(oid, 8);
            assert_eq!(done_status, err.status_code());
            let items: heapless::Vec<_, 4> = diagnostics.iter().collect();
            assert_eq!(items.len(), 1);
            assert_eq!(items[0].code, 27);
        }
        _ => panic!("expected Selftest"),
    }
    assert!(engine.is_none());
    assert!(
        !tmc_state()
            .commission_in_flight
            .load(core::sync::atomic::Ordering::Relaxed)
    );
}

#[fixture_test]
async fn selftest_done_restores_stored_current_gains() {
    use foci_tmc4671::registers::{PID_FLUX_P_FLUX_I, PID_TORQUE_P_TORQUE_I};

    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, _) = fresh_state_locals();
    let stored = crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    };
    let (flux_reg, torque_reg) = stored.to_registers();
    let mut gains = Some(stored);
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_selftest(3));
    let _outcome = drive_commission_result(
        crate::commissioning::types::StepResult::SelftestDone,
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_FLUX_P_FLUX_I.addr() && *val == flux_reg)),
        "expected PID_FLUX_P_FLUX_I restored to the pre-run stored value"
    );
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_TORQUE_P_TORQUE_I.addr() && *val == torque_reg)),
        "expected PID_TORQUE_P_TORQUE_I restored to the pre-run stored value"
    );
}

#[fixture_test]
async fn inner_failed_selftest_restores_stored_current_gains() {
    use foci_tmc4671::registers::{PID_FLUX_P_FLUX_I, PID_TORQUE_P_TORQUE_I};

    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, _) = fresh_state_locals();
    let stored = crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    };
    let (flux_reg, torque_reg) = stored.to_registers();
    let mut gains = Some(stored);
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_selftest(8));
    let err = crate::autotune::CommissionError::Spi;
    let _outcome = drive_commission_result(
        crate::commissioning::types::StepResult::InnerFailed(err),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_FLUX_P_FLUX_I.addr() && *val == flux_reg)),
        "expected PID_FLUX_P_FLUX_I restored to the pre-run stored value on selftest failure"
    );
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_TORQUE_P_TORQUE_I.addr() && *val == torque_reg)),
        "expected PID_TORQUE_P_TORQUE_I restored to the pre-run stored value on selftest failure"
    );
}

#[fixture_test]
async fn inner_failed_calibrate_restores_stored_current_gains() {
    use foci_tmc4671::registers::{PID_FLUX_P_FLUX_I, PID_TORQUE_P_TORQUE_I};

    tmc_state()
        .commission_in_flight
        .store(true, core::sync::atomic::Ordering::Relaxed);
    let mut backend = MockBackend::new();
    let (mut cal, mut en, _) = fresh_state_locals();
    let stored = crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    };
    let (flux_reg, torque_reg) = stored.to_registers();
    let mut gains = Some(stored);
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(8));
    let err = crate::autotune::CommissionError::Spi;
    let _outcome = drive_commission_result(
        crate::commissioning::types::StepResult::InnerFailed(err),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_FLUX_P_FLUX_I.addr() && *val == flux_reg)),
        "expected PID_FLUX_P_FLUX_I restored to the pre-run stored value on calibrate failure"
    );
    assert!(
        backend
            .spi_log
            .iter()
            .any(|op| matches!(op, SpiOp::Write(addr, val)
                if *addr == PID_TORQUE_P_TORQUE_I.addr() && *val == torque_reg)),
        "expected PID_TORQUE_P_TORQUE_I restored to the pre-run stored value on calibrate failure"
    );
}

#[fixture_test]
async fn calibrate_done_preserves_step_epoch_after_gain_restore() {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    backend.assert_motor_armed_false_on_write = true;
    tmc_state().motor_armed.store(false, Ordering::Relaxed);
    seed_motor_sentinel(&mut backend).await;
    let (mut cal, mut en, _) = fresh_state_locals();
    let mut gains = Some(crate::pid::InnerLoopGains {
        flux_p: crate::pid::p_gain(100),
        flux_i: crate::pid::i_gain(10),
        torque_p: crate::pid::p_gain(200),
        torque_i: crate::pid::i_gain(20),
    });
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(4));
    let cal_result = crate::commissioning::types::AdcCalResult {
        adc_i0: 1234,
        adc_i1: 5678,
        encoder_count: 999,
        encoder_alignment_electrical_residual_counts: 0,
        encoder_alignment_stability_counts: 0,
        encoder_alignment_movement_counts: 0,
        encoder_alignment_min_movement_counts: 0,
        encoder_alignment_counts_per_electrical_rev: 0,
        adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
    };
    stepper_state().position.store(42, Ordering::Relaxed);
    tmc_state().motor_armed.store(true, Ordering::Relaxed);

    let outcome = drive_commission_result(
        StepResult::CalibrateDone(cal_result.clone()),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert!(backend.enable_pin);
    assert!(*state.motor_enabled);
    assert!(*state.calibrated);
    assert!(!tmc_state().motor_armed.load(Ordering::Relaxed));
    assert_eq!(stepper_state().position.load(Ordering::Relaxed), 42);

    match outcome {
        CommissionOutcome::Terminal { reply, actions } => {
            assert!(!actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::ArmPreservePosition);
            match reply {
                ReplyPayload::CalibrateResult {
                    oid,
                    status,
                    result,
                    diagnostics,
                } => {
                    assert_eq!(oid, 4);
                    assert_eq!(status, 0);
                    assert_eq!(result.adc_i0, cal_result.adc_i0);
                    assert_eq!(result.encoder_count, cal_result.encoder_count);
                    assert_eq!(diagnostics.iter().count(), 0);
                }
                _ => panic!("expected CalibrateResult"),
            }
        }
        _ => panic!("expected Terminal"),
    }

    tmc_state().motor_armed.store(false, Ordering::Relaxed);
    stepper_state().position.store(0, Ordering::Relaxed);
    clear_motor_sentinel();
}

#[fixture_test]
async fn calibrate_arm_reports_a_tripped_interlock_as_fault_interlock() {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    tmc_state().motor_armed.store(false, Ordering::Relaxed);
    seed_motor_sentinel(&mut backend).await;
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_calibrate(4));
    backend.interlock_tripped = true;

    let outcome = drive_commission_result(
        StepResult::CalibrateDone(crate::commissioning::types::AdcCalResult {
            adc_i0: 1,
            adc_i1: 2,
            encoder_count: 3,
            encoder_alignment_electrical_residual_counts: 0,
            encoder_alignment_stability_counts: 0,
            encoder_alignment_movement_counts: 0,
            encoder_alignment_min_movement_counts: 0,
            encoder_alignment_counts_per_electrical_rev: 0,
            adc_residual_chop0: crate::commissioning::types::AdcResidualEvidence::EMPTY,
            adc_residual_chop7: crate::commissioning::types::AdcResidualEvidence::EMPTY,
        }),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert!(!backend.enable_pin);
    assert!(!*state.motor_enabled);
    match outcome {
        CommissionOutcome::Terminal {
            reply: ReplyPayload::CalibrateResult { status, .. },
            ..
        } => assert_eq!(
            status,
            crate::calibration::CalibrationError::FaultInterlock.status_code(),
            "a refused arm must not read as a generic SPI failure"
        ),
        _ => panic!("expected a CalibrateResult terminal"),
    }

    clear_motor_sentinel();
}

#[test]
fn commission_result_maps_current_loop_evidence() {
    let evidence = crate::autotune::CurrentLoopEvidence::measured_symmetric();
    let flux_validation = [
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 1,
            positive_response_permille: 720,
            negative_response_permille: 710,
            cross_axis_permille: 28,
            cross_axis_peak_permille: 28,
            voltage_output_permille: 390,
            encoder_delta_counts: 0,
            positive_encoder_delta_counts: 0,
            negative_encoder_delta_counts: 0,
            status_flags_or: 0,
        },
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 2,
            positive_response_permille: 960,
            negative_response_permille: 940,
            cross_axis_permille: 35,
            cross_axis_peak_permille: 35,
            voltage_output_permille: 420,
            encoder_delta_counts: 0,
            positive_encoder_delta_counts: 0,
            negative_encoder_delta_counts: 0,
            status_flags_or: 0,
        },
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 5,
            positive_response_permille: 1010,
            negative_response_permille: 1000,
            cross_axis_permille: 40,
            cross_axis_peak_permille: 40,
            voltage_output_permille: 430,
            encoder_delta_counts: 0,
            positive_encoder_delta_counts: 0,
            negative_encoder_delta_counts: 0,
            status_flags_or: 0,
        },
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 100,
            positive_response_permille: 1015,
            negative_response_permille: 1008,
            cross_axis_permille: 38,
            cross_axis_peak_permille: 38,
            voltage_output_permille: 410,
            encoder_delta_counts: 0,
            positive_encoder_delta_counts: 0,
            negative_encoder_delta_counts: 0,
            status_flags_or: 0,
        },
    ];
    let torque_validation = [
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 1,
            positive_response_permille: 610,
            negative_response_permille: 590,
            cross_axis_permille: 42,
            cross_axis_peak_permille: 42,
            voltage_output_permille: 510,
            encoder_delta_counts: 2,
            positive_encoder_delta_counts: 2,
            negative_encoder_delta_counts: -1,
            status_flags_or: 0,
        },
        crate::commissioning::types::CurrentValidationAxisEvidence {
            status: crate::autotune::CURRENT_AXIS_VALIDATION_PASS,
            attempt: 0,
            target: 250,
            sample_delay_ms: 2,
            positive_response_permille: 780,
            negative_response_permille: 770,
            cross_axis_permille: 38,
            cross_axis_peak_permille: 38,
            voltage_output_permille: 530,
            encoder_delta_counts: 4,
            positive_encoder_delta_counts: 4,
            negative_encoder_delta_counts: -2,
            status_flags_or: 0,
        },
        crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY,
        crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY,
    ];
    let mut result = sample_commission_result();
    result.inner.current_gains_source = evidence.gains_source;
    result.inner.axis_split_source = evidence.axis_split_source;
    result.inner.gains_tier = evidence.gains_tier;
    result.inner.measured_axis_split_permille = evidence.measured_axis_split_permille;
    result.inner.applied_axis_split_permille = evidence.applied_axis_split_permille;
    result.inner.axis_split_clamped = evidence.axis_split_clamped;
    result.inner.current_validation_axes = crate::autotune::CURRENT_VALIDATION_AXIS_FLUX
        | crate::autotune::CURRENT_VALIDATION_AXIS_TORQUE;
    result.inner.retry_budget_exhausted = evidence.retry_budget_exhausted;
    result.inner.current_loop_failure_reason = evidence.failure_reason;
    result.inner.current_flux_validation_count = 4;
    result.inner.current_flux_validation = flux_validation;
    result.inner.current_torque_validation_count = 2;
    result.inner.current_torque_validation = torque_validation;

    let mut sink = ReplyRecorder::default();
    emit_terminal_reply(
        &mut sink,
        0,
        ReplyPayload::CommissionResult {
            oid: 6,
            status: 0,
            result,
        },
    );

    assert_eq!(
        sink.events,
        std::vec![
            ReplyEvent::ResistanceAxis { electrical_axis: 0 },
            ReplyEvent::ResistanceAxis { electrical_axis: 1 },
            ReplyEvent::ResistanceRun,
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_FLUX,
                sample_index: 0,
                sample_delay_ms: 1,
                positive_response_permille: 720,
                positive_encoder_delta_counts: 0,
                negative_encoder_delta_counts: 0,
            },
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_FLUX,
                sample_index: 1,
                sample_delay_ms: 2,
                positive_response_permille: 960,
                positive_encoder_delta_counts: 0,
                negative_encoder_delta_counts: 0,
            },
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_FLUX,
                sample_index: 2,
                sample_delay_ms: 5,
                positive_response_permille: 1010,
                positive_encoder_delta_counts: 0,
                negative_encoder_delta_counts: 0,
            },
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_FLUX,
                sample_index: 3,
                sample_delay_ms: 100,
                positive_response_permille: 1015,
                positive_encoder_delta_counts: 0,
                negative_encoder_delta_counts: 0,
            },
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_TORQUE,
                sample_index: 0,
                sample_delay_ms: 1,
                positive_response_permille: 610,
                positive_encoder_delta_counts: 2,
                negative_encoder_delta_counts: -1,
            },
            ReplyEvent::CurrentValidationAxis {
                axis: crate::autotune::CURRENT_AXIS_TORQUE,
                sample_index: 1,
                sample_delay_ms: 2,
                positive_response_permille: 780,
                positive_encoder_delta_counts: 4,
                negative_encoder_delta_counts: -2,
            },
            ReplyEvent::CurrentLoopHold {
                hold_status: crate::autotune::HOLD_GATE_STATUS_NOT_RUN,
                sample_count: 0,
            },
            ReplyEvent::ClosedLoopActivation {
                entry_status: crate::autotune::CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN,
                drift_count: 0,
            },
            ReplyEvent::CurrentLoopRun {
                measured_axis_split_permille: 1000,
                applied_axis_split_permille: 1000,
                axis_split_clamped: 0,
            },
            ReplyEvent::Commission { oid: 6, status: 0 },
        ]
    );
}

#[fixture_test]
async fn commission_done_finalize_path() {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    tmc_state().store_current_limit(test_support::current_limit(0x10), Ordering::Relaxed);
    stepper_state().position.store(99, Ordering::Relaxed);
    let mut engine = Some(CommissioningEngine::new_commission(
        6,
        CommissionProfile::Balanced,
    ));
    let commission_result = sample_commission_result();
    let original = load_published_controller_cache(&state);
    seed_motor_sentinel(&mut backend).await;

    let outcome = drive_commission_result(
        StepResult::CommissionDone(commission_result.clone()),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert_eq!(
        *state.stored_gains,
        Some(crate::pid::InnerLoopGains {
            flux_p: crate::pid::p_gain(commission_result.inner.flux_p),
            flux_i: crate::pid::i_gain(commission_result.inner.flux_i),
            torque_p: crate::pid::p_gain(commission_result.inner.torque_p),
            torque_i: crate::pid::i_gain(commission_result.inner.torque_i),
        })
    );
    let published = state.tmc.load_outer_gains(Ordering::Relaxed).unwrap();
    assert_eq!(
        published.position_p.raw(),
        commission_result.fallback_position_p
    );
    assert_eq!(
        published.position_i.raw(),
        commission_result.fallback_position_i
    );
    assert_eq!(
        published.velocity_p.raw(),
        commission_result.fallback_velocity_p
    );
    assert_eq!(
        published.velocity_i.raw(),
        commission_result.fallback_velocity_i
    );
    assert_eq!(
        state.tmc.velocity_limit_cfg.load(Ordering::Relaxed),
        commission_result.fallback_velocity_limit
    );
    assert!(*state.calibrated);
    assert!(backend.enable_pin);
    assert!(!tmc_state().motor_armed.load(Ordering::Relaxed));
    assert_eq!(stepper_state().position.load(Ordering::Relaxed), 99);
    let writes: heapless::Vec<u8, 32> = backend
        .spi_log
        .iter()
        .filter_map(|op| {
            if let SpiOp::Write(a, _) = op {
                Some(*a)
            } else {
                None
            }
        })
        .collect();
    assert!(writes.contains(&foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr()));

    match outcome {
        CommissionOutcome::Terminal {
            reply:
                ReplyPayload::CommissionResult {
                    result: reply_result,
                    ..
                },
            actions,
        } => {
            assert_eq!(reply_result.inner.r_count_milli, 1706);
            assert_eq!(reply_result.inner.l_count_micro, 1245);
            assert!(actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::ArmPreservePosition);
        }
        _ => panic!("expected CommissionResult"),
    }
    tmc_state().motor_armed.store(false, Ordering::Relaxed);
    store_published_controller_cache(&mut state, original);
    stepper_state().position.store(0, Ordering::Relaxed);
    tmc_state().store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
        Ordering::Relaxed,
    );
    clear_motor_sentinel();
}

#[fixture_test]
async fn commission_done_failed_inner_status_skips_persist_and_arm() {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    tmc_state().store_current_limit(test_support::current_limit(0x10), Ordering::Relaxed);
    let mut engine = Some(CommissioningEngine::new_commission(
        6,
        CommissionProfile::Balanced,
    ));
    let mut commission_result = sample_commission_result();
    commission_result.inner.status = crate::autotune::CommissionStatus::Failed(
        crate::autotune::CommissionError::CurrentValidationFailed,
    );
    commission_result.inner.current_gains_source = crate::autotune::CURRENT_GAINS_SOURCE_FAILED;
    commission_result.inner.gains_tier = crate::autotune::CURRENT_GAINS_TIER_NONE;
    commission_result.inner.current_loop_failure_reason =
        crate::autotune::CURRENT_LOOP_FAILURE_SATURATION;
    commission_result.inner.current_validation_axes = crate::autotune::CURRENT_VALIDATION_AXIS_FLUX;

    let outcome = drive_commission_result(
        StepResult::CommissionDone(commission_result),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert!(state.stored_gains.is_none());
    assert!(!*state.calibrated);
    assert!(!*state.motor_enabled);
    assert!(!backend.enable_pin);
    assert!(!tmc_state().motor_armed.load(Ordering::Relaxed));
    assert!(!backend.spi_log.iter().any(|op| {
        matches!(
            op,
            SpiOp::Write(addr, _) if *addr == foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr()
        )
    }));

    match outcome {
        CommissionOutcome::Terminal {
            reply: ReplyPayload::CommissionResult { status, result, .. },
            actions,
        } => {
            assert_eq!(
                status,
                crate::autotune::CommissionError::CurrentValidationFailed.status_code()
            );
            assert_eq!(
                result.inner.current_loop_failure_reason,
                crate::autotune::CURRENT_LOOP_FAILURE_SATURATION
            );
            assert!(actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::Stop);
        }
        _ => panic!("expected failed CommissionResult"),
    }

    tmc_state().store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
        Ordering::Relaxed,
    );
}

async fn commission_done_limit_writes(reserved: bool) -> std::vec::Vec<u32> {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    let mut engine = Some(CommissioningEngine::new_commission(
        6,
        CommissionProfile::Balanced,
    ));
    seed_motor_sentinel(&mut backend).await;
    backend.spi_log.clear();
    tmc_state().store_current_limit(test_support::current_limit(2557), Ordering::Relaxed);
    tmc_state().set_offset_headroom_reserved(reserved, Ordering::Relaxed);

    let _ = drive_commission_result(
        StepResult::CommissionDone(sample_commission_result()),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    clear_motor_sentinel();
    backend
        .spi_log
        .iter()
        .filter_map(|op| match op {
            SpiOp::Write(addr, value)
                if *addr == foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr() =>
            {
                Some(*value)
            }
            _ => None,
        })
        .collect()
}

#[fixture_test]
async fn commission_restore_writes_the_reserved_limit_while_the_reservation_is_set() {
    let writes = commission_done_limit_writes(true).await;

    assert!(!writes.is_empty());
    assert!(
        writes.iter().all(|&value| value == 2557 - 1278),
        "{writes:?}"
    );
}

#[fixture_test]
async fn commission_restore_writes_the_committed_limit_while_the_reservation_is_clear() {
    let writes = commission_done_limit_writes(false).await;

    assert!(!writes.is_empty());
    assert!(writes.iter().all(|&value| value == 2557), "{writes:?}");
}

#[fixture_test]
async fn commission_done_current_limit_restore_failure_disarms() {
    use core::sync::atomic::Ordering;
    let mut backend = MockBackend::new();
    backend.fail_on_write = Some(foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr());
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    tmc_state().store_current_limit(test_support::current_limit(0x10), Ordering::Relaxed);
    tmc_state().motor_armed.store(true, Ordering::Relaxed);
    let mut engine = Some(CommissioningEngine::new_commission(
        6,
        CommissionProfile::Balanced,
    ));
    let original = load_published_controller_cache(&state);
    store_published_controller_cache(&mut state, PREVIOUS_CONTROLLER_CACHE);

    let outcome = drive_commission_result(
        StepResult::CommissionDone(sample_commission_result()),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert!(!*state.calibrated);
    assert!(!*state.motor_enabled);
    assert!(!backend.enable_pin);
    assert!(!tmc_state().motor_armed.load(Ordering::Relaxed));
    assert_eq!(
        load_published_controller_cache(&state),
        PREVIOUS_CONTROLLER_CACHE
    );

    match outcome {
        CommissionOutcome::Terminal {
            reply: ReplyPayload::CommissionResult { status, .. },
            actions,
        } => {
            assert_eq!(status, crate::autotune::CommissionError::Spi.status_code());
            assert!(actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::Stop);
        }
        _ => panic!("expected CommissionResult error"),
    }

    store_published_controller_cache(&mut state, original);
    tmc_state().store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
        Ordering::Relaxed,
    );
}

#[fixture_test]
async fn commission_done_sentinel_failure_preserves_published_cache() {
    use core::sync::atomic::Ordering;

    let mut backend = MockBackend::new();
    let (mut cal, mut en, mut gains) = fresh_state_locals();
    let mut state = dispatch_state(&mut cal, &mut en, &mut gains);
    state
        .tmc
        .store_current_limit(test_support::current_limit(0x10), Ordering::Relaxed);
    let mut engine = Some(CommissioningEngine::new_commission(
        6,
        CommissionProfile::Balanced,
    ));
    let original = load_published_controller_cache(&state);
    store_published_controller_cache(&mut state, PREVIOUS_CONTROLLER_CACHE);
    seed_motor_sentinel(&mut backend).await;
    backend.read_override = Some((
        foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS.addr(),
        TEST_MOTOR_SENTINEL ^ 1,
    ));

    let outcome = drive_commission_result(
        StepResult::CommissionDone(sample_commission_result()),
        &mut engine,
        &mut backend,
        &mut state,
        4095,
    )
    .await;

    assert_eq!(
        load_published_controller_cache(&state),
        PREVIOUS_CONTROLLER_CACHE
    );
    assert!(!*state.calibrated);
    assert!(!*state.motor_enabled);
    assert!(!backend.enable_pin);
    assert!(!tmc_state().motor_armed.load(Ordering::Relaxed));
    match outcome {
        CommissionOutcome::Terminal {
            reply: ReplyPayload::CommissionResult { status, .. },
            actions,
        } => {
            assert_eq!(
                status,
                crate::autotune::CommissionError::ChipResetDetected.status_code()
            );
            assert!(actions.stop_trace);
            assert_eq!(actions.stepper, StepperPostAction::Stop);
        }
        _ => panic!("expected CommissionResult sentinel error"),
    }

    store_published_controller_cache(&mut state, original);
    state.tmc.store_current_limit(
        foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
        Ordering::Relaxed,
    );
    clear_motor_sentinel();
}

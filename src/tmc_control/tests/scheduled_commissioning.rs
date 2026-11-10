use super::*;

#[test]
fn scheduled_step_preserves_explicit_engine_deadline_without_consuming_engine() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let tmc = crate::state::tmc::tmc_channel0();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        backend.elapsed_us_value = 42_000;
        runtime.set_commission_engine(CommissioningEngine::test_selftest(7).tmc(tmc).build());
        assert!(matches!(
            runtime
                .step_commissioning_scheduled(&mut backend)
                .await
                .expect("engine should be active"),
            crate::commissioning::schedule::CommissionPoll::At {
                timestamp_us: 292_000,
                event: None,
            }
        ));
    });
}

#[test]
fn scheduled_step_keeps_inductance_capture_inside_one_deadline_loop() {
    pollster::block_on(async {
        use crate::commissioning::capture_timing::{CaptureTiming, TimingEnvelope};
        use crate::commissioning::encoder_domain::EncoderDomain;
        use crate::commissioning::inner::InductanceCaptureState;

        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut engine = CommissioningEngine::test_commission(
            7,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        )
        .build();
        engine.enter_inductance_capture(InductanceCaptureState {
            encoder_domain: EncoderDomain::new(4_000).unwrap(),
            encoder_start: 0,
            start_us: 900,
            previous_elapsed_us: 0,
            previous_phi: 0,
            accumulated_phi_delta_counts: 0,
            accumulator: crate::electrical_capture::AcFrameAccumulator::new(),
            first_half: crate::electrical_capture::AcFrameAccumulator::new(),
            second_half: crate::electrical_capture::AcFrameAccumulator::new(),
            saliency: crate::electrical_capture::AcSaliencyAccumulator::new(),
            sample_count: 0,
            status_flags_or: 0,
            next_sample_us: 1_000,
            timing: CaptureTiming::new(200, TimingEnvelope::INDUCTANCE),
            current_envelope: 563,
        });
        runtime.set_commission_engine(engine);

        let mut backend = MockBackend::new();
        backend.elapsed_us_value = 1_138;
        backend.advance_elapsed_on_delay = true;
        let mut phi_samples = heapless::Vec::<u32, 128>::new();
        let mut current_samples = heapless::Vec::<u32, 128>::new();
        let actual = (u32::from(-84i16 as u16) << 16) | 20;
        for index in 1..=100u32 {
            phi_samples
                .push((index.wrapping_mul(20 * 65_536) / 100) & 0xffff)
                .unwrap();
            current_samples.push(actual).unwrap();
        }
        backend.set_openloop_phi_sequence(phi_samples.as_slice(), 0);
        backend.set_pid_torque_flux_actual_sequence(current_samples.as_slice());

        let poll = runtime
            .step_commissioning_scheduled(&mut backend)
            .await
            .expect("engine should be active");

        assert!(matches!(
            poll,
            crate::commissioning::schedule::CommissionPoll::ReadyNow { event: None }
        ));
        assert_eq!(backend.register_pair_reads, 100);
    });
}

#[test]
fn scheduled_capture_shutdown_uses_canonical_engine_failure_path() {
    pollster::block_on(async {
        use crate::commissioning::capture_timing::{CaptureTiming, TimingEnvelope};
        use crate::commissioning::encoder_domain::EncoderDomain;
        use crate::commissioning::inner::InductanceCaptureState;

        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut engine = CommissioningEngine::test_commission(
            7,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        )
        .build();
        engine.enter_inductance_capture(InductanceCaptureState {
            encoder_domain: EncoderDomain::new(4_000).unwrap(),
            encoder_start: 0,
            start_us: 900,
            previous_elapsed_us: 0,
            previous_phi: 0,
            accumulated_phi_delta_counts: 0,
            accumulator: crate::electrical_capture::AcFrameAccumulator::new(),
            first_half: crate::electrical_capture::AcFrameAccumulator::new(),
            second_half: crate::electrical_capture::AcFrameAccumulator::new(),
            saliency: crate::electrical_capture::AcSaliencyAccumulator::new(),
            sample_count: 0,
            status_flags_or: 0,
            next_sample_us: 1_000,
            timing: CaptureTiming::new(200, TimingEnvelope::INDUCTANCE),
            current_envelope: 563,
        });
        runtime.set_commission_engine(engine);

        let mut backend = MockBackend::new();
        backend.enable_pin = true;
        backend.elapsed_us_value = 900;
        backend.shutdown_requested = true;

        let poll = runtime
            .step_commissioning_scheduled(&mut backend)
            .await
            .expect("engine should be active");

        assert!(matches!(
            poll,
            crate::commissioning::schedule::CommissionPoll::Terminal {
                result: crate::commissioning::schedule::CommissionTerminal::InnerFailed(
                    crate::commissioning::run_types::CommissionError::Shutdown
                )
            }
        ));
        assert!(!backend.enable_pin);
        assert_eq!(backend.register_pair_reads, 0);
    });
}

#[test]
fn scheduled_classification_is_synchronous_for_at_action() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    crate::state::tmc::reset_all_tmc_channels();
    crate::state::stepper::reset_all_stepper_channels();
    let tmc = crate::state::tmc::tmc_channel0();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.set_commission_engine(CommissioningEngine::test_selftest(7).tmc(tmc).build());

    let action = runtime
        .classify_commission_poll(&crate::commissioning::schedule::CommissionPoll::At {
            timestamp_us: 43_000,
            event: None,
        })
        .expect("engine should be active");

    assert!(matches!(
        action,
        ScheduledCommissionTickAction::At {
            timestamp_us: 43_000,
            event: None,
        }
    ));
}

#[test]
fn scheduled_classification_preserves_phase_event_context_without_delay() {
    let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
    crate::state::tmc::reset_all_tmc_channels();
    crate::state::stepper::reset_all_stepper_channels();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.set_commission_engine(
        CommissioningEngine::test_commission(
            37,
            crate::commissioning::run_types::CommissionProfile::Balanced,
        )
        .build(),
    );
    let poll = crate::commissioning::schedule::adapt_step_result(
        crate::commissioning::types::StepResult::PhaseChanged(
            crate::commissioning::run_types::CommissionPhase::ElectricalIdentification,
        ),
        81_250,
        Some((37, crate::commissioning::types::EngineKind::Commission)),
    )
    .expect("phase change should produce a scheduled poll");

    assert!(matches!(
        &poll,
        crate::commissioning::schedule::CommissionPoll::ReadyNow {
            event: Some(
                crate::commissioning::schedule::CommissionEvent::PhaseChanged {
                    oid: 37,
                    phase_id:
                        crate::commissioning::run_types::CommissionPhase::ElectricalIdentification,
                    engine_kind: crate::commissioning::types::EngineKind::Commission,
                }
            ),
        }
    ));

    let action = runtime
        .classify_commission_poll(&poll)
        .expect("engine should be active");

    assert!(matches!(
        action,
        ScheduledCommissionTickAction::ReadyNow {
            event: Some(
                crate::commissioning::schedule::CommissionEvent::PhaseChanged {
                    oid: 37,
                    phase_id:
                        crate::commissioning::run_types::CommissionPhase::ElectricalIdentification,
                    engine_kind: crate::commissioning::types::EngineKind::Commission,
                }
            ),
        }
    ));
    assert!(runtime.is_commission_active());
}

#[test]
fn scheduled_dispatch_preserves_terminal_reply_and_actions() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let tmc = crate::state::tmc::tmc_channel0();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        let config = commissioning_runtime_config();
        runtime.set_commission_engine(CommissioningEngine::test_selftest(7).tmc(tmc).build());

        let action = runtime
            .drive_commissioning_terminal_for_test(
                crate::commissioning::schedule::CommissionTerminal::SelftestDone,
                &mut backend,
                &config,
            )
            .await;

        match action {
            ScheduledCommissionTickAction::Terminal {
                reply: ReplyPayload::Selftest { oid: 7, .. },
                actions,
            } => {
                assert_eq!(actions.stop_trace, PostActions::NONE.stop_trace);
                assert_eq!(actions.stepper, PostActions::NONE.stepper);
            }
            _ => panic!("expected Selftest terminal action"),
        }
        assert!(!runtime.is_commission_active());
    });
}

#[test]
fn scheduled_dispatch_preserves_accepted_commission_reply_and_actions() {
    pollster::block_on(async {
        use core::sync::atomic::Ordering;

        const MOTOR_SENTINEL: u32 = 0x0002_0032;

        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        tmc.reset();
        stepper.reset();
        tmc.arming.mark_pi_representation_established();
        tmc.limits
            .store_current_limit(current_limit(0x10), Ordering::Relaxed);
        tmc.arming
            .motor_sentinel
            .store(MOTOR_SENTINEL, Ordering::Relaxed);
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        backend
            .write_register(
                foci_tmc4671::registers::MOTOR_TYPE_N_POLE_PAIRS,
                MOTOR_SENTINEL,
            )
            .await
            .expect("test motor sentinel write should succeed");
        let config = commissioning_runtime_config();
        runtime.set_commission_engine(
            CommissioningEngine::test_commission(
                23,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            )
            .build(),
        );

        let action = runtime
            .drive_commissioning_terminal_for_test(
                crate::commissioning::schedule::CommissionTerminal::CommissionDone(
                    accepted_commission_result(),
                ),
                &mut backend,
                &config,
            )
            .await;

        match action {
            ScheduledCommissionTickAction::Terminal {
                reply:
                    ReplyPayload::CommissionResult {
                        oid,
                        status,
                        result,
                        ..
                    },
                actions,
            } => {
                assert_eq!(oid, 23);
                assert_eq!(status, 0);
                assert_eq!(result.inner.r_count_milli, 1706);
                assert_eq!(result.inner.l_count_micro, 1245);
                assert!(actions.stop_trace);
                assert_eq!(actions.stepper, StepperPostAction::ArmPreservePosition);
            }
            _ => panic!("expected accepted CommissionResult terminal action"),
        }
        assert!(!runtime.is_commission_active());
        assert!(runtime.is_calibrated());
        assert!(runtime.is_motor_enabled());
        assert!(runtime.stored_gains().is_some());
        assert!(backend.enable_pin);
        assert!(!tmc.arming.motor_armed.load(Ordering::Relaxed));
        assert!(
            !tmc.commissioning
                .commission_in_flight
                .load(Ordering::Relaxed)
        );

        tmc.reset();
        stepper.reset();
    });
}

use super::*;

fn armed_runtime_with_restore_started(runtime: &mut TmcControlRuntime, backend: &mut MockBackend) {
    use crate::commissioning::backend::CommissionMotorControl;

    let tmc = crate::state::tmc::tmc_channel0();
    tmc.arming.mark_pi_representation_established();
    tmc.arming.motor_armed.store(true, Relaxed);
    tmc.commissioning.commission_in_flight.store(true, Relaxed);
    backend.set_enable_pin(true);
    runtime.set_calibrated_for_test(true);
    runtime.set_motor_enabled_for_test(true);
    runtime.set_commission_engine(CommissioningEngine::test_calibrate(0).build());

    runtime.begin_commissioning_terminal(
        crate::commissioning::schedule::CommissionTerminal::CalibrateDone(zero_cal_result()),
        &commissioning_runtime_config(),
    );
    assert!(runtime.is_restore_pending());
    assert!(runtime.is_commission_active());
}

async fn armed_runtime_mid_restore(runtime: &mut TmcControlRuntime, backend: &mut MockBackend) {
    let tmc = crate::state::tmc::tmc_channel0();
    let stepper = crate::state::stepper::stepper_channel0();
    armed_runtime_with_restore_started(runtime, backend);
    assert!(
        runtime
            .poll_commissioning_terminal(backend, tmc, stepper)
            .await
            .is_none(),
        "the calibrate restore must need more than one poll"
    );
    assert!(runtime.is_restore_pending());
    assert!(runtime.is_commission_active());
}

async fn assert_drain_reaches_safe_state(
    runtime: &mut TmcControlRuntime,
    backend: &mut MockBackend,
) {
    let tmc = crate::state::tmc::tmc_channel0();
    let stepper = crate::state::stepper::stepper_channel0();

    assert!(
        runtime.restore_cancel_pending(),
        "the exit must latch a cancel before the drain runs"
    );
    assert!(
        runtime.is_restore_pending() && runtime.is_commission_active(),
        "both slots must survive until the drain has run"
    );

    let _ = runtime
        .drive_restore_cancel(
            backend,
            tmc,
            stepper,
            crate::commissioning::run_types::CommissionError::Shutdown,
        )
        .await;

    assert!(!backend.enable_pin, "the motor must be de-energized");
    assert!(!tmc.arming.motor_armed.load(Relaxed));
    assert!(!runtime.is_motor_enabled());
    assert!(!runtime.is_calibrated());
    assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
    assert!(
        !runtime.is_restore_pending(),
        "restore machine must be gone"
    );
    assert!(!runtime.is_commission_active(), "engine slot must be gone");
    assert!(!runtime.restore_cancel_pending());

    let before = backend.spi_log.len();
    assert!(
        runtime
            .poll_commissioning_terminal(backend, tmc, stepper)
            .await
            .is_none()
    );
    assert_eq!(backend.spi_log.len(), before, "a later tick must be inert");
    assert!(!backend.enable_pin);
}

fn cancel_test_signals<'a>(
    shutdown_active: &'a AtomicBool,
    queue_flush: &'a AtomicBool,
    fault_active: &'a AtomicBool,
    disable_signal: &'a Signal<CriticalSectionRawMutex, ()>,
) -> TmcControlSignals<'a> {
    TmcControlSignals::new(shutdown_active, queue_flush, fault_active, disable_signal)
}

#[test]
fn shutdown_mid_restore_drains_to_safe_state_before_clearing_slots() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;

        let _ = runtime.prepare_shutdown_quiesce();

        assert_drain_reaches_safe_state(&mut runtime, &mut backend).await;
    });
}

#[test]
fn shutdown_safe_state_drains_a_pending_restore_before_disarming() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;

        assert!(!runtime.restore_cancel_pending());
        crate::tmc_control::lifecycle::apply_shutdown_safe_state(
            &mut runtime,
            &mut backend,
            crate::state::tmc::tmc_channel0(),
            crate::state::stepper::stepper_channel0(),
        )
        .await;

        assert!(!backend.enable_pin);
        assert!(
            !crate::state::tmc::tmc_channel0()
                .arming
                .motor_armed
                .load(Relaxed)
        );
        assert!(!runtime.is_motor_enabled());
        assert!(!runtime.is_restore_pending());
        assert!(!runtime.is_commission_active());
        assert!(!runtime.restore_cancel_pending());
    });
}

#[test]
fn queue_flush_mid_restore_drains_to_safe_state_before_clearing_slots() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;

        let shutdown_active = AtomicBool::new(false);
        let queue_flush = AtomicBool::new(true);
        let fault_active = AtomicBool::new(false);
        let disable_signal = Signal::<CriticalSectionRawMutex, ()>::new();
        let signals = cancel_test_signals(
            &shutdown_active,
            &queue_flush,
            &fault_active,
            &disable_signal,
        );
        let _ = runtime.poll_queue_flush(
            &signals,
            crate::state::tmc::tmc_channel0(),
            crate::state::stepper::stepper_channel0(),
        );

        assert_drain_reaches_safe_state(&mut runtime, &mut backend).await;
    });
}

#[test]
fn lease_expiry_mid_restore_drains_to_safe_state_before_clearing_slots() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;

        runtime.request_restore_cancel();

        assert_drain_reaches_safe_state(&mut runtime, &mut backend).await;
    });
}

#[test]
fn request_restore_cancel_without_a_restore_is_inert() {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.request_restore_cancel();
    assert!(!runtime.restore_cancel_pending());
    assert!(!runtime.is_restore_pending());
}

#[test]
fn cancelled_mid_restore_reports_cancelled_status_not_shutdown() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;

        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        tmc.commissioning.cancel_requested.store(true, Relaxed);

        let pwm_maxcnt = commissioning_runtime_config().tmc.pwm_maxcnt;
        let outcome = runtime
            .drive_operator_cancel(&mut backend, tmc, stepper, pwm_maxcnt)
            .await
            .expect("a cancel latched mid-restore must produce a terminal outcome");

        match outcome {
            crate::commission_dispatch::CommissionOutcome::Terminal { reply, .. } => match reply {
                crate::commission_dispatch::ReplyPayload::CalibrateResult { status, .. } => {
                    assert_eq!(
                        status,
                        crate::calibration::CalibrationError::Cancelled.status_code(),
                        "a mid-restore operator cancel must report Cancelled, not Shutdown"
                    );
                }
                _ => panic!("expected a CalibrateResult reply from a CalibrateDone restore"),
            },
            _ => panic!("expected a Terminal outcome"),
        }

        assert!(!backend.enable_pin, "the motor must be de-energized");
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
        assert!(
            !tmc.commissioning.cancel_requested.load(Relaxed),
            "the cancel flag must be consumed"
        );
        assert!(!runtime.is_restore_pending());
        assert!(!runtime.is_commission_active());
    });
}

#[test]
fn cancelled_mid_phase_disarms_only_the_targeted_channel_and_reports_cancelled() {
    pollster::block_on(async {
        use crate::commissioning::backend::CommissionMotorControl;
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();

        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        tmc.arming.mark_pi_representation_established();
        tmc.arming.motor_armed.store(true, Relaxed);
        tmc.commissioning.commission_in_flight.store(true, Relaxed);
        tmc.commissioning.cancel_requested.store(true, Relaxed);

        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        backend.set_enable_pin(true);
        runtime.set_calibrated_for_test(true);
        runtime.set_motor_enabled_for_test(true);
        runtime.set_commission_engine(
            CommissioningEngine::test_commission(
                7,
                crate::commissioning::run_types::CommissionProfile::Balanced,
            )
            .build(),
        );
        assert!(runtime.is_commission_active());
        assert!(!runtime.is_restore_pending(), "no restore machine yet");

        let pwm_maxcnt = commissioning_runtime_config().tmc.pwm_maxcnt;
        let outcome = runtime
            .drive_operator_cancel(&mut backend, tmc, stepper, pwm_maxcnt)
            .await
            .expect("a cancel latched mid-phase must produce a terminal outcome");

        match outcome {
            crate::commission_dispatch::CommissionOutcome::Terminal { reply, .. } => match reply {
                crate::commission_dispatch::ReplyPayload::CommissionResult { status, .. } => {
                    assert_eq!(
                        status,
                        crate::commissioning::run_types::CommissionError::Cancelled.status_code()
                    );
                }
                _ => panic!("expected a CommissionResult reply from a Commission-kind engine"),
            },
            _ => panic!("expected a Terminal outcome"),
        }

        assert!(
            !backend.enable_pin,
            "channel 0's motor must be de-energized"
        );
        assert!(!tmc.arming.motor_armed.load(Relaxed));
        assert!(!tmc.commissioning.commission_in_flight.load(Relaxed));
        assert!(
            !tmc.commissioning.cancel_requested.load(Relaxed),
            "the cancel flag must be consumed"
        );
        assert!(!runtime.is_commission_active());
        assert!(!runtime.is_restore_pending());

        let other_channel = crate::state::tmc::tmc_channel(1)
            .expect("a second channel's static state must exist on this build");
        assert!(
            !other_channel.arming.motor_armed.load(Relaxed),
            "the other channel's motor state must be untouched"
        );
        assert!(
            !other_channel
                .commissioning
                .commission_in_flight
                .load(Relaxed),
            "the other channel's commissioning state must be untouched"
        );
        assert!(
            !other_channel.commissioning.cancel_requested.load(Relaxed),
            "the other channel's cancel flag must be untouched"
        );
    });
}

/// Asserts the retained disarm-then-safe-state order in a backend operation log: the step-timer
/// arm flag drops first, the enable pin goes low, the verified safe-state writes follow in their
/// fixed register order starting at the motion-mode stop, and the electrical-enable flag drops
/// last. Nothing re-asserts the enable pin along the way.
fn assert_disarm_then_safe_state_restore(ops: &[SpiOp]) {
    use crate::tmc_control::lifecycle::LifecycleFlag;
    use foci_tmc4671::registers::{
        PHI_E_SELECTION, PID_TORQUE_FLUX_TARGET, PWM_SV_CHOP, UQ_UD_EXT,
    };

    assert_eq!(
        &ops[..2],
        [
            SpiOp::Lifecycle {
                flag: LifecycleFlag::MotorArmed,
                value: false,
            },
            SpiOp::EnablePin(false),
        ],
        "the disarm must be the first thing the safe-state path does, got {ops:?}"
    );
    assert_eq!(
        ops.last(),
        Some(&SpiOp::Lifecycle {
            flag: LifecycleFlag::MotorEnabled,
            value: false,
        }),
        "the electrical-enable flag must drop after the restore completes"
    );
    assert!(
        !ops.contains(&SpiOp::EnablePin(true)),
        "nothing may re-energize during the safe-state path, got {ops:?}"
    );

    let restored: std::vec::Vec<u8> = ops
        .iter()
        .filter_map(|op| match op {
            SpiOp::Write(addr, _) => Some(*addr),
            _ => None,
        })
        .collect();
    let expected_order = [
        MODE_RAMP_MODE_MOTION.addr(),
        PID_TORQUE_FLUX_TARGET.addr(),
        PID_TORQUE_FLUX_OFFSET.addr(),
        UQ_UD_EXT.addr(),
        PHI_E_SELECTION.addr(),
        PWM_SV_CHOP.addr(),
        PID_VELOCITY_OFFSET.addr(),
        PIDOUT_UQ_UD_LIMITS.addr(),
    ];
    assert_eq!(
        &restored[..expected_order.len()],
        expected_order,
        "the safe-state restore must begin with the motion-mode stop and keep its register \
         order, got {restored:?}"
    );
}

fn engines_under_safe_state_tests() -> [(&'static str, CommissioningEngine); 3] {
    [
        ("setup", in_flight_commission_engine()),
        (
            "selftest",
            CommissioningEngine::test_selftest(7)
                .tmc(crate::state::tmc::tmc_channel0())
                .build(),
        ),
        ("calibrate", CommissioningEngine::test_calibrate(0).build()),
    ]
}

#[test]
fn an_operator_cancel_mid_commission_disarms_then_restores_safe_state() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        for (scenario, engine) in engines_under_safe_state_tests() {
            crate::state::tmc::reset_all_tmc_channels();
            crate::state::stepper::reset_all_stepper_channels();

            let mut backend = MockBackend::new();
            let tmc = crate::state::tmc::tmc_channel0();
            let stepper = crate::state::stepper::stepper_channel0();
            let mut runtime = TmcControlRuntime::new_for_channel(0);
            runtime.set_commission_engine(engine);
            assert!(
                !runtime.is_restore_pending(),
                "{scenario}: an engine in flight has not yet produced a terminal restore"
            );
            tmc.commissioning.cancel_requested.store(true, Relaxed);

            let pwm_maxcnt = commissioning_runtime_config().tmc.pwm_maxcnt;
            let outcome = runtime
                .drive_operator_cancel(&mut backend, tmc, stepper, pwm_maxcnt)
                .await
                .expect("a cancel latched mid-stroke must produce a terminal outcome");
            assert!(matches!(
                outcome,
                crate::commission_dispatch::CommissionOutcome::Terminal { .. }
            ));

            assert_disarm_then_safe_state_restore(&backend.spi_log);
        }
    });
}

#[test]
fn a_shutdown_safe_state_mid_commission_disarms_then_restores_safe_state() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        for (scenario, engine) in engines_under_safe_state_tests() {
            crate::state::tmc::reset_all_tmc_channels();
            crate::state::stepper::reset_all_stepper_channels();

            let mut backend = MockBackend::new();
            let tmc = crate::state::tmc::tmc_channel0();
            let stepper = crate::state::stepper::stepper_channel0();
            let mut runtime = TmcControlRuntime::new_for_channel(0);
            runtime.set_commission_engine(engine);
            assert!(
                !runtime.is_restore_pending(),
                "{scenario}: an engine in flight has not yet produced a terminal restore"
            );

            let () = crate::tmc_control::lifecycle::apply_shutdown_safe_state(
                &mut runtime,
                &mut backend,
                tmc,
                stepper,
            )
            .await;

            assert_disarm_then_safe_state_restore(&backend.spi_log);
        }
    });
}

#[test]
fn an_operator_cancel_mid_restore_disarms_then_restores_safe_state() {
    pollster::block_on(async {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX
            .lock()
            .await;
        crate::state::tmc::reset_all_tmc_channels();
        crate::state::stepper::reset_all_stepper_channels();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut backend = MockBackend::new();
        armed_runtime_mid_restore(&mut runtime, &mut backend).await;
        let ops_before = backend.spi_log.len();

        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        tmc.commissioning.cancel_requested.store(true, Relaxed);

        let pwm_maxcnt = commissioning_runtime_config().tmc.pwm_maxcnt;
        let outcome = runtime
            .drive_operator_cancel(&mut backend, tmc, stepper, pwm_maxcnt)
            .await
            .expect("a cancel latched mid-restore must produce a terminal outcome");
        assert!(matches!(
            outcome,
            crate::commission_dispatch::CommissionOutcome::Terminal { .. }
        ));

        assert_disarm_then_safe_state_restore(&backend.spi_log[ops_before..]);
    });
}

fn assert_dropped_mid_operation(backend: &MockBackend, ops_before: usize) {
    assert!(
        backend.spi_log.len() > ops_before,
        "the suspension must interrupt a real backend operation, not gate entry to one"
    );
    assert!(
        matches!(backend.spi_log.last(), Some(SpiOp::Write(_, _))),
        "the interrupted verified write must have landed its write and not yet read back, \
         got {:?}",
        backend.spi_log.last()
    );
}

fn lock_and_reset_shared_state() -> impl core::ops::DerefMut<Target = ()> + 'static {
    let guard =
        pollster::block_on(crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.lock());
    crate::state::tmc::reset_all_tmc_channels();
    crate::state::stepper::reset_all_stepper_channels();
    guard
}

#[test]
fn a_torn_down_restore_poll_keeps_both_slots_installed() {
    let _guard = lock_and_reset_shared_state();
    let tmc = crate::state::tmc::tmc_channel0();
    let stepper = crate::state::stepper::stepper_channel0();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut backend = MockBackend::new();
    armed_runtime_with_restore_started(&mut runtime, &mut backend);
    runtime.request_restore_cancel();
    pollster::block_on(runtime.drive_restore_cancel(
        &mut backend,
        tmc,
        stepper,
        crate::commissioning::run_types::CommissionError::Shutdown,
    ));
    runtime.set_commission_engine(CommissioningEngine::test_calibrate(0).build());
    runtime.begin_commissioning_terminal(
        crate::commissioning::schedule::CommissionTerminal::InnerFailed(
            crate::commissioning::run_types::CommissionError::EncoderFault,
        ),
        &commissioning_runtime_config(),
    );

    backend.pend_next_op = true;
    let ops_before = backend.spi_log.len();
    let suspended = {
        let mut future =
            std::boxed::Box::pin(runtime.poll_commissioning_terminal(&mut backend, tmc, stepper));
        let mut context = std::task::Context::from_waker(std::task::Waker::noop());
        matches!(future.as_mut().poll(&mut context), std::task::Poll::Pending)
    };

    assert!(
        suspended,
        "the mock must suspend so the poll is genuinely in flight when dropped"
    );
    assert_dropped_mid_operation(&backend, ops_before);
    assert!(
        runtime.is_restore_pending(),
        "a torn-down poll must not lose the restore machine"
    );
    assert!(
        runtime.is_commission_active(),
        "a torn-down poll must not lose the engine"
    );
}

#[test]
fn a_torn_down_restore_cancel_keeps_the_slots_and_latch_and_stays_resumable() {
    let _guard = lock_and_reset_shared_state();
    let tmc = crate::state::tmc::tmc_channel0();
    let stepper = crate::state::stepper::stepper_channel0();
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    let mut backend = MockBackend::new();
    pollster::block_on(armed_runtime_mid_restore(&mut runtime, &mut backend));
    runtime.request_restore_cancel();

    backend.pend_next_op = true;
    let ops_before = backend.spi_log.len();
    let suspended = {
        let mut future = std::boxed::Box::pin(runtime.drive_restore_cancel(
            &mut backend,
            tmc,
            stepper,
            crate::commissioning::run_types::CommissionError::Shutdown,
        ));
        let mut context = std::task::Context::from_waker(std::task::Waker::noop());
        matches!(future.as_mut().poll(&mut context), std::task::Poll::Pending)
    };

    assert!(
        suspended,
        "the mock must suspend so the drain is genuinely in flight when dropped"
    );
    assert_dropped_mid_operation(&backend, ops_before);
    assert!(
        runtime.is_restore_pending(),
        "a torn-down drain must not lose the restore machine"
    );
    assert!(
        runtime.is_commission_active(),
        "a torn-down drain must not lose the engine"
    );
    assert!(
        runtime.restore_cancel_pending(),
        "a torn-down drain must leave the cancel latched so it is retried"
    );
    pollster::block_on(assert_drain_reaches_safe_state(&mut runtime, &mut backend));
}

//! Characterization pins for the request handler's refusal and admission branches.
//!
//! Each test guards one branch that no other test
//! reaches, so that splitting the handler cannot reorder, drop or reclassify it unnoticed.

use super::*;

use foci_tmc4671::registers::{
    ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12, CONFIG_ADVANCED_PI_REPRESENT, PID_FLUX_P_FLUX_I,
    PID_TORQUE_FLUX_OFFSET, PID_VELOCITY_P_VELOCITY_I,
};

struct Observed {
    outcome: TmcControlRequestOutcome,
    board: RecordingBoard,
    runtime: TmcControlRuntime,
    spi: RuntimeMockSpi,
}

async fn drive_with(
    request: TmcRequest,
    pre_request: TmcPreRequestDisposition,
    mut runtime: TmcControlRuntime,
    mut board: RecordingBoard,
    spi: RuntimeMockSpi,
) -> Observed {
    let mut tmc = Tmc4671Spi::new(spi);
    let outcome =
        handle_tmc_control_request(request, pre_request, &mut runtime, &mut tmc, &mut board).await;
    Observed {
        outcome,
        board,
        runtime,
        spi: tmc.into_inner(),
    }
}

async fn drive(
    request: TmcRequest,
    runtime: TmcControlRuntime,
    board: RecordingBoard,
    spi: RuntimeMockSpi,
) -> Observed {
    std::boxed::Box::pin(drive_with(
        request,
        TmcPreRequestDisposition::ContinueRequest,
        runtime,
        board,
        spi,
    ))
    .await
}

fn request(kind: TmcRequestKind) -> TmcRequest {
    TmcRequest::new(0, kind)
}

fn fresh_runtime() -> TmcControlRuntime {
    TmcControlRuntime::new_for_channel(0)
}

fn enabled_runtime() -> TmcControlRuntime {
    let mut runtime = fresh_runtime();
    runtime.seed().motor_enabled(true).calibrated(true).apply();
    runtime
}

/// A runtime that holds the offset headroom reservation, so releasing it needs register writes.
///
/// Built here rather than with the diagnostics-only `held_headroom_runtime`, so these pins
/// compile in every feature configuration.
fn headroom_runtime_not_enabled() -> TmcControlRuntime {
    tmc_channel0()
        .motion_scale
        .configure(stepper_channel0(), 1_000, 3_200)
        .expect("valid motion scale");
    tmc_channel0()
        .limits
        .store_current_limit(current_limit(2_816), Relaxed);
    let mut runtime = fresh_runtime();
    runtime.seed().calibrated(true).apply();
    runtime.hold_offset_headroom_for_test(tmc_channel0(), 0x0400_0000);
    runtime
}

fn offset_write_fails() -> RuntimeMockSpi {
    RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr())
}

/// A refused request that admits nothing: skip tail, no shutdown, no refresh, no engine, no arm.
fn assert_refused(observed: &Observed) {
    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.outcome.shutdown, None);
    assert!(!observed.outcome.should_refresh_velocity_scale);
    assert_eq!(observed.runtime.pending_commission_kind(), None);
    assert_eq!(observed.board.arm_calls, 0);
}

fn assert_enable_shuts_down(observed: &Observed, reason: ShutdownReason) {
    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.outcome.shutdown, Some(reason));
    assert_eq!(observed.runtime.pending_commission_kind(), None);
    assert_eq!(observed.board.arm_calls, 0);
    assert!(!observed.runtime.is_motor_enabled());
}

fn assert_single_reply_on_channel_zero(observed: &Observed) {
    assert_eq!(observed.board.replies.len(), 1);
    assert_eq!(observed.board.reply_channels, std::vec![0]);
}

fn assert_in_flight_cleared(label: &str) {
    assert!(
        !tmc_channel0()
            .commissioning
            .commission_in_flight
            .load(Relaxed),
        "{label}: a refusal clears commission_in_flight"
    );
}

#[fixture_test]
async fn a_pre_handled_request_returns_the_board_tail_and_touches_nothing() {
    for tail in [
        TmcControlRequestTail::SkipTickTail,
        TmcControlRequestTail::FallThrough,
    ] {
        let board = RecordingBoard::new(tail);
        let observed = std::boxed::Box::pin(drive_with(
            request(TmcRequestKind::SetEnable(true)),
            TmcPreRequestDisposition::RequestHandled,
            enabled_runtime(),
            board,
            RuntimeMockSpi::default(),
        ))
        .await;

        assert_eq!(observed.outcome.tail, tail);
        assert_eq!(observed.outcome.shutdown, None);
        assert!(!observed.outcome.should_refresh_velocity_scale);
        assert!(observed.spi.write_attempts.is_empty() && observed.spi.read_requests.is_empty());
        assert_eq!(observed.board.arm_calls, 0);
        assert!(observed.board.replies.is_empty());
    }
}

#[fixture_test]
async fn enable_is_refused_while_commissioning_is_blocked_and_calibration_is_pending() {
    let mut board = RecordingBoard::fall_through();
    board.commissioning_blocked = true;
    set_auto_calibrate_on_enable_allowed(0, true);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert!(observed.board.replies.is_empty());
    assert!(observed.spi.write_attempts.is_empty() && observed.spi.read_requests.is_empty());
}

#[fixture_test]
async fn enable_is_refused_while_the_host_auto_calibrate_gate_is_closed() {
    let board = RecordingBoard::fall_through();
    assert!(
        !crate::tmc::auto_calibrate_on_enable_allowed(0),
        "the board fixture starts with the gate closed"
    );

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_enable_shuts_down(&observed, ShutdownReason::EnableRejectedNotCalibrated);
    assert!(observed.board.replies.is_empty());
    assert!(observed.spi.write_attempts.is_empty() && observed.spi.read_requests.is_empty());
}

#[fixture_test]
async fn enable_is_refused_without_a_verified_pi_representation_and_does_not_arm() {
    let board = RecordingBoard::fall_through();
    board
        .tmc_state()
        .arming
        .clear_pi_representation_established();
    let mut runtime = fresh_runtime();
    runtime.seed().calibrated(true).apply();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        runtime,
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_enable_shuts_down(&observed, ShutdownReason::EnableRejectedPiRepresentation);
    assert_eq!(observed.board.motor_arm_events, 0);
    assert!(observed.board.replies.is_empty());
}

#[fixture_test]
async fn enable_that_fails_the_sentinel_verify_disarms_and_shuts_down() {
    let mut board = RecordingBoard::fall_through();
    board.arm_result = Err(CommissionError::ChipResetDetected);
    let mut runtime = fresh_runtime();
    runtime.seed().calibrated(true).apply();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        runtime,
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(
        observed.outcome.shutdown,
        Some(ShutdownReason::EnableRejectedSentinelVerify)
    );
    assert_eq!(observed.board.disarm_calls, 1);
    assert_eq!(observed.board.motor_arm_events, 0);
    assert!(!observed.runtime.is_motor_enabled());
}

#[fixture_test]
async fn enable_is_skipped_while_a_commission_is_already_in_flight() {
    let board = RecordingBoard::fall_through();
    set_auto_calibrate_on_enable_allowed(0, true);
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);
    tmc_channel0()
        .commissioning
        .cancel_requested
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert!(
        tmc_channel0()
            .commissioning
            .commission_in_flight
            .load(Relaxed),
        "the swap leaves the flag set for the commission that owns it"
    );
    assert!(
        tmc_channel0().commissioning.cancel_requested.load(Relaxed),
        "a skipped admission must not clear the other commission's cancel request"
    );
}

#[fixture_test]
async fn enable_of_an_already_armed_motor_synchronizes_without_rearming() {
    // The board's normal tail is FallThrough, so only the early return yields SkipTickTail.
    let board = RecordingBoard::fall_through();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        enabled_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.outcome.shutdown, None);
    assert_eq!(observed.board.arm_calls, 0);
    assert_eq!(observed.board.disarm_calls, 0);
    assert_eq!(observed.board.motor_arm_events, 0);
    assert!(observed.runtime.is_motor_enabled());
    assert_eq!(
        observed.spi.write_attempts,
        std::vec![(
            CONFIG_ADVANCED_PI_REPRESENT.addr.addr(),
            u32::from(CONFIG_ADVANCED_PI_REPRESENT.sub_addr)
        )],
        "the only write is the PI verification's sub-register selector; nothing is armed"
    );
    assert_eq!(
        observed.spi.read_requests,
        std::vec![CONFIG_ADVANCED_PI_REPRESENT.data.addr()]
    );
}

#[fixture_test]
async fn calibrate_is_refused_while_the_motor_is_enabled() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Calibrate { oid: 4 }),
        enabled_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.outcome.shutdown, None);
    assert_eq!(observed.runtime.pending_commission_kind(), None);
    assert!(observed.runtime.is_motor_enabled());
    assert_single_reply_on_channel_zero(&observed);
    assert_calibrate_failure(
        &observed.board.replies[0],
        4,
        CalibrationError::AlreadyEnabled.status_code(),
    );
    assert_in_flight_cleared("calibrate while enabled");
}

#[fixture_test]
async fn calibrate_is_refused_when_the_offset_headroom_release_fails() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Calibrate { oid: 4 }),
        headroom_runtime_not_enabled(),
        board,
        offset_write_fails(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_calibrate_failure(
        &observed.board.replies[0],
        4,
        CalibrationError::SpiError.status_code(),
    );
    assert_in_flight_cleared("calibrate release failure");
}

#[fixture_test]
async fn calibrate_is_refused_without_a_verified_pi_representation() {
    let board = RecordingBoard::fall_through();
    board
        .tmc_state()
        .arming
        .clear_pi_representation_established();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Calibrate { oid: 4 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_calibrate_failure(
        &observed.board.replies[0],
        4,
        CalibrationError::ChipResetDetected.status_code(),
    );
    assert_in_flight_cleared("calibrate PI refusal");
}

#[fixture_test]
async fn commission_is_refused_while_the_motor_is_enabled() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        enabled_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_commission_phase_failure(
        &observed.board.replies[0],
        2,
        CommissionError::MotorEnabled.status_code(),
    );
    assert_in_flight_cleared("commission while enabled");
}

#[fixture_test]
async fn commission_is_refused_when_the_offset_headroom_release_fails() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        headroom_runtime_not_enabled(),
        board,
        offset_write_fails(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_commission_phase_failure(
        &observed.board.replies[0],
        2,
        CommissionError::Spi.status_code(),
    );
    assert_in_flight_cleared("commission release failure");
}

#[fixture_test]
async fn commission_is_refused_when_no_current_limit_is_configured() {
    let board = RecordingBoard::fall_through();
    assert_eq!(
        board.tmc_state().limits.load_current_limit(Relaxed).raw(),
        0
    );
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_commission_phase_failure(
        &observed.board.replies[0],
        2,
        CommissionError::NoCurrent.status_code(),
    );
    assert_in_flight_cleared("commission without a current limit");
}

/// The second PI check in the `Commission` arm reports its refusal with a *self-test* payload.
/// That looks like a copy-paste slip, and this test pins it exactly as it behaves today.
#[fixture_test]
async fn commission_second_pi_check_refuses_with_the_selftest_chip_reset_payload() {
    let board = RecordingBoard::fall_through();
    board
        .tmc_state()
        .limits
        .store_current_limit(current_limit(2_816), Relaxed);
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);
    let spi = RuntimeMockSpi::default().with_reads(&[ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12, 0]);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        fresh_runtime(),
        board,
        spi,
    ))
    .await;

    assert_refused(&observed);
    assert_eq!(
        observed.spi.read_requests.len(),
        2,
        "the first check passes on one read and the second fails on the next"
    );
    assert_single_reply_on_channel_zero(&observed);
    assert_selftest_failure(
        &observed.board.replies[0],
        2,
        CommissionError::ChipResetDetected.status_code(),
    );
    assert_in_flight_cleared("commission second PI check");
}

#[fixture_test]
async fn selftest_is_refused_while_the_motor_is_enabled() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SelfTest { oid: 6 }),
        enabled_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_selftest_failure(
        &observed.board.replies[0],
        6,
        CommissionError::MotorEnabled.status_code(),
    );
    assert_in_flight_cleared("selftest while enabled");
}

#[fixture_test]
async fn selftest_is_refused_when_the_offset_headroom_release_fails() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SelfTest { oid: 6 }),
        headroom_runtime_not_enabled(),
        board,
        offset_write_fails(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_selftest_failure(
        &observed.board.replies[0],
        6,
        CommissionError::Spi.status_code(),
    );
    assert_in_flight_cleared("selftest release failure");
}

#[cfg(feature = "diagnostics")]
#[fixture_test]
async fn a_diagnostic_is_refused_without_a_verified_pi_representation_and_never_runs() {
    let board = RecordingBoard::fall_through();
    board
        .tmc_state()
        .arming
        .clear_pi_representation_established();

    let observed = std::boxed::Box::pin(drive(
        crate::tmc::tmc_voltage_step_test(0, 1, 10, 10, 5),
        enabled_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.outcome.shutdown, None);
    assert_eq!(observed.board.diagnostic_calls, 0);
}

#[fixture_test]
async fn a_failed_live_inner_gain_write_shuts_down_and_keeps_the_stored_gains() {
    let board = RecordingBoard::fall_through();
    let mut runtime = fresh_runtime();
    *runtime.stored_gains_mut() = Some(stored_gains());
    let spi = RuntimeMockSpi::default().fail_writes_to(PID_FLUX_P_FLUX_I.addr());

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetPidGains {
            flux_p: crate::pid::p_gain(21),
            flux_i: crate::pid::i_gain(22),
            torque_p: crate::pid::p_gain(23),
            torque_i: crate::pid::i_gain(24),
        }),
        runtime,
        board,
        spi,
    ))
    .await;

    assert_eq!(
        observed.outcome.shutdown,
        Some(ShutdownReason::LiveGainApplyFailed)
    );
    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.runtime.stored_gains(), Some(stored_gains()));
}

#[fixture_test]
async fn a_failed_live_outer_gain_write_shuts_down_and_keeps_the_stored_gains() {
    let board = RecordingBoard::fall_through();
    let kept = crate::pid::OuterLoopGains {
        position_p: crate::pid::p_gain(31),
        position_i: crate::pid::i_gain(32),
        velocity_p: crate::pid::p_gain(33),
        velocity_i: crate::pid::i_gain(34),
    };
    tmc_channel0().host_config.store_outer_gains(kept, Relaxed);
    let spi = RuntimeMockSpi::default().fail_writes_to(PID_VELOCITY_P_VELOCITY_I.addr());

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetPositionGains {
            position_p: crate::pid::p_gain(41),
            position_i: crate::pid::i_gain(42),
            velocity_p: crate::pid::p_gain(43),
            velocity_i: crate::pid::i_gain(44),
        }),
        fresh_runtime(),
        board,
        spi,
    ))
    .await;

    assert_eq!(
        observed.outcome.shutdown,
        Some(ShutdownReason::LiveGainApplyFailed)
    );
    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(
        tmc_channel0().host_config.load_outer_gains(Relaxed).ok(),
        Some(kept)
    );
}

#[fixture_test]
async fn calibrate_is_refused_while_commissioning_is_blocked() {
    let mut board = RecordingBoard::fall_through();
    board.commissioning_blocked = true;
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Calibrate { oid: 4 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_calibrate_failure(
        &observed.board.replies[0],
        4,
        CalibrationError::InternalError.status_code(),
    );
    assert_in_flight_cleared("calibrate blocked");
}

#[fixture_test]
async fn commission_is_refused_while_commissioning_is_blocked() {
    let mut board = RecordingBoard::fall_through();
    board.commissioning_blocked = true;
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_commission_phase_failure(
        &observed.board.replies[0],
        2,
        CommissionError::AlreadyRunning.status_code(),
    );
    assert_in_flight_cleared("commission blocked");
}

#[fixture_test]
async fn selftest_is_refused_while_commissioning_is_blocked() {
    let mut board = RecordingBoard::fall_through();
    board.commissioning_blocked = true;
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SelfTest { oid: 6 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_selftest_failure(
        &observed.board.replies[0],
        6,
        CommissionError::AlreadyRunning.status_code(),
    );
    assert_in_flight_cleared("selftest blocked");
}

#[fixture_test]
async fn commission_first_pi_check_refuses_with_a_commission_chip_reset_payload() {
    let board = RecordingBoard::fall_through();
    board
        .tmc_state()
        .arming
        .clear_pi_representation_established();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Commission { oid: 2, profile: 0 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_refused(&observed);
    assert_single_reply_on_channel_zero(&observed);
    assert_commission_phase_failure(
        &observed.board.replies[0],
        2,
        CommissionError::ChipResetDetected.status_code(),
    );
    assert_in_flight_cleared("commission first PI check");
}

#[fixture_test]
async fn enable_is_refused_when_the_auto_calibrate_headroom_release_fails() {
    let board = RecordingBoard::fall_through();
    set_auto_calibrate_on_enable_allowed(0, true);
    let mut runtime = headroom_runtime_not_enabled();
    runtime.seed().calibrated(false).apply();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        runtime,
        board,
        offset_write_fails(),
    ))
    .await;

    assert_enable_shuts_down(&observed, ShutdownReason::EnableRejectedHeadroomRelease);
    assert!(observed.board.replies.is_empty());
}

#[fixture_test]
async fn an_admitted_calibrate_queues_the_engine_and_leaves_the_tail_to_the_board() {
    let board = RecordingBoard::fall_through();
    tmc_channel0()
        .commissioning
        .commission_in_flight
        .store(true, Relaxed);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Calibrate { oid: 4 }),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::FallThrough);
    assert_eq!(observed.outcome.shutdown, None);
    assert!(observed.runtime.pending_commission_kind().is_some());
    assert!(observed.board.replies.is_empty());
    assert!(
        tmc_channel0()
            .commissioning
            .commission_in_flight
            .load(Relaxed)
    );
}

#[fixture_test]
async fn an_enable_that_auto_calibrates_queues_the_engine_and_skips_the_tick_tail() {
    let board = RecordingBoard::fall_through();
    set_auto_calibrate_on_enable_allowed(0, true);

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::SetEnable(true)),
        fresh_runtime(),
        board,
        RuntimeMockSpi::default(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert!(observed.runtime.pending_commission_kind().is_some());
    assert!(!observed.runtime.is_motor_enabled());
    assert_eq!(observed.board.arm_calls, 0);
    assert!(
        tmc_channel0()
            .commissioning
            .commission_in_flight
            .load(Relaxed)
    );
}

#[cfg(feature = "dev")]
#[fixture_test]
async fn dev_init_is_refused_when_the_offset_headroom_release_fails() {
    let board = RecordingBoard::fall_through();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::Init),
        headroom_runtime_not_enabled(),
        board,
        offset_write_fails(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.board.dev_calls, 0);
}

#[cfg(feature = "dev")]
#[fixture_test]
async fn dev_test_spin_is_refused_when_the_offset_headroom_release_fails() {
    let board = RecordingBoard::fall_through();

    let observed = std::boxed::Box::pin(drive(
        request(TmcRequestKind::TestSpin { revolutions: 1 }),
        headroom_runtime_not_enabled(),
        board,
        offset_write_fails(),
    ))
    .await;

    assert_eq!(observed.outcome.tail, TmcControlRequestTail::SkipTickTail);
    assert_eq!(observed.board.dev_calls, 0);
}

use super::*;

async fn last_accel_offset_written(limit_raw: u32, interval_add: i32) -> Option<i16> {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime
        .seed()
        .motor_enabled(true)
        .planner_velocity_scale(84_000_000)
        .apply();
    let tmc_state = crate::state::tmc::TmcChannelState::new();
    let stepper_state = crate::state::stepper::StepperChannelState::new();
    let config = commissioning_runtime_config();
    tmc_state.feedforward.accel_feedforward.store(true, Relaxed);
    tmc_state
        .feedforward
        .accel_feedforward_accel_gain_permille
        .store(1_000, Relaxed);
    tmc_state
        .feedforward
        .accel_feedforward_decel_gain_permille
        .store(1_000, Relaxed);
    tmc_state
        .limits
        .store_current_limit(current_limit(limit_raw), Relaxed);
    stepper_state.interval.store(2_800, Relaxed);
    stepper_state.interval_add.store(interval_add, Relaxed);
    let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

    runtime
        .apply_feedforward_tick(
            &mut tmc,
            TmcControlStateRefs::new(&tmc_state, &stepper_state),
            &config,
            false,
            false,
            true,
        )
        .await
        .unwrap();

    tmc.into_inner()
        .writes
        .iter()
        .rev()
        .find(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
        .map(|(_, value)| decode_signed_upper_half(*value))
}

#[test]
fn accel_offset_is_capped_at_half_the_current_limit() {
    pollster::block_on(async {
        let offset = last_accel_offset_written(2557, -90).await;

        assert_eq!(offset.map(i16::unsigned_abs), Some(1278));
    });
}

#[test]
fn accel_offset_is_zero_when_headroom_is_zero() {
    pollster::block_on(async {
        let offset = last_accel_offset_written(1, -90).await;

        assert_eq!(offset.unwrap_or(0), 0);
    });
}

#[test]
fn engage_lowers_the_limit_before_any_nonzero_offset() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);

        rig.tick().await.unwrap();

        let first_limit = rig
            .log
            .iter()
            .position(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
            .expect("engage writes the reserved limit");
        assert_eq!(rig.log[first_limit].1, ReservationRig::reserved_for(1_000));
        let first_nonzero = rig
            .log
            .iter()
            .position(is_nonzero_offset)
            .expect("a held reservation applies the accel offset");
        assert!(first_limit < first_nonzero, "{:?}", rig.log);
        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn engage_limit_write_failure_keeps_the_offset_zero() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);

        for _ in 0..3 {
            let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
            let _ = rig.tick_on(failing, false, false).await;
        }

        assert!(!rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));

        rig.tick().await.unwrap();

        assert!(rig.log.contains(&(
            PID_TORQUE_FLUX_LIMITS.addr(),
            ReservationRig::reserved_for(1_000)
        )));
        assert!(rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn disengage_clears_the_offset_before_restoring_the_limit() {
    type Trigger = fn(&mut ReservationRig) -> bool;
    let triggers: [(&str, Trigger); 4] = [
        ("gains to zero", |rig| {
            rig.tmc_state
                .feedforward
                .accel_feedforward_accel_gain_permille
                .store(0, Relaxed);
            rig.tmc_state
                .feedforward
                .accel_feedforward_decel_gain_permille
                .store(0, Relaxed);
            false
        }),
        ("flag off", |rig| {
            rig.tmc_state
                .feedforward
                .accel_feedforward
                .store(false, Relaxed);
            false
        }),
        ("motor disabled", |rig| {
            rig.runtime.seed().motor_enabled(false).apply();
            false
        }),
        ("reset", |_| true),
    ];
    for (name, trigger) in triggers {
        pollster::block_on(async {
            let mut rig = ReservationRig::eligible(1_000);
            rig.tick().await.unwrap();
            let held_len = rig.log.len();

            let reset = trigger(&mut rig);
            rig.tick_on(RuntimeMockSpi::default(), false, reset)
                .await
                .unwrap();

            let release = limit_offset_writes(&rig.log[held_len..]);
            assert_eq!(
                release,
                std::vec![
                    (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                    (PID_TORQUE_FLUX_LIMITS.addr(), 1_000)
                ],
                "{name}"
            );
            assert!(
                !rig.tmc_state.limits.offset_headroom_reserved(Relaxed),
                "{name}"
            );
            assert_limit_plus_offset_within(&rig.log, 1_000);
        });
    }
}

#[test]
fn disengage_offset_write_failure_never_raises_the_limit() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tick().await.unwrap();
        rig.tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);

        for _ in 0..3 {
            let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr());
            assert_eq!(rig.tick_on(failing, false, false).await, Err(()));
        }

        let reserved = ReservationRig::reserved_for(1_000);
        assert!(
            !rig.log
                .iter()
                .any(|(addr, value)| *addr == PID_TORQUE_FLUX_LIMITS.addr() && *value > reserved),
            "{:?}",
            rig.log
        );
        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));

        rig.tick().await.unwrap();

        let zero = position_of(&rig.log, (PID_TORQUE_FLUX_OFFSET.addr(), 0));
        let full = position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), 1_000));
        assert!(zero < full);
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn disengage_limit_write_failure_is_retried() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tick().await.unwrap();
        rig.tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);

        let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
        assert_eq!(rig.tick_on(failing, false, false).await, Err(()));
        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert!(rig.runtime.offset_headroom_engaged());

        let retry_start = rig.log.len();
        rig.tick().await.unwrap();

        assert_eq!(
            limit_offset_writes(&rig.log[retry_start..]),
            std::vec![(PID_TORQUE_FLUX_LIMITS.addr(), 1_000)]
        );
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert!(!rig.runtime.offset_headroom_engaged());
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn back_emf_only_mode_never_touches_the_limit() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tmc_state
            .feedforward
            .accel_feedforward_accel_gain_permille
            .store(0, Relaxed);
        rig.tmc_state
            .feedforward
            .accel_feedforward_decel_gain_permille
            .store(0, Relaxed);

        for _ in 0..4 {
            rig.tick().await.unwrap();
        }

        assert!(
            !rig.log
                .iter()
                .any(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr()),
            "{:?}",
            rig.log
        );
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn decel_gain_alone_reserves() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tmc_state
            .feedforward
            .accel_feedforward_accel_gain_permille
            .store(0, Relaxed);
        rig.stepper_state.interval_add.store(90, Relaxed);

        rig.tick().await.unwrap();

        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert!(rig.log.contains(&(
            PID_TORQUE_FLUX_LIMITS.addr(),
            ReservationRig::reserved_for(1_000)
        )));
        assert!(rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn tiny_limit_has_no_headroom_and_no_error() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1);

        for _ in 0..3 {
            assert_eq!(rig.tick().await, Ok(()));
        }

        assert!(!rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert_limit_plus_offset_within(&rig.log, 1);
    });
}

#[test]
fn downward_current_change_from_a_full_reservation_stays_within_bounds() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tick().await.unwrap();
        assert!(rig.log.contains(&(
            PID_TORQUE_FLUX_LIMITS.addr(),
            ReservationRig::reserved_for(1_000)
        )));
        assert!(
            rig.log
                .iter()
                .any(|write| write.0 == PID_TORQUE_FLUX_OFFSET.addr()
                    && decode_signed_upper_half(write.1).unsigned_abs() == 500),
            "{:?}",
            rig.log
        );
        let change_start = rig.log.len();

        rig.tmc_state
            .limits
            .store_pending_run_limit(current_limit(600));
        rig.tick().await.unwrap();

        let change = limit_offset_writes(&rig.log[change_start..]);
        assert_eq!(
            change,
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), 600)
            ]
        );
        assert_eq!(rig.committed(), 600);
        let commit_at = position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), 600));

        rig.tick().await.unwrap();

        let reserved = ReservationRig::reserved_for(600);
        assert_eq!(reserved, 300);
        assert_eq!(
            rig.log.last().map(|write| write.0),
            Some(PID_TORQUE_FLUX_OFFSET.addr())
        );
        assert!(position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), reserved)) > commit_at);
        assert_eq!(
            rig.log
                .last()
                .map(|write| decode_signed_upper_half(write.1).unsigned_abs()),
            Some(300)
        );
        rig.assert_observed_invariant();
    });
}

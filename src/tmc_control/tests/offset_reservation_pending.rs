use super::*;

fn configure_homing(rig: &mut ReservationRig) {
    let tmc_state = rig.tmc_state;
    tmc_state
        .host_config
        .store_outer_gains(crate::pid::test_outer_gains(123, 0, 1152, 0), Relaxed);
    tmc_state.homing.homing_current_ma.store(700, Relaxed);
    tmc_state.homing.stall_ceiling_units.store(100, Relaxed);
    tmc_state.homing.stall_margin_units.store(99, Relaxed);
    tmc_state.homing.stall_persistence.store(2, Relaxed);
    tmc_state
        .motion_scale
        .configure(
            &crate::state::stepper::StepperChannelState::new(),
            1_000,
            3_200,
        )
        .unwrap();
    rig.runtime.seed().calibrated(true).apply();
}

#[test]
fn homing_snapshot_releases_before_the_clamp() {
    pollster::block_on(async {
        let run_limit = homing_limit_for(2300).register_value();
        let clamp = homing_limit_for(700).register_value();
        let mut rig = ReservationRig::eligible(run_limit);
        configure_homing(&mut rig);
        rig.tick().await.unwrap();
        assert!(rig.runtime.offset_headroom_engaged());
        let held_len = rig.log.len();

        let result = rig.maintenance_unit(RuntimeMockSpi::default(), 1).await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            limit_offset_writes(&rig.log[held_len..]),
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), run_limit),
                (PID_TORQUE_FLUX_LIMITS.addr(), clamp),
            ]
        );
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert_limit_plus_offset_within(&rig.log, run_limit);
    });
}

#[test]
fn homing_clamp_entry_waits_for_a_pending_release() {
    pollster::block_on(async {
        let run_limit = homing_limit_for(2300).register_value();
        let clamp = homing_limit_for(700).register_value();
        let mut rig = ReservationRig::eligible(run_limit);
        configure_homing(&mut rig);
        rig.tick().await.unwrap();
        let held_len = rig.log.len();

        let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr());
        let blocked = rig.maintenance_unit(failing, 1).await;

        assert_eq!(blocked, HomingMaintenanceResult::RetryCurrentState);
        assert!(
            limit_offset_writes(&rig.log[held_len..]).is_empty(),
            "{:?}",
            rig.log
        );
        assert!(!rig.tmc_state.homing.homing_clamp_active.load(Relaxed));

        let result = rig.maintenance_unit(RuntimeMockSpi::default(), 1).await;

        assert_eq!(result, HomingMaintenanceResult::ReadyToAdvance);
        assert_eq!(
            limit_offset_writes(&rig.log[held_len..]),
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), run_limit),
                (PID_TORQUE_FLUX_LIMITS.addr(), clamp),
            ]
        );
        assert_limit_plus_offset_within(&rig.log, run_limit);
    });
}

#[test]
fn no_engagement_while_homing_clamp_is_active() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tmc_state
            .homing
            .homing_clamp_active
            .store(true, Relaxed);

        for _ in 0..3 {
            rig.tick().await.unwrap();
        }

        assert!(
            !rig.log
                .iter()
                .any(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr()),
            "{:?}",
            rig.log
        );
        assert!(!rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));

        rig.tmc_state
            .homing
            .homing_clamp_active
            .store(false, Relaxed);
        rig.tick().await.unwrap();

        assert!(rig.runtime.offset_headroom_engaged());
        assert!(rig.log.iter().any(is_nonzero_offset), "{:?}", rig.log);
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn no_engagement_while_a_commissioning_engine_or_restore_is_pending() {
    type Setup = fn(&mut ReservationRig);
    let setups: [(&str, Setup); 2] = [
        ("commissioning engine", |rig| {
            rig.runtime
                .set_commission_engine(in_flight_commission_engine());
        }),
        ("restore pending", |rig| {
            let config = rig.config;
            rig.runtime.begin_commissioning_terminal(
                crate::commissioning::schedule::CommissionTerminal::CalibrateDone(
                    zero_cal_result(),
                ),
                &config,
            );
        }),
    ];
    for (name, setup) in setups {
        pollster::block_on(async {
            let mut rig = ReservationRig::eligible(1_000);
            setup(&mut rig);

            for _ in 0..3 {
                rig.tick().await.unwrap();
            }

            assert!(
                !rig.log
                    .iter()
                    .any(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr()),
                "{name}: {:?}",
                rig.log
            );
            assert!(
                !rig.log.iter().any(is_nonzero_offset),
                "{name}: {:?}",
                rig.log
            );
            assert!(!rig.runtime.offset_headroom_engaged(), "{name}");
            assert_limit_plus_offset_within(&rig.log, 1_000);
        });
    }
}

#[test]
fn set_current_arriving_during_a_transition_write_is_neither_lost_nor_unsafe() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        let tmc_state = rig.tmc_state;

        let engage_race = RuntimeMockSpi::default().race_pending_config_on_write(
            PID_TORQUE_FLUX_LIMITS.addr(),
            move || {
                tmc_state.limits.store_pending_run_limit(current_limit(600));
            },
        );
        rig.tick_on(engage_race, false, false).await.unwrap();
        assert_eq!(rig.committed(), 1_000);
        rig.tick().await.unwrap();
        assert_eq!(rig.committed(), 600);
        let first_write = position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), 600));
        rig.tick().await.unwrap();
        assert!(rig.runtime.offset_headroom_engaged());

        rig.tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);
        let release_race = RuntimeMockSpi::default().race_pending_config_on_write(
            PID_TORQUE_FLUX_LIMITS.addr(),
            move || {
                tmc_state.limits.store_pending_run_limit(current_limit(800));
            },
        );
        let _ = rig.tick_on(release_race, false, false).await;
        for _ in 0..2 {
            rig.tick().await.unwrap();
        }

        assert_eq!(rig.committed(), 800);
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert_eq!(rig.tmc_state.limits.peek_pending_run_limit(), None);
        let second_write = position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), 800));
        for write in [first_write, second_write] {
            let last_offset = rig.log[..write]
                .iter()
                .rev()
                .find(|(addr, _)| *addr == PID_TORQUE_FLUX_OFFSET.addr())
                .map(|write| write.1);
            assert_eq!(last_offset, Some(0), "{:?}", rig.log);
        }
        assert_eq!(
            rig.log.last(),
            Some(&(PID_TORQUE_FLUX_LIMITS.addr(), 800)),
            "{:?}",
            rig.log
        );
        rig.assert_observed_invariant();
    });
}

#[test]
fn reservation_obligation_keeps_maintenance_alive() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tick().await.unwrap();
        rig.runtime.seed().motor_enabled(false).apply();
        let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
        let _ = rig.tick_on(failing, false, false).await;

        assert!(!rig.runtime.maintenance_obligations_clear());
        assert!(rig.runtime.feedforward_restoration_pending());

        rig.tick().await.unwrap();

        assert!(rig.runtime.maintenance_obligations_clear());
        assert!(!rig.runtime.feedforward_restoration_pending());
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

#[test]
fn requested_release_completes_from_a_held_reservation() {
    pollster::block_on(async {
        let mut rig = ReservationRig::eligible(1_000);
        rig.tick().await.unwrap();
        let held_len = rig.log.len();

        let tmc_state = rig.tmc_state;
        rig.runtime.request_offset_headroom_release(tmc_state);
        assert!(rig.runtime.offset_headroom_engaged());
        rig.tick().await.unwrap();

        assert_eq!(
            limit_offset_writes(&rig.log[held_len..]),
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), 1_000)
            ]
        );
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        assert_eq!(
            rig.phase(),
            crate::tmc_control::state::OffsetHeadroomPhase::Released
        );
        assert_limit_plus_offset_within(&rig.log, 1_000);
    });
}

fn held_rig(limit_raw: u32) -> ReservationRig {
    let mut rig = ReservationRig::eligible(limit_raw);
    pollster::block_on(rig.tick()).unwrap();
    assert_eq!(
        rig.phase(),
        crate::tmc_control::state::OffsetHeadroomPhase::Held
    );
    rig
}

#[test]
fn downward_pending_limit_is_committed_only_once_the_chip_holds_it() {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);
        rig.tmc_state
            .limits
            .store_pending_run_limit(current_limit(300));

        let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
        assert_eq!(rig.tick_on(failing, false, false).await, Err(()));

        assert_eq!(rig.committed(), 1_000);
        assert!(rig.tmc_state.limits.has_pending_run_limit());

        rig.tick().await.unwrap();

        assert_eq!(rig.committed(), 300);
        assert_eq!(applied_pair(&rig.log, 1_000), (300, 0));
        assert!(!rig.tmc_state.limits.has_pending_run_limit());
        rig.assert_observed_invariant();
    });
}

#[test]
fn upward_pending_limit_is_committed_before_it_is_written() {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);
        let held_len = rig.log.len();
        rig.tmc_state
            .limits
            .store_pending_run_limit(current_limit(1_200));

        rig.tick().await.unwrap();

        assert_eq!(
            limit_offset_writes(&rig.log[held_len..]),
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), 1_200)
            ]
        );
        let write = position_of(&rig.log, (PID_TORQUE_FLUX_LIMITS.addr(), 1_200));
        assert_eq!(rig.committed_at_write.borrow()[write], 1_200);
        assert_eq!(rig.committed(), 1_200);
        rig.assert_observed_invariant();
    });
}

#[test]
fn pending_limit_arriving_during_the_release_write_waits_for_the_next_tick() {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);
        let tmc_state = rig.tmc_state;
        rig.tmc_state
            .feedforward
            .accel_feedforward
            .store(false, Relaxed);
        let race = RuntimeMockSpi::default().race_pending_config_on_write(
            PID_TORQUE_FLUX_LIMITS.addr(),
            move || {
                tmc_state.limits.store_pending_run_limit(current_limit(300));
            },
        );

        rig.tick_on(race, false, false).await.unwrap();

        assert_eq!(rig.committed(), 1_000);
        assert_eq!(
            rig.phase(),
            crate::tmc_control::state::OffsetHeadroomPhase::Releasing
        );
        assert!(rig.tmc_state.limits.offset_headroom_reserved(Relaxed));

        rig.tick().await.unwrap();

        assert_eq!(rig.committed(), 300);
        assert_eq!(applied_pair(&rig.log, 1_000), (300, 0));
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        rig.assert_observed_invariant();
    });
}

#[test]
fn failed_pending_limit_write_keeps_the_request() {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);
        rig.tmc_state
            .limits
            .store_pending_run_limit(current_limit(1_200));

        let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
        assert_eq!(rig.tick_on(failing, false, false).await, Err(()));

        assert!(rig.tmc_state.limits.has_pending_run_limit());

        rig.tick().await.unwrap();

        assert_eq!(rig.committed(), 1_200);
        assert_eq!(applied_pair(&rig.log, 1_000), (1_200, 0));
        assert!(!rig.tmc_state.limits.has_pending_run_limit());
        rig.assert_observed_invariant();
    });
}

impl ReservationRig {
    async fn drain_set_current(
        &mut self,
        run_ma: u32,
    ) -> Result<(), crate::commissioning::pending_config::PendingConfigItem> {
        self.tmc_state
            .host_config
            .run_current_ma_cfg
            .store(run_ma, Relaxed);
        self.tmc_state
            .host_config
            .config_apply_pending
            .fetch_or(crate::state::tmc::PENDING_CURRENT, Relaxed);
        let mut stored_inner_gains = None;
        let mut tmc = Tmc4671Spi::new(self.observed(RuntimeMockSpi::default()));
        let result = crate::tmc_control::pending_config::drain_pending_config(
            &mut tmc,
            self.tmc_state,
            self.config.tmc,
            crate::commissioning::pending_config::PendingConfigSink {
                stored_inner_gains: &mut stored_inner_gains,
            },
        )
        .await;
        self.record(tmc.into_inner());
        result
    }

    fn run_limit_for(&self, run_ma: u32) -> u32 {
        crate::commissioning::current_limit::current_limit_from_run_ma(
            run_ma,
            self.config.tmc.current_scale_ma_per_lsb,
        )
        .expect("current must be representable")
        .register_value()
    }
}

fn drained_set_current_while_held_converges(run_ma: u32) {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);
        let requested = rig.run_limit_for(run_ma);
        let drain_start = rig.log.len();

        assert_eq!(rig.drain_set_current(run_ma).await, Ok(()));

        assert!(limit_offset_writes(&rig.log[drain_start..]).is_empty());
        assert_eq!(rig.committed(), 1_000);
        assert_eq!(
            rig.tmc_state.host_config.config_apply_pending.load(Relaxed)
                & crate::state::tmc::PENDING_CURRENT,
            0
        );
        assert_eq!(
            rig.tmc_state
                .limits
                .peek_pending_run_limit()
                .map(foci_tmc4671::current_limit::PidTorqueFluxLimit::register_value),
            Some(requested)
        );
        let release_start = rig.log.len();

        rig.tick().await.unwrap();

        assert_eq!(
            limit_offset_writes(&rig.log[release_start..]),
            std::vec![
                (PID_TORQUE_FLUX_OFFSET.addr(), 0),
                (PID_TORQUE_FLUX_LIMITS.addr(), requested)
            ]
        );
        let write = release_start
            + rig.log[release_start..]
                .iter()
                .position(|entry| *entry == (PID_TORQUE_FLUX_LIMITS.addr(), requested))
                .expect("the release writes the requested limit");
        let committed_at_write = rig.committed_at_write.borrow()[write];
        if requested < 1_000 {
            assert_eq!(committed_at_write, 1_000);
        } else {
            assert_eq!(committed_at_write, requested);
        }
        assert_eq!(rig.committed(), requested);
        assert!(!rig.tmc_state.limits.has_pending_run_limit());
        assert!(!rig.tmc_state.limits.offset_headroom_reserved(Relaxed));
        rig.assert_observed_invariant();
    });
}

#[test]
fn firmware_defers_a_lower_set_current_drained_while_held() {
    drained_set_current_while_held_converges(400);
}

#[test]
fn firmware_defers_a_higher_set_current_drained_while_held() {
    drained_set_current_while_held_converges(1_000);
}

#[test]
fn set_current_while_held_keeps_the_committed_limit_until_the_release_commits_it() {
    pollster::block_on(async {
        let mut rig = held_rig(1_000);

        assert_eq!(rig.drain_set_current(400).await, Ok(()));
        assert_eq!(rig.committed(), 1_000);
        for _ in 0..3 {
            let failing = RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr());
            let _ = rig.tick_on(failing, false, false).await;
            assert_eq!(rig.committed(), 1_000);
        }

        rig.tick().await.unwrap();

        assert_eq!(rig.committed(), rig.run_limit_for(400));
        rig.assert_observed_invariant();
    });
}

#[test]
fn release_with_an_unknown_offset_writes_only_the_offset_zero() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        tmc_state
            .limits
            .store_current_limit(current_limit(1_000), Relaxed);
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());

        assert_eq!(
            runtime.release_offset_headroom(&mut tmc, &tmc_state).await,
            Ok(())
        );
        assert_eq!(
            runtime.release_offset_headroom(&mut tmc, &tmc_state).await,
            Ok(())
        );

        assert_eq!(
            tmc.into_inner().writes,
            std::vec![(PID_TORQUE_FLUX_OFFSET.addr(), 0)],
            "an unknown offset is cleared once and the limit is left to its owner"
        );
        assert!(!runtime.offset_headroom_engaged());
        assert!(!tmc_state.limits.offset_headroom_reserved(Relaxed));
    });
}

#[test]
fn failed_unknown_offset_clear_refuses_the_exclusive_activity() {
    pollster::block_on(async {
        let tmc_state = crate::state::tmc::TmcChannelState::new();
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        let mut tmc = Tmc4671Spi::new(
            RuntimeMockSpi::default().fail_writes_to(PID_TORQUE_FLUX_OFFSET.addr()),
        );

        let first = runtime.release_offset_headroom(&mut tmc, &tmc_state).await;
        let second = runtime.release_offset_headroom(&mut tmc, &tmc_state).await;

        assert_eq!((first, second), (Err(()), Err(())));
        let spi = tmc.into_inner();
        assert!(!spi.attempted_write_to(PID_TORQUE_FLUX_LIMITS));
        assert_eq!(
            spi.write_attempts,
            std::vec![(PID_TORQUE_FLUX_OFFSET.addr(), 0); 2],
            "the unknown offset stays unknown and is retried"
        );
    });
}

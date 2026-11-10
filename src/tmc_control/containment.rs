//! Containment decisions for commissioning wait boundaries and the host-liveness lease.

/// Breakdown of the host-liveness lease decision at one instant, for logging.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct LeaseSnapshot {
    /// Whether any of the first `N` channels is physically enabled.
    pub any_enabled: bool,
    /// Whether a valid `get_clock` has ever been received.
    pub has_received_valid_clock: bool,
    /// Timer value of the last host liveness proof.
    pub last_liveness_ticks: u32,
    /// Ticks elapsed from `last_liveness_ticks` to the sampled `now`.
    pub elapsed_ticks: u32,
    /// Whether the lease has expired.
    pub expired: bool,
}

impl LeaseSnapshot {
    /// Read the shared lease statics and decide whether the lease has expired at `now`.
    ///
    /// The lease is shared across all channels: it is armed whenever any of the first `N`
    /// channels is enabled, and does not disarm just because one channel disables while
    /// another remains enabled. It has expired when no valid `get_clock` has ever been received,
    /// or more than five seconds (`5 * clock_freq` ticks) have elapsed since the last one. `now`
    /// must be a freshly sampled timer value, never one captured once and reused across
    /// iterations.
    pub fn capture<const N: usize>(now: u32, clock_freq: u32) -> Self {
        use crate::state::lifecycle::{HAS_RECEIVED_VALID_CLOCK, LAST_HOST_LIVENESS_TICKS};
        use core::sync::atomic::Ordering::Relaxed;

        let any_enabled = (0..N).any(|channel| {
            crate::state::tmc::tmc_channel(channel as u8)
                .expect("validated TMC channel")
                .arming
                .enable_pin_asserted
                .load(Relaxed)
        });
        let has_received_valid_clock = HAS_RECEIVED_VALID_CLOCK.load(Relaxed);
        let last_liveness_ticks = LAST_HOST_LIVENESS_TICKS.load(Relaxed);
        let elapsed_ticks = crate::helpers::clock::elapsed_ticks(now, last_liveness_ticks);
        Self {
            any_enabled,
            has_received_valid_clock,
            last_liveness_ticks,
            elapsed_ticks,
            expired: any_enabled
                && (!has_received_valid_clock || elapsed_ticks > clock_freq.saturating_mul(5)),
        }
    }
}

/// Whether the host-liveness lease has expired at `now`; see [`LeaseSnapshot::capture`].
pub fn lease_expired<const N: usize>(now: u32, clock_freq: u32) -> bool {
    LeaseSnapshot::capture::<N>(now, clock_freq).expired
}

/// Whether channel `channel` holds state that must be driven to the safe state: the motor is
/// enabled or armed, or a commissioning run is active or in flight.
pub fn channel_needs_safe_state(channel: u8, driver: &super::ChannelDriver) -> bool {
    use core::sync::atomic::Ordering::Relaxed;

    let tmc = crate::state::tmc::tmc_channel(channel).expect("validated TMC channel");
    driver.runtime.is_motor_enabled()
        || driver.runtime.is_commission_active()
        || tmc.arming.motor_armed.load(Relaxed)
        || tmc.commissioning.commission_in_flight.load(Relaxed)
}

/// What the P1 loop should do with the clock-sync lease this iteration.
/// Checking the lease while shutdown is already active would re-enter
/// shutdown every tick and starve the safe-state application above this
/// check from ever completing, so this always resolves to `Proceed` in
/// that case regardless of `lease_expired`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LeaseCheckDisposition {
    /// The lease expired outside shutdown: enter the clock-sync shutdown.
    EnterClockSyncShutdown,
    /// Take no lease action this iteration.
    Proceed,
}

/// Classify the lease state for one P1 loop iteration.
pub const fn classify_lease_check(
    shutdown_active: bool,
    lease_expired: bool,
) -> LeaseCheckDisposition {
    if !shutdown_active && lease_expired {
        LeaseCheckDisposition::EnterClockSyncShutdown
    } else {
        LeaseCheckDisposition::Proceed
    }
}

/// Board signal that interrupts an absolute commissioning wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommissionWaitExit {
    /// Enter the existing shutdown safe-state path.
    Shutdown,
    /// Return to the queue-flush path.
    QueueFlush,
    /// Enter GPIO-first emergency-disable handling.
    EmergencyDisable,
    /// The host-liveness lease has expired; enter the shutdown safe-state
    /// path exactly like `Shutdown` above.
    ClockSyncExpired,
    /// An operator-requested cancel reached this checkpoint. Distinct from
    /// `Shutdown`: the MCU stays running and the run reports a graceful
    /// `Cancelled` terminal instead of requiring `FIRMWARE_RESTART`.
    Cancelled,
}

/// Classify board-owned signals checked between commissioning wait slices.
pub const fn classify_commission_wait_exit(
    shutdown: bool,
    queue_flush: bool,
    emergency_disable: bool,
    critical_status: bool,
    clock_sync_expired: bool,
    cancel_requested: bool,
) -> Option<CommissionWaitExit> {
    if emergency_disable || critical_status {
        Some(CommissionWaitExit::EmergencyDisable)
    } else if cancel_requested {
        Some(CommissionWaitExit::Cancelled)
    } else if shutdown {
        Some(CommissionWaitExit::Shutdown)
    } else if queue_flush {
        Some(CommissionWaitExit::QueueFlush)
    } else if clock_sync_expired {
        Some(CommissionWaitExit::ClockSyncExpired)
    } else {
        None
    }
}

/// Ownership route for a disable request received during a commissioning wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommissionWaitCancelRoute {
    /// Reject an out-of-range request before mutating either channel.
    Invalid,
    /// Cancel the channel whose absolute wait is currently being serviced.
    Current,
    /// Disable the requested channel and preserve the current absolute wait.
    Other,
}

/// Validate and classify ownership for a queued disable request.
pub const fn classify_commission_wait_cancel(
    waited_channel: u8,
    request_channel: u8,
    channel_count: u8,
) -> CommissionWaitCancelRoute {
    if request_channel >= channel_count {
        CommissionWaitCancelRoute::Invalid
    } else if request_channel == waited_channel {
        CommissionWaitCancelRoute::Current
    } else {
        CommissionWaitCancelRoute::Other
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::SHARED_STATE_MUTEX;
    use crate::state::lifecycle::{HAS_RECEIVED_VALID_CLOCK, LAST_HOST_LIVENESS_TICKS};
    use crate::state::tmc::{TmcChannelState, tmc_channel};
    use core::sync::atomic::Ordering::Relaxed;

    const TEST_CLOCK_FREQ: u32 = 260_000_000;
    const TEST_TIMEOUT_TICKS: u32 = 5 * TEST_CLOCK_FREQ;

    fn channel(index: u8) -> &'static TmcChannelState {
        tmc_channel(index).expect("test channel exists")
    }

    /// Takes the shared-statics lock for the test and clears the liveness atomics and
    /// every channel's `enable_pin_asserted`.
    fn reset_lease_state() -> tokio::sync::MutexGuard<'static, ()> {
        let guard = SHARED_STATE_MUTEX.blocking_lock();
        HAS_RECEIVED_VALID_CLOCK.store(false, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(0, Relaxed);
        for index in 0..2 {
            channel(index)
                .arming
                .enable_pin_asserted
                .store(false, Relaxed);
        }
        guard
    }

    #[test]
    fn lease_is_armed_by_any_channel() {
        let _guard = reset_lease_state();
        channel(1).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(100, Relaxed);
        assert!(lease_expired::<2>(
            100 + TEST_TIMEOUT_TICKS + 1,
            TEST_CLOCK_FREQ
        ));

        channel(1).arming.enable_pin_asserted.store(false, Relaxed);
        assert!(!lease_expired::<2>(
            100 + TEST_TIMEOUT_TICKS + 1,
            TEST_CLOCK_FREQ
        ));
    }

    #[test]
    fn lease_not_armed_when_no_clock_ever_received_and_no_channel_enabled() {
        let _guard = reset_lease_state();
        assert!(!lease_expired::<2>(0, TEST_CLOCK_FREQ));
    }

    #[test]
    fn lease_expired_false_when_no_channel_enabled() {
        let _guard = reset_lease_state();
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        assert!(!lease_expired::<2>(TEST_TIMEOUT_TICKS + 1, TEST_CLOCK_FREQ));
    }

    #[test]
    fn lease_expired_true_when_only_channel_1_enabled_and_stale() {
        let _guard = reset_lease_state();
        channel(1).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(100, Relaxed);
        assert!(lease_expired::<2>(
            100 + TEST_TIMEOUT_TICKS + 1,
            TEST_CLOCK_FREQ
        ));
    }

    #[test]
    fn lease_expired_false_when_only_channel_0_enabled_and_recent() {
        let _guard = reset_lease_state();
        channel(0).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(100, Relaxed);
        assert!(!lease_expired::<2>(
            100 + TEST_TIMEOUT_TICKS - 1,
            TEST_CLOCK_FREQ
        ));
    }

    #[test]
    fn lease_expired_true_when_enabled_and_no_clock_ever_received() {
        let _guard = reset_lease_state();
        channel(0).arming.enable_pin_asserted.store(true, Relaxed);
        assert!(lease_expired::<2>(0, TEST_CLOCK_FREQ));
    }

    #[test]
    fn lease_expired_false_when_last_liveness_races_ahead_of_now() {
        let _guard = reset_lease_state();
        channel(0).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(1_000, Relaxed);
        assert!(!lease_expired::<2>(999, TEST_CLOCK_FREQ));
    }

    #[test]
    fn lease_expired_stays_armed_when_one_of_two_channels_disarms() {
        let _guard = reset_lease_state();
        channel(0).arming.enable_pin_asserted.store(true, Relaxed);
        channel(1).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(100, Relaxed);
        channel(1).arming.enable_pin_asserted.store(false, Relaxed);
        assert!(lease_expired::<2>(
            100 + TEST_TIMEOUT_TICKS + 1,
            TEST_CLOCK_FREQ
        ));
    }

    #[test]
    fn lease_expired_transitions_true_across_an_advancing_sequence() {
        let _guard = reset_lease_state();
        channel(0).arming.enable_pin_asserted.store(true, Relaxed);
        HAS_RECEIVED_VALID_CLOCK.store(true, Relaxed);
        LAST_HOST_LIVENESS_TICKS.store(0, Relaxed);

        let slice_ticks = 1_000 * (TEST_CLOCK_FREQ / 1_000_000);
        let mut now = 0u32;
        let mut saw_expired = false;
        for _ in 0..(TEST_TIMEOUT_TICKS / slice_ticks + 2) {
            if lease_expired::<2>(now, TEST_CLOCK_FREQ) {
                saw_expired = true;
                break;
            }
            now = now.wrapping_add(slice_ticks);
        }
        assert!(
            saw_expired,
            "lease_expired never fired across an advancing sequence"
        );
    }

    #[test]
    fn classify_lease_check_enters_shutdown_when_not_active_and_expired() {
        assert_eq!(
            classify_lease_check(false, true),
            LeaseCheckDisposition::EnterClockSyncShutdown
        );
    }

    #[test]
    fn classify_lease_check_proceeds_when_not_active_and_not_expired() {
        assert_eq!(
            classify_lease_check(false, false),
            LeaseCheckDisposition::Proceed
        );
    }

    #[test]
    fn classify_lease_check_proceeds_when_active_and_expired() {
        assert_eq!(
            classify_lease_check(true, true),
            LeaseCheckDisposition::Proceed
        );
    }

    #[test]
    fn classify_lease_check_proceeds_when_active_and_not_expired() {
        assert_eq!(
            classify_lease_check(true, false),
            LeaseCheckDisposition::Proceed
        );
    }

    #[test]
    fn classify_commission_wait_exit_reports_clock_sync_expired() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, false, true, false),
            Some(CommissionWaitExit::ClockSyncExpired)
        );
    }

    #[test]
    fn classify_commission_wait_exit_emergency_disable_takes_priority_over_clock_sync() {
        assert_eq!(
            classify_commission_wait_exit(false, false, true, false, true, false),
            Some(CommissionWaitExit::EmergencyDisable)
        );
    }

    #[test]
    fn classify_commission_wait_exit_critical_status_takes_priority_over_clock_sync() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, true, true, false),
            Some(CommissionWaitExit::EmergencyDisable)
        );
    }

    #[test]
    fn classify_commission_wait_exit_shutdown_takes_priority_over_clock_sync() {
        assert_eq!(
            classify_commission_wait_exit(true, false, false, false, true, false),
            Some(CommissionWaitExit::Shutdown)
        );
    }

    #[test]
    fn classify_commission_wait_exit_none_when_nothing_set() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, false, false, false),
            None
        );
    }

    #[test]
    fn classify_commission_wait_exit_cancel_requested_returns_cancelled() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, false, false, true),
            Some(CommissionWaitExit::Cancelled)
        );
    }

    #[test]
    fn classify_commission_wait_exit_emergency_disable_takes_priority_over_cancel_requested() {
        assert_eq!(
            classify_commission_wait_exit(false, false, true, false, false, true),
            Some(CommissionWaitExit::EmergencyDisable)
        );
    }

    #[test]
    fn classify_commission_wait_exit_critical_status_takes_priority_over_cancel_requested() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, true, false, true),
            Some(CommissionWaitExit::EmergencyDisable)
        );
    }

    #[test]
    fn classify_commission_wait_exit_cancel_requested_takes_priority_over_shutdown() {
        assert_eq!(
            classify_commission_wait_exit(true, false, false, false, false, true),
            Some(CommissionWaitExit::Cancelled)
        );
    }

    #[test]
    fn classify_commission_wait_exit_cancel_requested_takes_priority_over_queue_flush() {
        assert_eq!(
            classify_commission_wait_exit(false, true, false, false, false, true),
            Some(CommissionWaitExit::Cancelled)
        );
    }

    #[test]
    fn classify_commission_wait_exit_cancel_requested_takes_priority_over_clock_sync() {
        assert_eq!(
            classify_commission_wait_exit(false, false, false, false, true, true),
            Some(CommissionWaitExit::Cancelled)
        );
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct CancelOwnershipModel {
        engine_active: [bool; 2],
        commission_in_flight: [bool; 2],
        driver_ready_count: [u8; 2],
        measurement_active: [bool; 2],
        max_tick_cycles: [u32; 2],
        deadline_us: [Option<u64>; 2],
        gpio_low: [bool; 2],
        disarmed: [bool; 2],
    }

    impl CancelOwnershipModel {
        const fn both_active() -> Self {
            Self {
                engine_active: [true, true],
                commission_in_flight: [true, true],
                driver_ready_count: [3, 7],
                measurement_active: [true, true],
                max_tick_cycles: [101, 202],
                deadline_us: [Some(11_000), Some(22_000)],
                gpio_low: [false, false],
                disarmed: [false, false],
            }
        }

        fn service_cancel(&mut self, waited_channel: u8, request_channel: u8) -> bool {
            match classify_commission_wait_cancel(waited_channel, request_channel, 2) {
                CommissionWaitCancelRoute::Invalid => false,
                CommissionWaitCancelRoute::Current | CommissionWaitCancelRoute::Other => {
                    let target = request_channel as usize;
                    self.engine_active[target] = false;
                    self.commission_in_flight[target] = false;
                    self.driver_ready_count[target] = 0;
                    self.measurement_active[target] = false;
                    self.max_tick_cycles[target] = 0;
                    self.deadline_us[target] = None;
                    self.gpio_low[target] = true;
                    self.disarmed[target] = true;
                    matches!(
                        classify_commission_wait_cancel(waited_channel, request_channel, 2),
                        CommissionWaitCancelRoute::Current
                    )
                }
            }
        }
    }

    #[test]
    fn wait_channel0_disable_channel1_preserves_channel0_ownership() {
        let mut model = CancelOwnershipModel::both_active();
        let channel0_before = (
            model.driver_ready_count[0],
            model.measurement_active[0],
            model.max_tick_cycles[0],
            model.deadline_us[0],
        );

        let discard_wait = model.service_cancel(0, 1);

        assert!(!discard_wait);
        assert!(model.engine_active[0]);
        assert!(model.commission_in_flight[0]);
        assert_eq!(
            (
                model.driver_ready_count[0],
                model.measurement_active[0],
                model.max_tick_cycles[0],
                model.deadline_us[0],
            ),
            channel0_before,
        );
        assert!(!model.engine_active[1]);
        assert!(!model.commission_in_flight[1]);
        assert!(model.gpio_low[1]);
        assert!(model.disarmed[1]);
        assert!(!model.gpio_low[0]);
        assert!(!model.disarmed[0]);
    }

    #[test]
    fn wait_channel1_disable_channel0_preserves_channel1_ownership() {
        let mut model = CancelOwnershipModel::both_active();
        let channel1_before = (
            model.driver_ready_count[1],
            model.measurement_active[1],
            model.max_tick_cycles[1],
            model.deadline_us[1],
        );

        let discard_wait = model.service_cancel(1, 0);

        assert!(!discard_wait);
        assert!(model.engine_active[1]);
        assert!(model.commission_in_flight[1]);
        assert_eq!(
            (
                model.driver_ready_count[1],
                model.measurement_active[1],
                model.max_tick_cycles[1],
                model.deadline_us[1],
            ),
            channel1_before,
        );
        assert!(!model.engine_active[0]);
        assert!(!model.commission_in_flight[0]);
        assert!(model.gpio_low[0]);
        assert!(model.disarmed[0]);
        assert!(!model.gpio_low[1]);
        assert!(!model.disarmed[1]);
    }

    #[test]
    fn both_active_cancellation_removes_only_request_channel_engine() {
        let mut model = CancelOwnershipModel::both_active();

        model.service_cancel(0, 1);

        assert_eq!(model.engine_active, [true, false]);
        assert_eq!(model.commission_in_flight, [true, false]);
        assert_eq!(model.driver_ready_count, [3, 0]);
        assert_eq!(model.measurement_active, [true, false]);
        assert_eq!(model.max_tick_cycles, [101, 0]);
        assert_eq!(model.deadline_us, [Some(11_000), None]);
    }

    #[test]
    fn same_channel_cancellation_discards_current_wait_action() {
        let mut model = CancelOwnershipModel::both_active();

        let discard_wait = model.service_cancel(1, 1);

        assert!(discard_wait);
        assert!(model.engine_active[0]);
        assert!(!model.engine_active[1]);
        assert_eq!(model.deadline_us, [Some(11_000), None]);
        assert_eq!(model.gpio_low, [false, true]);
        assert_eq!(model.disarmed, [false, true]);
    }

    #[test]
    fn invalid_cancel_channel_mutates_no_channel_state() {
        let mut model = CancelOwnershipModel::both_active();
        let before = model;

        let discard_wait = model.service_cancel(0, 2);

        assert!(!discard_wait);
        assert_eq!(model, before);
    }

    #[test]
    fn both_channel_fault_paths_enter_gpio_first_wait_exit() {
        let channel_cases = [(0, true, false), (1, false, true)];

        for (channel, interrupt_disable, critical_status) in channel_cases {
            let exit = classify_commission_wait_exit(
                false,
                false,
                interrupt_disable,
                critical_status,
                false,
                false,
            );

            assert_eq!(
                exit,
                Some(CommissionWaitExit::EmergencyDisable),
                "channel {channel} must use the GPIO-first exit",
            );
        }
    }

    #[test]
    fn post_yield_signals_exit_before_dispatch_on_both_channels() {
        let cases = [
            (0, true, false, false, false, false),
            (0, false, true, false, false, false),
            (0, false, false, true, false, true),
            (1, false, false, false, true, true),
        ];

        for (channel, shutdown, flush, disable, critical_status, gpio_first) in cases {
            let exit = classify_commission_wait_exit(
                shutdown,
                flush,
                disable,
                critical_status,
                false,
                false,
            );
            let dispatch = exit.is_none();
            let reply = dispatch;
            let trace = dispatch;
            let next_engine_poll = dispatch;

            assert!(exit.is_some(), "channel {channel} must exit after yield");
            assert_eq!(
                matches!(exit, Some(CommissionWaitExit::EmergencyDisable)),
                gpio_first,
            );
            assert!(!dispatch);
            assert!(!reply);
            assert!(!trace);
            assert!(!next_engine_poll);
        }
    }
}

//! Scheduler-unit phase of one loop iteration.

use core::sync::atomic::Ordering::{Relaxed, Release};

use super::{ChannelHandle, ControlBoard, ShutdownKind, TmcControlLoop, stepper_state, tmc_state};
use crate::state::trsync::{HOMING_REENTER_PENDING, HOMING_STATE, HOMING_TRIGGERED};
use crate::tmc::TmcRequest;
use crate::tmc_control::wake::{HomingPreparationProgress, HomingWakePolicy};
use crate::tmc_control::{
    AuditResult, ChannelMode, CommissionNext, HomingMaintenanceResult, MaintenanceGroup,
    TmcControlHomingRefs, TmcControlRuntime, Unit, UnitClass, UnitOutcome,
};
use crate::trace::commissioning::commission_trace_phase_samples_closed_loop_activation;

/// Time a commissioning unit may spend sampling closed-loop activation, in microseconds.
const ENGINE_TICK_BUDGET_US: u64 = 1_000;

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<'_, B, N> {
    /// Pick the next due scheduler unit, run it and apply its outcome.
    ///
    /// `levels` are the STATUS pin levels sampled at the start of the iteration.
    pub(super) async fn run_scheduler_unit(&mut self, levels: [bool; N]) {
        let now_us = self.board.now_us();
        self.apply_live_maintenance_arm(now_us);
        let homing_state = HOMING_STATE.load(Relaxed);
        let Some(unit) = self.scheduler.pick(now_us, homing_state) else {
            return;
        };
        let snapshot = self
            .scheduler
            .maintenance_group()
            .map_or(homing_state, MaintenanceGroup::homing_snapshot);
        let engine_tick_deadline_us = self.board.now_us() + ENGINE_TICK_BUDGET_US;
        let unit_start = self.board.cycle_count();
        let outcome = if unit.class == UnitClass::MaintenanceFinalize {
            self.finalize_maintenance_group(snapshot);
            None
        } else {
            self.drive_picked_unit(unit, now_us, snapshot, levels).await
        };
        let unit_cycles = self.board.cycle_count().wrapping_sub(unit_start);
        self.scheduler.record(self.board.now_us(), unit_cycles);
        if let Some(outcome) = outcome {
            self.apply_unit_outcome(unit.channel, outcome, engine_tick_deadline_us)
                .await;
        }
    }

    /// Drive `unit` on its channel. Returns `None` after entering the invalid-channel shutdown
    /// for a channel that has no device.
    async fn drive_picked_unit(
        &mut self,
        unit: Unit,
        now_us: u64,
        homing_snapshot: u8,
        levels: [bool; N],
    ) -> Option<UnitOutcome> {
        let ch = unit.channel;
        let idx = usize::from(ch);
        let ctx = self
            .board
            .drive_ctx(now_us, homing_snapshot, levels[idx], &self.config);
        let Some(mut handle) = self.board.channel(ch) else {
            self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch));
            return None;
        };
        let outcome = handle.drive_unit(&mut self.drivers[idx], unit, ctx).await;
        drop(handle);
        tmc_state(ch)
            .control_state
            .stamp(self.board.trace_now_ticks());
        Some(outcome)
    }

    /// Close a maintenance group: advance the shared homing state and release the homing latch
    /// when the group's result calls for it.
    fn finalize_maintenance_group(&mut self, snapshot: u8) {
        let progress = if self.group_all_ready {
            HomingPreparationProgress::Advanced
        } else if self.group_retry {
            HomingPreparationProgress::Retry
        } else {
            HomingPreparationProgress::Deferred
        };
        TmcControlRuntime::advance_homing_state_after_channels_ref(
            &TmcControlHomingRefs::new(&HOMING_STATE, &HOMING_TRIGGERED, &HOMING_REENTER_PENDING),
            snapshot,
            self.group_all_ready,
        );
        if snapshot == 1 && HomingWakePolicy::<TmcRequest>::should_clear_latch(progress) {
            self.homing_start_pending.store(false, Release);
        }
        self.group_all_ready = true;
        self.group_retry = false;
    }

    /// Record one channel's homing maintenance result in the open group.
    ///
    /// A fail-closed result also releases the clamp and stall latch, signals the emergency
    /// disable and releases the homing latch at once.
    fn record_homing_result(&mut self, ch: u8, homing: HomingMaintenanceResult) {
        match homing {
            HomingMaintenanceResult::ReadyToAdvance => {}
            HomingMaintenanceResult::RetryCurrentState => {
                self.group_all_ready = false;
                self.group_retry = true;
            }
            HomingMaintenanceResult::Deferred => {
                self.group_all_ready = false;
            }
            HomingMaintenanceResult::FailClosed => {
                self.group_all_ready = false;
                self.group_retry = true;
                tmc_state(ch)
                    .homing
                    .homing_clamp_active
                    .store(false, Relaxed);
                tmc_state(ch).homing.stall_latched.store(false, Relaxed);
                self.drivers[usize::from(ch)].runtime.clear_homing_runtime();
                self.signals.disable_signal.signal(());
                if HomingWakePolicy::<TmcRequest>::should_clear_latch(
                    HomingPreparationProgress::FailClosed,
                ) {
                    self.homing_start_pending.store(false, Release);
                }
            }
        }
    }

    /// Apply what a driven unit on channel `ch` produced.
    async fn apply_unit_outcome(
        &mut self,
        ch: u8,
        outcome: UnitOutcome,
        engine_tick_deadline_us: u64,
    ) {
        let idx = usize::from(ch);
        match outcome {
            UnitOutcome::Idle => {}
            UnitOutcome::Reschedule { fast_period_us } => {
                let now_us = self.board.now_us();
                self.scheduler.set_fast_period(ch, fast_period_us, now_us);
            }
            UnitOutcome::Ready => {
                self.board.enable_status_interrupt(ch);
                let now_us = self.board.now_us();
                self.scheduler.set_mode(ch, ChannelMode::Ready, now_us);
            }
            UnitOutcome::Parked(reason) => {
                let now_us = self.board.now_us();
                self.scheduler.set_mode(ch, ChannelMode::Parked, now_us);
                let kind = self.board.park_shutdown(ch, reason);
                self.board.enter_shutdown(kind);
            }
            UnitOutcome::Shutdown(reason) => {
                self.board.enter_shutdown(ShutdownKind::Request(reason));
            }
            UnitOutcome::Maintenance { homing } => {
                self.record_homing_result(ch, homing);
                self.board
                    .trace_after_maintenance(ch, &mut self.drivers[idx])
                    .await;
            }
            UnitOutcome::Audit(result) => {
                match result {
                    AuditResult::Clean | AuditResult::Warning { .. } => {}
                    AuditResult::Critical { .. }
                    | AuditResult::PinMismatch { .. }
                    | AuditResult::ReadFailed => {
                        self.signals.fault_active.store(true, Relaxed);
                        self.signals.disable_signal.signal(());
                    }
                }
                if ch == 0 {
                    self.log_scheduler_stats();
                }
            }
            UnitOutcome::Commission { event, next } => {
                self.apply_commission_poll(ch, event, next, engine_tick_deadline_us)
                    .await;
            }
            UnitOutcome::CommissionTerminal { reply, actions } => {
                let driver = &mut self.drivers[idx];
                let mut state = driver
                    .runtime
                    .dispatch_state(tmc_state(ch), stepper_state(ch));
                self.board
                    .apply_stepper_post_action(ch, actions.stepper, &mut state);
                crate::diagnostic::mark_p1_reply_construction_start();
                self.board.emit_terminal_reply(ch, reply);
                crate::diagnostic::mark_p1_reply_construction_end();
                defmt::info!(
                    "channel {} commissioning terminal max tick cycles: {}",
                    ch,
                    self.scheduler.commission_stats(ch).max_unit_cycles
                );
                self.scheduler.set_commission_due(ch, None);
                let now_us = self.board.now_us();
                self.scheduler
                    .set_mode(ch, self.drivers[idx].mode(), now_us);
            }
        }
    }

    /// Apply a commissioning poll that did not reach its terminal.
    ///
    /// Emits the phase reply, samples closed-loop activation when the channel's trace phase asks
    /// for it, and schedules the next poll.
    async fn apply_commission_poll(
        &mut self,
        ch: u8,
        event: Option<crate::commissioning::schedule::CommissionEvent>,
        next: CommissionNext,
        engine_tick_deadline_us: u64,
    ) {
        use crate::commissioning::schedule::CommissionEvent;

        let idx = usize::from(ch);
        if let Some(CommissionEvent::PhaseChanged { oid, phase_id, .. }) = event {
            self.board.emit_phase_reply(oid, phase_id);
        }
        if let Some((engine_kind, phase_id)) = self.drivers[idx].commission_trace_phase
            && commission_trace_phase_samples_closed_loop_activation(engine_kind, phase_id)
        {
            let sampled = self
                .board
                .trace_commission_activation(ch, &mut self.drivers[idx], engine_tick_deadline_us)
                .await;
            if !sampled {
                self.board.enter_shutdown(ShutdownKind::InvalidChannel(ch));
                return;
            }
        }
        let now_us = self.board.now_us();
        match next {
            CommissionNext::PollNow => self.scheduler.set_commission_due(ch, Some(now_us)),
            CommissionNext::WaitUntil(deadline_us) => {
                self.scheduler.set_commission_due(ch, Some(deadline_us));
            }
            CommissionNext::Yield => {
                self.scheduler.note_commission_yield(ch);
                self.scheduler.set_commission_due(ch, Some(now_us));
            }
        }
        self.scheduler
            .set_mode(ch, self.drivers[idx].mode(), now_us);
    }

    /// Log the scheduler counters, per channel and for the shared maintenance and audit sources.
    fn log_scheduler_stats(&self) {
        for ch in 0..N as u8 {
            let fast = self.scheduler.fast_stats(ch);
            let commission = self.scheduler.commission_stats(ch);
            defmt::info!(
                "sched ch{} fast req={} svc={} miss={} late={}us cyc={} | \
                 commission req={} svc={} late={}us cyc={}",
                ch,
                fast.requested,
                fast.serviced,
                fast.missed,
                fast.max_lateness_us,
                fast.max_unit_cycles,
                commission.requested,
                commission.serviced,
                commission.max_lateness_us,
                commission.max_unit_cycles,
            );
        }
        let maintenance = self.scheduler.maintenance_stats();
        let audit = self.scheduler.audit_stats();
        let arm = self.scheduler.maintenance_arm_stats();
        defmt::info!(
            "sched maint svc={} miss={} late={}us | audit svc={} miss={} | \
             maint arm={:?} a2d={} d2a={}",
            maintenance.serviced,
            maintenance.missed,
            maintenance.max_lateness_us,
            audit.serviced,
            audit.missed,
            arm.state,
            arm.armed_to_disarmed,
            arm.disarmed_to_armed,
        );
    }
}

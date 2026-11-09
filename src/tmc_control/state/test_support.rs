//! Test-only seams for [`TmcControlRuntime`].
//!
//! This is a child module of `state` so it can reach the runtime's private fields.

use core::sync::atomic::Ordering::Relaxed;

use super::*;

#[bon::bon]
impl TmcControlRuntime {
    /// Overwrite runtime fields in place; any field left unset keeps its current value.
    ///
    /// Usable on a fresh runtime and mid-test, so one call replaces a run of single-field
    /// setters: `runtime.seed().calibrated(true).motor_enabled(true).apply()`.
    #[builder(finish_fn = apply)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn seed(
        &mut self,
        calibrated: Option<bool>,
        motor_enabled: Option<bool>,
        feedforward_was_active: Option<bool>,
        torque_flux_offset_was_active: Option<bool>,
        homing_state_1_retries: Option<u8>,
        homing_state_3_retries: Option<u8>,
        applied_velocity_offset: Option<u32>,
        applied_torque_flux_offset: Option<u32>,
        pid_error_clear_countdown_ms: Option<u8>,
        stored_gains: Option<InnerLoopGains>,
        trace_control_tick: Option<u32>,
        planner_velocity_scale: Option<u64>,
    ) {
        if let Some(value) = calibrated {
            self.calibrated = value;
        }
        if let Some(value) = motor_enabled {
            self.motor_enabled = value;
        }
        if let Some(value) = feedforward_was_active {
            self.feedforward_was_active = value;
        }
        if let Some(value) = torque_flux_offset_was_active {
            self.torque_flux_offset_was_active = value;
        }
        if let Some(value) = homing_state_1_retries {
            self.homing_state_1_retries = value;
        }
        if let Some(value) = homing_state_3_retries {
            self.homing_state_3_retries = value;
        }
        if let Some(value) = pid_error_clear_countdown_ms {
            self.pid_error_clear_countdown_ms = value;
        }
        if let Some(value) = applied_velocity_offset {
            self.applied_velocity_offset = Some(value);
        }
        if let Some(value) = applied_torque_flux_offset {
            self.applied_torque_flux_offset = Some(value);
        }
        if let Some(value) = stored_gains {
            self.stored_gains = Some(value);
        }
        if let Some(value) = trace_control_tick {
            self.trace.control_tick = value;
        }
        if let Some(numerator) = planner_velocity_scale {
            self.planner_velocity_scale = Some(
                crate::motion_scale::PlannerVelocityScale::from_reduced(numerator, 1),
            );
            self.planner_rpm_scale = Some(crate::motion_scale::PlannerRpmScale::from_reduced(
                numerator, 1,
            ));
        }
    }
}

impl TmcControlRuntime {
    pub(crate) fn restore_status_error_for_test(&self) -> Option<CommissionError> {
        self.restore_machine
            .as_ref()
            .map(TerminalRestoreMachine::status_error)
    }

    pub(crate) async fn drive_commissioning_terminal_for_test<B>(
        &mut self,
        result: CommissionTerminal,
        backend: &mut B,
        config: &TmcControlConfig,
    ) -> ScheduledCommissionTickAction
    where
        B: CommissioningBackend,
    {
        let tmc = crate::state::tmc::tmc_channel0();
        let stepper = crate::state::stepper::stepper_channel0();
        self.begin_commissioning_terminal(result, config);
        loop {
            if let Some(action) = self
                .poll_commissioning_terminal(backend, tmc, stepper)
                .await
            {
                return action;
            }
        }
    }

    pub(crate) const fn offset_headroom_phase_for_test(&self) -> OffsetHeadroomPhase {
        self.offset_headroom
    }

    pub(crate) fn hold_offset_headroom_for_test(
        &mut self,
        tmc_state: &TmcChannelState,
        offset: u32,
    ) {
        tmc_state.limits.set_offset_headroom_reserved(true, Relaxed);
        self.offset_headroom = OffsetHeadroomPhase::Held;
        self.torque_flux_offset_was_active = true;
        self.applied_torque_flux_offset = Some(offset);
    }

    pub(crate) const fn homing_retry_counts_for_test(&self) -> (u8, u8) {
        (self.homing_state_1_retries, self.homing_state_3_retries)
    }

    pub(crate) fn stall_detector_armed_for_test(&self) -> bool {
        self.stall_detector.is_some()
    }

    pub(crate) fn homing_state_1_retries_for_test(&self) -> u8 {
        self.homing_state_1_retries
    }

    pub(crate) fn arm_stall_detector_for_test(
        &mut self,
        ceiling: u32,
        margin: u32,
        persistence: u8,
    ) {
        self.stall_detector = Some(crate::tmc_control::stall_detector::StallDetector::new(
            ceiling,
            margin,
            persistence,
            4_000,
        ));
    }

    pub(crate) fn pid_error_clear_countdown_for_test(&self) -> u8 {
        self.pid_error_clear_countdown_ms
    }

    pub(crate) fn pending_calibrate_inner_gains_for_test(
        &self,
    ) -> Option<crate::pid::InnerLoopGains> {
        self.commission_engine
            .as_ref()
            .and_then(crate::commissioning::CommissioningEngine::calibrate_entry_inner_gains)
    }

    pub(crate) fn torque_flux_offset_was_active_for_test(&self) -> bool {
        self.torque_flux_offset_was_active
    }
}

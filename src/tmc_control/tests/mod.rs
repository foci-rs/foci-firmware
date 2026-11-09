use super::*;
use crate::commission_dispatch::test_support::in_flight_commission_engine;
use crate::commission_dispatch::test_support::{
    MockBackend, SpiOp, accepted_commission_result, current_limit,
};
use crate::commission_dispatch::{PostActions, ReplyPayload, StepperPostAction};
use crate::commissioning::CommissioningEngine;
use crate::config::TmcConfig;
use crate::pid::InnerLoopGains;
use crate::tmc::{TmcRequestKind, decode_signed_upper_half};
use crate::tmc_control::dispatch::{
    RegisterRequestError, SharedTmcDispatch, apply_shared_tmc_request,
};
use crate::tmc_control::helpers::{
    LiveGainWriteStatus, apply_live_inner_gains, apply_live_outer_gains, apply_motion_scale,
    refresh_velocity_scale_from_state,
};
use crate::tmc_control::request::live_gain_failure_outcome;
use crate::tmc_control::state::{
    HOMING_CLAMP_MAX_RETRIES, HomingClockWindow, homing_clamp_due, homing_clamp_lead_ticks,
};
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering::Relaxed;

use crate::tmc_control::test_spi::{
    RuntimeMockSpi, assert_limit_plus_offset_within, assert_limit_plus_offset_within_schedule,
};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use foci_tmc4671::registers::{
    ABN_DECODER_MODE, ABN_DECODER_PPR, CONFIG_BIQUAD_T_ENABLE, MODE_RAMP_MODE_MOTION,
    PID_ERROR_PID_FLUX_ERROR_SUM, PID_ERROR_PID_POSITION_ERROR_SUM, PID_ERROR_PID_TORQUE_ERROR_SUM,
    PID_ERROR_PID_VELOCITY_ERROR_SUM, PID_FLUX_P_FLUX_I, PID_POSITION_ACTUAL,
    PID_POSITION_P_POSITION_I, PID_POSITION_TARGET, PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET,
    PID_TORQUE_P_TORQUE_I, PID_VELOCITY_OFFSET, PID_VELOCITY_P_VELOCITY_I, PIDOUT_UQ_UD_LIMITS,
    STATUS_FLAGS, STEP_WIDTH,
};
use foci_tmc4671::spi::Tmc4671Spi;

fn assert_no_actions(actions: &BoardActions) {
    assert_eq!(actions.len(), 0, "expected no board actions");
}

fn assert_single_stop_now(actions: &BoardActions) {
    assert_eq!(actions.len(), 1, "expected one StopNow action");
    assert_stop_now_at(actions, 0);
}

fn assert_stop_now_at(actions: &BoardActions, index: usize) {
    match &actions[index] {
        BoardAction::Stepper(StepperAction::StopNow) => {}
        BoardAction::Stepper(_) => panic!("expected StopNow stepper action at index {index}"),
        BoardAction::Shutdown(_) => panic!("expected StopNow, got Shutdown at index {index}"),
        BoardAction::SignalEmergencyDisable => {
            panic!("expected StopNow, got SignalEmergencyDisable at index {index}")
        }
    }
}

mod feedforward_and_trace;
mod homing_prepare;
mod homing_restore;
mod homing_ticks;
mod lifecycle_and_faults;
mod offset_reservation_engage;
mod offset_reservation_pending;
mod runtime_gains;
mod safe_state_restore;
mod scheduled_commissioning;
mod shared_dispatch;
mod state_and_pid_settle;

const HOMING_CURRENT_SCALE_MA_PER_LSB: f32 = 1.155;

fn homing_runtime_config() -> TmcControlConfig {
    let mut config = commissioning_runtime_config();
    config.current_scale_ma_per_lsb = HOMING_CURRENT_SCALE_MA_PER_LSB;
    config
}

fn due_homing_window() -> HomingClockWindow {
    HomingClockWindow { now: 0, start: 0 }
}

fn homing_limit_for(run_ma: u32) -> foci_tmc4671::current_limit::PidTorqueFluxLimit {
    crate::tmc_control::current_limit::current_limit_from_run_ma(
        run_ma,
        HOMING_CURRENT_SCALE_MA_PER_LSB,
    )
    .expect("current must be representable")
}

fn homing_state(runtime: &mut TmcControlRuntime) -> crate::state::tmc::TmcChannelState {
    let tmc_state = crate::state::tmc::TmcChannelState::new();
    tmc_state
        .host_config
        .store_outer_gains(crate::pid::test_outer_gains(123, 0, 1152, 0), Relaxed);
    tmc_state.homing.homing_current_ma.store(700, Relaxed);
    tmc_state.homing.stall_ceiling_units.store(100, Relaxed);
    tmc_state.homing.stall_margin_units.store(99, Relaxed);
    tmc_state.homing.stall_persistence.store(2, Relaxed);
    tmc_state
        .limits
        .store_current_limit(homing_limit_for(2300), Relaxed);
    tmc_state
        .motion_scale
        .configure(
            &crate::state::stepper::StepperChannelState::new(),
            1_000,
            3_200,
        )
        .unwrap();
    runtime.set_motor_enabled_for_test(true);
    runtime.set_calibrated_for_test(true);
    tmc_state
}

async fn homing_tick(
    runtime: &mut TmcControlRuntime,
    tmc: &mut Tmc4671Spi<RuntimeMockSpi>,
    refs: TmcControlStateRefs<'_>,
    state: u8,
) -> HomingMaintenanceResult {
    runtime
        .apply_homing_channel_tick(
            tmc,
            refs,
            &homing_runtime_config(),
            state,
            due_homing_window(),
        )
        .await
}

async fn three_homing_state_1_attempts(
    runtime: &mut TmcControlRuntime,
    tmc: &mut Tmc4671Spi<RuntimeMockSpi>,
    refs: TmcControlStateRefs<'_>,
) -> [HomingMaintenanceResult; 3] {
    [
        homing_tick(runtime, tmc, refs, 1).await,
        homing_tick(runtime, tmc, refs, 1).await,
        homing_tick(runtime, tmc, refs, 1).await,
    ]
}

const fn expected_exhausted_homing_state_1_budget() -> [HomingMaintenanceResult; 3] {
    [
        HomingMaintenanceResult::RetryCurrentState,
        HomingMaintenanceResult::RetryCurrentState,
        HomingMaintenanceResult::FailClosed,
    ]
}

fn commissioning_runtime_config() -> TmcControlConfig {
    let tmc = TmcConfig::default_for_test();
    TmcControlConfig::new(84_000_000, tmc.pwm_freq_hz(), 0.03125, tmc)
}

struct ReservationRig {
    runtime: TmcControlRuntime,
    tmc_state: &'static crate::state::tmc::TmcChannelState,
    stepper_state: &'static crate::state::stepper::StepperChannelState,
    config: TmcControlConfig,
    log: std::vec::Vec<(u8, u32)>,
    initial_limit: u32,
    committed_at_write: std::rc::Rc<std::cell::RefCell<std::vec::Vec<u32>>>,
}

impl ReservationRig {
    fn eligible(limit_raw: u32) -> Self {
        let tmc_state: &'static _ = std::boxed::Box::leak(std::boxed::Box::new(
            crate::state::tmc::TmcChannelState::new(),
        ));
        let stepper_state: &'static _ = std::boxed::Box::leak(std::boxed::Box::new(
            crate::state::stepper::StepperChannelState::new(),
        ));
        let mut runtime = TmcControlRuntime::new_for_channel(0);
        runtime.set_motor_enabled_for_test(true);
        runtime.set_planner_velocity_scale_for_test(84_000_000);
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
        stepper_state.interval_add.store(-90, Relaxed);
        Self {
            runtime,
            tmc_state,
            stepper_state,
            config: homing_runtime_config(),
            log: std::vec::Vec::new(),
            initial_limit: limit_raw,
            committed_at_write: std::rc::Rc::default(),
        }
    }

    fn observed(&self, spi: RuntimeMockSpi) -> RuntimeMockSpi {
        let committed_at_write = self.committed_at_write.clone();
        let tmc_state = self.tmc_state;
        spi.observe_writes(move |_, _| {
            committed_at_write.borrow_mut().push(
                tmc_state
                    .limits
                    .load_current_limit(Relaxed)
                    .register_value(),
            );
        })
    }

    fn record(&mut self, spi: RuntimeMockSpi) {
        self.log.extend(spi.writes);
        let (limit, offset) = applied_pair(&self.log, self.initial_limit);
        assert!(
            limit + offset <= self.committed(),
            "applied limit {limit} + |offset| {offset} exceeds committed limit {} between ticks: \
             {:?}",
            self.committed(),
            self.log
        );
    }

    fn assert_observed_invariant(&self) {
        let committed_at_write = self.committed_at_write.borrow();
        let mut previous = self.initial_limit;
        let schedule: std::vec::Vec<(usize, u32)> = committed_at_write
            .iter()
            .enumerate()
            .filter_map(|(index, &committed)| {
                let changed = committed != previous;
                previous = committed;
                changed.then_some((index, committed))
            })
            .collect();
        assert_limit_plus_offset_within_schedule(&self.log, self.initial_limit, &schedule);
    }

    fn refs(&self) -> TmcControlStateRefs<'static> {
        TmcControlStateRefs::new(self.tmc_state, self.stepper_state)
    }

    async fn tick_on(
        &mut self,
        spi: RuntimeMockSpi,
        homing_active: bool,
        reset: bool,
    ) -> Result<(), ()> {
        let mut tmc = Tmc4671Spi::new(self.observed(spi));
        let refs = self.refs();
        let result = self
            .runtime
            .apply_feedforward_tick(&mut tmc, refs, &self.config, homing_active, reset, true)
            .await;
        self.record(tmc.into_inner());
        result
    }

    async fn tick(&mut self) -> Result<(), ()> {
        self.tick_on(RuntimeMockSpi::default(), false, false).await
    }

    async fn maintenance_unit(
        &mut self,
        spi: RuntimeMockSpi,
        homing_snapshot: u8,
    ) -> HomingMaintenanceResult {
        let mut tmc = Tmc4671Spi::new(self.observed(spi));
        let refs = self.refs();
        let _ = self
            .runtime
            .apply_feedforward_tick(
                &mut tmc,
                refs,
                &self.config,
                homing_snapshot != 0,
                false,
                true,
            )
            .await;
        let result = self
            .runtime
            .apply_slow_channel_maintenance_tick(
                &mut tmc,
                refs,
                &self.config,
                homing_snapshot,
                due_homing_window(),
            )
            .await;
        self.record(tmc.into_inner());
        result
    }

    fn committed(&self) -> u32 {
        self.tmc_state
            .limits
            .load_current_limit(Relaxed)
            .register_value()
    }

    fn phase(&self) -> crate::tmc_control::state::OffsetHeadroomPhase {
        self.runtime.offset_headroom_phase_for_test()
    }

    fn reserved_for(limit_raw: u32) -> u32 {
        crate::tmc_control::current_limit::reserved_limit(current_limit(limit_raw)).register_value()
    }
}

fn applied_pair(log: &[(u8, u32)], initial_limit: u32) -> (u32, u32) {
    log.iter()
        .fold((initial_limit, 0), |(limit, offset), &(addr, value)| {
            if addr == PID_TORQUE_FLUX_LIMITS.addr() {
                (value & 0xffff, offset)
            } else if addr == PID_TORQUE_FLUX_OFFSET.addr() {
                (
                    limit,
                    u32::from(decode_signed_upper_half(value).unsigned_abs()),
                )
            } else {
                (limit, offset)
            }
        })
}

fn limit_offset_writes(log: &[(u8, u32)]) -> std::vec::Vec<(u8, u32)> {
    log.iter()
        .copied()
        .filter(|(addr, _)| {
            *addr == PID_TORQUE_FLUX_LIMITS.addr() || *addr == PID_TORQUE_FLUX_OFFSET.addr()
        })
        .collect()
}

fn is_nonzero_offset(write: &(u8, u32)) -> bool {
    write.0 == PID_TORQUE_FLUX_OFFSET.addr() && decode_signed_upper_half(write.1) != 0
}

fn position_of(log: &[(u8, u32)], write: (u8, u32)) -> usize {
    log.iter()
        .position(|entry| *entry == write)
        .unwrap_or_else(|| panic!("expected write {write:?} in {log:?}"))
}

fn zero_cal_result() -> crate::commissioning::types::AdcCalResult {
    crate::commissioning::types::AdcCalResult {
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
    }
}

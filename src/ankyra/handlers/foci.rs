//! FOCI-specific `foci_*` command handlers.

use ankyra::prelude::klipper_command;
use core::sync::atomic::Ordering::Relaxed;

use crate::context::{ShutdownRecovery, TmcHost};
use crate::shutdown::ShutdownReason;
use crate::state::tmc::TmcChannelState;

const ADC_VM_OFFSET_STATUS_OK: u8 = 0;
const ADC_VM_OFFSET_STATUS_NOT_READY: u8 = 1;

const STACK_WATERMARK_STATUS_OK: u8 = 0;
const STACK_WATERMARK_STATUS_NOT_PAINTED: u8 = 1;
const STACK_WATERMARK_STATUS_LOWER_BOUND: u8 = 2;
const STACK_WATERMARK_STATUS_MOTION_ACTIVE: u8 = 3;

/// Trigger TMC4671 self-test via the commissioning engine.
/// Rejected with `CommissionError::AlreadyRunning` if a commissioning operation is in flight.
#[klipper_command]
pub fn foci_selftest(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    let Some((channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    if state.commissioning.commission_in_flight.swap(true, Relaxed) {
        defmt::warn!("foci_selftest rejected: commission in flight");
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociSelftestDone,
            oid: u8 = oid,
            status: u8 = crate::commissioning::run_types::CommissionError::AlreadyRunning.status_code()
        );
        return;
    }
    if ctx
        .enqueue_request(crate::tmc::tmc_selftest(channel, oid))
        .is_err()
    {
        state
            .commissioning
            .commission_in_flight
            .store(false, Relaxed);
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociSelftestDone,
            oid: u8 = oid,
            status: u8 = crate::commissioning::run_types::CommissionError::QueueFull.status_code()
        );
    }
}

/// Calibrate the TMC4671: ADC offset, encoder alignment, closed-loop entry.
/// Requires the channel step width from `tmc_set_motion_scale`; rejected if unset or if a commissioning operation is in flight.
#[klipper_command]
pub fn foci_calibrate(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    let Some((channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    if state.motion_scale.physical_step_width().is_none() {
        defmt::error!(
            "foci_calibrate rejected: STEP_WIDTH not configured (call tmc_set_motion_scale first)"
        );
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociCalibrateResult,
            oid: u8 = oid,
            status: u8 = crate::calibration::CalibrationError::ConfigFault.status_code(),
            adc_i0: u16 = 0,
            adc_i1: u16 = 0,
            encoder_count: u32 = 0
        );
        return;
    }
    if state.commissioning.commission_in_flight.swap(true, Relaxed) {
        defmt::warn!("foci_calibrate rejected: commission in flight");
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociCalibrateResult,
            oid: u8 = oid,
            status: u8 = crate::calibration::CalibrationError::InternalError.status_code(),
            adc_i0: u16 = 0,
            adc_i1: u16 = 0,
            encoder_count: u32 = 0
        );
        return;
    }
    if ctx
        .enqueue_request(crate::tmc::tmc_calibrate(channel, oid))
        .is_err()
    {
        state
            .commissioning
            .commission_in_flight
            .store(false, Relaxed);
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociCalibrateResult,
            oid: u8 = oid,
            status: u8 = crate::calibration::CalibrationError::InternalError.status_code(),
            adc_i0: u16 = 0,
            adc_i1: u16 = 0,
            encoder_count: u32 = 0
        );
    }
}

/// Dump all TMC4671 registers as `foci_dump_value` replies terminated by `foci_dump_done`.
/// If the queue is full the request is dropped silently.
#[klipper_command]
pub fn foci_dump_registers(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    if let Some(fault) = crate::diagnostic::take_last_panic() {
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociLastBootDiagnostic,
            oid: u8 = oid,
            fault_kind: u8 = fault.kind,
            line: u32 = fault.line,
            pc: u32 = fault.pc,
            file_hash: u32 = fault.file_hash
        );
    }
    let Some((channel, _state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    if ctx
        .enqueue_request(crate::tmc::tmc_dump_registers(channel, oid))
        .is_err()
    {
        defmt::warn!("foci_dump_registers dropped");
    }
}

/// Return the cached `ADC_VM` mode-5 startup offset; does not touch TMC registers. The first call
/// per channel also reports a critical `STATUS_FLAGS` latch the boot bootstrap cleared.
#[klipper_command]
pub fn foci_adc_vm_offset(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    let Some((channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    if let Some(flags) = state.commissioning.take_bootstrap_cleared_flags() {
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociLastBootDiagnostic,
            oid: u8 = oid,
            fault_kind: u8 = crate::diagnostic::last_panic_kind::RETAINED_TMC_FAULT_CLEARED,
            line: u32 = u32::from(channel),
            pc: u32 = flags,
            file_hash: u32 = 0
        );
    }
    let Some(offset) = state.commissioning.adc_vm_offset_snapshot() else {
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociAdcVmOffsetResult,
            oid: u8 = oid,
            offset_raw: u16 = 0,
            sample_count: u8 = 0,
            status: u8 = ADC_VM_OFFSET_STATUS_NOT_READY
        );
        return;
    };
    ::ankyra::klipper_reply!(
        crate::ankyra::replies::FociAdcVmOffsetResult,
        oid: u8 = oid,
        offset_raw: u16 = offset.offset_raw,
        sample_count: u8 = offset.sample_count,
        status: u8 = ADC_VM_OFFSET_STATUS_OK
    );
}

/// Report the MSP stack high-water mark since boot.
/// The scan masks interrupts, so it is refused with `status = 3` unless every channel is disarmed, its step queue empty, and its step timer idle.
/// Otherwise `status` is 0 (first overwritten word found), 1 (board never painted), or 2 (window exhausted; `stack_unused_bytes` is a lower bound).
#[klipper_command]
pub fn foci_stack_watermark(ctx: &mut dyn TmcHost, oid: u8) {
    use crate::stack_watermark::StackScan;

    let (unused_bytes, painted_bytes, status) =
        match crate::stack_watermark::scan_admitted_by(|| ctx.motion_quiescent()) {
            StackScan::Refused => (0, 0, STACK_WATERMARK_STATUS_MOTION_ACTIVE),
            StackScan::NotPainted => (0, 0, STACK_WATERMARK_STATUS_NOT_PAINTED),
            StackScan::Measured(usage) => {
                let status = if usage.watermark_found {
                    STACK_WATERMARK_STATUS_OK
                } else {
                    STACK_WATERMARK_STATUS_LOWER_BOUND
                };
                defmt::info!(
                    "stack_unused_bytes={=u32} painted_bytes={=u32} status={=u8}",
                    usage.unused_bytes,
                    usage.painted_bytes,
                    status
                );
                (usage.unused_bytes, usage.painted_bytes, status)
            }
        };
    ::ankyra::klipper_reply!(
        crate::ankyra::replies::FociStackWatermarkResult,
        oid: u8 = oid,
        stack_unused_bytes: u32 = unused_bytes,
        painted_bytes: u32 = painted_bytes,
        status: u8 = status
    );
}

/// Start current-loop commissioning (diagnostics, current tune, closed-loop entry).
/// Rejected with `CommissionError::AlreadyRunning` if a commissioning operation is in flight.
#[klipper_command]
pub fn foci_commission(ctx: &mut dyn FociRuntimeHost, oid: u8, profile: u8) {
    let Some((channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    if state.commissioning.commission_in_flight.swap(true, Relaxed) {
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociCommissionPhase,
            oid: u8 = oid,
            phase: u8 = 0,
            status: u8 = crate::commissioning::run_types::CommissionError::AlreadyRunning.status_code()
        );
        return;
    }
    if ctx
        .enqueue_request(crate::tmc::tmc_commission(channel, oid, profile))
        .is_err()
    {
        state
            .commissioning
            .commission_in_flight
            .store(false, Relaxed);
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociCommissionPhase,
            oid: u8 = oid,
            phase: u8 = 0,
            status: u8 = crate::commissioning::run_types::CommissionError::QueueFull.status_code()
        );
    }
}

/// Request cancellation of the in-flight commissioning run on one channel; no-op if none.
#[klipper_command]
pub fn foci_commission_cancel(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    let Some((_channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    state.commissioning.cancel_requested.store(true, Relaxed);
}

const STALL_THRESHOLD_MAX_UNITS: u32 = 16_384;

/// Store the homing-move clamp current and stall detector tunables.
/// `homing_ma` of 0 disables the clamp and detector on this channel. `stall_units` is the unconditional ceiling and `margin_units` the baseline-relative margin, in TMC position units (65536 per revolution); `persistence` is the consecutive control ticks a check must hold before latching.
/// Out-of-range values, `margin_units >= stall_units`, or `homing_ma` above the board run current cap enter shutdown with nothing stored.
#[klipper_command]
pub fn foci_config_homing(
    ctx: &mut dyn FociRuntimeHost,
    oid: u8,
    homing_ma: u32,
    stall_units: u32,
    margin_units: u32,
    persistence: u8,
) {
    let Some((_channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    let valid = (1..=STALL_THRESHOLD_MAX_UNITS).contains(&stall_units)
        && (1..=STALL_THRESHOLD_MAX_UNITS).contains(&margin_units)
        && margin_units < stall_units
        && persistence >= 1;
    if !valid {
        defmt::error!(
            "foci_config_homing: oid={} stall_units={} margin_units={} persistence={} rejected",
            oid,
            stall_units,
            margin_units,
            persistence
        );
        if ctx.enter_shutdown() {
            let clock = ctx.now();
            ctx.send_shutdown(ShutdownReason::FociHomingConfigInvalid, clock);
        }
        return;
    }
    let cap_ma = ctx.max_run_current_ma();
    if homing_ma > cap_ma {
        defmt::error!(
            "foci_config_homing: oid={} homing_ma={} exceeds board cap {}",
            oid,
            homing_ma,
            cap_ma
        );
        if ctx.enter_shutdown() {
            let clock = ctx.now();
            ctx.send_shutdown(ShutdownReason::FociHomingCurrentExceedsBoardLimit, clock);
        }
        return;
    }
    state.homing.homing_current_ma.store(homing_ma, Relaxed);
    state.homing.stall_ceiling_units.store(stall_units, Relaxed);
    state.homing.stall_margin_units.store(margin_units, Relaxed);
    state.homing.stall_persistence.store(persistence, Relaxed);
}

/// Report the most recent homing-mode stall outcome and whether the clamp is still in force.
#[klipper_command]
pub fn foci_stall_query(ctx: &mut dyn FociRuntimeHost, oid: u8) {
    let Some((_channel, state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    ::ankyra::klipper_reply!(
        crate::ankyra::replies::FociStallResult,
        oid: u8 = oid,
        latched: u8 = u8::from(state.homing.stall_result_latched.load(Relaxed)),
        peak_error_units: u32 = state.homing.stall_peak_error_units.load(Relaxed),
        trigger_tick: u32 = state.homing.stall_trigger_tick.load(Relaxed),
        clamp_active: u8 = u8::from(state.homing.homing_clamp_active.load(Relaxed)),
        trigger_path: u8 = state.homing.stall_trigger_path.load(Relaxed),
        peak_margin_delta_units: u32 = state.homing.stall_peak_margin_delta_units.load(Relaxed)
    );
}

/// Set the device-wide trace mode. Rejects bytes outside 0..=2 without changing the mode.
#[klipper_command]
pub fn foci_set_trace_mode(ctx: &mut dyn FociRuntimeHost, oid: u8, mode: u8) {
    let Some((_channel, _state)) = foci_tmc_state_or_shutdown(ctx, oid) else {
        return;
    };
    let queued = crate::trace::sampling::TraceMode::from_wire(mode)
        .is_some_and(|requested| ctx.set_trace_mode(requested, oid).is_ok());
    if !queued {
        ::ankyra::klipper_reply!(
            crate::ankyra::replies::FociTraceModeState,
            oid: u8 = oid,
            mode: u8 = ctx.trace_mode()
        );
    }
}

/// Composite bound for runtime FOCI handlers: they enqueue TMC requests
/// and enter shutdown when an OID has no configured stepper channel.
pub trait FociRuntimeHost: ShutdownRecovery + TmcHost {}
impl<T: ?Sized + ShutdownRecovery + TmcHost> FociRuntimeHost for T {}

fn foci_tmc_state_or_shutdown(
    ctx: &mut dyn ShutdownRecovery,
    oid: u8,
) -> Option<(u8, &'static TmcChannelState)> {
    if let Some(channel) = ctx.state().stepper_channel(oid) {
        if let Some(state) = crate::state::tmc::tmc_channel(channel) {
            Some((channel, state))
        } else {
            shutdown_invalid_tmc_channel(ctx);
            None
        }
    } else {
        shutdown_invalid_tmc_channel(ctx);
        None
    }
}

fn shutdown_invalid_tmc_channel(ctx: &mut dyn ShutdownRecovery) {
    if ctx.enter_shutdown() {
        let clock = ctx.now();
        ctx.send_shutdown(ShutdownReason::InvalidTmcChannel, clock);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::context::{BoardChannels, ClockSource, QueueFull, StateAccess, TmcHost};
    use crate::shutdown::ShutdownReason;
    use foci_klipper::commands::stepper::config_stepper_channel;
    use foci_klipper::state::State;
    use std::cell::RefCell;

    struct MockCtx {
        state: State,
        channel_count: u8,
        last_request: RefCell<Option<crate::tmc::TmcRequest>>,
        last_shutdown: Option<ShutdownReason>,
        motion_quiescent: bool,
        max_run_current_ma: u32,
        trace_mode: u8,
        trace_queue_full: bool,
        queued_trace_mode: Option<(crate::trace::sampling::TraceMode, u8)>,
    }

    impl MockCtx {
        fn new(channel_count: u8) -> Self {
            Self {
                state: State::new(),
                channel_count,
                last_request: RefCell::new(None),
                last_shutdown: None,
                motion_quiescent: true,
                max_run_current_ma: 10_000,
                trace_mode: 0,
                trace_queue_full: false,
                queued_trace_mode: None,
            }
        }
    }

    impl StateAccess for MockCtx {
        fn state(&mut self) -> &mut State {
            &mut self.state
        }
    }

    impl ClockSource for MockCtx {
        fn now(&self) -> u32 {
            123
        }
    }

    impl ShutdownRecovery for MockCtx {
        fn enter_shutdown(&mut self) -> bool {
            true
        }

        fn reset_to_bootloader(&mut self) -> ! {
            panic!("reset_to_bootloader not used in tests")
        }

        fn send_shutdown(&mut self, reason: ShutdownReason, _clock: u32) {
            self.last_shutdown = Some(reason);
        }
    }

    impl BoardChannels for MockCtx {
        fn tmc_channel_count(&self) -> u8 {
            self.channel_count
        }

        fn step_pin_channel(&self, _pin: u8) -> Option<u8> {
            None
        }

        fn dir_pin_channel(&self, _pin: u8) -> Option<u8> {
            None
        }

        fn enable_pin_channel(&self, _pin: u32) -> Option<u8> {
            None
        }
    }

    impl TmcHost for MockCtx {
        fn enqueue_request(&self, req: crate::tmc::TmcRequest) -> Result<(), QueueFull> {
            self.last_request.replace(Some(req));
            Ok(())
        }

        fn motion_scale_idle(
            &self,
            _channel: u8,
        ) -> Result<(), crate::motion_scale::MotionScaleRejection> {
            Ok(())
        }

        fn motion_quiescent(&self) -> bool {
            self.motion_quiescent
        }

        fn max_run_current_ma(&self) -> u32 {
            self.max_run_current_ma
        }

        fn report_motion_scale_rejection(
            &mut self,
            _oid: u8,
            _rejection: crate::motion_scale::MotionScaleRejection,
        ) {
        }

        fn set_trace_mode(
            &mut self,
            mode: crate::trace::sampling::TraceMode,
            oid: u8,
        ) -> Result<(), QueueFull> {
            if self.trace_queue_full {
                return Err(QueueFull);
            }
            self.queued_trace_mode = Some((mode, oid));
            Ok(())
        }

        fn trace_mode(&self) -> u8 {
            self.trace_mode
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct AdcVmOffsetReply {
        oid: u8,
        offset_raw: u16,
        sample_count: u8,
        status: u8,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    struct StackWatermarkReply {
        oid: u8,
        stack_unused_bytes: u32,
        painted_bytes: u32,
        status: u8,
    }

    struct MockSender {
        adc_vm_offsets: std::vec::Vec<AdcVmOffsetReply>,
        last_boot_diagnostics: std::vec::Vec<crate::ankyra::replies::FociLastBootDiagnostic>,
        stack_watermark_payloads: std::vec::Vec<crate::ankyra::replies::FociStackWatermarkResult>,
        stall_results: std::vec::Vec<crate::ankyra::replies::FociStallResult>,
        trace_mode_states: std::vec::Vec<crate::ankyra::replies::FociTraceModeState>,
    }

    struct EmptySender;

    impl MockSender {
        fn new() -> Self {
            Self {
                adc_vm_offsets: std::vec::Vec::new(),
                last_boot_diagnostics: std::vec::Vec::new(),
                stack_watermark_payloads: std::vec::Vec::new(),
                stall_results: std::vec::Vec::new(),
                trace_mode_states: std::vec::Vec::new(),
            }
        }
    }

    impl ::ankyra::SendReply<crate::ankyra::replies::FociAdcVmOffsetResult> for MockSender {
        fn send(&mut self, payload: crate::ankyra::replies::FociAdcVmOffsetResult) {
            self.adc_vm_offsets.push(AdcVmOffsetReply {
                oid: payload.oid,
                offset_raw: payload.offset_raw,
                sample_count: payload.sample_count,
                status: payload.status,
            });
        }
    }

    impl ::ankyra::SendReply<crate::ankyra::replies::FociLastBootDiagnostic> for MockSender {
        fn send(&mut self, payload: crate::ankyra::replies::FociLastBootDiagnostic) {
            self.last_boot_diagnostics.push(payload);
        }
    }

    impl ::ankyra::SendReply<crate::ankyra::replies::FociStackWatermarkResult> for MockSender {
        fn send(&mut self, payload: crate::ankyra::replies::FociStackWatermarkResult) {
            self.stack_watermark_payloads.push(payload);
        }
    }

    impl ::ankyra::SendReply<crate::ankyra::replies::FociStallResult> for MockSender {
        fn send(&mut self, payload: crate::ankyra::replies::FociStallResult) {
            self.stall_results.push(payload);
        }
    }

    impl ::ankyra::SendReply<crate::ankyra::replies::FociTraceModeState> for MockSender {
        fn send(&mut self, payload: crate::ankyra::replies::FociTraceModeState) {
            self.trace_mode_states.push(payload);
        }
    }

    fn prepare_dump_test() -> (MockCtx, MockSender) {
        while crate::diagnostic::take_last_panic().is_some() {}
        let mut ctx = MockCtx::new(2);
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        (ctx, MockSender::new())
    }

    fn run_dump_test(
        fault: Option<crate::diagnostic::LastPanic>,
    ) -> std::vec::Vec<crate::ankyra::replies::FociLastBootDiagnostic> {
        let (mut ctx, mut sender) = prepare_dump_test();
        if let Some(fault) = fault {
            crate::diagnostic::set_last_panic(fault);
        }
        foci_dump_registers(&mut ctx, &mut sender, 10);
        sender.last_boot_diagnostics
    }

    #[test]
    fn foci_dump_registers_reports_a_recovered_fault() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let replies = run_dump_test(Some(crate::diagnostic::LastPanic {
            kind: crate::diagnostic::last_panic_kind::RUST_PANIC,
            line: 412,
            pc: 0,
            file_hash: 0x1234_5678,
        }));
        let [reply] = replies.as_slice() else {
            panic!("panic must emit one diagnostic");
        };
        assert_eq!(
            (reply.fault_kind, reply.line, reply.file_hash),
            (
                crate::diagnostic::last_panic_kind::RUST_PANIC,
                412,
                0x1234_5678
            )
        );

        let replies = run_dump_test(Some(crate::diagnostic::LastPanic {
            kind: crate::diagnostic::last_panic_kind::HARD_FAULT,
            line: 0,
            pc: 0x0801_2345,
            file_hash: 0,
        }));
        let [reply] = replies.as_slice() else {
            panic!("hard fault must emit one diagnostic");
        };
        assert_eq!((reply.fault_kind, reply.pc), (2, 0x0801_2345));

        assert!(run_dump_test(None).is_empty());
    }

    #[test]
    fn foci_dump_registers_consumes_last_boot_diagnostic_once() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let (mut ctx, mut sender) = prepare_dump_test();
        crate::diagnostic::set_last_panic(crate::diagnostic::LastPanic {
            kind: crate::diagnostic::last_panic_kind::RUST_PANIC,
            line: 7,
            pc: 0,
            file_hash: 1,
        });

        foci_dump_registers(&mut ctx, &mut sender, 10);
        foci_dump_registers(&mut ctx, &mut sender, 10);

        assert_eq!(sender.last_boot_diagnostics.len(), 1);
    }

    #[test]
    fn foci_adc_vm_offset_returns_cached_startup_value() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        tmc_state.commissioning.store_adc_vm_offset(33_662, 8);

        foci_adc_vm_offset(&mut ctx, &mut sender, 10);

        assert_eq!(
            sender.adc_vm_offsets,
            [AdcVmOffsetReply {
                oid: 10,
                offset_raw: 33_662,
                sample_count: 8,
                status: 0,
            }]
        );
        assert!(ctx.last_request.borrow().is_none());
        assert_eq!(ctx.last_shutdown, None);
    }

    #[test]
    fn foci_adc_vm_offset_reports_a_cleared_boot_fault_once_on_its_channel() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        tmc_state.commissioning.store_adc_vm_offset(33_662, 8);
        tmc_state
            .commissioning
            .store_bootstrap_cleared_flags(0x0400_0000);

        foci_adc_vm_offset(&mut ctx, &mut sender, 10);
        foci_adc_vm_offset(&mut ctx, &mut sender, 10);

        let [reply] = sender.last_boot_diagnostics.as_slice() else {
            panic!("a cleared boot fault is reported once");
        };
        assert_eq!(
            (reply.oid, reply.fault_kind, reply.line, reply.pc),
            (
                10,
                crate::diagnostic::last_panic_kind::RETAINED_TMC_FAULT_CLEARED,
                1,
                0x0400_0000
            )
        );
        assert_eq!(sender.adc_vm_offsets.len(), 2);
    }

    #[test]
    fn foci_adc_vm_offset_reports_not_ready_without_cached_value() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        tmc_state.commissioning.store_adc_vm_offset(0, 0);

        foci_adc_vm_offset(&mut ctx, &mut sender, 10);

        assert_eq!(
            sender.adc_vm_offsets,
            [AdcVmOffsetReply {
                oid: 10,
                offset_raw: 0,
                sample_count: 0,
                status: 1,
            }]
        );
        assert!(ctx.last_request.borrow().is_none());
        assert_eq!(ctx.last_shutdown, None);
    }

    fn dispatch_stack_watermark_over_the_wire(oid: u8) -> StackWatermarkReply {
        dispatch_stack_watermark_with_motion(oid, true)
    }

    fn dispatch_stack_watermark_with_motion(oid: u8, quiescent: bool) -> StackWatermarkReply {
        use ankyra::encoding::{Readable, Writable};

        let mut request = ankyra::ScratchOutput::<8>::new();
        oid.write(&mut request);
        let request = request.result().to_vec();

        let mut ctx = MockCtx::new(2);
        ctx.motion_quiescent = quiescent;
        let mut sender = MockSender::new();
        let mut frame: &[u8] = &request;
        super::__ankyra_dispatch_foci_stack_watermark(&mut frame, &mut ctx, &mut sender)
            .expect("dispatch must decode the request");
        assert!(frame.is_empty(), "dispatch left request bytes unread");

        let [reply] = sender.stack_watermark_payloads.as_slice() else {
            panic!("expected exactly one reply");
        };
        let mut payload = ankyra::ScratchOutput::<64>::new();
        reply.write(&mut payload);
        let payload = payload.result().to_vec();

        let mut cursor: &[u8] = &payload;
        let decoded = StackWatermarkReply {
            oid: u8::read(&mut cursor).expect("oid"),
            stack_unused_bytes: u32::read(&mut cursor).expect("stack_unused_bytes"),
            painted_bytes: u32::read(&mut cursor).expect("painted_bytes"),
            status: u8::read(&mut cursor).expect("status"),
        };
        assert!(cursor.is_empty(), "reply carried unexpected trailing bytes");
        decoded
    }

    #[test]
    fn foci_stack_watermark_wire_formats_match_the_klipper_dictionary() {
        assert_eq!(
            super::__ANKYRA_FORMAT_command_foci_stack_watermark,
            "foci_stack_watermark oid=%c"
        );
        let reply = crate::ankyra::replies::__ankyra_descriptor_FociStackWatermarkResult();
        assert_eq!(reply.protocol_name(), "foci_stack_watermark_result");
        assert_eq!(
            reply.message_format(),
            "foci_stack_watermark_result oid=%c stack_unused_bytes=%u painted_bytes=%u status=%c"
        );
    }

    #[test]
    fn foci_stack_watermark_round_trips_the_surviving_sentinel_run() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let sentinel = crate::stack_watermark::STACK_PAINT_SENTINEL;
        let words: &'static [u32] = std::vec::Vec::leak(std::vec![
            sentinel,
            sentinel,
            sentinel,
            0xDEAD_BEEF,
            sentinel,
        ]);
        // SAFETY: the span is leaked, so it outlives every later read.
        unsafe { crate::stack_watermark::set_painted_region_for_test(words) };

        assert_eq!(
            dispatch_stack_watermark_over_the_wire(10),
            StackWatermarkReply {
                oid: 10,
                stack_unused_bytes: 12,
                painted_bytes: 20,
                status: 0,
            }
        );
    }

    #[test]
    fn foci_stack_watermark_round_trips_a_lower_bound() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let sentinel = crate::stack_watermark::STACK_PAINT_SENTINEL;
        let words: &'static [u32] = std::vec::Vec::leak(std::vec![sentinel; 3]);
        // SAFETY: the span is leaked, so it outlives every later read.
        unsafe { crate::stack_watermark::set_painted_region_for_test(words) };

        assert_eq!(
            dispatch_stack_watermark_over_the_wire(11),
            StackWatermarkReply {
                oid: 11,
                stack_unused_bytes: 12,
                painted_bytes: 12,
                status: 2,
            }
        );
    }

    #[test]
    fn foci_stack_watermark_refuses_to_mask_interrupts_while_motion_is_live() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let sentinel = crate::stack_watermark::STACK_PAINT_SENTINEL;
        let words: &'static [u32] = std::vec::Vec::leak(std::vec![sentinel, 0xDEAD_BEEF]);
        // SAFETY: the span is leaked, so it outlives every later read.
        unsafe { crate::stack_watermark::set_painted_region_for_test(words) };

        assert_eq!(
            dispatch_stack_watermark_with_motion(12, false),
            StackWatermarkReply {
                oid: 12,
                stack_unused_bytes: 0,
                painted_bytes: 0,
                status: 3,
            }
        );
    }

    #[test]
    fn foci_stack_watermark_round_trips_an_unpainted_board() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        crate::stack_watermark::clear_painted_region_for_test();

        assert_eq!(
            dispatch_stack_watermark_over_the_wire(7),
            StackWatermarkReply {
                oid: 7,
                stack_unused_bytes: 0,
                painted_bytes: 0,
                status: 1,
            }
        );
    }

    #[test]
    fn foci_commission_cancel_sets_cancel_requested_for_the_resolved_channel() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = EmptySender;
        config_stepper_channel(ctx.state(), 10, 1).unwrap();

        foci_commission_cancel(&mut ctx, &mut sender, 10);

        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        assert!(tmc_state.commissioning.cancel_requested.load(Relaxed));
    }

    #[test]
    fn foci_stall_query_reports_last_result_and_clamp_state() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        tmc_state.homing.stall_result_latched.store(true, Relaxed);
        tmc_state.homing.stall_peak_error_units.store(1234, Relaxed);
        tmc_state.homing.stall_trigger_tick.store(77, Relaxed);
        tmc_state.homing.homing_clamp_active.store(true, Relaxed);
        tmc_state.homing.stall_trigger_path.store(2, Relaxed);
        tmc_state
            .homing
            .stall_peak_margin_delta_units
            .store(45, Relaxed);

        foci_stall_query(&mut ctx, &mut sender, 10);

        assert_eq!(sender.stall_results.len(), 1);
        let reply = &sender.stall_results[0];
        assert_eq!(reply.oid, 10);
        assert_eq!(reply.latched, 1);
        assert_eq!(reply.peak_error_units, 1234);
        assert_eq!(reply.trigger_tick, 77);
        assert_eq!(reply.clamp_active, 1);
        assert_eq!(reply.trigger_path, 2);
        assert_eq!(reply.peak_margin_delta_units, 45);
    }

    #[test]
    fn foci_set_trace_mode_queues_a_valid_mode_and_sends_no_reply_itself() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();

        foci_set_trace_mode(&mut ctx, &mut sender, 10, 2);

        assert_eq!(
            ctx.queued_trace_mode,
            Some((crate::trace::sampling::TraceMode::Diagnostic, 10))
        );
        assert_eq!(ctx.trace_mode(), 0);
        assert!(sender.trace_mode_states.is_empty());
    }

    #[test]
    fn foci_set_trace_mode_rejects_an_invalid_byte_and_replies_with_the_live_mode() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        ctx.trace_mode = 1;

        foci_set_trace_mode(&mut ctx, &mut sender, 10, 7);

        assert_eq!(ctx.queued_trace_mode, None);
        assert_eq!(sender.trace_mode_states.len(), 1);
        assert_eq!(sender.trace_mode_states[0].oid, 10);
        assert_eq!(sender.trace_mode_states[0].mode, 1);
    }

    #[test]
    fn foci_set_trace_mode_replies_with_the_live_mode_when_the_ring_is_full() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        ctx.trace_queue_full = true;

        foci_set_trace_mode(&mut ctx, &mut sender, 10, 1);

        assert_eq!(ctx.queued_trace_mode, None);
        assert_eq!(sender.trace_mode_states.len(), 1);
        assert_eq!(sender.trace_mode_states[0].mode, 0);
    }

    #[test]
    fn foci_set_trace_mode_with_an_unknown_oid_shuts_down_like_other_handlers() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = MockSender::new();

        foci_set_trace_mode(&mut ctx, &mut sender, 99, 1);

        assert_eq!(ctx.last_shutdown, Some(ShutdownReason::InvalidTmcChannel));
        assert_eq!(ctx.queued_trace_mode, None);
        assert!(sender.trace_mode_states.is_empty());
    }

    #[test]
    fn foci_config_homing_stores_channel_tunables() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = EmptySender;
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();

        foci_config_homing(&mut ctx, &mut sender, 10, 700, 819, 100, 3);

        assert_eq!(tmc_state.homing.homing_current_ma.load(Relaxed), 700);
        assert_eq!(tmc_state.homing.stall_ceiling_units.load(Relaxed), 819);
        assert_eq!(tmc_state.homing.stall_margin_units.load(Relaxed), 100);
        assert_eq!(tmc_state.homing.stall_persistence.load(Relaxed), 3);
        assert_eq!(ctx.last_shutdown, None);
    }

    #[test]
    fn foci_config_homing_accepts_cap_level_and_zero_homing_current() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        for homing_ma in [10_000u32, 0] {
            let mut ctx = MockCtx::new(2);
            let mut sender = EmptySender;
            config_stepper_channel(ctx.state(), 10, 1).unwrap();
            let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();

            foci_config_homing(&mut ctx, &mut sender, 10, homing_ma, 819, 100, 3);

            assert_eq!(tmc_state.homing.homing_current_ma.load(Relaxed), homing_ma);
            assert_eq!(ctx.last_shutdown, None);
        }
    }

    #[test]
    fn foci_config_homing_over_cap_shuts_down_before_storing_anything() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        let mut ctx = MockCtx::new(2);
        let mut sender = EmptySender;
        config_stepper_channel(ctx.state(), 10, 1).unwrap();
        let tmc_state = crate::state::tmc::tmc_channel(1).unwrap();
        tmc_state.homing.homing_current_ma.store(111, Relaxed);
        tmc_state.homing.stall_ceiling_units.store(222, Relaxed);
        tmc_state.homing.stall_margin_units.store(33, Relaxed);
        tmc_state.homing.stall_persistence.store(4, Relaxed);

        foci_config_homing(&mut ctx, &mut sender, 10, 10_001, 819, 100, 3);

        assert_eq!(
            ctx.last_shutdown,
            Some(ShutdownReason::FociHomingCurrentExceedsBoardLimit)
        );
        assert_eq!(tmc_state.homing.homing_current_ma.load(Relaxed), 111);
        assert_eq!(tmc_state.homing.stall_ceiling_units.load(Relaxed), 222);
        assert_eq!(tmc_state.homing.stall_margin_units.load(Relaxed), 33);
        assert_eq!(tmc_state.homing.stall_persistence.load(Relaxed), 4);
    }

    #[test]
    fn foci_config_homing_rejects_out_of_range_values() {
        let _guard = crate::commission_dispatch::test_support::SHARED_STATE_MUTEX.blocking_lock();
        for (stall_units, margin_units, persistence) in [
            (0u32, 100u32, 3u8),
            (16_385, 100, 3),
            (819, 0, 3),
            (819, 16_385, 3),
            (819, 819, 3),
            (819, 900, 3),
            (819, 100, 0),
        ] {
            let mut ctx = MockCtx::new(2);
            let mut sender = EmptySender;
            config_stepper_channel(ctx.state(), 10, 1).unwrap();

            foci_config_homing(
                &mut ctx,
                &mut sender,
                10,
                700,
                stall_units,
                margin_units,
                persistence,
            );

            assert_eq!(
                ctx.last_shutdown,
                Some(ShutdownReason::FociHomingConfigInvalid)
            );
        }
    }
}

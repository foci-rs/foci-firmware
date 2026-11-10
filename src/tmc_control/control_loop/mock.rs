//! Scriptable [`ControlBoard`] that records every call, for host tests of the shared loop.

use core::cell::Cell;
use core::future::Future;
use core::marker::PhantomData;
use core::sync::atomic::AtomicBool;
use core::sync::atomic::Ordering::Relaxed;
use std::cell::RefCell;
use std::rc::Rc;
use std::vec::Vec;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use foci_tmc4671::registers::{ADC_VM_LIMITS, CHIPINFO_DATA, STATUS_FLAGS};
use foci_tmc4671::spi::Tmc4671Spi;

use super::{ChannelHandle, ControlBoard, MaintenanceExtras, ShutdownKind, messages};
use crate::commission_dispatch::{DispatchState, ReplyPayload, StepperPostAction};
use crate::commissioning::run_types::CommissionPhase;
use crate::pid::InnerLoopGains;
use crate::tmc::TmcRequest;
use crate::tmc_control::maintenance::ChannelMaintenanceSnapshot;
use crate::tmc_control::test_spi::{RuntimeMockSpi, TestBackend, TestPin};
use crate::tmc_control::wake::{HomingWait, TmcControlEvent};
use crate::tmc_control::{
    ChannelDriver, DriveCtx, HomingClockWindow, ParkReason, TmcControlConfig,
    TmcControlRequestOutcome, TmcControlRuntime, Unit, UnitClass, UnitOutcome,
};
use crate::trace::sampling::TraceMode;

const EVENT_CAPACITY: usize = 1024;

/// Outcomes `drive_unit` returns instead of running the driver, keyed by unit class and channel.
type UnitOutcomeScript = Rc<RefCell<Vec<(UnitClass, u8, UnitOutcome)>>>;

/// One recorded call to a mutating [`ControlBoard`] method.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(super) enum BoardEvent {
    Channel(u8),
    StatusLevels,
    Wait(HomingWait, u64),
    EnterShutdown(ShutdownKind),
    QuiesceAll,
    DrainEvents,
    LowerAllEnablePins,
    LowerEnablePin(u8),
    EnableStatusInterrupt(u8),
    StopStepper(u8),
    ApplyStepperPostAction(u8, StepperPostAction),
    EmitTerminalReply(u8),
    TraceEmergencyDisable(u8, Result<u32, ()>),
    ServiceTrace,
    EmitControlStateFrame(u8),
    EmitPhaseReply(u8, CommissionPhase),
    TraceAfterMaintenance(u8),
    TraceCommissionActivation(u8, u64),
    HandleRequest(u8, bool),
    RejectCommissionWaitRequest(u8),
    VelocityScaleRefresh(u8),
}

/// Mock board with `N` channels.
pub(super) struct MockBoard<const N: usize> {
    events: heapless::Vec<BoardEvent, EVENT_CAPACITY>,
    wait_script: heapless::Deque<Option<TmcControlEvent>, 64>,
    /// Number of waits that returned a `HomingStart` doorbell.
    doorbells_delivered: u32,
    /// Monotonic clock; `MaintenanceOnly` waits advance it to their deadline.
    now_us: Cell<u64>,
    trace_mode: TraceMode,
    pending_trace_mode: Option<TraceMode>,
    request_outcomes: heapless::Deque<TmcControlRequestOutcome, 8>,
    unit_outcomes: UnitOutcomeScript,
    flag_on_wait: Option<&'static AtomicBool>,
    commission_activation_ok: bool,
    device_present: [bool; N],
    adc_vm_limits_write_fails: [bool; N],
    status_flags: [Option<Result<u32, ()>>; N],
    status_levels: [bool; N],
    shutdown_flag: Option<&'static AtomicBool>,
    disable_signal_on_emergency_trace: Option<&'static Signal<CriticalSectionRawMutex, ()>>,
    signal_on_clock_call: Option<(u32, &'static Signal<CriticalSectionRawMutex, ()>)>,
    clock_calls: Cell<u32>,
    spi_writes: Rc<RefCell<Vec<(u8, u8, u32)>>>,
}

impl<const N: usize> MockBoard<N> {
    /// Board with every device present, no scripted waits and a clean SPI log.
    pub(super) fn new() -> Self {
        Self {
            events: heapless::Vec::new(),
            wait_script: heapless::Deque::new(),
            doorbells_delivered: 0,
            now_us: Cell::new(0),
            trace_mode: TraceMode::Dormant,
            pending_trace_mode: None,
            request_outcomes: heapless::Deque::new(),
            unit_outcomes: Rc::new(RefCell::new(Vec::new())),
            flag_on_wait: None,
            commission_activation_ok: true,
            device_present: [true; N],
            adc_vm_limits_write_fails: [false; N],
            status_flags: [None; N],
            status_levels: [false; N],
            shutdown_flag: None,
            disable_signal_on_emergency_trace: None,
            signal_on_clock_call: None,
            clock_calls: Cell::new(0),
            spi_writes: Rc::new(RefCell::new(Vec::new())),
        }
    }

    /// Queue the result of the next `ReceiverOrDeadline` or `MaintenanceOnly` wait. Once the
    /// script is empty, those waits never complete. `RunScheduler` and `ProcessRetained` return
    /// `None` at once without consuming the script, as the trait documents.
    pub(super) fn script_wait(&mut self, result: Option<TmcControlEvent>) {
        assert!(
            self.wait_script.push_back(result).is_ok(),
            "wait script full"
        );
    }

    /// Make the next `service_trace` apply `mode`, as a host trace-mode request would.
    pub(super) fn request_trace_mode(&mut self, mode: TraceMode) {
        self.pending_trace_mode = Some(mode);
    }

    /// Queue the outcome the next `handle_request` returns. Once the queue is empty,
    /// `handle_request` returns the fall-through outcome.
    pub(super) fn script_request_outcome(&mut self, outcome: TmcControlRequestOutcome) {
        assert!(
            self.request_outcomes.push_back(outcome).is_ok(),
            "request outcome script full"
        );
    }

    /// Make the next `class` unit on channel `ch` return `outcome` without running the driver.
    pub(super) fn script_unit_outcome(&mut self, class: UnitClass, ch: u8, outcome: UnitOutcome) {
        self.unit_outcomes.borrow_mut().push((class, ch, outcome));
    }

    /// Make every `wait` raise `flag`, as a producer setting a latch while the loop waits.
    pub(super) fn raise_during_wait(&mut self, flag: &'static AtomicBool) {
        self.flag_on_wait = Some(flag);
    }

    /// Make `trace_commission_activation` report that the channel has no device.
    pub(super) fn fail_commission_activation_trace(&mut self) {
        self.commission_activation_ok = false;
    }

    /// Make `channel(ch)` return `None`.
    pub(super) fn remove_device(&mut self, ch: usize) {
        self.device_present[ch] = false;
    }

    /// Make every `ADC_VM_LIMITS` write on channel `ch` fail at the SPI layer.
    pub(super) fn fail_adc_vm_limits_write(&mut self, ch: usize) {
        self.adc_vm_limits_write_fails[ch] = true;
    }

    /// Make `enter_shutdown` raise `flag`, as a board's shutdown entry raises `SHUTDOWN_ACTIVE`.
    pub(super) fn raise_on_shutdown(&mut self, flag: &'static AtomicBool) {
        self.shutdown_flag = Some(flag);
    }

    /// Make `read_status_flags` on channel `ch` return `result` instead of reading the device.
    pub(super) fn set_status_flags(&mut self, ch: usize, result: Result<u32, ()>) {
        self.status_flags[ch] = Some(result);
    }

    /// Make `status_levels` return `levels` on every call.
    pub(super) fn hold_status_levels(&mut self, levels: [bool; N]) {
        self.status_levels = levels;
    }

    /// Make `trace_emergency_disable` signal `signal`, as a STATUS interrupt firing during
    /// containment would.
    pub(super) fn signal_on_emergency_trace(
        &mut self,
        signal: &'static Signal<CriticalSectionRawMutex, ()>,
    ) {
        self.disable_signal_on_emergency_trace = Some(signal);
    }

    /// Make the `call`-th `clock_ticks` call (1-based) signal `signal`, as a STATUS interrupt
    /// firing between two phases of one iteration would.
    pub(super) fn signal_on_clock_call(
        &mut self,
        call: u32,
        signal: &'static Signal<CriticalSectionRawMutex, ()>,
    ) {
        self.signal_on_clock_call = Some((call, signal));
    }

    /// Number of waits that have returned a `HomingStart` doorbell to the loop.
    pub(super) fn doorbells_delivered(&self) -> u32 {
        self.doorbells_delivered
    }

    /// Calls recorded so far, in order.
    pub(super) fn events(&self) -> &[BoardEvent] {
        &self.events
    }

    /// `(channel, value)` of every successful SPI write to register `addr`, in order.
    pub(super) fn spi_writes_to(&self, addr: u8) -> Vec<(u8, u32)> {
        self.spi_writes
            .borrow()
            .iter()
            .filter(|(_, written, _)| *written == addr)
            .map(|(ch, _, value)| (*ch, *value))
            .collect()
    }

    /// `(register address, value)` of every successful SPI write on channel `ch`, in order.
    pub(super) fn spi_writes_on(&self, ch: u8) -> Vec<(u8, u32)> {
        self.spi_writes
            .borrow()
            .iter()
            .filter(|(written_ch, _, _)| *written_ch == ch)
            .map(|(_, addr, value)| (*addr, *value))
            .collect()
    }

    fn record(&mut self, event: BoardEvent) {
        assert!(self.events.push(event).is_ok(), "event log full");
    }
}

/// Channel handle over a mock SPI device.
pub(super) struct MockChannel<'a> {
    ch: u8,
    tmc: Tmc4671Spi<RuntimeMockSpi>,
    pin: TestPin,
    status_flags: Option<Result<u32, ()>>,
    unit_outcomes: UnitOutcomeScript,
    board: PhantomData<&'a mut ()>,
}

impl ChannelHandle for MockChannel<'_> {
    type Backend<'b>
        = TestBackend<'b>
    where
        Self: 'b;

    fn backend(&mut self) -> TestBackend<'_> {
        TestBackend::new(
            self.ch,
            &mut self.tmc,
            &mut self.pin,
            crate::state::tmc::tmc_channel(self.ch).expect("validated TMC channel"),
        )
    }

    async fn drive_unit(
        &mut self,
        driver: &mut ChannelDriver,
        unit: Unit,
        ctx: DriveCtx<'_>,
    ) -> UnitOutcome {
        let scripted = {
            let mut script = self.unit_outcomes.borrow_mut();
            script
                .iter()
                .position(|(class, ch, _)| *class == unit.class && *ch == self.ch)
                .map(|index| script.remove(index).2)
        };
        match scripted {
            Some(outcome) => outcome,
            None => driver.drive(unit, &mut self.backend(), ctx).await,
        }
    }

    async fn read_status_flags(&mut self) -> Result<u32, ()> {
        match self.status_flags {
            Some(result) => result,
            None => self
                .tmc
                .read_register_retried(STATUS_FLAGS)
                .await
                .map_err(|_| ()),
        }
    }
}

impl<const N: usize> ControlBoard<N> for MockBoard<N> {
    const STATUS_CRITICAL_MASK: u32 = 1 << 26;

    type Channel<'a>
        = MockChannel<'a>
    where
        Self: 'a;

    fn channel(&mut self, ch: u8) -> Option<MockChannel<'_>> {
        self.record(BoardEvent::Channel(ch));
        if !self
            .device_present
            .get(usize::from(ch))
            .copied()
            .unwrap_or(false)
        {
            return None;
        }
        let log = Rc::clone(&self.spi_writes);
        let mut spi = RuntimeMockSpi::default()
            .echo_writes()
            .observe_writes(move |addr, value| log.borrow_mut().push((ch, addr, value)));
        spi.written
            .insert(CHIPINFO_DATA.addr(), foci_tmc4671::CHIP_ID);
        if self.adc_vm_limits_write_fails[usize::from(ch)] {
            spi = spi.fail_writes_to(ADC_VM_LIMITS.addr());
        }
        Some(MockChannel {
            ch,
            tmc: Tmc4671Spi::new(spi),
            pin: TestPin::default(),
            status_flags: self.status_flags[usize::from(ch)],
            unit_outcomes: Rc::clone(&self.unit_outcomes),
            board: PhantomData,
        })
    }

    fn status_levels(&mut self) -> [bool; N] {
        self.record(BoardEvent::StatusLevels);
        self.status_levels
    }

    fn now_us(&self) -> u64 {
        self.now_us.get()
    }

    fn clock_ticks(&self) -> u32 {
        let call = self.clock_calls.get() + 1;
        self.clock_calls.set(call);
        if let Some((signal_call, signal)) = self.signal_on_clock_call
            && signal_call == call
        {
            signal.signal(());
        }
        0
    }

    fn trace_now_ticks(&self) -> u64 {
        0
    }

    fn cycle_count(&self) -> u32 {
        0
    }

    async fn wait(&mut self, wait: HomingWait, deadline_us: u64) -> Option<TmcControlEvent> {
        self.record(BoardEvent::Wait(wait, deadline_us));
        if let Some(flag) = self.flag_on_wait {
            flag.store(true, Relaxed);
        }
        match wait {
            HomingWait::RunScheduler | HomingWait::ProcessRetained => None,
            HomingWait::ReceiverOrDeadline | HomingWait::MaintenanceOnly => {
                if wait == HomingWait::MaintenanceOnly {
                    self.now_us.set(self.now_us.get().max(deadline_us));
                }
                match self.wait_script.pop_front() {
                    Some(result) => {
                        if matches!(result, Some(TmcControlEvent::HomingStart)) {
                            self.doorbells_delivered += 1;
                        }
                        result
                    }
                    None => core::future::pending().await,
                }
            }
        }
    }

    fn enter_shutdown(&mut self, kind: ShutdownKind) {
        self.record(BoardEvent::EnterShutdown(kind));
        if let Some(flag) = self.shutdown_flag {
            flag.store(true, Relaxed);
        }
    }

    fn quiesce_all(&mut self, _drivers: &mut [ChannelDriver; N]) {
        self.record(BoardEvent::QuiesceAll);
    }

    /// Discard the queued events. A scripted timeout is not an event, so it survives the drain.
    fn drain_events(&mut self) {
        self.record(BoardEvent::DrainEvents);
        for _ in 0..self.wait_script.len() {
            let entry = self.wait_script.pop_front().expect("length checked");
            if entry.is_none() {
                assert!(self.wait_script.push_back(entry).is_ok());
            }
        }
    }

    fn lower_all_enable_pins(&mut self) {
        self.record(BoardEvent::LowerAllEnablePins);
    }

    fn lower_enable_pin(&mut self, ch: u8) {
        self.record(BoardEvent::LowerEnablePin(ch));
    }

    fn enable_status_interrupt(&mut self, ch: u8) {
        self.record(BoardEvent::EnableStatusInterrupt(ch));
    }

    fn drive_ctx<'c>(
        &self,
        now_us: u64,
        homing_snapshot: u8,
        status_asserted: bool,
        config: &'c TmcControlConfig,
    ) -> DriveCtx<'c> {
        DriveCtx {
            now_us,
            homing_active: false,
            homing_snapshot,
            homing_clock: HomingClockWindow { now: 0, start: 0 },
            status_pin_asserted: status_asserted,
            status_mask: Self::STATUS_CRITICAL_MASK,
            config,
        }
    }

    fn maintenance_channel(&self, _ch: u8, driver: &ChannelDriver) -> ChannelMaintenanceSnapshot {
        ChannelMaintenanceSnapshot {
            mode: driver.mode(),
            driver_obligations_clear: driver.maintenance_obligations_clear(),
            enable_pin_asserted: false,
            motor_armed: false,
            commission_in_flight: false,
            config_apply_pending: 0,
            feedforward_reset: false,
            pid_error_sums_clear: false,
            homing_clamp_active: false,
            stall_latched: false,
            step_timer_active: false,
            step_queue_empty: true,
        }
    }

    fn maintenance_extras(&self) -> MaintenanceExtras {
        MaintenanceExtras {
            homing_state: 0,
            homing_triggered: 0xFF,
            trace_mode: self.trace_mode,
        }
    }

    fn park_shutdown(&self, ch: u8, reason: ParkReason) -> ShutdownKind {
        match reason {
            ParkReason::SafetyBootstrap(stage) => ShutdownKind::Reason(
                crate::tmc_control::TmcSafetyBootstrapFailure { stage }.shutdown_reason(ch),
            ),
            ParkReason::SpiUnavailable => ShutdownKind::Message(messages::SPI_FAILED_AT_BOOT),
            ParkReason::ChipIdMismatch(_) => ShutdownKind::Message(messages::CHIP_ID_MISMATCH),
            ParkReason::PiRepresentation => {
                ShutdownKind::Message(messages::PI_REPRESENTATION_FAILED_AT_BOOT)
            }
        }
    }

    fn stop_stepper(&mut self, ch: u8) {
        self.record(BoardEvent::StopStepper(ch));
    }

    fn apply_stepper_post_action(
        &mut self,
        ch: u8,
        action: StepperPostAction,
        _state: &mut DispatchState<'_>,
    ) {
        self.record(BoardEvent::ApplyStepperPostAction(ch, action));
    }

    fn emit_terminal_reply(&mut self, ch: u8, _reply: ReplyPayload) {
        self.record(BoardEvent::EmitTerminalReply(ch));
    }

    fn trace_emergency_disable(&mut self, ch: u8, status_flags: Result<u32, ()>) {
        self.record(BoardEvent::TraceEmergencyDisable(ch, status_flags));
        if let Some(signal) = self.disable_signal_on_emergency_trace {
            signal.signal(());
        }
    }

    fn service_trace(&mut self) {
        self.record(BoardEvent::ServiceTrace);
        if let Some(mode) = self.pending_trace_mode.take() {
            self.trace_mode = mode;
        }
    }

    fn emit_control_state_frame(&mut self, ch: u8, _gains: Option<InnerLoopGains>) {
        self.record(BoardEvent::EmitControlStateFrame(ch));
    }

    async fn trace_after_maintenance(&mut self, ch: u8, _driver: &mut ChannelDriver) {
        self.record(BoardEvent::TraceAfterMaintenance(ch));
    }

    fn trace_commission_activation(
        &mut self,
        ch: u8,
        _driver: &mut ChannelDriver,
        deadline_us: u64,
    ) -> impl Future<Output = bool> {
        self.record(BoardEvent::TraceCommissionActivation(ch, deadline_us));
        core::future::ready(
            self.commission_activation_ok
                && self
                    .device_present
                    .get(usize::from(ch))
                    .copied()
                    .unwrap_or(false),
        )
    }

    fn handle_request(
        &mut self,
        ch: u8,
        _req: TmcRequest,
        commissioning_blocked: bool,
        _drivers: &mut [ChannelDriver; N],
    ) -> impl Future<Output = Option<TmcControlRequestOutcome>> {
        self.record(BoardEvent::HandleRequest(ch, commissioning_blocked));
        core::future::ready(Some(
            self.request_outcomes
                .pop_front()
                .unwrap_or(TmcControlRequestOutcome::fall_through()),
        ))
    }

    fn emit_phase_reply(&mut self, oid: u8, phase: CommissionPhase) {
        self.record(BoardEvent::EmitPhaseReply(oid, phase));
    }

    fn reject_commission_wait_request(&mut self, req: &TmcRequest) -> TmcControlRequestOutcome {
        self.record(BoardEvent::RejectCommissionWaitRequest(req.channel));
        TmcControlRequestOutcome::fall_through()
    }

    fn velocity_scale_refresh(&mut self, ch: u8, _runtime: &mut TmcControlRuntime) {
        self.record(BoardEvent::VelocityScaleRefresh(ch));
    }
}

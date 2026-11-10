//! Hardware seam of the shared TMC control loop.

use crate::commission_dispatch::{DispatchState, ReplyPayload, StepperPostAction};
use crate::commissioning::CommissioningBackend;
use crate::commissioning::run_types::CommissionPhase;
use crate::pid::InnerLoopGains;
use crate::shutdown::ShutdownReason;
use crate::tmc::TmcRequest;
use crate::tmc_control::actions::ShutdownReason as RequestShutdownReason;
use crate::tmc_control::maintenance::ChannelMaintenanceSnapshot;
use crate::tmc_control::wake::{HomingWait, TmcControlEvent};
use crate::tmc_control::{
    ChannelDriver, DriveCtx, ParkReason, TmcControlConfig, TmcControlRequestOutcome,
    TmcControlRuntime, Unit, UnitOutcome,
};
use crate::trace::sampling::TraceMode;

/// Why the board is asked to enter shutdown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShutdownKind {
    /// A fixed message the host and dashboards already match on.
    Message(&'static str),
    /// A stage-specific shutdown reason.
    Reason(ShutdownReason),
    /// A board-local shutdown reason a request handler returned. The board emits the message it
    /// already maps this reason to.
    Request(RequestShutdownReason),
    /// A channel index with no device or no state. The board emits its invalid-channel
    /// diagnostic and the "Invalid TMC channel" shutdown.
    InvalidChannel(u8),
}

/// Global state the maintenance-arm decision reads besides the per-channel snapshots.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MaintenanceExtras {
    /// Current homing state.
    pub homing_state: u8,
    /// Homing trigger value; `0xFF` means untriggered.
    pub homing_triggered: u8,
    /// Live trace mode.
    pub trace_mode: TraceMode,
}

/// One TMC channel's device access, owned for the duration of a borrow of the board.
///
/// The handle owns what must outlive the backend, such as the SPI driver built around a bus
/// device, and holds the channel's enable pin. The backend borrows from the handle, so nothing
/// is self-referential and the handle can be used across awaits.
#[allow(async_fn_in_trait)]
pub trait ChannelHandle {
    /// Commissioning backend borrowed from this handle.
    type Backend<'b>: CommissioningBackend
    where
        Self: 'b;

    /// Borrow the commissioning backend for this channel.
    fn backend(&mut self) -> Self::Backend<'_>;

    /// Run one scheduler `unit` of `driver` against this channel's device.
    ///
    /// `ChannelDriver::drive` takes the concrete shared backend, not any
    /// [`CommissioningBackend`], so the board forwards to it with its own backend.
    async fn drive_unit(
        &mut self,
        driver: &mut ChannelDriver,
        unit: Unit,
        ctx: DriveCtx<'_>,
    ) -> UnitOutcome;

    /// Read `STATUS_FLAGS` with the production retry policy.
    ///
    /// # Errors
    ///
    /// Returns `Err(())` when the read exhausts its retry budget.
    async fn read_status_flags(&mut self) -> Result<u32, ()>;
}

/// Everything the shared control loop needs from a board.
///
/// Methods are synchronous except those that touch a device or wait. The board owns its
/// statics, its clocks and the wrapping of its shutdown path.
#[allow(async_fn_in_trait)]
pub trait ControlBoard<const N: usize> {
    /// `STATUS_MASK` value for the safety bootstrap and the audit. The loop also applies it as
    /// `DriveCtx::status_mask` of every driven unit.
    const STATUS_CRITICAL_MASK: u32;

    /// Device handle for one channel.
    type Channel<'a>: ChannelHandle
    where
        Self: 'a;

    /// Borrow channel `ch`, or `None` when the channel has no device.
    fn channel(&mut self, ch: u8) -> Option<Self::Channel<'_>>;

    /// Sample every channel's STATUS pin; `true` means the pin reads high.
    fn status_levels(&mut self) -> [bool; N];

    /// Monotonic time in microseconds.
    fn now_us(&self) -> u64;

    /// Free-running clock the shutdown stamps and the host lease use, in timer ticks.
    fn clock_ticks(&self) -> u32;

    /// Current time in the trace timestamp domain, in timer ticks.
    ///
    /// Control-state frames are stamped with this value after every driven unit.
    fn trace_now_ticks(&self) -> u64;

    /// Free-running cycle counter, in CPU cycles, that times each scheduler unit.
    fn cycle_count(&self) -> u32;

    /// Wait for the source selected by `wait`.
    ///
    /// `ReceiverOrDeadline` waits on the event receiver, the trace wake and `deadline_us`.
    /// `MaintenanceOnly` waits on `deadline_us` alone. `RunScheduler` and `ProcessRetained`
    /// return `None` immediately. Returns the received event, if any.
    async fn wait(&mut self, wait: HomingWait, deadline_us: u64) -> Option<TmcControlEvent>;

    /// Enter shutdown once; later calls are ignored by the board.
    fn enter_shutdown(&mut self, kind: ShutdownKind);

    /// Step the steppers to a stop, clear `commission_in_flight` and lower every enable pin.
    fn quiesce_all(&mut self, drivers: &mut [ChannelDriver; N]);

    /// Discard queued control events.
    fn drain_events(&mut self);

    /// Drive every channel's enable pin low.
    fn lower_all_enable_pins(&mut self);

    /// Drive the enable pin of channel `ch` low.
    fn lower_enable_pin(&mut self, ch: u8);

    /// Enable the STATUS interrupt of channel `ch`, once its safety bootstrap has run.
    fn enable_status_interrupt(&mut self, ch: u8);

    /// Build the per-unit drive context. The loop overwrites its `status_mask` with
    /// [`Self::STATUS_CRITICAL_MASK`].
    fn drive_ctx<'c>(
        &self,
        now_us: u64,
        homing_snapshot: u8,
        status_asserted: bool,
        config: &'c TmcControlConfig,
    ) -> DriveCtx<'c>;

    /// Copy the maintenance-relevant state of channel `ch`.
    fn maintenance_channel(&self, ch: u8, driver: &ChannelDriver) -> ChannelMaintenanceSnapshot;

    /// Copy the global maintenance-relevant state.
    fn maintenance_extras(&self) -> MaintenanceExtras;

    /// How a parked channel is reported to the host.
    fn park_shutdown(&self, ch: u8, reason: ParkReason) -> ShutdownKind;

    /// Stop the stepper of channel `ch` from the control task; P2 reconciles its timer state
    /// afterwards.
    fn stop_stepper(&mut self, ch: u8);

    /// Perform the stepper-runtime transition that follows a terminal outcome.
    fn apply_stepper_post_action(
        &mut self,
        ch: u8,
        action: StepperPostAction,
        state: &mut DispatchState<'_>,
    );

    /// Emit the terminal commissioning reply for channel `ch`.
    fn emit_terminal_reply(&mut self, ch: u8, reply: ReplyPayload);

    /// Record the emergency-disable trace event for channel `ch`.
    fn trace_emergency_disable(&mut self, ch: u8, status_flags: Result<u32, ()>);

    /// Apply pending trace-mode changes. Runs before the maintenance-arm decision.
    fn service_trace(&mut self);

    /// Emit the control-state trace frame for channel `ch`.
    fn emit_control_state_frame(&mut self, ch: u8, gains: Option<InnerLoopGains>);

    /// Trace work that follows a maintenance unit on channel `ch`.
    async fn trace_after_maintenance(&mut self, ch: u8, driver: &mut ChannelDriver);

    /// Sample closed-loop activation after a commissioning unit on channel `ch`.
    ///
    /// Returns `false` when the channel has no device.
    async fn trace_commission_activation(
        &mut self,
        ch: u8,
        driver: &mut ChannelDriver,
        deadline_us: u64,
    ) -> bool;

    /// Handle one host request on channel `req.channel`.
    ///
    /// Returns `None` when the board entered shutdown and the loop continues.
    async fn handle_request(
        &mut self,
        ch: u8,
        req: TmcRequest,
        commissioning_blocked: bool,
        drivers: &mut [ChannelDriver; N],
    ) -> Option<TmcControlRequestOutcome>;

    /// Reject `req` with the busy reply of its request family while commissioning owns the
    /// motor. The request is not handled otherwise.
    fn reject_commission_wait_request(&mut self, req: &TmcRequest) -> TmcControlRequestOutcome;

    /// Emit the progress reply for commissioning run `oid` entering `phase`.
    fn emit_phase_reply(&mut self, oid: u8, phase: CommissionPhase);

    /// Recompute the runtime velocity scale of channel `ch`.
    fn velocity_scale_refresh(&mut self, ch: u8, runtime: &mut TmcControlRuntime);
}

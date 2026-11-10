//! Shared TMC control runtime for board firmware.
//!
//! The runtime owns board-agnostic TMC control state. Board crates own RTIC
//! resources, SPI handles, GPIO pins, reply macros, shutdown macros, and task
//! spawning.

pub mod actions;
pub mod bootstrap;
mod commission_pending_config;
pub mod commission_poll;
pub mod config;
pub mod containment;
pub mod control_loop;
pub mod dispatch;
pub mod driver;
pub mod helpers;
pub mod lifecycle;
pub mod maintenance;
pub mod pending_config;
pub mod register_dispatch;
pub mod request;
pub mod request_writes;
pub mod scheduler;
pub mod settle;
pub mod signals;
pub mod stall_detector;
pub mod state;
pub mod wake;

#[cfg(test)]
mod register_dispatch_tests;
#[cfg(test)]
pub(crate) mod test_spi;
#[cfg(test)]
mod tests;

pub use crate::commissioning::interlock::fault_interlock_tripped;
pub use actions::{
    BoardAction, BoardActions, ScheduledCommissionTickAction, ShutdownReason, StepperAction,
    TmcControlRequestOutcome, TmcControlRequestTail, push_action,
};
pub use bootstrap::{
    TmcSafetyBootstrapFailure, TmcSafetyBootstrapStage, bootstrap_tmc_safety,
    first_tmc_safety_bootstrap_failure,
};
pub use commission_poll::{
    AbsoluteWaitAction, COMMISSION_WAIT_SLICE_US, CommissionPollDriver,
    CommissionWaitRequestDisposition, FORCED_READY_YIELD_US, MAX_CONSECUTIVE_READY_POLLS,
    PollDriverAction, classify_absolute_wait, classify_wait_request, nonterminal_continuation,
};
pub use config::{TmcControlConfig, TmcControlHomingRefs, TmcControlStateRefs};
pub use control_loop::{
    ChannelHandle, ControlBoard, MaintenanceExtras, ShutdownKind, TmcControlLoop,
};
pub use driver::{
    AuditResult, BootstrapStep, ChannelDriver, CommissionNext, DriveCtx, DriverPhase, ParkReason,
    UnitOutcome,
};
pub use request::{TmcPreRequestDisposition, TmcRequestBoard};
pub use scheduler::{
    ChannelMode, ChannelScheduler, MAINTENANCE_PERIOD_US, MaintenanceArm, MaintenanceArmStats,
    MaintenanceGroup, STATUS_AUDIT_PERIOD_US, SourceStats, Unit, UnitClass,
};
pub use signals::TmcControlSignals;
pub use state::{
    EmergencyDisableFault, HomingClockWindow, HomingMaintenanceResult, TmcControlRuntime,
    TmcControlTraceState, TmcControlTraceTick, classify_emergency_disable_fault,
    combine_emergency_disable_fault, homing_clamp_due, homing_clamp_lead_ticks,
    is_adc_current_clipped,
};

/// Slow-control ticks to wait before clearing settled PID error sums.
pub const HOLD_SETTLE_DELAY_MS: u8 = 100;

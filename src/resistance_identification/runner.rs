//! Shared register-sequenced resistance-identification runner.
//!
//! Commissioning drives it with [`ResistanceRunMode::CommissioningManagedEnable`]; the
//! `FOCI_RESISTANCE_TEST` diagnostic drives it with [`ResistanceRunMode::ExternallyArmed`].

use super::profile::ResistanceProfile;
use super::types::{ResistanceCurrentEvidence, ResistanceError, ResistanceRunResult};

pub use super::state::{ResistancePoll, ResistanceRunner, ResistanceTimingEvidence};

/// How the runner manages the TMC4671 enable pin during the sweep.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum ResistanceRunMode {
    /// Commissioning owns the enable pin and may assert it for the sweep.
    CommissioningManagedEnable,
    /// The motor is already armed and enabled by the normal lifecycle path;
    /// the runner must not touch the enable pin.
    ExternallyArmed,
}

/// Terminal resistance-run outcome with current evidence retained on failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct ResistanceRunTerminal {
    result: Result<ResistanceRunResult, ResistanceError>,
    current: ResistanceCurrentEvidence,
}

impl ResistanceRunTerminal {
    /// Return the measurement result or terminal error.
    pub const fn result(self) -> Result<ResistanceRunResult, ResistanceError> {
        self.result
    }

    /// Return current evidence retained through restoration.
    #[must_use]
    pub const fn current(self) -> ResistanceCurrentEvidence {
        self.current
    }
}

/// Error returned by backend register I/O during resistance identification.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum ResistanceBackendError {
    /// SPI transaction failed.
    Spi,
    /// The motor is not armed for open-loop voltage.
    NotArmed,
}

/// Board glue the runner needs to sequence a resistance run.
///
/// The diagnostic adapter implements [`set_enable_pin`](Self::set_enable_pin)
/// as a no-op and uses [`ResistanceRunMode::ExternallyArmed`]; the
/// commissioning adapter manages the enable pin and uses
/// [`ResistanceRunMode::CommissioningManagedEnable`].
#[allow(async_fn_in_trait)]
pub trait ResistanceBackend {
    /// Read a raw TMC4671 register by 7-bit address.
    async fn read_register(&mut self, addr: u8) -> Result<u32, ResistanceBackendError>;
    /// Write a raw TMC4671 register by 7-bit address.
    async fn write_register(&mut self, addr: u8, value: u32) -> Result<(), ResistanceBackendError>;
    /// Clear `STATUS_FLAGS`. The raw-address writer cannot name that register; the permit proves
    /// the caller consulted the fault interlock (see `commissioning::interlock`).
    async fn clear_status_flags(
        &mut self,
        permit: &impl foci_tmc4671::spi::StatusClearPermit,
    ) -> Result<(), ResistanceBackendError>;
    /// Delay for the given number of milliseconds.
    async fn delay_ms(&mut self, ms: u64);
    /// Monotonic microsecond timestamp.
    fn elapsed_us(&self) -> u64;
    /// Set the TMC4671 enable pin. No-op in [`ResistanceRunMode::ExternallyArmed`].
    fn set_enable_pin(&mut self, enabled: bool);
    /// True when a fault is latched, a disable is pending, or the STATUS pin
    /// is asserted; checked before the setup-step `STATUS_FLAGS` clear.
    fn interlock_tripped(&self) -> bool;
    /// Synchronously lower the physical power stage before any cleanup I/O.
    fn trip_power_stage(&mut self);
    /// Whether the motor is already armed and enabled for open-loop voltage.
    fn is_armed_for_open_loop_voltage(&self) -> bool;
    /// The board's resistance-identification profile.
    fn profile(&self) -> ResistanceProfile;
    /// Encoder counts per revolution, used to wrap the encoder-move delta.
    fn encoder_counts_per_rev(&self) -> u32;
    /// This channel's feedback wiring.
    fn feedback_config(&self) -> crate::config::FeedbackConfig;
    /// Whether ADC current-offset calibration is ready.
    fn adc_offsets_ready(&self) -> bool;
    /// How to turn a raw `ADC_VM` count into bus millivolts, or `None` when the board has
    /// not captured an `ADC_VM` offset; the runner then runs the unscaled ladder.
    fn bus_voltage_sense(&self) -> Option<super::bus_voltage::BusVoltageSense>;
}

/// Run the shared resistance-identification sweep.
///
/// Sequences power-stage setup, a fixed two-axis voltage sweep, the fixed-point fit,
/// and a safe-state restore.
///
/// # Terminal failures
///
/// Failures are returned through [`ResistanceRunTerminal::result`], while
/// [`ResistanceRunTerminal::current`] retains current evidence collected before
/// or during restoration.
///
/// - [`ResistanceError::NotAdcReady`] when ADC offsets are not ready.
/// - [`ResistanceError::NotArmed`] in [`ResistanceRunMode::ExternallyArmed`]
///   when the motor is not armed for open-loop voltage.
/// - [`ResistanceError::OutOfBoundsParameter`] in
///   [`ResistanceRunMode::ExternallyArmed`] when the saved operational voltage
///   limit cannot cover the profile's full sweep authority.
/// - [`ResistanceError::InvalidMotorType`] when `MOTOR_TYPE` is not the
///   two-phase stepper type.
/// - [`ResistanceError::BusVoltageOutOfRange`] when the bus reading is at or below the
///   captured offset or outside 18 to 60 V.
/// - [`ResistanceError::UnsupportedProfile`] when the fixed profile would exceed
///   the per-window or total energized-exposure budget.
/// - [`ResistanceError::WrongPowerStage`] when the power-stage readback does not
///   match the profile.
/// - [`ResistanceError::PeakCurrentExceeded`] when an individual energized
///   current sample exceeds the profile ceiling.
/// - [`ResistanceError::BackendIo`] when a backend register transaction fails.
/// - Any fit/evaluation error produced by the resumable runner.
///
/// All errors except the entry pre-checks and pre-energize validations
/// ([`ResistanceError::NotAdcReady`], [`ResistanceError::NotArmed`],
/// [`ResistanceError::OutOfBoundsParameter`], [`ResistanceError::InvalidMotorType`],
/// [`ResistanceError::BusVoltageOutOfRange`], and [`ResistanceError::UnsupportedProfile`])
/// restore safe TMC4671 state before returning.
pub async fn run_resistance_identification<B: ResistanceBackend>(
    backend: &mut B,
    mode: ResistanceRunMode,
) -> ResistanceRunTerminal {
    let mut logical_now_us = backend.elapsed_us();
    let profile = backend.profile();
    let mut runner = match ResistanceRunner::new(mode, profile, logical_now_us) {
        Ok(runner) => runner,
        Err(error) => {
            return ResistanceRunTerminal {
                result: Err(error),
                current: ResistanceCurrentEvidence::new(profile.max_expected_current_count),
            };
        }
    };
    loop {
        match runner.poll(backend, logical_now_us).await {
            ResistancePoll::ReadyNow => {}
            ResistancePoll::At(deadline_us) => {
                let delay_us = deadline_us.saturating_sub(logical_now_us);
                backend.delay_ms(delay_us.div_ceil(1_000)).await;
                logical_now_us = backend.elapsed_us().max(deadline_us);
            }
            ResistancePoll::Complete(result) => {
                return ResistanceRunTerminal {
                    result,
                    current: runner.current_evidence(),
                };
            }
        }
    }
}

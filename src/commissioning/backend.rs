//! Hardware backend capability traits for commissioning.

use core::convert::Infallible;
use core::marker::PhantomData;

use crate::commissioning::current_limit::LimitWrite;
use crate::commissioning::pending_config::{PendingConfigItem, PendingConfigSink};
use crate::config::TmcConfig;
use embedded_hal::digital::OutputPin;
use embedded_hal_async::spi::{ErrorType, SpiDevice};
use foci_tmc4671::current_limit::PidTorqueFluxLimit;
use foci_tmc4671::registers::{ABN_DECODER_COUNT, MotorTypeNPolePairs, ReadableRegister, Register};
use foci_tmc4671::spi::{SpiError, StatusClearPermit, Tmc4671Spi};

/// Register I/O capability for TMC4671 commissioning operations.
#[allow(async_fn_in_trait)]
pub trait CommissionRegisterIo {
    type Error;

    async fn read_register(&mut self, reg: impl ReadableRegister) -> Result<u32, Self::Error>;

    /// Read one register for a fixed-rate capture observation.
    async fn read_capture_register(&mut self, reg: Register) -> Result<u32, Self::Error> {
        self.read_register(reg).await
    }

    /// Read two TMC4671 registers for one capture observation.
    async fn read_register_pair(
        &mut self,
        first: Register,
        second: Register,
    ) -> Result<(u32, u32), Self::Error> {
        let first = self.read_register(first).await?;
        let second = self.read_register(second).await?;
        Ok((first, second))
    }

    async fn write_register(&mut self, reg: Register, val: u32) -> Result<(), Self::Error>;

    /// Clear `STATUS_FLAGS`, the only path that may write that register.
    ///
    /// The permit proves the caller owns the clear's preconditions; see
    /// `commissioning::interlock` and `tmc_control::bootstrap`.
    async fn clear_status_flags(
        &mut self,
        permit: &impl StatusClearPermit,
    ) -> Result<(), Self::Error>;

    /// Write `PID_TORQUE_FLUX_LIMITS`, the only path that may touch that register.
    async fn write_torque_flux_limit(&mut self, limit: LimitWrite) -> Result<(), Self::Error>;

    /// Write a register, read it back, and compare against `val`.
    ///
    /// Production board implementations and production-semantic test backends
    /// must preserve the `Tmc4671Spi` retry policy.
    async fn write_register_verified(&mut self, reg: Register, val: u32)
    -> Result<(), Self::Error>;

    /// Read a register and compare against `expected`.
    ///
    /// Production board implementations and production-semantic test backends
    /// must preserve the `Tmc4671Spi` retry policy.
    async fn read_register_verified(
        &mut self,
        reg: Register,
        expected: u32,
    ) -> Result<u32, Self::Error>;
}

/// Result of one existing register await with measured monotonic wall time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimedRegisterIo<T> {
    pub result: T,
    /// Time spent inside the register-operation await, in microseconds.
    pub wall_us: u32,
    /// Whether elapsed-time subtraction or narrowing could not be represented.
    pub overflowed: bool,
}

#[cfg(test)]
pub(crate) async fn timed_read_register<B>(
    backend: &mut B,
    reg: Register,
) -> TimedRegisterIo<Result<u32, B::Error>>
where
    B: CommissioningBackend,
{
    let start_us = backend.elapsed_us();
    let result = backend.read_register(reg).await;
    let end_us = backend.elapsed_us();
    let (wall_us, overflowed) = measured_wall_us(start_us, end_us);
    TimedRegisterIo {
        result,
        wall_us,
        overflowed,
    }
}

/// Read two registers as one backend operation and measure its wall time.
pub async fn timed_read_register_pair<B>(
    backend: &mut B,
    first: Register,
    second: Register,
) -> TimedRegisterIo<Result<(u32, u32), B::Error>>
where
    B: CommissioningBackend,
{
    let start_us = backend.elapsed_us();
    let result = backend.read_register_pair(first, second).await;
    let end_us = backend.elapsed_us();
    let (wall_us, overflowed) = measured_wall_us(start_us, end_us);
    TimedRegisterIo {
        result,
        wall_us,
        overflowed,
    }
}

#[cfg(test)]
pub(crate) async fn timed_write_register<B>(
    backend: &mut B,
    reg: Register,
    value: u32,
) -> TimedRegisterIo<Result<(), B::Error>>
where
    B: CommissioningBackend,
{
    let start_us = backend.elapsed_us();
    let result = backend.write_register(reg, value).await;
    let end_us = backend.elapsed_us();
    let (wall_us, overflowed) = measured_wall_us(start_us, end_us);
    TimedRegisterIo {
        result,
        wall_us,
        overflowed,
    }
}

fn measured_wall_us(start_us: u64, end_us: u64) -> (u32, bool) {
    let Some(wall_us) = end_us.checked_sub(start_us) else {
        return (0, true);
    };
    match u32::try_from(wall_us) {
        Ok(wall_us) => (wall_us, false),
        Err(_) => (u32::MAX, true),
    }
}

/// Explicit motor lifecycle side effects used by commissioning.
pub trait CommissionMotorControl {
    /// Store the chip-verified `MOTOR_TYPE_N_POLE_PAIRS` sentinel checked by `arm_motor_electrical`.
    fn store_motor_sentinel(&self, _value: u32) {}

    fn set_enable_pin(&mut self, state: bool);

    /// True when a fault is latched, a disable is pending, or the STATUS pin
    /// is asserted. Checked before every non-bootstrap `STATUS_FLAGS` clear
    /// and before every enable-pin assertion outside the calibration phases.
    fn interlock_tripped(&self) -> bool;

    /// Record a motor lifecycle flag transition at the exact mutation site.
    fn record_lifecycle(
        &mut self,
        _flag: crate::commissioning::lifecycle::LifecycleFlag,
        _value: bool,
    ) {
    }

    /// Persist the outcome of a safe-state restore pass.
    ///
    /// `timestamp_ms` is a board-monotonic millisecond timestamp.
    fn record_safe_state_report(
        &mut self,
        _report: crate::tmc_safe_state::SafeStateRestoreReport,
        _timestamp_ms: u32,
    ) {
    }
}

/// Encoder sampling capability used by inner and outer commissioning.
#[allow(async_fn_in_trait)]
pub trait CommissionEncoderRead: CommissionRegisterIo {
    /// Read the current ABN encoder position, in quadrature counts.
    async fn read_mechanical_encoder_position_counts(&mut self) -> u32;

    /// Read the current ABN encoder position in counts and preserve read failures.
    async fn try_read_mechanical_encoder_position_counts(&mut self) -> Result<u32, Self::Error> {
        Ok(self.read_mechanical_encoder_position_counts().await)
    }
}

/// Cooperative timing and shutdown checks for the commissioning engine.
#[allow(async_fn_in_trait)]
pub trait CommissionTiming {
    /// Microseconds since an arbitrary reference point; strictly monotonic across a session.
    fn elapsed_us(&self) -> u64;

    fn is_shutdown_requested(&self) -> bool;

    /// Cumulative analog and USB interference counters (see `capture_interference`); the
    /// default reports none.
    fn interference_snapshot(&self) -> crate::capture_interference::InterferenceSnapshot {
        crate::capture_interference::InterferenceSnapshot::default()
    }

    /// Suppresses analog sampling until `deadline_us` on the `elapsed_us` clock; the default
    /// does nothing.
    fn defer_analog_until(&self, _deadline_us: u64) {}

    /// Cooperative microsecond delay that yields to higher-priority tasks.
    ///
    /// Implementations must override; the default panics.
    async fn delay_us(&mut self, _us: u32) {
        panic!(
            "CommissioningBackend impl missing delay_us override; \
             firmware-side cooperative waits would not yield"
        );
    }
}

/// Whether any board-owned shutdown signal (disable request, lease expiry, shutdown, fault) is active.
pub const fn shutdown_requested_from(
    disable_signal: bool,
    lease_expired: bool,
    shutdown_active: bool,
    fault_active: bool,
) -> bool {
    disable_signal || lease_expired || shutdown_active || fault_active
}

/// Board and channel configuration values consumed by commissioning.
pub trait CommissionBoardConfig {
    fn current_limit(&self) -> PidTorqueFluxLimit;

    fn pwm_maxcnt(&self) -> u16;

    fn bbm_register(&self) -> u32;

    fn dsadc_mdec_register(&self) -> u32;

    /// Test excitation voltage magnitude.
    fn excitation_voltage(&self) -> u16;

    fn tmc_config(&self) -> &TmcConfig;

    /// The channel's captured `ADC_VM` offset, if the board sampled one at init.
    fn adc_vm_offset(&self) -> Option<crate::state::tmc::AdcVmOffsetSnapshot>;

    fn feedback_config(&self) -> crate::config::FeedbackConfig;

    /// Host-configured torque filter cutoff, including explicit zero disable.
    fn configured_torque_filter_hz(&self) -> Option<u16> {
        None
    }

    /// Host-configured flux filter cutoff, including explicit zero disable.
    fn configured_flux_filter_hz(&self) -> Option<u16> {
        None
    }

    /// Published TMC4671 position units per physical emitted pulse.
    ///
    /// Returns `None` until the complete motion scale has been configured.
    fn configured_physical_step_width(&self) -> Option<u32>;

    fn mechanical_encoder_quadrature_counts_per_rev(&self) -> u32;

    /// Configured motor electrical pole-pair count.
    ///
    /// Zero means not yet calibrated; callers must treat that as a failure.
    fn motor_pole_pairs(&self) -> u16;

    /// Whether ADC current-offset calibration has been established.
    fn adc_offsets_ready(&self) -> bool;

    fn operational_velocity_limit(&self) -> u32;

    fn operational_voltage_limit(&self) -> u32;

    /// Configured stall-detection threshold, in position-error units.
    ///
    /// Zero means unconfigured.
    fn stall_threshold_units(&self) -> u32 {
        0
    }

    /// Configured velocity feedforward gain, in permille (1000 = unity), or
    /// zero when the channel's velocity feedforward is not enabled.
    fn velocity_feedforward_gain_permille(&self) -> u32 {
        0
    }
}

/// Commissioning trace emission capability.
pub trait CommissionTrace {
    fn record_commission_trace_event(
        &mut self,
        _event: crate::trace::events::CommissionTraceEvent,
    ) {
    }
}

/// Connect-time configuration drain capability.
#[allow(async_fn_in_trait)]
pub trait CommissionPendingConfig {
    /// Push every recorded-but-unapplied configuration item to the TMC4671.
    ///
    /// # Errors
    ///
    /// Returns the [`PendingConfigItem`] whose write failed. That item's
    /// pending bit stays set so a later drain retries it.
    async fn drain_pending_config(
        &mut self,
        sink: PendingConfigSink<'_>,
    ) -> Result<(), PendingConfigItem>;
}

/// Board-specific hooks used by [`SharedCommissioningBackend`].
#[allow(async_fn_in_trait)]
pub trait CommissionBackendHooks {
    fn commission_tmc_config() -> &'static TmcConfig;

    /// Board-specific per-channel feedback wiring, indexed by channel.
    fn commission_feedback_configs() -> &'static [crate::config::FeedbackConfig];

    fn commission_elapsed_us() -> u64;

    fn commission_is_shutdown_requested() -> bool;

    async fn commission_delay_us(us: u32);

    fn record_commission_trace_event(
        _channel: u8,
        _event: crate::trace::events::CommissionTraceEvent,
    ) {
    }
}

/// Shared production commissioning backend core used by board crates.
pub struct SharedCommissioningBackend<'a, Spi, Pin, Hooks> {
    channel: u8,
    pub(crate) tmc: &'a mut Tmc4671Spi<Spi>,
    enable_pin: &'a mut Pin,
    pub(crate) tmc_state: &'static crate::state::tmc::TmcChannelState,
    _hooks: PhantomData<fn() -> Hooks>,
}

impl<Spi, Pin, Hooks> SharedCommissioningBackend<'_, Spi, Pin, Hooks> {
    /// Raw access to the TMC4671 SPI driver for the per-channel driver's bootstrap, status audit
    /// and maintenance work.
    pub fn tmc_spi(&mut self) -> &mut Tmc4671Spi<Spi> {
        self.tmc
    }

    /// The runtime state of the TMC channel this backend drives.
    pub fn tmc_state(&self) -> &'static crate::state::tmc::TmcChannelState {
        self.tmc_state
    }
}

impl<'a, Spi, Pin, Hooks> SharedCommissioningBackend<'a, Spi, Pin, Hooks> {
    /// Create a shared commissioning backend from board-owned hardware handles.
    #[must_use]
    pub fn new(
        channel: u8,
        tmc: &'a mut Tmc4671Spi<Spi>,
        enable_pin: &'a mut Pin,
        tmc_state: &'static crate::state::tmc::TmcChannelState,
    ) -> Self {
        Self {
            channel,
            tmc,
            enable_pin,
            tmc_state,
            _hooks: PhantomData,
        }
    }
}

impl<Spi, Pin, Hooks> CommissionRegisterIo for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Spi: SpiDevice<u8> + embedded_hal::spi::SpiDevice<u8>,
{
    type Error = SpiError<<Spi as ErrorType>::Error>;

    async fn read_register(&mut self, reg: impl ReadableRegister) -> Result<u32, Self::Error> {
        self.tmc.read_register(reg).await
    }

    fn read_capture_register(
        &mut self,
        reg: Register,
    ) -> impl core::future::Future<Output = Result<u32, Self::Error>> {
        core::future::ready(self.tmc.read_register_blocking(reg))
    }

    fn read_register_pair(
        &mut self,
        first: Register,
        second: Register,
    ) -> impl core::future::Future<Output = Result<(u32, u32), Self::Error>> {
        core::future::ready(self.tmc.read_register_pair_blocking(first, second))
    }

    async fn write_register(&mut self, reg: Register, val: u32) -> Result<(), Self::Error> {
        self.tmc.write_register(reg, val).await
    }

    async fn write_torque_flux_limit(&mut self, limit: LimitWrite) -> Result<(), Self::Error> {
        self.tmc.write_torque_flux_limit(limit.limit()).await
    }

    async fn clear_status_flags(
        &mut self,
        permit: &impl StatusClearPermit,
    ) -> Result<(), Self::Error> {
        self.tmc.clear_status_flags(permit).await
    }

    async fn write_register_verified(
        &mut self,
        reg: Register,
        val: u32,
    ) -> Result<(), Self::Error> {
        self.tmc.write_register_verified(reg, val).await
    }

    async fn read_register_verified(
        &mut self,
        reg: Register,
        expected: u32,
    ) -> Result<u32, Self::Error> {
        self.tmc.read_register_verified(reg, expected).await
    }
}

impl<Spi, Pin, Hooks> CommissionEncoderRead for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Spi: SpiDevice<u8> + embedded_hal::spi::SpiDevice<u8>,
{
    async fn read_mechanical_encoder_position_counts(&mut self) -> u32 {
        self.tmc.read_register(ABN_DECODER_COUNT).await.unwrap_or(0)
    }

    async fn try_read_mechanical_encoder_position_counts(&mut self) -> Result<u32, Self::Error> {
        self.tmc.read_register(ABN_DECODER_COUNT).await
    }
}

impl<Spi, Pin, Hooks> CommissionMotorControl for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Pin: OutputPin<Error = Infallible>,
{
    fn store_motor_sentinel(&self, value: u32) {
        self.tmc_state
            .arming
            .motor_sentinel
            .store(value, core::sync::atomic::Ordering::Relaxed);
    }

    fn set_enable_pin(&mut self, state: bool) {
        if state {
            let _ = self.enable_pin.set_high();
        } else {
            let _ = self.enable_pin.set_low();
        }
        self.tmc_state
            .arming
            .enable_pin_asserted
            .store(state, core::sync::atomic::Ordering::Relaxed);
    }

    fn interlock_tripped(&self) -> bool {
        crate::commissioning::interlock::fault_interlock_tripped(self.tmc_state)
    }

    fn record_safe_state_report(
        &mut self,
        report: crate::tmc_safe_state::SafeStateRestoreReport,
        timestamp_ms: u32,
    ) {
        use core::sync::atomic::Ordering::Relaxed;

        let tmc = self.tmc_state;
        let last_pass_failed = report.failed_writes > 0;
        tmc.arming.safe_state_incomplete.store(true, Relaxed);
        tmc.arming
            .safe_state_last_pass_failed
            .store(last_pass_failed, Relaxed);
        tmc.arming
            .safe_state_failed_writes
            .store(report.failed_writes, Relaxed);
        tmc.arming
            .safe_state_first_failed_register
            .store(report.first_failed_register.unwrap_or(0xFF), Relaxed);
        tmc.arming
            .safe_state_first_failed_sub_addr
            .store(report.first_failed_sub_addr.unwrap_or(0xFF), Relaxed);
        tmc.arming
            .safe_state_failure_timestamp_ms
            .store(timestamp_ms, Relaxed);
        tmc.arming.safe_state_pass_count.store(
            tmc.arming
                .safe_state_pass_count
                .load(Relaxed)
                .saturating_add(1),
            Relaxed,
        );
    }
}

impl<Spi, Pin, Hooks> CommissionBoardConfig for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Hooks: CommissionBackendHooks,
{
    fn current_limit(&self) -> PidTorqueFluxLimit {
        self.tmc_state
            .limits
            .load_current_limit(core::sync::atomic::Ordering::Relaxed)
    }

    fn pwm_maxcnt(&self) -> u16 {
        Hooks::commission_tmc_config().pwm_maxcnt
    }

    fn bbm_register(&self) -> u32 {
        Hooks::commission_tmc_config().bbm_register()
    }

    fn dsadc_mdec_register(&self) -> u32 {
        Hooks::commission_tmc_config().dsadc_mdec_register()
    }

    fn excitation_voltage(&self) -> u16 {
        Hooks::commission_tmc_config().excitation_voltage
    }

    fn tmc_config(&self) -> &TmcConfig {
        Hooks::commission_tmc_config()
    }

    fn adc_vm_offset(&self) -> Option<crate::state::tmc::AdcVmOffsetSnapshot> {
        self.tmc_state.commissioning.adc_vm_offset_snapshot()
    }

    fn feedback_config(&self) -> crate::config::FeedbackConfig {
        Hooks::commission_feedback_configs()[self.channel as usize]
    }

    fn configured_torque_filter_hz(&self) -> Option<u16> {
        self.tmc_state
            .host_config
            .torque_filter_hz
            .load(core::sync::atomic::Ordering::Relaxed)
    }

    fn configured_flux_filter_hz(&self) -> Option<u16> {
        self.tmc_state
            .host_config
            .flux_filter_hz
            .load(core::sync::atomic::Ordering::Relaxed)
    }

    fn configured_physical_step_width(&self) -> Option<u32> {
        self.tmc_state.motion_scale.physical_step_width()
    }

    fn mechanical_encoder_quadrature_counts_per_rev(&self) -> u32 {
        self.tmc_state
            .motion_scale
            .encoder_ppr
            .load(core::sync::atomic::Ordering::Relaxed)
            .saturating_mul(4)
    }

    fn motor_pole_pairs(&self) -> u16 {
        MotorTypeNPolePairs::from(
            self.tmc_state
                .arming
                .motor_sentinel
                .load(core::sync::atomic::Ordering::Relaxed),
        )
        .n_pole_pairs()
    }

    fn adc_offsets_ready(&self) -> bool {
        self.tmc_state
            .arming
            .motor_sentinel
            .load(core::sync::atomic::Ordering::Relaxed)
            != 0
    }

    fn operational_velocity_limit(&self) -> u32 {
        self.tmc_state
            .host_config
            .velocity_limit_cfg
            .load(core::sync::atomic::Ordering::Relaxed)
    }

    fn operational_voltage_limit(&self) -> u32 {
        self.tmc_state
            .host_config
            .voltage_limit_cfg
            .load(core::sync::atomic::Ordering::Relaxed)
    }

    fn stall_threshold_units(&self) -> u32 {
        self.tmc_state
            .homing
            .stall_ceiling_units
            .load(core::sync::atomic::Ordering::Relaxed)
    }

    fn velocity_feedforward_gain_permille(&self) -> u32 {
        let channel = self.tmc_state;
        if channel
            .feedforward
            .velocity_feedforward
            .load(core::sync::atomic::Ordering::Relaxed)
        {
            u32::from(
                channel
                    .feedforward
                    .velocity_feedforward_gain_permille
                    .load(core::sync::atomic::Ordering::Relaxed),
            )
        } else {
            0
        }
    }
}

impl<Spi, Pin, Hooks> CommissionTiming for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Hooks: CommissionBackendHooks,
{
    fn elapsed_us(&self) -> u64 {
        Hooks::commission_elapsed_us()
    }

    fn is_shutdown_requested(&self) -> bool {
        Hooks::commission_is_shutdown_requested()
    }

    fn interference_snapshot(&self) -> crate::capture_interference::InterferenceSnapshot {
        crate::capture_interference::CAPTURE_INTERFERENCE.snapshot()
    }

    fn defer_analog_until(&self, deadline_us: u64) {
        crate::capture_interference::CAPTURE_INTERFERENCE.defer_analog_until(deadline_us);
    }

    async fn delay_us(&mut self, us: u32) {
        Hooks::commission_delay_us(us).await;
    }
}

impl<Spi, Pin, Hooks> CommissionTrace for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Hooks: CommissionBackendHooks,
{
    fn record_commission_trace_event(&mut self, event: crate::trace::events::CommissionTraceEvent) {
        Hooks::record_commission_trace_event(self.channel, event);
    }
}

/// Complete commissioning backend capability bundle.
pub trait CommissioningBackend:
    CommissionRegisterIo
    + CommissionMotorControl
    + CommissionEncoderRead
    + CommissionTiming
    + CommissionBoardConfig
    + CommissionTrace
    + CommissionPendingConfig
{
}

impl<T> CommissioningBackend for T where
    T: CommissionRegisterIo
        + CommissionMotorControl
        + CommissionEncoderRead
        + CommissionTiming
        + CommissionBoardConfig
        + CommissionTrace
        + CommissionPendingConfig
{
}

#[cfg(test)]
mod tests {
    use super::*;

    use core::convert::Infallible;
    use core::sync::atomic::{
        AtomicBool, AtomicU8, AtomicU16, AtomicU32, AtomicU64, Ordering::Relaxed,
    };

    use embedded_hal_async::spi::Operation;
    use foci_firmware_macros::fixture_test;
    use foci_tmc4671::registers::PID_POSITION_TARGET;
    use std::sync::Mutex;
    use std::vec::Vec;

    use crate::commissioning::types::EngineKind;
    use crate::trace::events::{
        CommissionTraceEvent, EVENT_COMMISSION_PHASE_START, TraceEventLevel,
    };

    #[test]
    fn shutdown_requested_from_false_when_all_clear() {
        assert!(!shutdown_requested_from(false, false, false, false));
    }

    #[test]
    fn shutdown_requested_from_true_when_disable_signal_set() {
        assert!(shutdown_requested_from(true, false, false, false));
    }

    #[test]
    fn shutdown_requested_from_true_when_lease_expired() {
        assert!(shutdown_requested_from(false, true, false, false));
    }

    #[test]
    fn shutdown_requested_from_true_when_shutdown_active() {
        assert!(shutdown_requested_from(false, false, true, false));
    }

    #[test]
    fn shutdown_requested_from_true_when_fault_active() {
        assert!(shutdown_requested_from(false, false, false, true));
    }

    static TEST_LOCK: Mutex<()> = Mutex::new(());
    static TEST_TMC_STATE: crate::state::tmc::TmcChannelState =
        crate::state::tmc::TmcChannelState::new();
    static TEST_CONFIG: TmcConfig = TmcConfig {
        pwm_maxcnt: 3999,
        tmc_clock_hz: 25_000_000,
        bbm_h: 10,
        bbm_l: 10,
        dsadc_mdec_a: 331,
        dsadc_mdec_b: 331,
        adc_i_select: crate::config::ADC_I_SELECT_UX_I0_V_I2_WY_I1,
        excitation_voltage: 512,
        electrical_model_theta_e_us: 160,
        current_validation_flux_max_encoder_delta_counts: 4,
        current_validation_torque_max_encoder_delta_counts: 16,
        resistance_max_expected_current_count: 1600,
        resistance_scale_metadata_validated: false,
        current_scale_ma_per_lsb: 1.155,
        max_run_current_ma: 10_000,
        vm_divider_high_ohms: 71_500,
        vm_divider_low_ohms: 1_500,
        vm_adc_reference_millivolts: 2_500,
        vm_adc_center_counts: 32_767,
    };
    static TEST_FEEDBACK_CONFIGS: [crate::config::FeedbackConfig; 8] = {
        let mut configs = [crate::config::FeedbackConfig::abn_abn(); 8];
        configs[3] = crate::config::FeedbackConfig {
            phi_e_source: crate::config::FeedbackSource::Analog,
            position_source: crate::config::FeedbackSource::Abn,
        };
        configs
    };
    static ELAPSED_US: AtomicU64 = AtomicU64::new(0);
    static SHUTDOWN_REQUESTED: AtomicBool = AtomicBool::new(false);
    static LAST_DELAY_US: AtomicU32 = AtomicU32::new(0);
    static LAST_TRACE_CHANNEL: AtomicU8 = AtomicU8::new(u8::MAX);
    static LAST_TRACE_EVENT_ID: AtomicU16 = AtomicU16::new(0);
    #[derive(Default)]
    struct RecordingSpi {
        writes: Vec<(u8, u32)>,
        read_addrs: Vec<u8>,
    }

    impl embedded_hal_async::spi::ErrorType for RecordingSpi {
        type Error = Infallible;
    }

    impl embedded_hal_async::spi::SpiDevice<u8> for RecordingSpi {
        fn transaction(
            &mut self,
            operations: &mut [Operation<'_, u8>],
        ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
            core::future::ready({
                for operation in operations {
                    match operation {
                        Operation::Write(buf) if buf.len() == 5 && (buf[0] & 0x80) != 0 => {
                            let addr = buf[0] & 0x7F;
                            let value = u32::from_be_bytes([buf[1], buf[2], buf[3], buf[4]]);
                            self.writes.push((addr, value));
                        }
                        Operation::Write(buf) if buf.len() == 1 => self.read_addrs.push(buf[0]),
                        Operation::Read(buf) => {
                            buf.fill(0);
                        }
                        _ => {}
                    }
                }
                Ok(())
            })
        }
    }

    impl embedded_hal::spi::SpiDevice<u8> for RecordingSpi {
        fn transaction(&mut self, operations: &mut [Operation<'_, u8>]) -> Result<(), Self::Error> {
            for operation in operations {
                match operation {
                    Operation::Write(buf) if buf.len() == 5 && (buf[0] & 0x80) != 0 => {
                        let addr = buf[0] & 0x7F;
                        let value = u32::from_be_bytes([buf[1], buf[2], buf[3], buf[4]]);
                        self.writes.push((addr, value));
                    }
                    Operation::Write(buf) if buf.len() == 1 => self.read_addrs.push(buf[0]),
                    Operation::Read(buf) => {
                        buf.fill(0);
                    }
                    _ => {}
                }
            }
            Ok(())
        }
    }

    #[derive(Default)]
    struct RecordingPin {
        is_high: bool,
    }

    impl embedded_hal::digital::ErrorType for RecordingPin {
        type Error = Infallible;
    }

    impl embedded_hal::digital::OutputPin for RecordingPin {
        fn set_low(&mut self) -> Result<(), Self::Error> {
            self.is_high = false;
            Ok(())
        }

        fn set_high(&mut self) -> Result<(), Self::Error> {
            self.is_high = true;
            Ok(())
        }
    }

    struct RecordingHooks;

    impl CommissionBackendHooks for RecordingHooks {
        fn commission_tmc_config() -> &'static TmcConfig {
            &TEST_CONFIG
        }

        fn commission_feedback_configs() -> &'static [crate::config::FeedbackConfig] {
            &TEST_FEEDBACK_CONFIGS
        }

        fn commission_elapsed_us() -> u64 {
            ELAPSED_US.load(Relaxed)
        }

        fn commission_is_shutdown_requested() -> bool {
            SHUTDOWN_REQUESTED.load(Relaxed)
        }

        async fn commission_delay_us(us: u32) {
            LAST_DELAY_US.store(us, Relaxed);
        }

        fn record_commission_trace_event(channel: u8, event: CommissionTraceEvent) {
            LAST_TRACE_CHANNEL.store(channel, Relaxed);
            LAST_TRACE_EVENT_ID.store(event.event_id, Relaxed);
        }
    }

    fn reset_hooks() {
        ELAPSED_US.store(0, Relaxed);
        SHUTDOWN_REQUESTED.store(false, Relaxed);
        LAST_DELAY_US.store(0, Relaxed);
        LAST_TRACE_CHANNEL.store(u8::MAX, Relaxed);
        LAST_TRACE_EVENT_ID.store(0, Relaxed);
        TEST_TMC_STATE.arming.motor_sentinel.store(0, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_incomplete
            .store(false, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_last_pass_failed
            .store(false, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_failed_writes
            .store(0, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_first_failed_register
            .store(0xFF, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_first_failed_sub_addr
            .store(0xFF, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_failure_timestamp_ms
            .store(0, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_pass_count
            .store(0, Relaxed);
    }

    #[fixture_test]
    fn set_enable_pin_updates_enable_pin_asserted() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();
        TEST_TMC_STATE
            .arming
            .enable_pin_asserted
            .store(false, Relaxed);

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let mut backend =
            SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
                0,
                &mut tmc,
                &mut enable_pin,
                &TEST_TMC_STATE,
            );

        backend.set_enable_pin(true);
        assert!(TEST_TMC_STATE.arming.enable_pin_asserted.load(Relaxed));

        backend.set_enable_pin(false);
        assert!(!TEST_TMC_STATE.arming.enable_pin_asserted.load(Relaxed));
    }

    #[fixture_test]
    fn shared_backend_persists_safe_state_report_into_tmc_state() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let mut backend =
            SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
                0,
                &mut tmc,
                &mut enable_pin,
                &TEST_TMC_STATE,
            );

        let report = crate::tmc_safe_state::SafeStateRestoreReport {
            failed_writes: 2,
            first_failed_register: Some(0x1A),
            first_failed_sub_addr: Some(6),
        };
        backend.record_safe_state_report(report, 12_345);

        assert!(TEST_TMC_STATE.arming.safe_state_incomplete.load(Relaxed));
        assert!(
            TEST_TMC_STATE
                .arming
                .safe_state_last_pass_failed
                .load(Relaxed)
        );
        assert_eq!(
            TEST_TMC_STATE.arming.safe_state_failed_writes.load(Relaxed),
            2
        );
        assert_eq!(
            TEST_TMC_STATE
                .arming
                .safe_state_first_failed_register
                .load(Relaxed),
            0x1A
        );
        assert_eq!(
            TEST_TMC_STATE
                .arming
                .safe_state_first_failed_sub_addr
                .load(Relaxed),
            6
        );
        assert_eq!(
            TEST_TMC_STATE
                .arming
                .safe_state_failure_timestamp_ms
                .load(Relaxed),
            12_345
        );
        assert_eq!(TEST_TMC_STATE.arming.safe_state_pass_count.load(Relaxed), 1);

        backend.record_safe_state_report(report, 12_346);
        assert_eq!(
            TEST_TMC_STATE.arming.safe_state_pass_count.load(Relaxed),
            2,
            "every completed pass counts, not just failed ones"
        );
    }

    #[fixture_test]
    fn shared_backend_clean_report_leaves_incomplete_latch_set_but_clears_last_pass_failed() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();
        TEST_TMC_STATE
            .arming
            .safe_state_incomplete
            .store(false, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_last_pass_failed
            .store(true, Relaxed);
        TEST_TMC_STATE
            .arming
            .safe_state_pass_count
            .store(3, Relaxed);

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let mut backend =
            SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
                0,
                &mut tmc,
                &mut enable_pin,
                &TEST_TMC_STATE,
            );

        let report = crate::tmc_safe_state::SafeStateRestoreReport {
            failed_writes: 0,
            first_failed_register: None,
            first_failed_sub_addr: None,
        };
        backend.record_safe_state_report(report, 0);

        assert!(
            TEST_TMC_STATE.arming.safe_state_incomplete.load(Relaxed),
            "only arm_motor_electrical's sentinel success may clear the compound latch"
        );
        assert!(
            !TEST_TMC_STATE
                .arming
                .safe_state_last_pass_failed
                .load(Relaxed),
            "a clean pass should clear the last-pass-failed flag"
        );
        assert_eq!(
            TEST_TMC_STATE.arming.safe_state_pass_count.load(Relaxed),
            4,
            "a clean pass still counts as a completed restore attempt"
        );
    }

    #[fixture_test]
    fn shared_backend_decodes_motor_pole_pairs_from_sentinel() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        let sentinel: u32 = foci_tmc4671::registers::MotorTypeNPolePairs::new()
            .with_n_pole_pairs(50)
            .into();
        TEST_TMC_STATE
            .arming
            .motor_sentinel
            .store(sentinel, Relaxed);

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let backend = SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
            1,
            &mut tmc,
            &mut enable_pin,
            &TEST_TMC_STATE,
        );

        assert_eq!(backend.motor_pole_pairs(), 50);
    }

    #[fixture_test]
    fn shared_backend_reads_feedback_config_for_its_own_channel() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let backend = SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
            3,
            &mut tmc,
            &mut enable_pin,
            &TEST_TMC_STATE,
        );

        assert_eq!(
            backend.feedback_config(),
            crate::config::FeedbackConfig {
                phi_e_source: crate::config::FeedbackSource::Analog,
                position_source: crate::config::FeedbackSource::Abn,
            }
        );
    }

    #[fixture_test]
    fn shared_backend_reports_zero_pole_pairs_for_uncalibrated_sentinel() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();
        let backend = SharedCommissioningBackend::<RecordingSpi, RecordingPin, RecordingHooks>::new(
            1,
            &mut tmc,
            &mut enable_pin,
            &TEST_TMC_STATE,
        );

        assert_eq!(backend.motor_pole_pairs(), 0);
    }

    #[fixture_test]
    fn shared_backend_drains_pending_config_through_the_real_drain() {
        use foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS;

        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        pollster::block_on(async {
            TEST_TMC_STATE
                .host_config
                .run_current_ma_cfg
                .store(1_000, Relaxed);
            TEST_TMC_STATE
                .host_config
                .set_pending_for_test(crate::state::tmc::PENDING_CURRENT);

            let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
            let mut enable_pin = RecordingPin::default();
            {
                let mut backend = SharedCommissioningBackend::<
                    RecordingSpi,
                    RecordingPin,
                    RecordingHooks,
                >::new(
                    0, &mut tmc, &mut enable_pin, &TEST_TMC_STATE
                );
                let mut stored_inner_gains = None;
                backend
                    .drain_pending_config(PendingConfigSink {
                        stored_inner_gains: &mut stored_inner_gains,
                    })
                    .await
                    .expect("a recording SPI accepts every drain write");
            }

            let expected = crate::commissioning::current_limit::current_limit_from_run_ma(
                1_000,
                TEST_CONFIG.current_scale_ma_per_lsb,
            )
            .expect("1000 mA at the board scale is representable")
            .register_value();
            let spi = tmc.into_inner();
            assert_eq!(
                spi.writes,
                std::vec![(PID_TORQUE_FLUX_LIMITS.addr(), expected)],
                "the delegation must reach the real drain, not report success without writing"
            );
            assert_eq!(TEST_TMC_STATE.host_config.pending_bits(), 0);

            TEST_TMC_STATE
                .host_config
                .run_current_ma_cfg
                .store(0, Relaxed);
        });
    }

    #[test]
    fn shared_backend_satisfies_commissioning_backend_bundle() {
        fn assert_backend<T: CommissioningBackend>() {}

        assert_backend::<
            SharedCommissioningBackend<'static, RecordingSpi, RecordingPin, RecordingHooks>,
        >();
    }

    #[fixture_test]
    fn shared_backend_delegates_access_traits() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();

        pollster::block_on(async {
            ELAPSED_US.store(123_456, Relaxed);
            SHUTDOWN_REQUESTED.store(true, Relaxed);

            let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
            let mut enable_pin = RecordingPin::default();
            let trace_event = CommissionTraceEvent {
                level: TraceEventLevel::Warn,
                event_id: EVENT_COMMISSION_PHASE_START,
                engine_kind: EngineKind::Commission,
                payload: [7, 8],
                payload_count: 2,
            };

            {
                let mut backend = SharedCommissioningBackend::<
                    RecordingSpi,
                    RecordingPin,
                    RecordingHooks,
                >::new(
                    7, &mut tmc, &mut enable_pin, &TEST_TMC_STATE
                );

                assert!(core::ptr::eq(
                    backend.tmc_state(),
                    &raw const TEST_TMC_STATE
                ));
                assert_eq!(backend.tmc_config().pwm_maxcnt, TEST_CONFIG.pwm_maxcnt);
                assert_eq!(backend.elapsed_us(), 123_456);
                assert!(backend.is_shutdown_requested());

                backend.delay_us(250).await;
                backend.record_commission_trace_event(trace_event);
                backend.set_enable_pin(true);
                backend.set_enable_pin(false);
                backend
                    .tmc_spi()
                    .write_register(PID_POSITION_TARGET, 0x0102_0304)
                    .await
                    .expect("recording SPI write succeeds");
            }

            assert!(!enable_pin.is_high);
            assert_eq!(LAST_DELAY_US.load(Relaxed), 250);
            assert_eq!(LAST_TRACE_CHANNEL.load(Relaxed), 7);
            assert_eq!(
                LAST_TRACE_EVENT_ID.load(Relaxed),
                EVENT_COMMISSION_PHASE_START
            );

            let spi = tmc.into_inner();
            assert_eq!(
                spi.writes,
                std::vec![(PID_POSITION_TARGET.addr(), 0x0102_0304)]
            );
        });
    }

    #[fixture_test]
    fn capture_reads_reach_the_bus_in_program_order() {
        let _guard = TEST_LOCK
            .lock()
            .expect("commissioning backend test lock is available");
        reset_hooks();
        let mut tmc = Tmc4671Spi::new(RecordingSpi::default());
        let mut enable_pin = RecordingPin::default();

        pollster::block_on(async {
            let mut backend = SharedCommissioningBackend::<
                RecordingSpi,
                RecordingPin,
                RecordingHooks,
            >::new(0, &mut tmc, &mut enable_pin, &TEST_TMC_STATE);

            backend
                .read_register_pair(PID_POSITION_TARGET, ABN_DECODER_COUNT)
                .await
                .expect("recording SPI read succeeds");
            backend
                .read_capture_register(foci_tmc4671::registers::PID_VELOCITY_ACTUAL)
                .await
                .expect("recording SPI read succeeds");
            backend
                .read_register_pair(ABN_DECODER_COUNT, PID_POSITION_TARGET)
                .await
                .expect("recording SPI read succeeds");
        });

        assert_eq!(
            tmc.into_inner().read_addrs,
            std::vec![
                PID_POSITION_TARGET.addr(),
                ABN_DECODER_COUNT.addr(),
                foci_tmc4671::registers::PID_VELOCITY_ACTUAL.addr(),
                ABN_DECODER_COUNT.addr(),
                PID_POSITION_TARGET.addr(),
            ]
        );
    }
}

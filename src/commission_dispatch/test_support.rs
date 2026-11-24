use crate::commissioning::backend::{
    CommissionBoardConfig, CommissionEncoderRead, CommissionMotorControl, CommissionPendingConfig,
    CommissionRegisterIo, CommissionTiming, CommissionTrace,
};
use crate::commissioning::lifecycle::LifecycleFlag;
use crate::commissioning::pending_config::{PendingConfigItem, PendingConfigSink};
use crate::config::TmcConfig;
use foci_tmc4671::current_limit::PidTorqueFluxLimit;
use foci_tmc4671::registers::{ReadableRegister, Register};
use heapless::Vec;

/// Synthetic SPI error for test injection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct MockSpiError;

/// Parameters for `MockBackend::script_gain_floor_capture`'s synthesized
/// quadratic position / exponential current response.
#[derive(Debug, Clone, Copy)]
pub struct GainFloorCaptureScript {
    pub accel_raw_per_us2_per_count: f64,
    pub accel_raw_offset_per_us2: f64,
    pub tau_current_us: f64,
    pub overshoot_ratio: f64,
    pub creep_below_target: i16,
    pub creep_excess_accel_per_us2: f64,
}

const GAIN_FLOOR_RING_ONSET_US: f64 = 60.0;
const GAIN_FLOOR_RING_DECAY_US: f64 = 300.0;

/// Construct a validated current limit for test fixtures.
pub fn current_limit(raw: u32) -> PidTorqueFluxLimit {
    PidTorqueFluxLimit::new(raw).expect("test current limit must be valid")
}

/// Build an inner commissioning engine that is installed but has not stepped yet, for tests that
/// need a commissioning run in flight on a channel.
pub fn in_flight_commission_engine() -> crate::commissioning::CommissioningEngine {
    crate::commissioning::CommissioningEngine::test_commission(
        0,
        crate::commissioning::run_types::CommissionProfile::Balanced,
    )
    .build()
}

/// A single SPI operation recorded by `MockBackend`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiOp {
    Read,
    Write(u8, u32),
    EnablePin(bool),
    Lifecycle { flag: LifecycleFlag, value: bool },
    DrainPendingConfig,
}

/// A recorded operation together with the register a read addressed, in issue order.
///
/// `SpiOp::Read` carries no address, so two reads of different registers look identical in
/// `spi_log`. This view adds it without changing `spi_log` or anything that asserts on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AddressedOp {
    Read(u8),
    Write(u8, u32),
    EnablePin(bool),
    Lifecycle { flag: LifecycleFlag, value: bool },
    DrainPendingConfig,
}

/// Mock implementation of `CommissioningBackend` for host-side unit tests.
pub struct MockBackend {
    pub registers: heapless::LinearMap<u8, u32, 64>,
    config_selected_subregister: u8,
    advanced_pi_representation: u32,
    pub spi_log: std::vec::Vec<SpiOp>,
    /// `(index into spi_log, register address)` for every `SpiOp::Read`.
    ///
    /// Indices refer to `spi_log` as it stood when each read happened. A test that clears
    /// `spi_log` must not call `addressed_ops`, which would pair stale indices with new entries.
    pub addressed_reads: std::vec::Vec<(usize, u8)>,
    pub register_pair_reads: usize,
    pub capture_register_reads: usize,
    /// Fails the capture-register read whose 1-based count equals this value.
    pub fail_capture_read_at: Option<usize>,
    /// Raw register operations issued so far: every read and write the mock performs, retries included.
    pub raw_op_count: usize,
    /// Fails the raw register operation whose 1-based count is `n`: only that operation when the flag is
    /// `false` (a retrying caller absorbs it), or it and every later one when `true` (retries exhaust).
    pub fail_raw_op: Option<(usize, bool)>,
    /// Calls to backend methods that read live state or have an effect outside the register log, each with
    /// `spi_log.len()` at the call, in call order. Pure configuration getters are not recorded.
    pub call_log: core::cell::RefCell<std::vec::Vec<(usize, &'static str)>>,
    pub velocity_controller_output_selects: usize,
    pub pid_velocity_error_sum_clears: usize,
    pub pid_velocity_actual_reads: usize,
    pub pid_velocity_actual_update_interim_on_read: Option<(usize, u32)>,
    pub trace_events: Vec<crate::trace::events::CommissionTraceEvent, 64>,
    pub trace_emission_order: Vec<u16, 256>,
    pub enable_pin: bool,
    pub interlock_tripped: bool,
    pub trip_interlock_on_write: Option<u8>,
    pub delay_us_log: Vec<u32, 32>,
    pub fail_on_write: Option<u8>,
    pub fail_on_write_occurrence: Option<(u8, usize)>,
    pub fail_on_read: Option<u8>,
    pub pend_next_op: bool,
    pub fail_writes_remaining: Option<(u8, u8)>,
    pub fail_reads_remaining: Option<(u8, u8)>,
    pub last_motor_sentinel_stored: core::cell::Cell<Option<u32>>,
    pub read_override: Option<(u8, u32)>,
    pub read_override_remaining: Option<(u8, u32, u8)>,
    pub elapsed_us_value: u64,
    elapsed_us_sequence: Vec<u64, 16>,
    elapsed_us_pos: core::cell::Cell<usize>,
    pub advance_elapsed_on_delay: bool,
    pub spi_elapsed_step_us: u64,
    /// Snapshots returned by `interference_snapshot` in order; the default once exhausted.
    pub interference_snapshots: Vec<crate::capture_interference::InterferenceSnapshot, 4>,
    interference_snapshot_pos: core::cell::Cell<usize>,
    /// Deadlines passed to `defer_analog_until`, in call order.
    pub analog_defer_calls: core::cell::RefCell<std::vec::Vec<u64>>,
    pub shutdown_requested: bool,
    pub current_limit_value: PidTorqueFluxLimit,
    pub pwm_maxcnt_value: u16,
    pub bbm_register_value: u32,
    pub dsadc_mdec_register_value: u32,
    pub excitation_voltage_value: u16,
    pub configured_physical_width: Option<u32>,
    pub mechanical_encoder_quadrature_counts_per_rev_value: u32,
    pub adc_offsets_ready_value: bool,
    pub adc_vm_offset_value: Option<crate::state::tmc::AdcVmOffsetSnapshot>,
    pub operational_velocity_limit_value: u32,
    pub operational_voltage_limit_value: u32,
    pub tmc_config: TmcConfig,
    pub feedback_config: crate::config::FeedbackConfig,
    pub configured_torque_filter_hz: Option<u16>,
    pub configured_flux_filter_hz: Option<u16>,
    pub mechanical_encoder_position_counts_value: u32,
    pub read_position_actual_sequence: Vec<u32, 8>,
    pub read_position_actual_pos: usize,
    pub abn_decoder_count_sequence: Vec<u32, 16>,
    pub abn_decoder_count_pos: usize,
    pub pid_torque_flux_actual_sequence: Vec<u32, 128>,
    pub pid_torque_flux_actual_pos: usize,
    pub openloop_phi_sequence: Vec<u32, 128>,
    pub openloop_phi_pos: usize,
    pub openloop_phi_elapsed_step_us: u64,
    pub assert_motor_armed_false_on_write: bool,
    pub script_resistance_current_proportional_to_ud: bool,
    last_uq_ud_ext_write: u32,
    pub script_gain_floor_capture: Option<GainFloorCaptureScript>,
    pub gain_floor_step_start_us: u64,
    pub gain_floor_commanded_target: i16,
    /// `elapsed_us` at which the enable pin last dropped; the scripted position holds here.
    pub gain_floor_released_us: u64,
    /// While de-energized, keep the scripted position moving until this `elapsed_us`.
    pub gain_floor_position_moves_until_us: Option<u64>,
    pub safe_state_incomplete: bool,
    pub safe_state_last_pass_failed: bool,
    pub safe_state_report: Option<crate::tmc_safe_state::SafeStateRestoreReport>,
    pub safe_state_report_timestamp_ms: Option<u32>,
    pub safe_state_pass_count: u16,
    pub tmc_state: &'static crate::state::tmc::TmcChannelState,
    pub pending_config_result: Result<(), PendingConfigItem>,
    pub pending_config_set_during_drain: u8,
    pub pending_config_set_at_interlock_check: u8,
    pub verified_write_calls: usize,
    pub raw_ops_attributed_to_verified_calls: usize,
    pub stall_threshold_units_value: u32,
    pub velocity_feedforward_gain_value: u32,
}

impl MockBackend {
    /// `spi_log` with each read's register address filled in.
    pub fn addressed_ops(&self) -> std::vec::Vec<AddressedOp> {
        self.spi_log
            .iter()
            .enumerate()
            .map(|(index, op)| match *op {
                SpiOp::Read => {
                    let addr = self
                        .addressed_reads
                        .iter()
                        .find(|(at, _)| *at == index)
                        .map(|(_, addr)| *addr)
                        .expect("every logged read has an address");
                    AddressedOp::Read(addr)
                }
                SpiOp::Write(addr, value) => AddressedOp::Write(addr, value),
                SpiOp::EnablePin(state) => AddressedOp::EnablePin(state),
                SpiOp::Lifecycle { flag, value } => AddressedOp::Lifecycle { flag, value },
                SpiOp::DrainPendingConfig => AddressedOp::DrainPendingConfig,
            })
            .collect()
    }
}

impl MockBackend {
    /// Count one raw register operation and report whether `fail_raw_op` fails it.
    fn raw_op_fails(&mut self) -> bool {
        self.raw_op_count += 1;
        match self.fail_raw_op {
            Some((n, permanent)) => self.raw_op_count == n || (permanent && self.raw_op_count >= n),
            None => false,
        }
    }

    /// Record a call to a live-state or side-effect backend method.
    fn log_call(&self, name: &'static str) {
        self.call_log.borrow_mut().push((self.spi_log.len(), name));
    }

    /// Construct a `MockBackend` with sensible defaults for unit tests.
    pub fn new() -> Self {
        Self {
            registers: heapless::LinearMap::new(),
            config_selected_subregister: 0,
            advanced_pi_representation:
                foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12,
            spi_log: std::vec::Vec::new(),
            addressed_reads: std::vec::Vec::new(),
            register_pair_reads: 0,
            capture_register_reads: 0,
            fail_capture_read_at: None,
            raw_op_count: 0,
            fail_raw_op: None,
            call_log: core::cell::RefCell::new(std::vec::Vec::new()),
            velocity_controller_output_selects: 0,
            pid_velocity_error_sum_clears: 0,
            pid_velocity_actual_reads: 0,
            pid_velocity_actual_update_interim_on_read: None,
            trace_events: Vec::new(),
            trace_emission_order: Vec::new(),
            enable_pin: false,
            interlock_tripped: false,
            trip_interlock_on_write: None,
            delay_us_log: Vec::new(),
            fail_on_write: None,
            fail_on_write_occurrence: None,
            fail_on_read: None,
            pend_next_op: false,
            fail_writes_remaining: None,
            fail_reads_remaining: None,
            last_motor_sentinel_stored: core::cell::Cell::new(None),
            read_override: None,
            read_override_remaining: None,
            elapsed_us_value: 0,
            elapsed_us_sequence: Vec::new(),
            elapsed_us_pos: core::cell::Cell::new(0),
            advance_elapsed_on_delay: false,
            spi_elapsed_step_us: 0,
            interference_snapshots: Vec::new(),
            interference_snapshot_pos: core::cell::Cell::new(0),
            analog_defer_calls: core::cell::RefCell::new(std::vec::Vec::new()),
            shutdown_requested: false,
            current_limit_value: PidTorqueFluxLimit::ZERO,
            pwm_maxcnt_value: 4095,
            bbm_register_value: 0,
            dsadc_mdec_register_value: 0,
            excitation_voltage_value: 1024,
            configured_physical_width: None,
            mechanical_encoder_quadrature_counts_per_rev_value: 4000,
            adc_offsets_ready_value: true,
            adc_vm_offset_value: None,
            operational_velocity_limit_value: 500_000,
            operational_voltage_limit_value:
                crate::state::tmc::DEFAULT_OPERATIONAL_PIDOUT_UQ_UD_LIMIT,
            tmc_config: TmcConfig::default_for_test(),
            feedback_config: crate::config::FeedbackConfig::abn_abn(),
            configured_torque_filter_hz: None,
            configured_flux_filter_hz: None,
            mechanical_encoder_position_counts_value: 0,
            read_position_actual_sequence: Vec::new(),
            read_position_actual_pos: 0,
            abn_decoder_count_sequence: Vec::new(),
            abn_decoder_count_pos: 0,
            pid_torque_flux_actual_sequence: Vec::new(),
            pid_torque_flux_actual_pos: 0,
            openloop_phi_sequence: Vec::new(),
            openloop_phi_pos: 0,
            openloop_phi_elapsed_step_us: 0,
            assert_motor_armed_false_on_write: false,
            script_resistance_current_proportional_to_ud: false,
            last_uq_ud_ext_write: 0,
            script_gain_floor_capture: None,
            gain_floor_step_start_us: 0,
            gain_floor_commanded_target: 0,
            gain_floor_released_us: 0,
            gain_floor_position_moves_until_us: None,
            safe_state_incomplete: false,
            safe_state_last_pass_failed: false,
            safe_state_report: None,
            safe_state_report_timestamp_ms: None,
            safe_state_pass_count: 0,
            tmc_state: crate::state::tmc::tmc_channel0(),
            pending_config_result: Ok(()),
            pending_config_set_during_drain: 0,
            pending_config_set_at_interlock_check: 0,
            verified_write_calls: 0,
            raw_ops_attributed_to_verified_calls: 0,
            stall_threshold_units_value: 819,
            velocity_feedforward_gain_value: 1_750,
        }
    }

    /// Seed the value the chip reports for `STATUS_FLAGS`.
    pub fn seed_status_flags(&mut self, value: u32) {
        let _ = self
            .registers
            .insert(foci_tmc4671::registers::STATUS_FLAGS.addr(), value);
    }

    /// Set sequential `ABN_DECODER_COUNT` values for read-register tests.
    pub fn set_abn_decoder_count_sequence(&mut self, values: &[u32]) {
        self.abn_decoder_count_sequence.clear();
        for &value in values {
            let _ = self.abn_decoder_count_sequence.push(value);
        }
        self.abn_decoder_count_pos = 0;
    }

    /// Set sequential timestamps for elapsed-time observations.
    pub fn set_elapsed_us_sequence(&mut self, values: &[u64]) {
        self.elapsed_us_sequence.clear();
        for &value in values {
            let _ = self.elapsed_us_sequence.push(value);
        }
        self.elapsed_us_pos.set(0);
    }

    /// Set sequential `PID_TORQUE_FLUX_ACTUAL` values for read-register tests.
    pub fn set_pid_torque_flux_actual_sequence(&mut self, values: &[u32]) {
        self.pid_torque_flux_actual_sequence.clear();
        for &value in values {
            let _ = self.pid_torque_flux_actual_sequence.push(value);
        }
        self.pid_torque_flux_actual_pos = 0;
    }

    /// Set sequential `OPENLOOP_PHI` values for read-register tests.
    pub fn set_openloop_phi_sequence(&mut self, values: &[u32], elapsed_step_us: u64) {
        self.openloop_phi_sequence.clear();
        for &value in values {
            let _ = self.openloop_phi_sequence.push(value);
        }
        self.openloop_phi_pos = 0;
        self.openloop_phi_elapsed_step_us = elapsed_step_us;
    }

    /// Write a register through the mock's register-I/O trait implementation.
    pub async fn write_register(&mut self, reg: Register, val: u32) -> Result<(), MockSpiError> {
        <Self as CommissionRegisterIo>::write_register(self, reg, val).await
    }

    /// Record a write to `addr`, applying the mock's register side effects.
    fn write_addr(&mut self, addr: u8, val: u32) -> Result<(), MockSpiError> {
        if addr
            == foci_tmc4671::registers::INTERIM_PIDOUT_TARGET_TORQUE
                .addr
                .addr()
            && val == u32::from(foci_tmc4671::registers::INTERIM_PIDOUT_TARGET_TORQUE.sub_addr)
        {
            self.velocity_controller_output_selects += 1;
        }
        if addr
            == foci_tmc4671::registers::PID_ERROR_PID_VELOCITY_ERROR_SUM
                .data
                .addr()
            && val == 0
        {
            self.pid_velocity_error_sum_clears += 1;
        }
        if addr == foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET.addr() {
            let target = ((val >> 16) as u16).cast_signed();
            if target != 0 {
                self.gain_floor_step_start_us = self.elapsed_us_value;
                self.gain_floor_commanded_target = target;
            }
        }
        self.elapsed_us_value = self
            .elapsed_us_value
            .saturating_add(self.spi_elapsed_step_us);
        if self.assert_motor_armed_false_on_write {
            assert!(
                !crate::state::tmc::tmc_channel0()
                    .arming
                    .motor_armed
                    .load(core::sync::atomic::Ordering::Relaxed),
                "dispatch SPI write ran while step processing was armed"
            );
        }
        if self.script_resistance_current_proportional_to_ud
            && addr == foci_tmc4671::registers::UQ_UD_EXT.addr()
        {
            self.last_uq_ud_ext_write = val;
        }
        let address_occurrence = self
            .spi_log
            .iter()
            .filter(|operation| matches!(operation, SpiOp::Write(logged, _) if *logged == addr))
            .count();
        self.spi_log.push(SpiOp::Write(addr, val));
        if self.raw_op_fails() {
            return Err(MockSpiError);
        }
        if self.fail_on_write_occurrence == Some((addr, address_occurrence)) {
            return Err(MockSpiError);
        }
        if let Some((failure_addr, remaining)) = self.fail_writes_remaining.as_mut()
            && *failure_addr == addr
            && *remaining > 0
        {
            *remaining -= 1;
            return Err(MockSpiError);
        }
        if self.fail_on_write == Some(addr) {
            return Err(MockSpiError);
        }
        if addr
            == foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                .addr
                .addr()
        {
            self.config_selected_subregister = val as u8;
        } else if addr
            == foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                .data
                .addr()
            && self.config_selected_subregister
                == foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT.sub_addr
        {
            self.advanced_pi_representation = val;
        }
        let _ = self.registers.insert(addr, val);
        if self.trip_interlock_on_write == Some(addr) {
            self.interlock_tripped = true;
        }
        Ok(())
    }

    async fn write_register_verified_inner(
        &mut self,
        reg: Register,
        val: u32,
    ) -> Result<(), MockSpiError> {
        let max_attempts = foci_tmc4671::spi::RetryPolicy::production()
            .max_attempts
            .max(1);
        for attempt in 0..max_attempts {
            let result = async {
                self.write_register(reg, val).await?;
                if core::mem::take(&mut self.pend_next_op) {
                    YieldOnce::default().await;
                }
                self.read_register(reg).await
            }
            .await;
            match result {
                Ok(actual) if actual == val => return Ok(()),
                Ok(_) => {}
                Err(error) if attempt + 1 == max_attempts => return Err(error),
                Err(_) => continue,
            }
        }
        Err(MockSpiError)
    }
}

#[derive(Default)]
struct YieldOnce {
    yielded: bool,
}

impl core::future::Future for YieldOnce {
    type Output = ();

    fn poll(
        mut self: core::pin::Pin<&mut Self>,
        cx: &mut core::task::Context<'_>,
    ) -> core::task::Poll<()> {
        if self.yielded {
            return core::task::Poll::Ready(());
        }
        self.yielded = true;
        cx.waker().wake_by_ref();
        core::task::Poll::Pending
    }
}

impl CommissionRegisterIo for MockBackend {
    type Error = MockSpiError;

    fn read_register(
        &mut self,
        reg: impl ReadableRegister,
    ) -> impl core::future::Future<Output = Result<u32, Self::Error>> {
        core::future::ready((|| -> Result<u32, Self::Error> {
            let addr = reg.read_addr();
            self.elapsed_us_value = self
                .elapsed_us_value
                .saturating_add(self.spi_elapsed_step_us);
            self.addressed_reads.push((self.spi_log.len(), addr));
            self.spi_log.push(SpiOp::Read);
            if self.raw_op_fails() {
                return Err(MockSpiError);
            }
            if let Some((failure_addr, remaining)) = self.fail_reads_remaining.as_mut()
                && *failure_addr == addr
                && *remaining > 0
            {
                *remaining -= 1;
                return Err(MockSpiError);
            }
            if self.fail_on_read == Some(addr) {
                return Err(MockSpiError);
            }
            if let Some((override_addr, val, remaining)) = self.read_override_remaining.as_mut()
                && *override_addr == addr
                && *remaining > 0
            {
                *remaining -= 1;
                return Ok(*val);
            }
            if let Some((addr_override, val)) = self.read_override
                && addr_override == addr
            {
                return Ok(val);
            }
            if addr
                == foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                    .data
                    .addr()
                && self.config_selected_subregister
                    == foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT.sub_addr
            {
                return Ok(self.advanced_pi_representation);
            }
            if addr == foci_tmc4671::registers::PID_POSITION_ACTUAL.addr()
                && self.read_position_actual_pos < self.read_position_actual_sequence.len()
            {
                let val = self.read_position_actual_sequence[self.read_position_actual_pos];
                self.read_position_actual_pos += 1;
                return Ok(val);
            }
            if addr == foci_tmc4671::registers::PID_VELOCITY_ACTUAL.addr() {
                self.pid_velocity_actual_reads += 1;
                if let Some((selected_read, interim_value)) =
                    self.pid_velocity_actual_update_interim_on_read
                    && self.pid_velocity_actual_reads == selected_read
                {
                    let _ = self.registers.insert(
                        foci_tmc4671::registers::INTERIM_PIDOUT_TARGET_TORQUE
                            .data
                            .addr(),
                        interim_value,
                    );
                }
            }
            if addr == foci_tmc4671::registers::ABN_DECODER_COUNT.addr()
                && self.abn_decoder_count_pos < self.abn_decoder_count_sequence.len()
            {
                let val = self.abn_decoder_count_sequence[self.abn_decoder_count_pos];
                self.abn_decoder_count_pos += 1;
                return Ok(val);
            }
            if addr == foci_tmc4671::registers::PID_TORQUE_FLUX_ACTUAL.addr()
                && self.pid_torque_flux_actual_pos < self.pid_torque_flux_actual_sequence.len()
            {
                let val = self.pid_torque_flux_actual_sequence[self.pid_torque_flux_actual_pos];
                self.pid_torque_flux_actual_pos += 1;
                return Ok(val);
            }
            if addr == foci_tmc4671::registers::OPENLOOP_PHI.addr()
                && self.openloop_phi_pos < self.openloop_phi_sequence.len()
            {
                let val = self.openloop_phi_sequence[self.openloop_phi_pos];
                self.openloop_phi_pos += 1;
                self.elapsed_us_value = self
                    .elapsed_us_value
                    .saturating_add(self.openloop_phi_elapsed_step_us);
                return Ok(val);
            }
            if let Some(script) = self.script_gain_floor_capture {
                let mut now = self.elapsed_us_value;
                if !self.enable_pin {
                    let hold = self
                        .gain_floor_position_moves_until_us
                        .map_or(self.gain_floor_released_us, |until| {
                            until.max(self.gain_floor_released_us)
                        });
                    now = now.min(hold);
                }
                let t = now.saturating_sub(self.gain_floor_step_start_us);
                let t = crate::lossy_float!(t, f64);
                let target = f64::from(self.gain_floor_commanded_target);
                if addr == foci_tmc4671::registers::PID_POSITION_ACTUAL.addr() {
                    let creep = if self.gain_floor_commanded_target <= script.creep_below_target {
                        script.creep_excess_accel_per_us2
                    } else {
                        0.0
                    };
                    let accel = script.accel_raw_per_us2_per_count * target
                        + script.accel_raw_offset_per_us2
                        + creep;
                    let position = (0.5 * accel * t * t) as i32;
                    return Ok(position as u32);
                }
                if addr == foci_tmc4671::registers::PID_TORQUE_FLUX_ACTUAL.addr() {
                    let rise = target * (1.0 - (-t / script.tau_current_us).exp());
                    let ring = if t >= GAIN_FLOOR_RING_ONSET_US {
                        target
                            * (script.overshoot_ratio - 1.0)
                            * (-(t - GAIN_FLOOR_RING_ONSET_US) / GAIN_FLOOR_RING_DECAY_US).exp()
                    } else {
                        0.0
                    };
                    let torque_actual = (rise + ring) as i16;
                    let packed = foci_tmc4671::registers::PidTorqueFluxActual::new()
                        .with_pid_flux_actual(0)
                        .with_pid_torque_actual(torque_actual);
                    return Ok(packed.into());
                }
            }
            if self.script_resistance_current_proportional_to_ud {
                if addr == foci_tmc4671::registers::ADC_IWY_IUX.addr() {
                    let half = u32::from((self.last_uq_ud_ext_write & 0xffff) as u16);
                    return Ok((half << 16) | half);
                }
                if addr == foci_tmc4671::registers::STATUS_FLAGS.addr() {
                    return Ok(0);
                }
            }
            Ok(*self.registers.get(&addr).unwrap_or(&0))
        })())
    }

    async fn read_register_pair(
        &mut self,
        first: Register,
        second: Register,
    ) -> Result<(u32, u32), Self::Error> {
        self.register_pair_reads += 1;
        let first = self.read_register(first).await?;
        let second = self.read_register(second).await?;
        Ok((first, second))
    }

    async fn read_capture_register(&mut self, reg: Register) -> Result<u32, Self::Error> {
        self.capture_register_reads += 1;
        if self.fail_capture_read_at == Some(self.capture_register_reads) {
            return Err(MockSpiError);
        }
        self.read_register(reg).await
    }

    fn write_torque_flux_limit(
        &mut self,
        limit: crate::commissioning::current_limit::LimitWrite,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        core::future::ready(self.write_addr(
            foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS.addr(),
            limit.limit().register_value(),
        ))
    }

    fn write_register(
        &mut self,
        reg: Register,
        val: u32,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        core::future::ready(self.write_addr(reg.addr(), val))
    }

    fn clear_status_flags(
        &mut self,
        _permit: &impl foci_tmc4671::spi::StatusClearPermit,
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        core::future::ready(self.write_addr(foci_tmc4671::registers::STATUS_FLAGS.addr(), 0))
    }

    async fn write_register_verified(
        &mut self,
        reg: Register,
        val: u32,
    ) -> Result<(), Self::Error> {
        self.verified_write_calls += 1;
        let before = self.spi_log.len();
        let result = self.write_register_verified_inner(reg, val).await;
        self.raw_ops_attributed_to_verified_calls += self.spi_log.len() - before;
        result
    }

    async fn read_register_verified(
        &mut self,
        reg: Register,
        expected: u32,
    ) -> Result<u32, Self::Error> {
        let max_attempts = foci_tmc4671::spi::RetryPolicy::production()
            .max_attempts
            .max(1);
        for attempt in 0..max_attempts {
            match self.read_register(reg).await {
                Ok(actual) if actual == expected => return Ok(actual),
                Ok(_) => {}
                Err(error) if attempt + 1 == max_attempts => return Err(error),
                Err(_) => continue,
            }
        }
        Err(MockSpiError)
    }
}

impl CommissionMotorControl for MockBackend {
    fn store_motor_sentinel(&self, value: u32) {
        self.log_call("store_motor_sentinel");
        self.last_motor_sentinel_stored.set(Some(value));
    }

    fn set_enable_pin(&mut self, state: bool) {
        if self.enable_pin && !state {
            self.gain_floor_released_us = self.elapsed_us_value;
        }
        self.enable_pin = state;
        self.spi_log.push(SpiOp::EnablePin(state));
    }

    fn interlock_tripped(&self) -> bool {
        self.log_call("interlock_tripped");
        self.tmc_state
            .host_config
            .raise_pending(self.pending_config_set_at_interlock_check);
        self.interlock_tripped
    }

    fn record_lifecycle(&mut self, flag: LifecycleFlag, value: bool) {
        self.spi_log.push(SpiOp::Lifecycle { flag, value });
    }

    fn record_safe_state_report(
        &mut self,
        report: crate::tmc_safe_state::SafeStateRestoreReport,
        timestamp_ms: u32,
    ) {
        self.log_call("record_safe_state_report");
        self.safe_state_incomplete = true;
        self.safe_state_last_pass_failed = report.failed_writes > 0;
        self.safe_state_pass_count = self.safe_state_pass_count.saturating_add(1);
        self.safe_state_report = Some(report);
        self.safe_state_report_timestamp_ms = Some(timestamp_ms);
    }
}

impl CommissionPendingConfig for MockBackend {
    fn drain_pending_config(
        &mut self,
        _sink: PendingConfigSink<'_>,
    ) -> impl core::future::Future<Output = Result<(), PendingConfigItem>> {
        core::future::ready((|| -> Result<(), PendingConfigItem> {
            self.spi_log.push(SpiOp::DrainPendingConfig);
            let observed = self.tmc_state.host_config.pending_bits();
            self.pending_config_result?;
            self.tmc_state.host_config.claim_pending(observed);
            self.tmc_state
                .host_config
                .raise_pending(self.pending_config_set_during_drain);
            Ok(())
        })())
    }
}

impl CommissionEncoderRead for MockBackend {
    fn read_mechanical_encoder_position_counts(
        &mut self,
    ) -> impl core::future::Future<Output = u32> {
        core::future::ready({
            self.log_call("read_mechanical_encoder_position_counts");
            self.mechanical_encoder_position_counts_value
        })
    }

    fn try_read_mechanical_encoder_position_counts(
        &mut self,
    ) -> impl core::future::Future<Output = Result<u32, Self::Error>> {
        core::future::ready((|| -> Result<u32, Self::Error> {
            self.log_call("try_read_mechanical_encoder_position_counts");
            let addr = foci_tmc4671::registers::ABN_DECODER_COUNT.addr();
            self.addressed_reads.push((self.spi_log.len(), addr));
            self.spi_log.push(SpiOp::Read);
            if self.raw_op_fails() {
                return Err(MockSpiError);
            }
            if self.fail_on_read == Some(addr) {
                return Err(MockSpiError);
            }
            Ok(self.mechanical_encoder_position_counts_value)
        })())
    }
}

impl CommissionTiming for MockBackend {
    fn elapsed_us(&self) -> u64 {
        self.log_call("elapsed_us");
        let position = self.elapsed_us_pos.get();
        if position < self.elapsed_us_sequence.len() {
            self.elapsed_us_pos.set(position + 1);
            return self.elapsed_us_sequence[position];
        }
        self.elapsed_us_value
    }

    fn is_shutdown_requested(&self) -> bool {
        self.log_call("is_shutdown_requested");
        self.shutdown_requested
    }

    fn interference_snapshot(&self) -> crate::capture_interference::InterferenceSnapshot {
        let position = self.interference_snapshot_pos.get();
        self.interference_snapshot_pos.set(position + 1);
        self.interference_snapshots
            .get(position)
            .copied()
            .unwrap_or_default()
    }

    fn defer_analog_until(&self, deadline_us: u64) {
        self.analog_defer_calls.borrow_mut().push(deadline_us);
    }

    fn delay_us(&mut self, us: u32) -> impl core::future::Future<Output = ()> {
        self.log_call("delay_us");
        self.delay_us_log.push(us).ok();
        if self.advance_elapsed_on_delay {
            self.elapsed_us_value = self.elapsed_us_value.saturating_add(u64::from(us));
        }
        core::future::ready(())
    }
}

impl CommissionBoardConfig for MockBackend {
    fn current_limit(&self) -> PidTorqueFluxLimit {
        self.current_limit_value
    }

    fn pwm_maxcnt(&self) -> u16 {
        self.pwm_maxcnt_value
    }

    fn bbm_register(&self) -> u32 {
        self.bbm_register_value
    }

    fn dsadc_mdec_register(&self) -> u32 {
        self.dsadc_mdec_register_value
    }

    fn excitation_voltage(&self) -> u16 {
        self.excitation_voltage_value
    }

    fn tmc_config(&self) -> &TmcConfig {
        &self.tmc_config
    }

    fn adc_vm_offset(&self) -> Option<crate::state::tmc::AdcVmOffsetSnapshot> {
        self.log_call("adc_vm_offset");
        self.adc_vm_offset_value
    }

    fn feedback_config(&self) -> crate::config::FeedbackConfig {
        self.feedback_config
    }

    fn configured_torque_filter_hz(&self) -> Option<u16> {
        self.configured_torque_filter_hz
    }

    fn configured_flux_filter_hz(&self) -> Option<u16> {
        self.configured_flux_filter_hz
    }

    fn configured_physical_step_width(&self) -> Option<u32> {
        self.configured_physical_width
    }

    fn mechanical_encoder_quadrature_counts_per_rev(&self) -> u32 {
        self.mechanical_encoder_quadrature_counts_per_rev_value
    }

    fn motor_pole_pairs(&self) -> u16 {
        self.log_call("motor_pole_pairs");
        foci_tmc4671::registers::MotorTypeNPolePairs::from(
            self.last_motor_sentinel_stored.get().unwrap_or(0),
        )
        .n_pole_pairs()
    }

    fn adc_offsets_ready(&self) -> bool {
        self.log_call("adc_offsets_ready");
        self.adc_offsets_ready_value
    }

    fn operational_velocity_limit(&self) -> u32 {
        self.operational_velocity_limit_value
    }

    fn operational_voltage_limit(&self) -> u32 {
        self.operational_voltage_limit_value
    }

    fn stall_threshold_units(&self) -> u32 {
        self.stall_threshold_units_value
    }

    fn velocity_feedforward_gain_permille(&self) -> u32 {
        self.velocity_feedforward_gain_value
    }
}

impl CommissionTrace for MockBackend {
    fn record_commission_trace_event(&mut self, event: crate::trace::events::CommissionTraceEvent) {
        self.log_call("record_commission_trace_event");
        self.trace_emission_order.push(event.event_id).ok();
        self.trace_events.push(event).ok();
    }
}

/// Mutex for tests that mutate firmware-shared statics
/// (channel motor-armed / in-flight flags, and the gain/filter atomics in
/// `state::tmc`).
pub static SHARED_STATE_MUTEX: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

/// Build locals for a fresh dispatch state.
pub fn fresh_state_locals() -> (bool, bool, Option<crate::pid::InnerLoopGains>) {
    (false, false, None)
}

/// Build a `DispatchState` for channel 0 from the three locals a test owns.
pub fn dispatch_state<'a>(
    calibrated: &'a mut bool,
    motor_enabled: &'a mut bool,
    stored_gains: &'a mut Option<crate::pid::InnerLoopGains>,
) -> crate::commission_dispatch::DispatchState<'a> {
    crate::state::tmc::tmc_channel0()
        .arming
        .mark_pi_representation_established();
    crate::commission_dispatch::DispatchState::new(
        0,
        crate::state::tmc::tmc_channel0(),
        crate::state::stepper::stepper_channel0(),
        calibrated,
        motor_enabled,
        stored_gains,
    )
}

/// Build an accepted commissioning result with distinct gains and evidence.
pub fn accepted_commission_result() -> crate::commissioning::types::CommissionResult {
    use crate::commissioning::run_types::CommissionStatus;
    use crate::commissioning::types::{CommissionResult, InnerResult};

    CommissionResult {
        inner: InnerResult {
            status: CommissionStatus::Accepted,
            r_count_milli: 1706,
            l_count_micro: 1245,
            flux_p: 100,
            flux_i: 10,
            torque_p: 200,
            torque_i: 20,
            candidate: crate::commissioning::types::CandidateGains {
                gains_source: crate::commissioning::analysis::CURRENT_GAINS_SOURCE_MEASURED,
                axis_split_source: crate::commissioning::analysis::AXIS_SPLIT_SOURCE_NONE,
                gains_tier: crate::commissioning::analysis::CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                measured_axis_split_permille: 1000,
                applied_axis_split_permille: 1000,
                axis_split_clamped: 0,
                flux_p: 100,
                flux_i: 10,
                torque_p: 200,
                torque_i: 20,
                attempt: 0,
            },
            inductance_run: crate::commissioning::types::InductanceIdentificationEvidence {
                lambda_us: 100,
                theta_e_us: 50,
                theta_source: 0,
                bandwidth_hz: 1000,
                inductance: crate::commissioning::types::InductanceEvidence::EMPTY,
                inner_warning_flags: 0,
                timing: [crate::commissioning::types::CommissionTimingSummary::NOT_RUN; 3],
                timing_summary: 0,
            },
            resistance: crate::commissioning::types::ResistanceEvidence {
                selected_count_slope_milli: 1706,
                gain_path_count_slope_milli: 1706,
                axis0_count_slope_milli: 1700,
                axis1_count_slope_milli: 1712,
                axis0_intercept_count: 0,
                axis1_intercept_count: 0,
                axis0_rmse_permille: 0,
                axis1_rmse_permille: 0,
                selected_mask_axis0: 0b1111_1000,
                selected_mask_axis1: 0b1111_1000,
                axis0_signed_count_slope_milli: 1702,
                axis1_signed_count_slope_milli: 1710,
                axis0_signed_asymmetry_permille: 0,
                axis1_signed_asymmetry_permille: 0,
                axis0_drift_permille: 0,
                axis1_drift_permille: 0,
                status_flags_or: 0,
                warning_flags: 0,
                peak_abs_current_count: 1_440,
                max_abs_steady_mean_current_count: 1_280,
                current_ceiling_count: 1_600,
                power_stage_tripped: false,
            },
            encoder_alignment_count: 0,
            gains: crate::commissioning::types::GainsVerdict {
                gains_source: crate::commissioning::analysis::CURRENT_GAINS_SOURCE_MEASURED,
                axis_split_source: crate::commissioning::analysis::AXIS_SPLIT_SOURCE_NONE,
                gains_tier: crate::commissioning::analysis::CURRENT_GAINS_TIER_MEASURED_SYMMETRIC,
                measured_axis_split_permille: 1000,
                applied_axis_split_permille: 1000,
                axis_split_clamped: 0,
                retry_budget_exhausted: 0,
                failure_reason: crate::commissioning::analysis::CURRENT_LOOP_FAILURE_NONE,
            },
            validation: crate::commissioning::types::CurrentValidationEvidence {
                axes: crate::commissioning::analysis::CURRENT_VALIDATION_AXIS_TORQUE,
                flux_sample_count: 0,
                flux_samples: [crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY;
                    crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
                torque_sample_count: 0,
                torque_samples: [crate::commissioning::types::CurrentValidationAxisEvidence::EMPTY;
                    crate::commissioning::analysis::CURRENT_VALIDATION_MAX_SAMPLES_PER_AXIS],
            },
            closed_loop_activation: crate::commissioning::types::ClosedLoopActivationEvidence {
                status: crate::commissioning::run_types::CLOSED_LOOP_ACTIVATION_STATUS_NOT_RUN,
                position_1: 0,
                position_2: 0,
                drift_count: 0,
                threshold_count: 0,
                runaway: 0,
            },
            hold: crate::commissioning::types::CurrentHoldEvidence {
                status: crate::commissioning::analysis::HOLD_GATE_STATUS_NOT_RUN,
                warning_flags: 0,
                elapsed_us: 0,
                requested_sample_period_us:
                    crate::commissioning::analysis::HOLD_GATE_SAMPLE_PERIOD_US as u16,
                sample_count: 0,
                position_span_count: 0,
                position_drift_count: 0,
                torque_mean_count: 0,
                torque_rms_count: 0,
                torque_peak_to_peak_count: 0,
                torque_crossing_count: 0,
                flux_mean_count: 0,
                flux_rms_count: 0,
                flux_peak_to_peak_count: 0,
                flux_crossing_count: 0,
                status_flags_or: 0,
                actionable_status_count: 0,
            },
        },
        velocity_p: 1152,
        velocity_i: 0,
        position_p: 640,
        position_i: 0,
        velocity_limit: 500_000,
        velocity_filter_hz: 0,
        torque_filter_hz: 0,
        position_filter_hz: 0,
        flux_filter_hz: 0,
        plant_gain_milli: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mock_backend_satisfies_split_backend_traits() {
        fn assert_register_io<T: crate::commissioning::backend::CommissionRegisterIo>() {}
        fn assert_motor_control<T: crate::commissioning::backend::CommissionMotorControl>() {}
        fn assert_encoder_read<T: crate::commissioning::backend::CommissionEncoderRead>() {}
        fn assert_timing<T: crate::commissioning::backend::CommissionTiming>() {}
        fn assert_board_config<T: crate::commissioning::backend::CommissionBoardConfig>() {}
        fn assert_trace<T: crate::commissioning::backend::CommissionTrace>() {}
        fn assert_backend<T: crate::commissioning::backend::CommissioningBackend>() {}

        assert_register_io::<MockBackend>();
        assert_motor_control::<MockBackend>();
        assert_encoder_read::<MockBackend>();
        assert_timing::<MockBackend>();
        assert_board_config::<MockBackend>();
        assert_trace::<MockBackend>();
        assert_backend::<MockBackend>();
    }

    #[test]
    fn timed_register_helpers_measure_existing_awaits() {
        pollster::block_on(async {
            use crate::commissioning::backend::{timed_read_register, timed_write_register};
            use foci_tmc4671::registers::STATUS_MASK;

            let mut backend = MockBackend::new();
            backend.elapsed_us_value = 100;
            backend.spi_elapsed_step_us = 7;
            let _ = backend.registers.insert(STATUS_MASK.addr(), 0x1234_5678);

            let read = timed_read_register(&mut backend, STATUS_MASK).await;
            assert_eq!(read.result, Ok(0x1234_5678));
            assert_eq!(read.wall_us, 7);
            assert!(!read.overflowed);

            let write = timed_write_register(&mut backend, STATUS_MASK, 0).await;
            assert_eq!(write.result, Ok(()));
            assert_eq!(write.wall_us, 7);
            assert!(!write.overflowed);
        });
    }

    #[test]
    fn timed_register_helpers_preserve_backend_errors_without_retry() {
        pollster::block_on(async {
            use crate::commissioning::backend::{timed_read_register, timed_write_register};
            use foci_tmc4671::registers::STATUS_MASK;

            let mut read_backend = MockBackend::new();
            read_backend.elapsed_us_value = 100;
            read_backend.spi_elapsed_step_us = 7;
            read_backend.fail_on_read = Some(STATUS_MASK.addr());

            let read = timed_read_register(&mut read_backend, STATUS_MASK).await;
            assert_eq!(read.result, Err(MockSpiError));
            assert_eq!(read.wall_us, 7);
            assert!(!read.overflowed);
            assert_eq!(read_backend.spi_log.len(), 1);
            assert!(matches!(read_backend.spi_log[0], SpiOp::Read));

            let mut write_backend = MockBackend::new();
            write_backend.elapsed_us_value = 200;
            write_backend.spi_elapsed_step_us = 11;
            write_backend.fail_on_write = Some(STATUS_MASK.addr());

            let write = timed_write_register(&mut write_backend, STATUS_MASK, 0x1234_5678).await;
            assert_eq!(write.result, Err(MockSpiError));
            assert_eq!(write.wall_us, 11);
            assert!(!write.overflowed);
            assert_eq!(write_backend.spi_log.len(), 1);
            assert!(matches!(
                write_backend.spi_log[0],
                SpiOp::Write(addr, 0x1234_5678) if addr == STATUS_MASK.addr()
            ));
        });
    }

    #[test]
    fn mock_store_motor_sentinel_writes_field() {
        let backend = MockBackend::new();
        backend.store_motor_sentinel(0x0002_0032);
        assert_eq!(backend.last_motor_sentinel_stored.get(), Some(0x0002_0032));
    }

    #[test]
    fn mock_write_register_verified_succeeds_on_match() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let result = backend
                .write_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;
            assert!(result.is_ok());
            assert_eq!(
                backend
                    .registers
                    .get(&foci_tmc4671::registers::PID_POSITION_TARGET.addr())
                    .copied(),
                Some(42),
            );
        });
    }

    #[test]
    fn mock_write_register_verified_returns_error_on_mismatch() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override =
                Some((foci_tmc4671::registers::PID_POSITION_TARGET.addr(), 999));
            let result = backend
                .write_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;
            assert!(result.is_err(), "expected verify mismatch");
            assert_eq!(backend.spi_log.len(), 6);
        });
    }

    #[test]
    fn mock_write_register_verified_recovers_from_transient_write_failure() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.fail_writes_remaining =
                Some((foci_tmc4671::registers::PID_POSITION_TARGET.addr(), 1));

            let result = backend
                .write_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;

            assert_eq!(result, Ok(()));
            assert_eq!(backend.spi_log.len(), 3);
        });
    }

    #[test]
    fn mock_write_register_verified_recovers_from_transient_mismatch() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override_remaining =
                Some((foci_tmc4671::registers::PID_POSITION_TARGET.addr(), 999, 1));

            let result = backend
                .write_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;

            assert_eq!(result, Ok(()));
            assert_eq!(backend.spi_log.len(), 4);
        });
    }

    #[test]
    fn mock_read_register_verified_succeeds_on_match() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let _ = backend
                .registers
                .insert(foci_tmc4671::registers::PID_POSITION_TARGET.addr(), 42);

            let result = backend
                .read_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;

            assert_eq!(result, Ok(42));
        });
    }

    #[test]
    fn mock_read_register_verified_returns_error_on_mismatch() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let _ = backend
                .registers
                .insert(foci_tmc4671::registers::PID_POSITION_TARGET.addr(), 999);

            let result = backend
                .read_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;

            assert!(result.is_err(), "expected verify mismatch");
            assert_eq!(backend.spi_log.len(), 3);
        });
    }

    #[test]
    fn mock_read_register_verified_recovers_from_transient_failure() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let addr = foci_tmc4671::registers::PID_POSITION_TARGET.addr();
            let _ = backend.registers.insert(addr, 42);
            backend.fail_reads_remaining = Some((addr, 1));

            let result = backend
                .read_register_verified(foci_tmc4671::registers::PID_POSITION_TARGET, 42)
                .await;

            assert_eq!(result, Ok(42));
            assert_eq!(backend.spi_log.len(), 2);
        });
    }

    #[test]
    fn mock_try_read_mechanical_encoder_position_counts_propagates_read_failure() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.fail_on_read = Some(foci_tmc4671::registers::ABN_DECODER_COUNT.addr());

            let result = backend.try_read_mechanical_encoder_position_counts().await;

            assert_eq!(result, Err(MockSpiError));
        });
    }

    #[test]
    fn mock_mechanical_encoder_accessors_report_explicit_units() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.mechanical_encoder_position_counts_value = 1_234;
            backend.mechanical_encoder_quadrature_counts_per_rev_value = 8_000;

            assert_eq!(
                backend.read_mechanical_encoder_position_counts().await,
                1_234
            );
            assert_eq!(
                backend.mechanical_encoder_quadrature_counts_per_rev(),
                8_000
            );
        });
    }
}

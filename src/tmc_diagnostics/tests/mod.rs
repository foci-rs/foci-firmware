use super::*;
use crate::tmc::{
    CurrentStepAxis, TorqueSampleKind, tmc_current_step_test, tmc_current_torque_sample_test,
    tmc_current_vector_step_test, tmc_position_torque_offset_sample_test, tmc_voltage_step_test,
};
use crate::tmc_control::TmcControlRuntime;
use foci_firmware_macros::fixture_test;
use foci_tmc4671::registers::{
    ABN_DECODER_COUNT, ABN_DECODER_PPR, ADC_AGPI_A_RAW_ADC_VM_RAW, INTERIM_FOC_IQ_ID,
    INTERIM_FOC_UQ_UD_LIMITED, MODE_RAMP_MODE_MOTION, PID_ERROR_PID_FLUX_ERROR_SUM,
    PID_ERROR_PID_TORQUE_ERROR_SUM, PID_POSITION_ACTUAL, PID_POSITION_TARGET,
    PID_TORQUE_FLUX_ACTUAL, PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET, PID_TORQUE_FLUX_TARGET,
    PIDOUT_UQ_UD_LIMITS, STATUS_FLAGS, UQ_UD_EXT,
};
use foci_tmc4671::spi::Tmc4671Spi;

mod current_step;
mod dispatcher_and_resistance;
mod pins;
mod position_offset;
mod reports;
mod torque_samples;
mod voltage_step;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct MockSpiError;

impl embedded_hal_async::spi::Error for MockSpiError {
    fn kind(&self) -> embedded_hal_async::spi::ErrorKind {
        embedded_hal_async::spi::ErrorKind::Other
    }
}

#[derive(Default)]
struct DiagnosticMockSpi {
    writes: std::vec::Vec<(u8, u32)>,
    write_attempts: std::vec::Vec<(u8, u32)>,
    read_requests: std::vec::Vec<u8>,
    reads: std::collections::VecDeque<u32>,
    register_values: std::collections::BTreeMap<u8, u32>,
    last_read_addr: Option<u8>,
    transaction_attempts: usize,
    fail_transaction: Option<usize>,
    fail_writes_to: Option<u8>,
    fail_reads_from: Option<u8>,
    fail_write_when: Option<std::boxed::Box<WriteFailure>>,
}

type WriteFailure = dyn FnMut(usize, u8, u32) -> bool;

impl DiagnosticMockSpi {
    fn with_read(mut self, value: u32) -> Self {
        self.reads.push_back(value);
        self
    }

    fn fail_writes_to(mut self, addr: u8) -> Self {
        self.fail_writes_to = Some(addr);
        self
    }

    fn fail_reads_from(mut self, addr: u8) -> Self {
        self.fail_reads_from = Some(addr);
        self
    }

    /// Fail each write for which `fails(attempt_index, addr, value)` returns true.
    fn fail_write_when(mut self, fails: impl FnMut(usize, u8, u32) -> bool + 'static) -> Self {
        self.fail_write_when = Some(std::boxed::Box::new(fails));
        self
    }

    fn with_register(
        mut self,
        register: impl foci_tmc4671::registers::ReadableRegister,
        value: u32,
    ) -> Self {
        self.register_values.insert(register.read_addr(), value);
        self
    }
}

impl embedded_hal_async::spi::ErrorType for DiagnosticMockSpi {
    type Error = MockSpiError;
}

impl embedded_hal_async::spi::SpiDevice<u8> for DiagnosticMockSpi {
    fn transaction(
        &mut self,
        operations: &mut [embedded_hal_async::spi::Operation<'_, u8>],
    ) -> impl core::future::Future<Output = Result<(), Self::Error>> {
        core::future::ready((|| -> Result<(), Self::Error> {
            self.transaction_attempts += 1;
            let fail_this_transaction = self.fail_transaction == Some(self.transaction_attempts);
            for op in operations {
                match op {
                    embedded_hal_async::spi::Operation::Write(buf) if buf.len() == 5 => {
                        let addr = buf[0] & 0x7f;
                        let value = u32::from_be_bytes([buf[1], buf[2], buf[3], buf[4]]);
                        let attempt = self.write_attempts.len();
                        self.write_attempts.push((addr, value));
                        let predicate_fails = self
                            .fail_write_when
                            .as_mut()
                            .is_some_and(|fails| fails(attempt, addr, value));
                        if fail_this_transaction
                            || self.fail_writes_to == Some(addr)
                            || predicate_fails
                        {
                            return Err(MockSpiError);
                        }
                        self.writes.push((addr, value));
                        self.register_values.insert(addr, value);
                    }
                    embedded_hal_async::spi::Operation::Write(buf) if buf.len() == 1 => {
                        let addr = buf[0];
                        self.read_requests.push(addr);
                        self.last_read_addr = Some(addr);
                        if fail_this_transaction || self.fail_reads_from == Some(addr) {
                            return Err(MockSpiError);
                        }
                    }
                    embedded_hal_async::spi::Operation::Read(buf) => {
                        let value = self.reads.pop_front().unwrap_or_else(|| {
                            self.last_read_addr
                                .and_then(|addr| self.register_values.get(&addr).copied())
                                .unwrap_or(0)
                        });
                        buf.copy_from_slice(&value.to_be_bytes());
                    }
                    embedded_hal_async::spi::Operation::Write(_)
                    | embedded_hal_async::spi::Operation::DelayNs(_)
                    | embedded_hal_async::spi::Operation::TransferInPlace(_) => {}
                    embedded_hal_async::spi::Operation::Transfer(read, write) => {
                        read.copy_from_slice(write);
                    }
                }
            }
            Ok(())
        })())
    }
}

#[derive(Default)]
struct MockDelay {
    delays_ms: std::vec::Vec<u64>,
    delays_us: std::vec::Vec<u32>,
    now_us: core::cell::Cell<u64>,
    advance_on_delay: bool,
    advance_on_now_us: u64,
}

#[derive(Default)]
struct MockDiagnosticPowerStage {
    trip_calls: u8,
    motor_armed_at_trip: bool,
}

impl DiagnosticPowerStage for MockDiagnosticPowerStage {
    fn trip_power_stage(&mut self) {
        self.trip_calls = self.trip_calls.saturating_add(1);
        self.motor_armed_at_trip = crate::state::tmc::tmc_channel0()
            .arming
            .motor_armed
            .load(core::sync::atomic::Ordering::Relaxed);
    }
}

impl DiagnosticDelay for MockDelay {
    fn delay_ms(&mut self, ms: u64) -> impl core::future::Future<Output = ()> {
        self.delays_ms.push(ms);
        if self.advance_on_delay {
            self.now_us
                .set(self.now_us.get().wrapping_add(ms.saturating_mul(1_000)));
        }
        core::future::ready(())
    }

    fn delay_us(&mut self, us: u32) -> impl core::future::Future<Output = ()> {
        self.delays_us.push(us);
        if self.advance_on_delay {
            self.now_us
                .set(self.now_us.get().wrapping_add(u64::from(us)));
        }
        core::future::ready(())
    }

    fn now_us(&self) -> u64 {
        let now_us = self.now_us.get();
        self.now_us.set(now_us.wrapping_add(self.advance_on_now_us));
        now_us
    }
}

/// Board config fixture for diagnostics that need `DiagnosticContext::tmc_config`.
/// Mirrors a board's own `const TMC_CONFIG`; values match
/// `crate::config::TmcConfig::default_for_test`.
static TEST_TMC_CONFIG: crate::config::TmcConfig = crate::config::TmcConfig {
    pwm_maxcnt: 3999,
    tmc_clock_hz: 25_000_000,
    bbm_h: 9,
    bbm_l: 9,
    dsadc_mdec_a: 331,
    dsadc_mdec_b: 331,
    adc_i_select: crate::config::ADC_I_SELECT_UX_I0_V_I2_WY_I1,
    excitation_voltage: 512,
    electrical_model_theta_e_us: 160,
    current_validation_flux_max_encoder_delta_counts: 4,
    current_validation_torque_max_encoder_delta_counts: 16,
    resistance_max_expected_current_count: 1600,
    resistance_scale_metadata_validated: true,
    current_scale_ma_per_lsb: 1.155,
    max_run_current_ma: 10_000,
    vm_divider_high_ohms: 71_500,
    vm_divider_low_ohms: 1_500,
    vm_adc_reference_millivolts: 2_500,
    vm_adc_center_counts: 32_767,
};

fn ready_runtime() -> TmcControlRuntime {
    let mut runtime = TmcControlRuntime::new_for_channel(0);
    runtime.seed().motor_enabled(true).calibrated(true).apply();
    runtime
}

const OFFSET_SAMPLE_LIMIT: u32 = 1_000;

fn store_channel0_limit(raw: u32) {
    crate::state::tmc::tmc_channel0()
        .limits
        .store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::new(raw).expect("valid limit"),
            core::sync::atomic::Ordering::Relaxed,
        );
}

fn offset_sample_spi() -> DiagnosticMockSpi {
    DiagnosticMockSpi::default()
        .with_register(
            MODE_RAMP_MODE_MOTION,
            crate::tmc_register_values::MOTION_POSITION_ADVANCED_PI,
        )
        .with_register(ABN_DECODER_PPR, 1_000)
}

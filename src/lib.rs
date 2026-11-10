//! Board-agnostic FOCI firmware library.

#![no_std]
// Lints that fire only in test code; production code is still checked for them.
#![cfg_attr(
    test,
    allow(
        clippy::decimal_bitwise_operands,
        clippy::default_trait_access,
        clippy::large_types_passed_by_value,
        clippy::match_wildcard_for_single_variants,
        clippy::needless_continue,
        clippy::ref_option,
        clippy::should_panic_without_expect,
        clippy::trivially_copy_pass_by_ref,
        clippy::unnecessary_wraps
    )
)]

#[cfg(test)]
extern crate std;

extern crate self as foci_firmware;

pub mod adc_vm;
pub mod analog_in;
pub mod ankyra;
pub mod biquad;
pub mod calibration;
pub mod capture_interference;
pub mod commission_dispatch;
pub mod commissioning;
pub mod config;
pub mod context;
pub mod cpu_load;
pub mod diagnostic;
pub mod dump;
pub mod electrical_capture;
pub mod helpers;
pub mod mcu_temp;
pub mod motion_scale;
pub mod permille;
pub mod pid;
pub mod resistance_identification;
pub mod selftest;
pub mod shutdown;
pub mod stack_watermark;
pub mod state;
pub mod step_pulse;
pub mod stepper_runtime;
pub mod tmc;
pub mod tmc_control;
pub mod tmc_diagnostics;
pub mod tmc_register_values;
pub mod tmc_safe_state;
pub mod trace;
pub mod transport;
pub mod usb_pump;

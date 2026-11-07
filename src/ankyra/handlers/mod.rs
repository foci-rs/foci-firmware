//! Per-subsystem ankyra `#[klipper_command]` handlers.

// `#[klipper_command]` derives each wire parameter name from its Rust binding with a leading `_`
// stripped, and its generated decoder reads every binding, including the ones a handler ignores.
#![allow(clippy::used_underscore_binding)]

pub mod analog_in;
pub mod digital_out;
pub mod endstop;
pub mod foci;
pub mod lifecycle;
pub mod spi;
pub mod stepper;
pub mod tmc;
pub mod trsync;

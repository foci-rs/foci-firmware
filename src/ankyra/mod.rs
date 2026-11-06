//! Ankyra Klipper-protocol surface shared across all FOCI boards.

pub mod constants;
pub mod handlers;
pub mod provider;
pub mod replies;
// The outer commissioning engine was its only producer; the module is deleted with the rest of
// the outer-only `autotune` leftovers.
#[allow(dead_code)]
pub mod velocity_sweep_encoding;

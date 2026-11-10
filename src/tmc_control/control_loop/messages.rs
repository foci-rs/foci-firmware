//! Fixed shutdown messages carried by [`ShutdownKind::Message`](super::ShutdownKind::Message).
//!
//! The host and dashboards match on these strings, and each board maps them to a Klipper
//! shutdown reply with a string-literal match, so a message missing here or there silently
//! degrades to the generic fault message. [`ALL`] lists every one so a test can pin the set.

/// A channel's SPI link failed during bootstrap.
pub const SPI_FAILED_AT_BOOT: &str = "TMC4671 SPI failed at boot";
/// A channel answered the chip-ID probe with the wrong ID.
pub const CHIP_ID_MISMATCH: &str = "TMC4671 chip ID mismatch";
/// A channel rejected the PI representation write during bootstrap.
pub const PI_REPRESENTATION_FAILED_AT_BOOT: &str = "TMC4671 PI representation failed at boot";
/// An emergency disable found the ADC current clipped.
pub const ADC_CURRENT_CLIPPED: &str = "TMC4671: ADC current clipped (overcurrent)";
/// An emergency disable could not read `STATUS_FLAGS`.
pub const STATUS_FLAGS_READ_FAILED: &str = "TMC4671: STATUS_FLAGS read failed";
/// An emergency disable with no more specific cause.
pub const FAULT: &str = "TMC4671 fault";

/// Every message the shared loop or a board's park mapping can emit.
pub const ALL: [&str; 6] = [
    SPI_FAILED_AT_BOOT,
    CHIP_ID_MISMATCH,
    PI_REPRESENTATION_FAILED_AT_BOOT,
    ADC_CURRENT_CLIPPED,
    STATUS_FLAGS_READ_FAILED,
    FAULT,
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shutdown_messages_match_the_strings_the_boards_map() {
        assert_eq!(
            ALL,
            [
                "TMC4671 SPI failed at boot",
                "TMC4671 chip ID mismatch",
                "TMC4671 PI representation failed at boot",
                "TMC4671: ADC current clipped (overcurrent)",
                "TMC4671: STATUS_FLAGS read failed",
                "TMC4671 fault",
            ]
        );
    }
}

use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};

const OPTIONAL_FILTER_HZ_UNSET: u32 = u32::MAX;

/// `None` means no host override has been configured, `Some(0)` means the host
/// explicitly disabled the filter, and `Some(hz)` means the host supplied a
/// concrete cutoff.
pub struct AtomicOptionalFilterHz {
    pub(super) raw: AtomicU32,
}

impl AtomicOptionalFilterHz {
    /// Create optional filter storage with the given initial value.
    pub const fn new(filter_hz: Option<u16>) -> Self {
        Self {
            raw: AtomicU32::new(Self::encode(filter_hz)),
        }
    }

    /// Load the optional cutoff value.
    pub fn load(&self, ordering: Ordering) -> Option<u16> {
        Self::decode(self.raw.load(ordering))
    }

    /// Load the cutoff value, treating an unset filter as disabled.
    pub fn load_or_zero(&self, ordering: Ordering) -> u16 {
        self.load(ordering).unwrap_or(0)
    }

    /// Store the optional cutoff value.
    pub fn store(&self, filter_hz: Option<u16>, ordering: Ordering) {
        self.raw.store(Self::encode(filter_hz), ordering);
    }

    /// Store `new` only if the slot still holds `current`.
    ///
    /// # Errors
    ///
    /// Returns the value actually held when it differs from `current`; the slot is left
    /// unchanged.
    pub fn compare_exchange(
        &self,
        current: Option<u16>,
        new: Option<u16>,
        success: Ordering,
        failure: Ordering,
    ) -> Result<Option<u16>, Option<u16>> {
        self.raw
            .compare_exchange(Self::encode(current), Self::encode(new), success, failure)
            .map(Self::decode)
            .map_err(Self::decode)
    }

    const fn decode(raw: u32) -> Option<u16> {
        match raw {
            OPTIONAL_FILTER_HZ_UNSET => None,
            raw => Some(raw as u16),
        }
    }

    const fn encode(filter_hz: Option<u16>) -> u32 {
        match filter_hz {
            Some(hz) => hz as u32,
            None => OPTIONAL_FILTER_HZ_UNSET,
        }
    }
}

const OPTIONAL_INVERT_UNSET: u8 = u8::MAX;

/// `None` means the host has never configured encoder direction on this
/// channel — the drain must not write a default to `ABN_DECODER_MODE` in
/// that case, since there is no safe direction to pick blind. `Some(false)`
/// and `Some(true)` are both real, host-supplied configurations.
pub struct AtomicOptionalInvert {
    pub(super) raw: AtomicU8,
}

impl AtomicOptionalInvert {
    /// Create optional invert storage with the given initial value.
    pub const fn new(invert: Option<bool>) -> Self {
        Self {
            raw: AtomicU8::new(Self::encode(invert)),
        }
    }

    /// Load the optional invert flag.
    pub fn load(&self, ordering: Ordering) -> Option<bool> {
        match self.raw.load(ordering) {
            OPTIONAL_INVERT_UNSET => None,
            raw => Some(raw != 0),
        }
    }

    /// Store the optional invert flag.
    pub fn store(&self, invert: Option<bool>, ordering: Ordering) {
        self.raw.store(Self::encode(invert), ordering);
    }

    const fn encode(invert: Option<bool>) -> u8 {
        match invert {
            Some(true) => 1,
            Some(false) => 0,
            None => OPTIONAL_INVERT_UNSET,
        }
    }
}

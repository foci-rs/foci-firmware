//! Published motion-scale mirrors for one TMC4671 channel.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// Encoder and planner resolution mirrors, published together under `configured`.
pub struct MotionScaleState {
    /// Encoder pulses per mechanical revolution; prefer `encoder_ppr()`, which honors `configured`.
    pub encoder_ppr: AtomicU32,
    encoder_counts_per_rev: AtomicU32,
    tmc_grid: AtomicU32,
    step_width: AtomicU32,
    configured: AtomicBool,
}

impl MotionScaleState {
    /// Create motion-scale state with no scale published.
    pub const fn new() -> Self {
        Self {
            encoder_ppr: AtomicU32::new(0),
            encoder_counts_per_rev: AtomicU32::new(0),
            tmc_grid: AtomicU32::new(0),
            step_width: AtomicU32::new(0),
            configured: AtomicBool::new(false),
        }
    }

    /// Unpublish the scale, then clear the mirrors.
    ///
    /// The Release store comes first so a reader that observes the mirrors cleared can never
    /// still see the scale as configured.
    pub fn reset(&self) {
        self.configured.store(false, Ordering::Release);
        self.encoder_ppr.store(0, Ordering::Relaxed);
        self.encoder_counts_per_rev.store(0, Ordering::Relaxed);
        self.tmc_grid.store(0, Ordering::Relaxed);
        self.step_width.store(0, Ordering::Relaxed);
    }

    /// Validates and publishes a complete motion scale to its channel mirrors.
    ///
    /// # Errors
    ///
    /// Returns [`crate::motion_scale::MotionScaleError`] without changing any mirror when encoder
    /// or planner resolution is invalid.
    pub fn configure(
        &self,
        stepper_state: &crate::state::stepper::StepperChannelState,
        encoder_ppr: u32,
        planner_steps_per_rev: u32,
    ) -> Result<crate::motion_scale::MotionScale, crate::motion_scale::MotionScaleError> {
        let scale = crate::motion_scale::MotionScale::new(encoder_ppr, planner_steps_per_rev)?;

        self.configured.store(false, Ordering::Release);
        self.encoder_ppr
            .store(scale.encoder_ppr(), Ordering::Relaxed);
        self.encoder_counts_per_rev
            .store(scale.encoder_counts_per_rev(), Ordering::Relaxed);
        stepper_state.store_planner_steps_per_rev(scale.planner_steps_per_rev());
        self.tmc_grid.store(scale.tmc_grid(), Ordering::Relaxed);
        self.step_width
            .store(scale.physical_step_width(), Ordering::Relaxed);
        self.configured.store(true, Ordering::Release);
        Ok(scale)
    }

    pub(crate) fn clear(&self, stepper_state: &crate::state::stepper::StepperChannelState) {
        self.configured.store(false, Ordering::Release);
        self.encoder_ppr.store(0, Ordering::Relaxed);
        self.encoder_counts_per_rev.store(0, Ordering::Relaxed);
        stepper_state.store_planner_steps_per_rev(0);
        self.tmc_grid.store(0, Ordering::Relaxed);
        self.step_width.store(0, Ordering::Relaxed);
    }

    /// Loads the raw mirrors, ignoring `configured`, so tests can see whether a reset cleared them.
    #[cfg(test)]
    pub(super) fn raw_mirrors(&self) -> [u32; 4] {
        [
            self.encoder_ppr.load(Ordering::Relaxed),
            self.encoder_counts_per_rev.load(Ordering::Relaxed),
            self.tmc_grid.load(Ordering::Relaxed),
            self.step_width.load(Ordering::Relaxed),
        ]
    }

    /// Returns whether a complete motion scale has been published.
    pub fn configured(&self) -> bool {
        self.configured.load(Ordering::Acquire)
    }

    /// Returns configured encoder pulses per mechanical revolution.
    pub fn encoder_ppr(&self) -> Option<u32> {
        self.configured()
            .then(|| self.encoder_ppr.load(Ordering::Relaxed))
    }

    /// Returns configured quadrature encoder counts per mechanical revolution.
    pub fn encoder_counts_per_rev(&self) -> Option<u32> {
        self.configured()
            .then(|| self.encoder_counts_per_rev.load(Ordering::Relaxed))
    }

    /// Returns configured physical TMC pulses per mechanical revolution.
    pub fn tmc_grid(&self) -> Option<u32> {
        self.configured()
            .then(|| self.tmc_grid.load(Ordering::Relaxed))
    }

    /// Returns configured TMC4671 position units per physical pulse.
    pub fn physical_step_width(&self) -> Option<u32> {
        self.configured()
            .then(|| self.step_width.load(Ordering::Relaxed))
    }
}

impl Default for MotionScaleState {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod motion_scale_tests {
    use crate::state::stepper::StepperChannelState;
    use crate::state::tmc::TmcChannelState;

    #[test]
    fn motion_scale_configuration_publishes_named_mirrors() {
        let tmc = TmcChannelState::new();
        let stepper = StepperChannelState::new();

        let scale = tmc.motion_scale.configure(&stepper, 1_000, 3_200).unwrap();

        assert!(tmc.motion_scale.configured());
        assert_eq!(tmc.motion_scale.encoder_ppr(), Some(1_000));
        assert_eq!(tmc.motion_scale.encoder_counts_per_rev(), Some(4_000));
        assert_eq!(stepper.planner_steps_per_rev(&tmc), Some(3_200));
        assert_eq!(tmc.motion_scale.tmc_grid(), Some(4_096));
        assert_eq!(tmc.motion_scale.physical_step_width(), Some(16));
        assert_eq!(scale.physical_step_width(), 16);
    }

    #[test]
    fn invalid_motion_scale_does_not_partially_update_mirrors() {
        let tmc = TmcChannelState::new();
        let stepper = StepperChannelState::new();
        tmc.motion_scale.configure(&stepper, 1_000, 3_200).unwrap();

        assert!(
            tmc.motion_scale
                .configure(&stepper, u32::MAX, 4_000)
                .is_err()
        );

        assert_eq!(tmc.motion_scale.encoder_ppr(), Some(1_000));
        assert_eq!(tmc.motion_scale.encoder_counts_per_rev(), Some(4_000));
        assert_eq!(stepper.planner_steps_per_rev(&tmc), Some(3_200));
        assert_eq!(tmc.motion_scale.physical_step_width(), Some(16));
    }

    #[test]
    fn reset_unpublishes_motion_scale_before_clearing_mirrors() {
        let tmc = TmcChannelState::new();
        let stepper = StepperChannelState::new();
        tmc.motion_scale.configure(&stepper, 1_000, 3_200).unwrap();

        tmc.reset();
        stepper.reset();

        assert!(!tmc.motion_scale.configured());
        assert_eq!(tmc.motion_scale.encoder_counts_per_rev(), None);
        assert_eq!(stepper.planner_steps_per_rev(&tmc), None);
        assert_eq!(tmc.motion_scale.physical_step_width(), None);
    }
}

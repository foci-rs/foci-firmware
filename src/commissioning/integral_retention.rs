//! RAM-only Integral retention slots shared by the commissioning dispatch and the TMC request
//! runner, independent of the `outer` module tree that currently supplies the retained content.

use crate::commissioning::outer::velocity::integral_reproduction::{
    AcceptancePoint, IntegralAuthoritySummary, IntegralPlanIdentity, IntegralReproductionDecision,
    RetainedIntegralEvidence, compare_integral_runs_with_boundaries,
};

/// Externally visible lifecycle state of the Integral RAM slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum IntegralRetentionSlotState {
    /// No Proportional handoff authority is retained.
    Empty,
    /// Proportional authority exists but no sufficient Integral curve is retained.
    AuthorityOnly,
    /// Authority and one sufficient Integral curve await reproduction.
    Candidate,
    /// One target-reaching breakaway point is retained for the robustness gate.
    AcceptancePoint,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
#[allow(clippy::large_enum_variant)]
enum RetainedIntegral {
    Empty,
    AuthorityOnly(IntegralAuthoritySummary),
    Candidate(RetainedIntegralEvidence),
    AcceptancePoint(AcceptancePoint),
}

/// One RAM-only Integral authority/candidate slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralRetentionSlot {
    retained: RetainedIntegral,
}

impl IntegralRetentionSlot {
    /// Construct an empty slot. MCU restart therefore clears both authority and evidence.
    pub const fn new() -> Self {
        Self {
            retained: RetainedIntegral::Empty,
        }
    }

    /// Return the current lifecycle state without exposing enum payload layout.
    pub const fn state(&self) -> IntegralRetentionSlotState {
        match self.retained {
            RetainedIntegral::Empty => IntegralRetentionSlotState::Empty,
            RetainedIntegral::AuthorityOnly(_) => IntegralRetentionSlotState::AuthorityOnly,
            RetainedIntegral::Candidate(_) => IntegralRetentionSlotState::Candidate,
            RetainedIntegral::AcceptancePoint(_) => IntegralRetentionSlotState::AcceptancePoint,
        }
    }

    /// Return retained authority from either nonempty state.
    pub const fn authority(&self) -> Option<IntegralAuthoritySummary> {
        match self.retained {
            RetainedIntegral::Empty => None,
            RetainedIntegral::AuthorityOnly(authority) => Some(authority),
            RetainedIntegral::Candidate(candidate) => Some(candidate.authority),
            RetainedIntegral::AcceptancePoint(_) => None,
        }
    }

    /// Return the retained sufficient curve, if present.
    pub const fn candidate(&self) -> Option<RetainedIntegralEvidence> {
        match self.retained {
            RetainedIntegral::Candidate(candidate) => Some(candidate),
            RetainedIntegral::Empty
            | RetainedIntegral::AuthorityOnly(_)
            | RetainedIntegral::AcceptancePoint(_) => None,
        }
    }

    /// Return the accepted breakaway operating point, if present.
    pub const fn acceptance_point(&self) -> Option<AcceptancePoint> {
        match self.retained {
            RetainedIntegral::AcceptancePoint(point) => Some(point),
            RetainedIntegral::Empty
            | RetainedIntegral::AuthorityOnly(_)
            | RetainedIntegral::Candidate(_) => None,
        }
    }

    /// Install newly reproduced Proportional handoff authority.
    pub fn install_authority(&mut self, authority: IntegralAuthoritySummary) {
        self.retained = RetainedIntegral::AuthorityOnly(authority);
    }

    /// Install one target-reaching breakaway operating point.
    pub fn install_acceptance_point(&mut self, point: AcceptancePoint) {
        self.retained = RetainedIntegral::AcceptancePoint(point);
    }

    /// Reject a changed plan before actuation without modifying retention.
    pub fn preflight(
        &self,
        requested: IntegralPlanIdentity,
    ) -> Option<IntegralReproductionDecision> {
        let retained = self.authority()?.identity;
        (retained != requested).then_some(IntegralReproductionDecision::RejectedPlanMismatch {
            retained,
            requested,
        })
    }

    /// Retain or compare one independently sufficient Integral run.
    pub fn observe_sufficient(
        &mut self,
        current: RetainedIntegralEvidence,
    ) -> IntegralReproductionDecision {
        let Some(authority) = self.authority() else {
            return IntegralReproductionDecision::EvidenceIntegrityFault;
        };
        if authority != current.authority {
            return IntegralReproductionDecision::RejectedPlanMismatch {
                retained: authority.identity,
                requested: current.authority.identity,
            };
        }
        let Some(previous) = self.candidate() else {
            self.retained = RetainedIntegral::Candidate(current);
            return IntegralReproductionDecision::FirstRunRetained(current);
        };
        let delta = match compare_integral_runs_with_boundaries(
            previous.evidence,
            current.evidence,
            usize::from(authority.positive_rung_count),
            previous.rest_boundary,
            current.rest_boundary,
        ) {
            Ok(delta) => delta,
            Err(_) => {
                self.observe_fault();
                return IntegralReproductionDecision::EvidenceIntegrityFault;
            }
        };
        if delta.reproduces() {
            self.observe_fault();
            IntegralReproductionDecision::RepeatabilityConfirmed(delta)
        } else {
            self.retained = RetainedIntegral::Candidate(current);
            IntegralReproductionDecision::RepeatabilityMismatch(delta)
        }
    }

    /// Discard candidate evidence after a safe Inconclusive while preserving authority.
    pub fn observe_inconclusive(&mut self) {
        if let RetainedIntegral::Candidate(candidate) = self.retained {
            self.retained = RetainedIntegral::AuthorityOnly(candidate.authority);
        }
    }

    /// Clear authority and evidence after a firmware safety or integrity Fault.
    pub fn observe_fault(&mut self) {
        self.retained = RetainedIntegral::Empty;
    }

    /// Same-channel explicit homing calibration preserves retained Integral state.
    pub fn preserve_for_same_channel_calibration(&mut self, channel: u8) {
        self.invalidate_for_channel(channel);
    }

    /// Invalidate authority and evidence when the active channel changes.
    pub fn invalidate_for_channel(&mut self, channel: u8) {
        let retained_channel = match self.retained {
            RetainedIntegral::AuthorityOnly(authority) => Some(authority.identity.channel),
            RetainedIntegral::Candidate(candidate) => Some(candidate.authority.identity.channel),
            RetainedIntegral::AcceptancePoint(point) => Some(point.identity.channel),
            RetainedIntegral::Empty => None,
        };
        if retained_channel.is_some_and(|retained| retained != channel) {
            self.observe_fault();
        }
    }

    /// Invalidate authority and evidence before unrelated commissioning begins.
    pub fn invalidate_for_unrelated_commissioning(&mut self) {
        self.observe_fault();
    }
}

impl Default for IntegralRetentionSlot {
    fn default() -> Self {
        Self::new()
    }
}

/// Channel-indexed RAM-only integral retention slots.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralRetentionSlots<const CHANNELS: usize> {
    slots: [IntegralRetentionSlot; CHANNELS],
}

impl<const CHANNELS: usize> IntegralRetentionSlots<CHANNELS> {
    /// Construct an empty slot for every board-local TMC4671 channel.
    pub const fn new() -> Self {
        Self {
            slots: [IntegralRetentionSlot::new(); CHANNELS],
        }
    }

    /// Return the retention slot for `channel`, or `None` when it is invalid.
    pub fn slot(&self, channel: u8) -> Option<&IntegralRetentionSlot> {
        self.slots.get(usize::from(channel))
    }

    /// Return the mutable retention slot for `channel`, or `None` when it is invalid.
    pub fn slot_mut(&mut self, channel: u8) -> Option<&mut IntegralRetentionSlot> {
        self.slots.get_mut(usize::from(channel))
    }

    /// Clear retention for every channel after a board-wide fault or reset.
    pub fn invalidate_all(&mut self) {
        self.slots
            .iter_mut()
            .for_each(IntegralRetentionSlot::observe_fault);
    }
}

impl<const CHANNELS: usize> Default for IntegralRetentionSlots<CHANNELS> {
    fn default() -> Self {
        Self::new()
    }
}

const _: () = assert!(core::mem::size_of::<IntegralRetentionSlot>() <= 656);

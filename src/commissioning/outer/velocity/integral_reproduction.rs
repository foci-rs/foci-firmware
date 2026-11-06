//! RAM-only Integral authority, candidate retention, and curve reproduction.

use super::integral_evidence::{ExactRateInterval, IntegralEvidenceError, IntegralRunEvidence};
use super::integral_plan::{INTEGRAL_MAX_POSITIVE_RUNGS, VelocityIntegralExecutionPlan};
use super::reproduction::ProportionalDirectionalValidity;

pub use crate::commissioning::integral_retention::{
    IntegralRetentionSlot, IntegralRetentionSlotState, IntegralRetentionSlots,
};

const DIRECTION_COUNT: usize = 2;

/// Compact report-only reference to one positive-I rest boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralRestBoundaryReference {
    /// Zero-based positive-I rung index, excluding the opening anchor.
    pub positive_rung_index: u8,
    /// Fixed F/R observation slot that reached the boundary.
    pub slot: u8,
}

/// Pre-motion identity for one exact Integral plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralPlanIdentity {
    /// Physical firmware channel.
    pub channel: u8,
    /// Analysis-rule contract this plan was built under.
    pub build_features: u16,
    /// Integral evidence schema revision.
    pub schema_revision: u16,
    /// Exact digest of Integral authority, geometry, durations, and safety identity.
    pub plan_digest: u64,
}

/// Compact Proportional-derived authority retained across Integral commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralAuthoritySummary {
    /// Exact pre-motion identity.
    pub identity: IntegralPlanIdentity,
    /// Which acquisition authorized this Integral plan, and its exact digest.
    pub acquisition: super::integral_plan::ConfirmedAcquisitionDigest,
    /// Firmware-authoritative fixed proportional gain.
    pub fixed_p: u16,
    /// Cross-run forward and reverse model-or-fragment intersections.
    pub directional_memberships: [u32; DIRECTION_COUNT],
    /// Reproduced Proportional joint-operability component before Integral filtering.
    pub proportional_joint_membership: u32,
    /// Integral transition-capable subset of the reproduced joint component.
    pub joint_membership: u32,
    /// Cross-run validity of the forward and reverse Proportional models.
    pub directional_validity: [ProportionalDirectionalValidity; DIRECTION_COUNT],
    /// Whether the selected joint component contains fewer than three rungs.
    pub reduced_margin: bool,
    /// Reproduced pooled intervals, or selected response intervals for a combined plan.
    pub directional_pooled_intervals: [[i32; 2]; DIRECTION_COUNT],
    /// Held-out confirmation confidence in Q0.16, or `0` off the breakaway path.
    pub confidence_q: u16,
    /// Held-out confirmation band position in Q0.16, or `0` off the breakaway path.
    pub band_position_q: u16,
    /// Frozen encoder-domain amplitude.
    pub planned_velocity_mrev_s: u32,
    /// Frozen signed-target magnitude.
    pub target_velocity_rpm: i32,
    /// Frozen PWM frequency defining every I time constant.
    pub pwm_hz: u32,
    /// Mechanical encoder quadrature counts per revolution.
    pub encoder_counts_per_rev: u32,
    /// Hard torque-target limit the plan was built under.
    pub hard_torque_limit: u16,
    /// Inclusive usable torque-target boundary the plan was built under; retained, not recomputed.
    pub usable_torque_limit: u16,
    pub(crate) limit_evidence_capability: super::velocity_clamp::VelocityLimitEvidenceCapability,
    /// Number of positive-I rungs.
    pub positive_rung_count: u8,
    /// Simultaneous interval family size per direction.
    pub family_size: u16,
    /// Conservative Integral schedule maximum.
    pub maximum_workflow_ms: u32,
    /// The commissioning probe clamp removed at least one Proportional-operable rung.
    pub probe_constrained_test_point: bool,
}

impl IntegralAuthoritySummary {
    /// Compact one emitted Integral execution plan into retained authority.
    pub fn from_plan(
        channel: u8,
        build_features: u16,
        schema_revision: u16,
        acquisition: super::integral_plan::ConfirmedAcquisitionDigest,
        plan: VelocityIntegralExecutionPlan,
        authority: super::integral_plan::IntegralAcquisitionAuthority,
    ) -> Self {
        Self {
            identity: IntegralPlanIdentity {
                channel,
                build_features,
                schema_revision,
                plan_digest: plan.plan_digest,
            },
            acquisition,
            fixed_p: plan.fixed_p,
            directional_memberships: authority.directional_memberships,
            proportional_joint_membership: authority.proportional_joint_membership,
            joint_membership: authority.joint_membership,
            directional_validity: authority.directional_validity,
            reduced_margin: authority.reduced_margin,
            directional_pooled_intervals: authority.directional_pooled_intervals,
            confidence_q: authority.confidence_q,
            band_position_q: authority.band_position_q,
            planned_velocity_mrev_s: plan.planned_velocity_mrev_s,
            target_velocity_rpm: plan.target_velocity_rpm,
            pwm_hz: plan.pwm_hz,
            encoder_counts_per_rev: plan.encoder_counts_per_rev,
            hard_torque_limit: plan.hard_torque_limit,
            usable_torque_limit: plan.usable_torque_limit,
            limit_evidence_capability: plan.limit_evidence_capability,
            positive_rung_count: plan.positive_rung_count,
            family_size: plan.family_size,
            maximum_workflow_ms: plan.maximum_workflow_ms,
            probe_constrained_test_point: plan.probe_constrained_test_point,
        }
    }

    /// Rebuild the exact Proportional handoff used by Integral planning.
    pub const fn integral_authority(self) -> super::integral_plan::IntegralAcquisitionAuthority {
        super::integral_plan::IntegralAcquisitionAuthority {
            channel: self.identity.channel,
            acquisition: self.acquisition,
            directional_memberships: self.directional_memberships,
            proportional_joint_membership: self.proportional_joint_membership,
            joint_membership: self.joint_membership,
            directional_validity: self.directional_validity,
            reduced_margin: self.reduced_margin,
            directional_pooled_intervals: self.directional_pooled_intervals,
            confidence_q: self.confidence_q,
            band_position_q: self.band_position_q,
        }
    }

    /// Whether one direction carries a reproduced cross-P model interval.
    pub const fn model_interval_available(&self, direction: usize) -> bool {
        self.integral_authority()
            .model_interval_available(direction)
    }
}

/// One sufficient raw curve retained for a separately commanded repeat.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct RetainedIntegralEvidence {
    /// Authority shared by both runs in a valid pair.
    pub authority: IntegralAuthoritySummary,
    /// Exact unmodified anchor and positive-rung intervals.
    pub evidence: IntegralRunEvidence,
    /// Optional response-boundary location; never part of reproduction authority.
    pub rest_boundary: Option<IntegralRestBoundaryReference>,
    /// One-based breakaway target-terminus rung, or `0` when this run did not record one.
    ///
    /// Distinct from `rest_boundary`, which cannot represent a terminus.
    pub target_terminus_rung_plus_one: u8,
    /// Run-completion time retained as non-gating context.
    pub run_completed_us: u64,
    /// Exact digest of the emitted run evidence.
    pub run_digest: u64,
}

/// Compact RAM-only handoff from one target-reaching breakaway run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct AcceptancePoint {
    /// Exact breakaway Integral identity that established the point.
    pub identity: IntegralPlanIdentity,
    /// Firmware-selected proportional gain.
    pub selected_p: u16,
    /// First raw Q4.12 integral gain whose response reached the target.
    pub selected_i: u16,
    /// Exact signed TMC mechanical-RPM target used by the breakaway run.
    pub target_velocity_rpm: i32,
    /// Exact compact response intervals needed to reconstruct the accepted plan identity.
    pub selected_response_intervals_q: [[i32; 2]; 2],
    /// Held-out confirmation confidence in Q0.16, or `0` off the breakaway path.
    pub confidence_q: u16,
    /// Held-out confirmation band position in Q0.16, or `0` off the breakaway path.
    pub band_position_q: u16,
    /// Packed operating-point, model-validity, and evidence-quality qualifiers.
    pub qualifier_bits: u16,
    /// Unforgeable breakaway confirmation token that authorized this point.
    pub token: Option<super::integral_plan::ConfirmedAcquisitionDigest>,
}

/// Exact per-direction masks and interval comparisons for one run pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralReproductionDelta {
    /// Exact retained-run curve used to derive every comparison interval.
    pub previous_evidence: IntegralRunEvidence,
    /// Retained-run response boundary, when present.
    pub previous_rest_boundary: Option<IntegralRestBoundaryReference>,
    /// Current-run response boundary, when present.
    pub current_rest_boundary: Option<IntegralRestBoundaryReference>,
    /// Retained-run positive-I membership.
    pub previous_masks: [u32; DIRECTION_COUNT],
    /// Current-run positive-I membership.
    pub current_masks: [u32; DIRECTION_COUNT],
    /// Membership present in both runs.
    pub shared_masks: [u32; DIRECTION_COUNT],
    /// Shared rungs whose anchor-relative intervals overlap.
    pub reproduced_masks: [u32; DIRECTION_COUNT],
    /// Shared rungs whose anchor-relative intervals are disjoint.
    pub divergent_masks: [u32; DIRECTION_COUNT],
    /// Rungs present only in the retained run.
    pub previous_only_masks: [u32; DIRECTION_COUNT],
    /// Rungs present only in the current run.
    pub current_only_masks: [u32; DIRECTION_COUNT],
}

impl IntegralReproductionDelta {
    /// Whether both directions contain at least three reproduced response points.
    pub fn reproduces(&self) -> bool {
        self.reproduced_masks
            .iter()
            .all(|mask| mask.count_ones() >= 3)
    }
}

const _: () = assert!(core::mem::size_of::<IntegralReproductionDelta>() <= 600);

/// Firmware-owned outcome of one Integral retained-state transition.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum IntegralReproductionDecision {
    /// First sufficient curve retained for a separately commanded repeat.
    FirstRunRetained(RetainedIntegralEvidence),
    /// Second sufficient curve reproduced at least three points per direction.
    RepeatabilityConfirmed(IntegralReproductionDelta),
    /// Requested plan differs; no motion begins and retention is unchanged.
    RejectedPlanMismatch {
        /// Existing retained identity.
        retained: IntegralPlanIdentity,
        /// Newly requested identity.
        requested: IntegralPlanIdentity,
    },
    /// Sufficient evidence did not reproduce and replaced the retained curve.
    RepeatabilityMismatch(IntegralReproductionDelta),
    /// Retained or live evidence violated an exact structural invariant.
    EvidenceIntegrityFault,
}

/// Derive one anchor-relative response interval with checked outward subtraction.
pub fn delta_e(
    rung: ExactRateInterval,
    anchor: ExactRateInterval,
) -> Result<ExactRateInterval, IntegralEvidenceError> {
    let low = i64::from(rung.low_q) - i64::from(anchor.high_q);
    let high = i64::from(rung.high_q) - i64::from(anchor.low_q);
    ExactRateInterval::new(
        i32::try_from(low).map_err(|_| IntegralEvidenceError::Conversion)?,
        i32::try_from(high).map_err(|_| IntegralEvidenceError::Conversion)?,
    )
}

/// Return the exact closed overlap, including endpoint touch.
pub const fn closed_intersection(
    left: ExactRateInterval,
    right: ExactRateInterval,
) -> Option<ExactRateInterval> {
    let low_q = if left.low_q > right.low_q {
        left.low_q
    } else {
        right.low_q
    };
    let high_q = if left.high_q < right.high_q {
        left.high_q
    } else {
        right.high_q
    };
    if low_q <= high_q {
        Some(ExactRateInterval { low_q, high_q })
    } else {
        None
    }
}

/// Return positive current-above-retained, negative current-below-retained, or zero overlap.
pub fn signed_divergence_gap(
    previous: ExactRateInterval,
    current: ExactRateInterval,
) -> Result<i32, IntegralEvidenceError> {
    let gap = if current.low_q > previous.high_q {
        i64::from(current.low_q) - i64::from(previous.high_q)
    } else if current.high_q < previous.low_q {
        i64::from(current.high_q) - i64::from(previous.low_q)
    } else {
        0
    };
    i32::try_from(gap).map_err(|_| IntegralEvidenceError::Conversion)
}

pub(crate) fn compare_integral_runs_with_boundaries(
    previous: IntegralRunEvidence,
    current: IntegralRunEvidence,
    positive_rung_count: usize,
    previous_rest_boundary: Option<IntegralRestBoundaryReference>,
    current_rest_boundary: Option<IntegralRestBoundaryReference>,
) -> Result<IntegralReproductionDelta, IntegralEvidenceError> {
    if positive_rung_count == 0 || positive_rung_count > INTEGRAL_MAX_POSITIVE_RUNGS {
        return Err(IntegralEvidenceError::MaskOutOfRange);
    }
    let valid_mask = (1_u32 << positive_rung_count) - 1;
    if previous
        .eligible_masks
        .iter()
        .chain(current.eligible_masks.iter())
        .any(|mask| mask & !valid_mask != 0)
    {
        return Err(IntegralEvidenceError::MaskOutOfRange);
    }

    let mut result = IntegralReproductionDelta {
        previous_evidence: previous,
        previous_rest_boundary,
        current_rest_boundary,
        previous_masks: previous.eligible_masks,
        current_masks: current.eligible_masks,
        shared_masks: [0; DIRECTION_COUNT],
        reproduced_masks: [0; DIRECTION_COUNT],
        divergent_masks: [0; DIRECTION_COUNT],
        previous_only_masks: [0; DIRECTION_COUNT],
        current_only_masks: [0; DIRECTION_COUNT],
    };
    for direction in 0..DIRECTION_COUNT {
        result.shared_masks[direction] =
            previous.eligible_masks[direction] & current.eligible_masks[direction];
        result.previous_only_masks[direction] =
            previous.eligible_masks[direction] & !current.eligible_masks[direction] & valid_mask;
        result.current_only_masks[direction] =
            current.eligible_masks[direction] & !previous.eligible_masks[direction] & valid_mask;
        for rung in 0..positive_rung_count {
            let bit = 1_u32 << rung;
            if result.shared_masks[direction] & bit == 0 {
                continue;
            }
            let previous_delta = delta_e(
                previous.positive[direction][rung],
                previous.opening[direction],
            )?;
            let current_delta = delta_e(
                current.positive[direction][rung],
                current.opening[direction],
            )?;
            if closed_intersection(previous_delta, current_delta).is_some() {
                result.reproduced_masks[direction] |= bit;
            } else {
                result.divergent_masks[direction] |= bit;
                signed_divergence_gap(previous_delta, current_delta)?;
            }
        }
    }
    Ok(result)
}

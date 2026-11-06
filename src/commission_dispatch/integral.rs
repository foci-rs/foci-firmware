//! Integral admission preflight and the dispatch cause codes the outer engine reports.

use crate::commissioning::outer::OuterMotionBudget;
use crate::commissioning::outer::velocity::integral_plan::{
    IntegralFailedAdmission, VelocityIntegralPlan, VelocityIntegralPlanError,
};
use crate::commissioning::outer::velocity::integral_reproduction::{
    IntegralAuthoritySummary, IntegralPlanIdentity, IntegralReproductionDelta,
    IntegralRetentionSlot,
};
use crate::commissioning::outer::velocity::reproduction::BUILD_FEATURES;
use crate::commissioning::outer::velocity::sweep_plan::VelocitySweepRequest;

/// Dedicated cause for retained or live Integral evidence violating its contract.
pub const INTEGRAL_DISPATCH_CAUSE_EVIDENCE_INTEGRITY: u8 = 4;
/// Dedicated cause for a sufficient curve that did not reproduce.
pub const INTEGRAL_DISPATCH_CAUSE_REPRODUCTION_MISMATCH: u8 = 6;
/// Dedicated cause for a frozen Integral plan mismatch.
pub const INTEGRAL_DISPATCH_CAUSE_PLAN_MISMATCH: u8 = 7;
/// No reproduced operating rung can run under the Integral probe clamp.
pub const INTEGRAL_DISPATCH_CAUSE_NO_TRANSITION_CAPABLE_OPERATING_POINT: u8 = 11;
/// An Integral resume was requested with nothing retained to resume from.
pub const INTEGRAL_DISPATCH_CAUSE_NO_RETAINED_AUTHORITY: u8 = 12;
/// A breakaway acceptance `RepeatabilityConfirmed` recorded no target terminus.
pub const INTEGRAL_DISPATCH_CAUSE_NO_ACCEPTANCE_TERMINUS: u8 = 13;
/// An Integral terminal arrived with no retained authority to dispatch against.
pub const INTEGRAL_DISPATCH_CAUSE_AUTHORITY_LOST_MID_RUN: u8 = 14;
/// An Integral terminal arrived already carrying an outcome only this dispatch assigns.
pub const INTEGRAL_DISPATCH_CAUSE_UNEXPECTED_TERMINAL_OUTCOME: u8 = 15;

/// Immutable plan and identity accepted before Integral actuation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntegralPreflight {
    pub plan: VelocityIntegralPlan,
    pub identity: IntegralPlanIdentity,
    pub run_sequence: u32,
}

/// Install retained Integral authority from one exact execution plan.
pub fn install_authority_from_plan(
    channel: u8,
    integral_candidate: &mut IntegralRetentionSlot,
    plan: VelocityIntegralPlan,
) -> IntegralAuthoritySummary {
    let authority = IntegralAuthoritySummary::from_plan(
        channel,
        BUILD_FEATURES,
        plan.schema_revision,
        plan.authority.acquisition,
        plan.execution_plan(),
        plan.authority,
    );
    integral_candidate.install_authority(authority);
    authority
}

/// Fail-closed reason a retained Integral request was rejected before actuation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum IntegralPreflightRejection {
    InvalidPlan,
    RejectedPlanMismatch { retained: IntegralPlanIdentity },
    NoTransitionCapableOperatingPoint(IntegralFailedAdmission),
}

/// Cross-run comparison attached to the Integral terminal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct IntegralReproductionReport {
    pub delta: IntegralReproductionDelta,
    /// One for RepeatabilityConfirmed, two for RepeatabilityMismatch.
    pub outcome: u8,
    pub previous_run_digest: u64,
    pub current_run_digest: u64,
}

/// Device parameters needed to reproduce a retained Integral authority's plan.
pub struct IntegralPreflightConfig {
    pub encoder_counts_per_rev: u32,
    pub torque_limit: u16,
    pub limit_evidence_capability: u32,
    pub channel: u8,
    pub pwm_hz: u32,
}

fn preflight_retained_breakaway(
    token: crate::commissioning::outer::velocity::integral_plan::ConfirmedAcquisitionDigest,
    authority: IntegralAuthoritySummary,
    motion_budget: OuterMotionBudget,
    config: &IntegralPreflightConfig,
    run_sequence: u32,
    integral_candidate: &IntegralRetentionSlot,
) -> Result<Option<IntegralPreflight>, IntegralPreflightRejection> {
    use crate::commissioning::outer::velocity::integral_plan::{
        AcquisitionContext, BreakawayIntegralEvidence, IntegralPlanPhysics,
        plan_retained_breakaway_velocity_integral_response,
    };

    let context = AcquisitionContext {
        planned_velocity_mrev_s: authority.planned_velocity_mrev_s,
        target_velocity_rpm: authority.target_velocity_rpm,
        hard_torque_limit: authority.hard_torque_limit,
        usable_torque_limit: authority.usable_torque_limit,
        limit_evidence_capability: authority.limit_evidence_capability,
        channel: authority.identity.channel,
        plan_time_pwm_hz: authority.pwm_hz,
        plan_time_encoder_counts_per_rev: authority.encoder_counts_per_rev,
    };
    let plan = match plan_retained_breakaway_velocity_integral_response(
        token,
        authority.fixed_p,
        context,
        BreakawayIntegralEvidence {
            held_out_response_intervals_q: authority.directional_pooled_intervals,
            confidence_q: authority.confidence_q,
            band_position_q: authority.band_position_q,
        },
        IntegralPlanPhysics {
            motion_budget,
            pwm_hz: config.pwm_hz,
            encoder_counts_per_rev: config.encoder_counts_per_rev,
        },
    ) {
        Ok(plan) => plan,
        Err(VelocityIntegralPlanError::NoTransitionCapableOperatingPoint(failure)) => {
            return Err(IntegralPreflightRejection::NoTransitionCapableOperatingPoint(failure));
        }
        Err(_) => return Err(IntegralPreflightRejection::InvalidPlan),
    };
    let identity = IntegralPlanIdentity {
        channel: authority.identity.channel,
        build_features: BUILD_FEATURES,
        schema_revision: plan.schema_revision,
        plan_digest: plan.digest(),
    };
    if integral_candidate.preflight(identity).is_some() {
        return Err(IntegralPreflightRejection::RejectedPlanMismatch {
            retained: authority.identity,
        });
    }
    Ok(Some(IntegralPreflight {
        plan,
        identity,
        run_sequence,
    }))
}

/// Reconstruct and identity-check retained Integral authority before any SPI work.
///
/// `Ok(None)` means no Integral authority exists and admission must proceed to Proportional.
pub fn preflight_integral_request(
    request: VelocitySweepRequest,
    config: &IntegralPreflightConfig,
    run_sequence: u32,
    integral_candidate: &IntegralRetentionSlot,
) -> Result<Option<IntegralPreflight>, IntegralPreflightRejection> {
    let Some(authority) = integral_candidate.authority() else {
        return Ok(None);
    };
    if authority.identity.channel != config.channel {
        return Err(IntegralPreflightRejection::RejectedPlanMismatch {
            retained: authority.identity,
        });
    }
    let motion_budget = OuterMotionBudget {
        requested_velocity_mrev_s: request.requested_velocity_mrev_s,
        machine_velocity_ceiling_mrev_s: request.machine_velocity_ceiling_mrev_s,
        requested_velocity_source: request.requested_velocity_source,
        max_stroke_travel_mrev: request.max_stroke_travel_mrev,
        settle_travel_reserve_mrev: request.settle_travel_reserve_mrev,
        negative_position_headroom_mrev: request.negative_position_headroom_mrev,
        positive_position_headroom_mrev: request.positive_position_headroom_mrev,
        max_duration_ms: request.max_duration_ms,
        homing_speed_mrev_s: 0,
        max_accel_mrev_s2: request.max_accel_mrev_s2,
    };
    preflight_retained_breakaway(
        authority.acquisition,
        authority,
        motion_budget,
        config,
        run_sequence,
        integral_candidate,
    )
}

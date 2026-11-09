//! Engine-level phase emission.

use super::CommissioningEngine;
use crate::commission_dispatch::test_support::MockBackend;
use crate::commissioning::run_types::CommissionPhase;
use crate::commissioning::types::StepResult;
use foci_firmware_macros::fixture_test;

fn phase_of(result: &StepResult) -> Option<CommissionPhase> {
    match result {
        StepResult::PhaseChanged(phase) => Some(*phase),
        _ => None,
    }
}

#[fixture_test]
async fn inner_commissioning_reports_no_synthetic_entry_phase() {
    let mut engine = CommissioningEngine::test_commission(
        0,
        crate::commissioning::run_types::CommissionProfile::Balanced,
    )
    .build();
    let mut backend = MockBackend::new();

    let first = engine.step(&mut backend).await;
    assert_eq!(
        phase_of(&first),
        None,
        "an inner engine must not synthesize an entry phase event"
    );
}

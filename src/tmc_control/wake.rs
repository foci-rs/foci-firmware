//! Pure homing-wake policy for the TMC control task.

use crate::tmc::TmcRequest;

/// Message consumed by the TMC control task.
#[derive(Debug, defmt::Format)]
pub enum TmcControlEvent {
    /// An ordinary host-originated TMC request.
    Request(TmcRequest),
    /// A coalescing doorbell for urgent homing preparation.
    HomingStart,
}

/// Source selected by the control task for its next wait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomingWait {
    /// Poll the event receiver while awaiting the normal scheduler deadline.
    ReceiverOrDeadline,
    /// Await only the maintenance deadline without polling the receiver.
    MaintenanceOnly,
    /// Run scheduler work immediately because at least one source is due.
    RunScheduler,
    /// Process the retained request before polling the receiver again.
    ProcessRetained,
}

/// Event presented to the pure homing-wake policy.
#[derive(Debug, PartialEq, Eq)]
pub enum HomingWakeEvent<T> {
    /// An ordinary TMC control request.
    Request(T),
    /// A coalescing homing-start doorbell.
    HomingStart,
}

/// Result of presenting an event to the policy.
#[derive(Debug, PartialEq, Eq)]
pub enum HomingReceive<T> {
    /// Process the request through the normal request path.
    Process(T),
    /// The request was retained while urgent preparation owns the loop.
    Retained,
    /// The doorbell carries no data; the authoritative latch owns urgency.
    Doorbell,
    /// The existing request was preserved and the new request is returned.
    RetainedSlotOccupied(T),
}

/// Result of an urgent homing-preparation attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HomingPreparationProgress {
    /// State 1 remains active and requires another maintenance group.
    Retry,
    /// State 1 advanced successfully.
    Advanced,
    /// The clamp window has not opened; state 1 waits for a later group.
    Deferred,
    /// The fail-closed path took ownership of containment.
    FailClosed,
}

/// Pure policy state for the single request that can race a homing start.
pub struct HomingWakePolicy<T> {
    retained_request: Option<T>,
}

impl<T> Default for HomingWakePolicy<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> HomingWakePolicy<T> {
    /// Create an empty policy state.
    pub const fn new() -> Self {
        Self {
            retained_request: None,
        }
    }

    /// Choose whether the task may poll the receiver on its next wait.
    pub const fn next_wait(
        &self,
        homing_start_pending: bool,
        scheduler_work_due: bool,
    ) -> HomingWait {
        if homing_start_pending {
            if scheduler_work_due {
                HomingWait::RunScheduler
            } else {
                HomingWait::MaintenanceOnly
            }
        } else if self.retained_request.is_some() {
            HomingWait::ProcessRetained
        } else {
            HomingWait::ReceiverOrDeadline
        }
    }

    /// Classify a received event and retain a racing request when required.
    pub fn on_event(
        &mut self,
        event: HomingWakeEvent<T>,
        homing_start_pending: bool,
    ) -> HomingReceive<T> {
        match event {
            HomingWakeEvent::HomingStart => HomingReceive::Doorbell,
            HomingWakeEvent::Request(request) => {
                if homing_start_pending || self.retained_request.is_some() {
                    if self.retained_request.is_some() {
                        HomingReceive::RetainedSlotOccupied(request)
                    } else {
                        self.retained_request = Some(request);
                        HomingReceive::Retained
                    }
                } else {
                    HomingReceive::Process(request)
                }
            }
        }
    }

    /// Take the retained request, leaving the slot empty.
    pub fn take_retained_request(&mut self) -> Option<T> {
        self.retained_request.take()
    }

    /// Discard work owned by the request epoch that a queue flush ends.
    pub fn reset_for_queue_flush(&mut self) {
        self.retained_request = None;
    }

    /// Return whether an urgent preparation result releases the latch.
    pub const fn should_clear_latch(progress: HomingPreparationProgress) -> bool {
        match progress {
            HomingPreparationProgress::Retry => false,
            HomingPreparationProgress::Advanced
            | HomingPreparationProgress::Deferred
            | HomingPreparationProgress::FailClosed => true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn homing_wake_dispatches_unlatched_requests_and_doorbells() {
        let mut policy = HomingWakePolicy::new();

        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), false),
            HomingReceive::Process(7)
        );
        assert_eq!(
            policy.on_event(HomingWakeEvent::<u8>::HomingStart, true),
            HomingReceive::Doorbell
        );
        assert_eq!(policy.take_retained_request(), None);
    }

    #[test]
    fn homing_wake_retains_a_racing_request_without_overwrite() {
        let mut policy = HomingWakePolicy::new();

        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), true),
            HomingReceive::Retained
        );
        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(9), true),
            HomingReceive::RetainedSlotOccupied(9)
        );
        assert_eq!(policy.take_retained_request(), Some(7));
    }

    #[test]
    fn homing_wake_uses_only_maintenance_while_urgent() {
        let mut policy = HomingWakePolicy::new();
        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), true),
            HomingReceive::Retained
        );

        assert_eq!(policy.next_wait(true, false), HomingWait::MaintenanceOnly);
        assert_eq!(policy.next_wait(true, true), HomingWait::RunScheduler);
        assert_eq!(policy.next_wait(false, false), HomingWait::ProcessRetained);
    }

    #[test]
    fn homing_wake_retry_keeps_the_latch_and_success_releases_once() {
        let mut policy = HomingWakePolicy::new();
        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), true),
            HomingReceive::Retained
        );

        assert!(!HomingWakePolicy::<u8>::should_clear_latch(
            HomingPreparationProgress::Retry
        ));
        assert_eq!(policy.next_wait(true, true), HomingWait::RunScheduler);
        assert!(
            HomingWakePolicy::<u8>::should_clear_latch(HomingPreparationProgress::Deferred),
            "a deferred clamp window is not a failure: release the latch so P1 waits \
             on its normal deadline instead of spinning on urgent maintenance"
        );
        assert!(HomingWakePolicy::<u8>::should_clear_latch(
            HomingPreparationProgress::Advanced
        ));
        assert_eq!(policy.next_wait(false, false), HomingWait::ProcessRetained);
        assert_eq!(policy.take_retained_request(), Some(7));
        assert_eq!(policy.take_retained_request(), None);
        assert_eq!(
            policy.next_wait(false, false),
            HomingWait::ReceiverOrDeadline
        );
    }

    #[test]
    fn homing_wake_fail_closed_releases_latch_ownership() {
        let mut policy = HomingWakePolicy::new();
        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), true),
            HomingReceive::Retained
        );

        assert!(HomingWakePolicy::<u8>::should_clear_latch(
            HomingPreparationProgress::FailClosed
        ));
        assert_eq!(policy.next_wait(false, false), HomingWait::ProcessRetained);
        assert_eq!(policy.take_retained_request(), Some(7));
        assert_eq!(policy.take_retained_request(), None);
    }

    #[test]
    fn homing_wake_queue_flush_discards_the_retained_epoch() {
        let mut policy = HomingWakePolicy::new();
        assert_eq!(
            policy.on_event(HomingWakeEvent::Request(7), true),
            HomingReceive::Retained
        );

        policy.reset_for_queue_flush();

        assert_eq!(policy.take_retained_request(), None);
        assert_eq!(
            policy.next_wait(false, false),
            HomingWait::ReceiverOrDeadline
        );
    }
}

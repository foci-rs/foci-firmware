//! Request-admission phase of one loop iteration.

use core::sync::atomic::Ordering::{Acquire, Relaxed};

use super::{ControlBoard, ShutdownKind, TmcControlLoop, tmc_state};
use crate::shutdown::ShutdownReason;
use crate::tmc::{TmcRequest, TmcRequestKind};
use crate::tmc_control::commission_poll::{
    CommissionWaitRequestDisposition, classify_wait_request,
};
use crate::tmc_control::containment::{CommissionWaitCancelRoute, classify_commission_wait_cancel};
use crate::tmc_control::scheduler::ChannelMode;
use crate::tmc_control::wake::{HomingReceive, HomingWait, HomingWakeEvent, TmcControlEvent};
use crate::tmc_control::{ChannelDriver, TmcControlRequestTail};

/// What the wait handed to request processing.
#[derive(Debug, PartialEq, Eq)]
pub(super) enum RequestSelection {
    /// No request to process this iteration.
    Nothing,
    /// Process this request now.
    Request(TmcRequest),
    /// A request arrived while another was retained for urgent homing preparation.
    RetainedSlotOccupied,
}

/// Whether any channel has a commissioning engine, which excludes new commissioning work.
fn commissioning_request_blocked<const N: usize>(drivers: &[ChannelDriver; N]) -> bool {
    drivers
        .iter()
        .any(|driver| driver.runtime.is_commission_active())
}

impl<B: ControlBoard<N>, const N: usize> TmcControlLoop<B, N> {
    /// Turn the wait result into the request to process, if any.
    ///
    /// A retained request is taken when the wait was `ProcessRetained`. A received request is
    /// retained while the homing latch is set, and processed otherwise.
    pub(super) fn select_request(
        &mut self,
        wait: HomingWait,
        event: Option<TmcControlEvent>,
    ) -> RequestSelection {
        if wait == HomingWait::ProcessRetained {
            return self
                .homing_wake
                .take_retained_request()
                .map_or(RequestSelection::Nothing, RequestSelection::Request);
        }
        let Some(event) = event else {
            return RequestSelection::Nothing;
        };
        let event = match event {
            TmcControlEvent::Request(req) => HomingWakeEvent::Request(req),
            TmcControlEvent::HomingStart => HomingWakeEvent::HomingStart,
        };
        match self
            .homing_wake
            .on_event(event, self.homing_start_pending.load(Acquire))
        {
            HomingReceive::Process(req) => RequestSelection::Request(req),
            HomingReceive::Retained | HomingReceive::Doorbell => RequestSelection::Nothing,
            HomingReceive::RetainedSlotOccupied(_) => RequestSelection::RetainedSlotOccupied,
        }
    }

    /// Admit and handle the request the wait delivered.
    ///
    /// Returns `false` when the iteration must restart: a shutdown was entered, the request
    /// ended a commissioning run, or its handler skips the scheduler tail.
    pub(super) async fn admit_request(
        &mut self,
        wait: HomingWait,
        event: Option<TmcControlEvent>,
    ) -> bool {
        let req = match self.select_request(wait, event) {
            RequestSelection::Nothing => return true,
            RequestSelection::Request(req) => req,
            RequestSelection::RetainedSlotOccupied => {
                self.board.enter_shutdown(ShutdownKind::Reason(
                    ShutdownReason::TmcRequestValidationFailed,
                ));
                return false;
            }
        };
        if usize::from(req.channel) >= N {
            self.board
                .enter_shutdown(ShutdownKind::InvalidChannel(req.channel));
            return false;
        }
        if !self.route_request(req).await {
            return false;
        }
        self.sync_scheduler_modes();
        true
    }

    /// Route `req` by its channel's commissioning state.
    ///
    /// Returns `false` when the iteration must restart without syncing the scheduler modes.
    async fn route_request(&mut self, req: TmcRequest) -> bool {
        let channel = req.channel;
        let idx = usize::from(channel);
        let commissioning = matches!(
            self.drivers[idx].mode(),
            ChannelMode::Commissioning | ChannelMode::Restore
        );
        let disposition = if commissioning {
            classify_wait_request(&req.kind)
        } else {
            CommissionWaitRequestDisposition::Cancel
        };
        match disposition {
            CommissionWaitRequestDisposition::Cancel => {
                self.handle_cancel_path_request(req, commissioning).await
            }
            CommissionWaitRequestDisposition::RejectBusy => {
                let outcome = self.board.reject_commission_wait_request(&req);
                if let Some(reason) = outcome.shutdown {
                    self.board.enter_shutdown(ShutdownKind::Request(reason));
                }
                true
            }
            CommissionWaitRequestDisposition::DropBusy => true,
        }
    }

    /// Hand `req` to the board's request handler, first ending any commissioning wait it cancels.
    ///
    /// Returns `false` when the iteration must restart without syncing the scheduler modes.
    async fn handle_cancel_path_request(&mut self, req: TmcRequest, commissioning: bool) -> bool {
        let channel = req.channel;
        let idx = usize::from(channel);
        if commissioning {
            let route = classify_commission_wait_cancel(channel, req.channel, N as u8);
            if route == CommissionWaitCancelRoute::Invalid {
                self.board
                    .enter_shutdown(ShutdownKind::InvalidChannel(req.channel));
                self.drivers[idx].runtime.request_restore_cancel();
                return false;
            }
            self.board.lower_enable_pin(channel);
            tmc_state(channel)
                .commissioning
                .commission_in_flight
                .store(false, Relaxed);
        }
        let commissioning_blocked = match &req.kind {
            TmcRequestKind::SetEnable(true) => {
                !self.drivers[idx].runtime.is_calibrated()
                    && commissioning_request_blocked(&self.drivers)
            }
            TmcRequestKind::Calibrate { .. }
            | TmcRequestKind::Commission { .. }
            | TmcRequestKind::SelfTest { .. } => commissioning_request_blocked(&self.drivers),
            _ => false,
        };
        let Some(outcome) = self
            .board
            .handle_request(channel, req, commissioning_blocked, &mut self.drivers)
            .await
        else {
            return false;
        };
        if let Some(reason) = outcome.shutdown {
            self.board.enter_shutdown(ShutdownKind::Request(reason));
        }
        if outcome.should_refresh_velocity_scale {
            self.board
                .velocity_scale_refresh(channel, &mut self.drivers[idx].runtime);
        }
        if !commissioning && self.drivers[idx].mode() == ChannelMode::Commissioning {
            self.scheduler
                .set_commission_due(channel, Some(self.board.now_us()));
        }
        if commissioning {
            self.drivers[idx].runtime.request_restore_cancel();
            return false;
        }
        outcome.tail != TmcControlRequestTail::SkipTickTail
    }
}

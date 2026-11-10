//! Motor lifecycle vocabulary and the closed-loop hold settle shared by the arm path.

use crate::commissioning::types::CommissioningBackend;
use crate::tmc_register_values::MOTION_POSITION_ADVANCED_PI;

/// A motor lifecycle flag transitioned by the electrical arm, step arm and disarm helpers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum LifecycleFlag {
    /// `DispatchState::motor_enabled` (electrical arm/disarm).
    MotorEnabled,
    /// `ArmingState::motor_armed` (step-timer processing arm/disarm).
    MotorArmed,
    /// `DispatchState::calibrated`.
    Calibrated,
}

pub(crate) async fn settle_closed_loop_hold_before_enable<B: CommissioningBackend>(
    backend: &mut B,
) -> Result<(), crate::commissioning::run_types::CommissionError> {
    let mut step = ClosedLoopHoldSettleStep::start();
    loop {
        if let Some(result) = step.advance(backend).await {
            return result;
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum ClosedLoopHoldSettleStep {
    CheckMode,
    ReadPositionActual,
    WritePositionActual {
        actual: u32,
    },
    ClearIntegrators {
        ops: [(foci_tmc4671::registers::Register, u32); 8],
        next: u8,
    },
    ClearStatusFlags,
}

impl ClosedLoopHoldSettleStep {
    pub(crate) const fn start() -> Self {
        Self::CheckMode
    }

    pub(crate) async fn advance<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
    ) -> Option<Result<(), crate::commissioning::run_types::CommissionError>> {
        use crate::commissioning::run_types::CommissionError;

        match self {
            Self::CheckMode => {
                let Ok(mode) = backend
                    .read_register(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION)
                    .await
                else {
                    return Some(Err(CommissionError::Spi));
                };
                if mode != MOTION_POSITION_ADVANCED_PI {
                    return Some(Ok(()));
                }
                *self = Self::ReadPositionActual;
                None
            }
            Self::ReadPositionActual => {
                match backend
                    .read_register(foci_tmc4671::registers::PID_POSITION_ACTUAL)
                    .await
                {
                    Ok(actual) => {
                        *self = Self::WritePositionActual { actual };
                        None
                    }
                    Err(_) => Some(Err(CommissionError::Spi)),
                }
            }
            Self::WritePositionActual { actual } => {
                use foci_tmc4671::registers::{
                    PID_ERROR_PID_FLUX_ERROR_SUM, PID_ERROR_PID_POSITION_ERROR_SUM,
                    PID_ERROR_PID_TORQUE_ERROR_SUM, PID_ERROR_PID_VELOCITY_ERROR_SUM, Register,
                };
                let actual = *actual;
                if backend
                    .write_register(foci_tmc4671::registers::PID_POSITION_ACTUAL, actual)
                    .await
                    .is_err()
                {
                    return Some(Err(CommissionError::Spi));
                }
                let mut ops = [(Register::new(0), 0u32); 8];
                for (i, sub) in [
                    PID_ERROR_PID_TORQUE_ERROR_SUM,
                    PID_ERROR_PID_FLUX_ERROR_SUM,
                    PID_ERROR_PID_VELOCITY_ERROR_SUM,
                    PID_ERROR_PID_POSITION_ERROR_SUM,
                ]
                .into_iter()
                .enumerate()
                {
                    ops[i * 2] = (sub.addr, u32::from(sub.sub_addr));
                    ops[i * 2 + 1] = (sub.data, 0);
                }
                *self = Self::ClearIntegrators { ops, next: 0 };
                None
            }
            Self::ClearIntegrators { ops, next } => {
                let (reg, value) = ops[*next as usize];
                if backend.write_register(reg, value).await.is_err() {
                    return Some(Err(CommissionError::Spi));
                }
                *next += 1;
                if *next >= 8 {
                    *self = Self::ClearStatusFlags;
                }
                None
            }
            Self::ClearStatusFlags => {
                Some(crate::commissioning::interlock::clear_status_flags_via_backend(backend).await)
            }
        }
    }
}

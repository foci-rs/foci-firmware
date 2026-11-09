//! Commissioning restore sequences used by terminal dispatch outcomes.

use crate::commissioning::types::CommissioningBackend;
use crate::state::tmc::TmcChannelState;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub(crate) enum GainsRestoreErrorKind {
    PiRepresentation,
    Spi,
    InvalidGains,
}

#[derive(Clone, Copy)]
pub(crate) enum CalibrateGainsRestoreStep {
    VerifyPiRepresentation {
        stored: Option<crate::pid::InnerLoopGains>,
        step: crate::tmc_control::pi_representation::PiRepresentationVerifyStep,
    },
    WriteFlux {
        gains: crate::pid::InnerLoopGains,
    },
    WriteTorque {
        torque_reg: u32,
    },
    WriteVelocity,
    WritePosition {
        position_reg: u32,
    },
    WriteVelocityLimit,
    WriteCurrentLimit,
}

impl CalibrateGainsRestoreStep {
    pub(crate) fn start(stored: Option<crate::pid::InnerLoopGains>) -> Self {
        Self::VerifyPiRepresentation {
            stored,
            step: crate::tmc_control::pi_representation::PiRepresentationVerifyStep::start(),
        }
    }

    pub(crate) async fn advance<B: CommissioningBackend>(
        &mut self,
        backend: &mut B,
        tmc_state: &TmcChannelState,
    ) -> Option<Result<(), GainsRestoreErrorKind>> {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::{
            PID_FLUX_P_FLUX_I, PID_POSITION_P_POSITION_I, PID_TORQUE_FLUX_LIMITS,
            PID_TORQUE_P_TORQUE_I, PID_VELOCITY_LIMIT, PID_VELOCITY_P_VELOCITY_I,
        };

        match self {
            Self::VerifyPiRepresentation { stored, step } => {
                let stored = *stored;
                match step.advance(backend, tmc_state).await {
                    None => None,
                    Some(Err(_)) => Some(Err(GainsRestoreErrorKind::PiRepresentation)),
                    Some(Ok(())) => {
                        *self = match stored {
                            Some(gains) => Self::WriteFlux { gains },
                            None => Self::WriteVelocity,
                        };
                        None
                    }
                }
            }
            Self::WriteFlux { gains } => {
                let gains = *gains;
                let (flux_reg, torque_reg) = gains.to_registers();
                if backend
                    .write_register(PID_FLUX_P_FLUX_I, flux_reg)
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                *self = Self::WriteTorque { torque_reg };
                None
            }
            Self::WriteTorque { torque_reg } => {
                let torque_reg = *torque_reg;
                if backend
                    .write_register(PID_TORQUE_P_TORQUE_I, torque_reg)
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                *self = Self::WriteVelocity;
                None
            }
            Self::WriteVelocity => {
                let Ok(gains) = tmc_state.host_config.load_outer_gains(Relaxed) else {
                    return Some(Err(GainsRestoreErrorKind::InvalidGains));
                };
                let (velocity_reg, position_reg) = gains.to_registers();
                if backend
                    .write_register(PID_VELOCITY_P_VELOCITY_I, velocity_reg)
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                *self = Self::WritePosition { position_reg };
                None
            }
            Self::WritePosition { position_reg } => {
                let position_reg = *position_reg;
                if backend
                    .write_register(PID_POSITION_P_POSITION_I, position_reg)
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                *self = Self::WriteVelocityLimit;
                None
            }
            Self::WriteVelocityLimit => {
                let velocity_limit = tmc_state.host_config.velocity_limit_cfg.load(Relaxed);
                if backend
                    .write_register(PID_VELOCITY_LIMIT, velocity_limit)
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                *self = Self::WriteCurrentLimit;
                None
            }
            Self::WriteCurrentLimit => {
                if backend
                    .write_register(
                        PID_TORQUE_FLUX_LIMITS,
                        crate::tmc_control::current_limit::operational_limit_register(tmc_state),
                    )
                    .await
                    .is_err()
                {
                    return Some(Err(GainsRestoreErrorKind::Spi));
                }
                Some(Ok(()))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::{MockBackend, SpiOp};
    use foci_firmware_macros::fixture_test;

    fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
        let state = crate::state::tmc::tmc_channel0();
        state.arming.mark_pi_representation_established();
        state
    }

    fn write_log(backend: &MockBackend) -> heapless::Vec<(u8, u32), 128> {
        let write_count = backend
            .spi_log
            .iter()
            .filter(|op| matches!(op, SpiOp::Write(_, _)))
            .count();
        let writes = backend
            .spi_log
            .iter()
            .filter_map(|op| {
                if let SpiOp::Write(addr, val) = op {
                    Some((*addr, *val))
                } else {
                    None
                }
            })
            .collect::<heapless::Vec<_, 128>>();
        assert_eq!(
            writes.len(),
            write_count,
            "write_log helper capacity truncated the SPI log"
        );
        writes
    }

    #[fixture_test]
    async fn calibrate_gains_restore_step_writes_all_gains_when_stored_present() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::*;
        let mut backend = MockBackend::new();
        let outer_gains = crate::pid::test_outer_gains(333, 44, 111, 22);
        tmc_state()
            .host_config
            .store_outer_gains(outer_gains, Relaxed);
        tmc_state()
            .host_config
            .velocity_limit_cfg
            .store(555_000, Relaxed);
        tmc_state().limits.store_current_limit(
            crate::commission_dispatch::test_support::current_limit(0x30),
            Relaxed,
        );
        let stored_gains = crate::pid::InnerLoopGains {
            flux_p: crate::pid::p_gain(100),
            flux_i: crate::pid::i_gain(10),
            torque_p: crate::pid::p_gain(200),
            torque_i: crate::pid::i_gain(20),
        };
        let (flux_reg, torque_reg) = stored_gains.to_registers();
        let mut step = CalibrateGainsRestoreStep::start(Some(stored_gains));
        let result = loop {
            match step.advance(&mut backend, tmc_state()).await {
                None => continue,
                Some(result) => break result,
            }
        };
        assert!(result.is_ok());
        let (velocity_reg, position_reg) = outer_gains.to_registers();
        assert_eq!(
            write_log(&backend).as_slice(),
            &[
                (
                    CONFIG_ADVANCED_PI_REPRESENT.addr.addr(),
                    u32::from(CONFIG_ADVANCED_PI_REPRESENT.sub_addr),
                ),
                (PID_FLUX_P_FLUX_I.addr(), flux_reg),
                (PID_TORQUE_P_TORQUE_I.addr(), torque_reg),
                (PID_VELOCITY_P_VELOCITY_I.addr(), velocity_reg),
                (PID_POSITION_P_POSITION_I.addr(), position_reg),
                (PID_VELOCITY_LIMIT.addr(), 555_000),
                (PID_TORQUE_FLUX_LIMITS.addr(), 0x30),
            ]
        );
        tmc_state()
            .host_config
            .store_outer_gains(crate::pid::DEFAULT_OUTER_GAINS, Relaxed);
        tmc_state().host_config.velocity_limit_cfg.store(0, Relaxed);
        tmc_state().limits.store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
            Relaxed,
        );
    }

    async fn gains_restore_limit_writes(reserved: bool) -> std::vec::Vec<u32> {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS;
        let mut backend = MockBackend::new();
        tmc_state()
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(377, 55, 211, 33), Relaxed);
        tmc_state().limits.store_current_limit(
            crate::commission_dispatch::test_support::current_limit(2557),
            Relaxed,
        );
        tmc_state()
            .limits
            .set_offset_headroom_reserved(reserved, Relaxed);
        let mut step = CalibrateGainsRestoreStep::start(None);

        let result = loop {
            if let Some(result) = step.advance(&mut backend, tmc_state()).await {
                break result;
            }
        };

        assert!(result.is_ok());
        write_log(&backend)
            .iter()
            .filter(|(addr, _)| *addr == PID_TORQUE_FLUX_LIMITS.addr())
            .map(|(_, value)| *value)
            .collect()
    }

    #[fixture_test]
    async fn gains_restore_writes_the_reserved_limit_while_the_reservation_is_set() {
        assert_eq!(
            gains_restore_limit_writes(true).await,
            std::vec![2557 - 1278]
        );
    }

    #[fixture_test]
    async fn gains_restore_writes_the_committed_limit_while_the_reservation_is_clear() {
        assert_eq!(gains_restore_limit_writes(false).await, std::vec![2557]);
    }

    #[fixture_test]
    async fn calibrate_gains_restore_step_skips_inner_when_stored_none() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::*;
        let mut backend = MockBackend::new();
        let outer_gains = crate::pid::test_outer_gains(377, 55, 211, 33);
        tmc_state()
            .host_config
            .store_outer_gains(outer_gains, Relaxed);
        tmc_state()
            .host_config
            .velocity_limit_cfg
            .store(666_000, Relaxed);
        tmc_state().limits.store_current_limit(
            crate::commission_dispatch::test_support::current_limit(0x50),
            Relaxed,
        );
        let mut step = CalibrateGainsRestoreStep::start(None);
        let result = loop {
            match step.advance(&mut backend, tmc_state()).await {
                None => continue,
                Some(result) => break result,
            }
        };
        assert!(result.is_ok());
        let (velocity_reg, position_reg) = outer_gains.to_registers();
        assert_eq!(
            write_log(&backend).as_slice(),
            &[
                (
                    CONFIG_ADVANCED_PI_REPRESENT.addr.addr(),
                    u32::from(CONFIG_ADVANCED_PI_REPRESENT.sub_addr),
                ),
                (PID_VELOCITY_P_VELOCITY_I.addr(), velocity_reg),
                (PID_POSITION_P_POSITION_I.addr(), position_reg),
                (PID_VELOCITY_LIMIT.addr(), 666_000),
                (PID_TORQUE_FLUX_LIMITS.addr(), 0x50),
            ]
        );
        tmc_state()
            .host_config
            .store_outer_gains(crate::pid::DEFAULT_OUTER_GAINS, Relaxed);
        tmc_state().host_config.velocity_limit_cfg.store(0, Relaxed);
        tmc_state().limits.store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::ZERO,
            Relaxed,
        );
    }

    #[fixture_test]
    async fn calibrate_gains_restore_step_rejects_corrupt_outer_storage_before_pid_write() {
        let mut backend = MockBackend::new();
        tmc_state().host_config.corrupt_outer_gain_for_test(0x8000);

        let mut step = CalibrateGainsRestoreStep::start(None);
        let result = loop {
            match step.advance(&mut backend, tmc_state()).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(result, Err(GainsRestoreErrorKind::InvalidGains));
        assert!(!backend.spi_log.iter().any(|op| {
            matches!(
                op,
                SpiOp::Write(addr, _)
                    if *addr
                        == foci_tmc4671::registers::PID_VELOCITY_P_VELOCITY_I.addr()
                        || *addr
                            == foci_tmc4671::registers::PID_POSITION_P_POSITION_I.addr()
            )
        }));
        tmc_state().host_config.store_outer_gains(
            crate::pid::DEFAULT_OUTER_GAINS,
            core::sync::atomic::Ordering::Relaxed,
        );
    }

    #[fixture_test]
    async fn calibrate_gains_restore_step_rejects_pi_representation_mismatch_before_pid_write() {
        let mut backend = MockBackend::new();
        tmc_state().arming.mark_pi_representation_established();
        backend.read_override = Some((
            foci_tmc4671::registers::CONFIG_ADVANCED_PI_REPRESENT
                .data
                .addr(),
            0,
        ));

        let mut step = CalibrateGainsRestoreStep::start(None);
        let result = loop {
            match step.advance(&mut backend, tmc_state()).await {
                None => continue,
                Some(result) => break result,
            }
        };

        assert_eq!(result, Err(GainsRestoreErrorKind::PiRepresentation));
        assert!(!backend.spi_log.iter().any(|op| {
            matches!(
                op,
                SpiOp::Write(addr, _)
                    if *addr
                        == foci_tmc4671::registers::PID_VELOCITY_P_VELOCITY_I.addr()
                        || *addr
                            == foci_tmc4671::registers::PID_POSITION_P_POSITION_I.addr()
            )
        }));
        tmc_state().arming.clear_pi_representation_established();
    }

    #[fixture_test]
    async fn calibrate_gains_restore_step_advances_one_op_per_call() {
        use core::sync::atomic::Ordering::Relaxed;
        crate::state::tmc::tmc_channel0().reset();
        tmc_state()
            .host_config
            .store_outer_gains(crate::pid::test_outer_gains(333, 44, 111, 22), Relaxed);
        tmc_state()
            .host_config
            .velocity_limit_cfg
            .store(555_000, Relaxed);
        tmc_state().limits.store_current_limit(
            foci_tmc4671::current_limit::PidTorqueFluxLimit::new(1234).unwrap(),
            Relaxed,
        );
        tmc_state().arming.mark_pi_representation_established();
        let stored = crate::pid::test_inner_gains(100, 10, 200, 20);

        let mut backend = MockBackend::new();
        let mut step = CalibrateGainsRestoreStep::start(Some(stored));
        let mut ticks = 0usize;
        loop {
            let before = backend.spi_log.len();
            let result = step.advance(&mut backend, tmc_state()).await;
            let after = backend.spi_log.len();
            assert!(
                after - before <= 1,
                "tick {}: advance() issued {} ops, expected at most 1",
                ticks,
                after - before
            );
            ticks += 1;
            if result.is_some() {
                break;
            }
        }

        crate::state::tmc::tmc_channel0().reset();
    }
}

//! Checked TMC4671 safety-register bootstrap shared by board firmware.

use crate::commissioning::backend::CommissionRegisterIo;
use crate::shutdown::ShutdownReason;
use foci_tmc4671::registers::{ADC_VM_LIMITS, ReadableRegister, STATUS_FLAGS, STATUS_MASK};
use foci_tmc4671::spi::{RetryPolicy, StatusClearPermit};

/// Safety-bootstrap operation that exhausted its retry budget.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum TmcSafetyBootstrapStage {
    /// Writing and verifying `ADC_VM_LIMITS` failed.
    AdcVmLimitsWrite,
    /// Writing and verifying `STATUS_MASK` failed.
    StatusMaskWrite,
    /// Reading pending `STATUS_FLAGS` failed.
    StatusFlagsRead,
    /// Clearing pending `STATUS_FLAGS` failed.
    StatusFlagsClear,
    /// `STATUS_FLAGS` still has a bit set that the corrected `status_mask`
    /// considers critical after the flags were cleared: a genuinely live fault,
    /// not a latch or a masked-out stale bit. Carries the flags read back.
    RetainedCriticalFault { flags: u32 },
}

/// Retained failure from one TMC4671 safety bootstrap.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub struct TmcSafetyBootstrapFailure {
    /// First bootstrap stage that exhausted its retry budget.
    pub stage: TmcSafetyBootstrapStage,
}

impl TmcSafetyBootstrapFailure {
    /// Map this failure to the channel-specific static shutdown reason.
    pub const fn shutdown_reason(self, channel: u8) -> ShutdownReason {
        match (channel, self.stage) {
            (0, TmcSafetyBootstrapStage::AdcVmLimitsWrite) => {
                ShutdownReason::TmcBootstrapCh0AdcVmLimitsWriteFailed
            }
            (0, TmcSafetyBootstrapStage::StatusMaskWrite) => {
                ShutdownReason::TmcBootstrapCh0StatusMaskWriteFailed
            }
            (0, TmcSafetyBootstrapStage::StatusFlagsRead) => {
                ShutdownReason::TmcBootstrapCh0StatusFlagsReadFailed
            }
            (0, TmcSafetyBootstrapStage::StatusFlagsClear) => {
                ShutdownReason::TmcBootstrapCh0StatusFlagsClearFailed
            }
            (1, TmcSafetyBootstrapStage::AdcVmLimitsWrite) => {
                ShutdownReason::TmcBootstrapCh1AdcVmLimitsWriteFailed
            }
            (1, TmcSafetyBootstrapStage::StatusMaskWrite) => {
                ShutdownReason::TmcBootstrapCh1StatusMaskWriteFailed
            }
            (1, TmcSafetyBootstrapStage::StatusFlagsRead) => {
                ShutdownReason::TmcBootstrapCh1StatusFlagsReadFailed
            }
            (1, TmcSafetyBootstrapStage::StatusFlagsClear) => {
                ShutdownReason::TmcBootstrapCh1StatusFlagsClearFailed
            }
            (0, TmcSafetyBootstrapStage::RetainedCriticalFault { .. }) => {
                ShutdownReason::TmcBootstrapCh0RetainedCriticalFault
            }
            (1, TmcSafetyBootstrapStage::RetainedCriticalFault { .. }) => {
                ShutdownReason::TmcBootstrapCh1RetainedCriticalFault
            }
            _ => ShutdownReason::InvalidTmcChannel,
        }
    }
}

async fn retry_plain_read<B: CommissionRegisterIo>(
    backend: &mut B,
    register: impl ReadableRegister,
) -> Result<u32, ()> {
    let max_attempts = RetryPolicy::production().max_attempts.max(1);
    for attempt in 0..max_attempts {
        match backend.read_register(register).await {
            Ok(value) => return Ok(value),
            Err(_) if attempt + 1 == max_attempts => return Err(()),
            Err(_) => {}
        }
    }
    Err(())
}

/// Permit for the boot-time `STATUS_FLAGS` clear.
///
/// The bootstrap clear runs before the fault interlock has any state to consult, so it does not go
/// through `commissioning::interlock`. Its precondition is that the stage is still disabled at
/// boot, which [`bootstrap_tmc_safety`] runs under, and only that function constructs this token.
struct BootstrapClear(());

impl StatusClearPermit for BootstrapClear {}

async fn retry_status_flags_clear<B: CommissionRegisterIo>(
    backend: &mut B,
    permit: &BootstrapClear,
) -> Result<(), ()> {
    let max_attempts = RetryPolicy::production().max_attempts.max(1);
    for attempt in 0..max_attempts {
        match backend.clear_status_flags(permit).await {
            Ok(()) => return Ok(()),
            Err(_) if attempt + 1 == max_attempts => return Err(()),
            Err(_) => {}
        }
    }
    Err(())
}

/// Configure the safety registers required before normal TMC operation.
///
/// Writes `ADC_VM_LIMITS` to its maximum-safe value, writes `status_mask`
/// to `STATUS_MASK`, then reads back `STATUS_FLAGS`. A critical bit set in the
/// readback is a latch the chip kept across a reset: the stage is disabled at
/// this point, so the flags are cleared and read back. A latch that stays down
/// is recovered and its flags are returned; one that re-asserts is a live fault
/// and fails with `RetainedCriticalFault`. `STATUS_FLAGS` is then cleared.
/// `channel` is used for diagnostics only.
///
/// # Errors
///
/// Returns `Err` if any SPI write-verify or read exhausts its retry
/// budget (`AdcVmLimitsWrite`, `StatusMaskWrite`, `StatusFlagsRead`,
/// `StatusFlagsClear`), or if a critical fault survives the clear
/// (`RetainedCriticalFault`, carrying the flags read back).
pub async fn bootstrap_tmc_safety<B: CommissionRegisterIo>(
    backend: &mut B,
    channel: u8,
    status_mask: u32,
) -> Result<Option<u32>, TmcSafetyBootstrapFailure> {
    backend
        .write_register_verified(ADC_VM_LIMITS, u32::MAX)
        .await
        .map_err(|_| TmcSafetyBootstrapFailure {
            stage: TmcSafetyBootstrapStage::AdcVmLimitsWrite,
        })?;
    backend
        .write_register_verified(STATUS_MASK, status_mask)
        .await
        .map_err(|_| TmcSafetyBootstrapFailure {
            stage: TmcSafetyBootstrapStage::StatusMaskWrite,
        })?;
    let flags = retry_plain_read(backend, STATUS_FLAGS)
        .await
        .map_err(|()| TmcSafetyBootstrapFailure {
            stage: TmcSafetyBootstrapStage::StatusFlagsRead,
        })?;
    let mut cleared = None;
    if flags & status_mask != 0 {
        defmt::error!(
            "TMC4671 channel {} safety bootstrap: latched critical fault, STATUS_FLAGS={:#010x}",
            channel,
            flags
        );
        retry_status_flags_clear(backend, &BootstrapClear(()))
            .await
            .map_err(|()| TmcSafetyBootstrapFailure {
                stage: TmcSafetyBootstrapStage::StatusFlagsClear,
            })?;
        let after = retry_plain_read(backend, STATUS_FLAGS)
            .await
            .map_err(|()| TmcSafetyBootstrapFailure {
                stage: TmcSafetyBootstrapStage::StatusFlagsRead,
            })?;
        if after & status_mask != 0 {
            defmt::error!(
                "TMC4671 channel {} safety bootstrap: fault persists after clear, STATUS_FLAGS={:#010x}",
                channel,
                after
            );
            return Err(TmcSafetyBootstrapFailure {
                stage: TmcSafetyBootstrapStage::RetainedCriticalFault { flags: after },
            });
        }
        cleared = Some(flags);
    }
    retry_status_flags_clear(backend, &BootstrapClear(()))
        .await
        .map_err(|()| TmcSafetyBootstrapFailure {
            stage: TmcSafetyBootstrapStage::StatusFlagsClear,
        })?;
    Ok(cleared)
}

/// Return the lowest channel whose bootstrap failed without consuming results.
pub fn first_tmc_safety_bootstrap_failure(
    results: &[Result<(), TmcSafetyBootstrapFailure>],
) -> Option<(u8, TmcSafetyBootstrapFailure)> {
    results.iter().enumerate().find_map(|(index, result)| {
        let channel = u8::try_from(index).ok()?;
        result
            .as_ref()
            .err()
            .copied()
            .map(|failure| (channel, failure))
    })
}

#[cfg(test)]
mod tests {
    use super::{
        TmcSafetyBootstrapFailure, TmcSafetyBootstrapStage, bootstrap_tmc_safety,
        first_tmc_safety_bootstrap_failure,
    };
    use crate::commission_dispatch::test_support::{MockBackend, SpiOp};
    use crate::shutdown::ShutdownReason;
    use foci_tmc4671::registers::{ADC_VM_LIMITS, STATUS_FLAGS, STATUS_MASK};

    const MASKS: [u32; 2] = [1 << 26, (1 << 26) | (1 << 27)];

    fn failure(stage: TmcSafetyBootstrapStage) -> TmcSafetyBootstrapFailure {
        TmcSafetyBootstrapFailure { stage }
    }

    #[test]
    fn tmc_safety_bootstrap_writes_exact_sequence_for_each_board_mask() {
        pollster::block_on(async {
            for mask in MASKS {
                let mut backend = MockBackend::new();
                let result = bootstrap_tmc_safety(&mut backend, 0, mask).await;

                assert_eq!(result, Ok(None));
                assert_eq!(backend.spi_log.len(), 6);
                assert!(
                    matches!(backend.spi_log[0], SpiOp::Write(addr, u32::MAX) if addr == ADC_VM_LIMITS.addr())
                );
                assert!(matches!(backend.spi_log[1], SpiOp::Read));
                assert!(
                    matches!(backend.spi_log[2], SpiOp::Write(addr, value) if addr == STATUS_MASK.addr() && value == mask)
                );
                assert!(matches!(backend.spi_log[3], SpiOp::Read));
                assert!(matches!(backend.spi_log[4], SpiOp::Read));
                assert!(
                    matches!(backend.spi_log[5], SpiOp::Write(addr, 0) if addr == STATUS_FLAGS.addr())
                );
            }
        });
    }

    #[test]
    fn tmc_safety_bootstrap_recovers_one_transient_failure_at_every_stage() {
        pollster::block_on(async {
            let cases = [
                (ADC_VM_LIMITS.addr(), true),
                (STATUS_MASK.addr(), true),
                (STATUS_FLAGS.addr(), false),
                (STATUS_FLAGS.addr(), true),
            ];

            for (index, (address, is_write)) in cases.into_iter().enumerate() {
                let mut backend = MockBackend::new();
                if is_write {
                    backend.fail_writes_remaining = Some((address, 1));
                } else {
                    backend.fail_reads_remaining = Some((address, 1));
                }

                let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

                assert_eq!(result, Ok(None), "transient stage {index}");
                assert_eq!(backend.spi_log.len(), 7, "transient stage {index}");
            }
        });
    }

    #[test]
    fn tmc_safety_bootstrap_stops_after_first_exhausted_stage() {
        pollster::block_on(async {
            let cases = [
                (
                    TmcSafetyBootstrapStage::AdcVmLimitsWrite,
                    ADC_VM_LIMITS.addr(),
                    true,
                    3,
                ),
                (
                    TmcSafetyBootstrapStage::StatusMaskWrite,
                    STATUS_MASK.addr(),
                    true,
                    5,
                ),
                (
                    TmcSafetyBootstrapStage::StatusFlagsRead,
                    STATUS_FLAGS.addr(),
                    false,
                    7,
                ),
                (
                    TmcSafetyBootstrapStage::StatusFlagsClear,
                    STATUS_FLAGS.addr(),
                    true,
                    8,
                ),
            ];

            for (stage, address, is_write, expected_ops) in cases {
                let mut backend = MockBackend::new();
                if is_write {
                    backend.fail_on_write = Some(address);
                } else {
                    backend.fail_on_read = Some(address);
                }

                let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

                assert_eq!(result, Err(failure(stage)));
                assert_eq!(backend.spi_log.len(), expected_ops, "stage {stage:?}");
            }
        });
    }

    #[test]
    fn tmc_safety_bootstrap_clears_a_latched_critical_fault_and_reports_its_flags() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override_remaining = Some((STATUS_FLAGS.addr(), MASKS[0], 1));

            let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

            assert_eq!(result, Ok(Some(MASKS[0])));
            assert_eq!(backend.spi_log.len(), 8);
            assert!(
                matches!(backend.spi_log[5], SpiOp::Write(addr, 0) if addr == STATUS_FLAGS.addr()),
                "the latch is cleared before it is read back"
            );
            assert!(matches!(backend.spi_log[6], SpiOp::Read));
        });
    }

    #[test]
    fn tmc_safety_bootstrap_fails_when_a_critical_fault_survives_the_clear() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override = Some((STATUS_FLAGS.addr(), MASKS[0]));

            let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

            assert_eq!(
                result,
                Err(TmcSafetyBootstrapFailure {
                    stage: TmcSafetyBootstrapStage::RetainedCriticalFault { flags: MASKS[0] },
                })
            );
            assert_eq!(backend.spi_log.len(), 7);
            assert!(matches!(backend.spi_log[6], SpiOp::Read));
        });
    }

    #[test]
    fn tmc_safety_bootstrap_fails_when_the_latched_fault_cannot_be_cleared() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override = Some((STATUS_FLAGS.addr(), MASKS[0]));
            backend.fail_on_write = Some(STATUS_FLAGS.addr());

            let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

            assert_eq!(
                result,
                Err(failure(TmcSafetyBootstrapStage::StatusFlagsClear))
            );
        });
    }

    #[test]
    fn tmc_safety_bootstrap_clears_a_stale_masked_out_bit_normally() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override = Some((STATUS_FLAGS.addr(), 1 << 28));

            let result = bootstrap_tmc_safety(&mut backend, 0, MASKS[0]).await;

            assert_eq!(result, Ok(None));
            assert_eq!(backend.spi_log.len(), 6);
            assert!(
                matches!(backend.spi_log[5], SpiOp::Write(addr, 0) if addr == STATUS_FLAGS.addr())
            );
        });
    }

    #[test]
    fn tmc_safety_bootstrap_retained_fault_check_uses_each_board_critical_mask() {
        pollster::block_on(async {
            const BOARD_MASK: u32 = 1 << 26;
            let mut backend = MockBackend::new();
            backend.read_override = Some((STATUS_FLAGS.addr(), BOARD_MASK));

            let result = bootstrap_tmc_safety(&mut backend, 1, BOARD_MASK).await;

            assert_eq!(
                result,
                Err(TmcSafetyBootstrapFailure {
                    stage: TmcSafetyBootstrapStage::RetainedCriticalFault { flags: BOARD_MASK },
                })
            );
        });
    }

    #[test]
    fn tmc_safety_bootstrap_selects_lowest_failed_channel_without_consuming_results() {
        let channel_zero = failure(TmcSafetyBootstrapStage::StatusMaskWrite);
        let channel_one = failure(TmcSafetyBootstrapStage::StatusFlagsClear);
        let results = [Err(channel_zero), Err(channel_one)];

        assert_eq!(
            first_tmc_safety_bootstrap_failure(&results),
            Some((0, channel_zero))
        );
        assert_eq!(results, [Err(channel_zero), Err(channel_one)]);
    }

    #[test]
    fn tmc_safety_bootstrap_maps_all_channel_stage_shutdown_reasons() {
        let cases = [
            (
                0,
                TmcSafetyBootstrapStage::AdcVmLimitsWrite,
                ShutdownReason::TmcBootstrapCh0AdcVmLimitsWriteFailed,
                "TMC4671 ch0 bootstrap: ADC_VM_LIMITS write failed",
            ),
            (
                0,
                TmcSafetyBootstrapStage::StatusMaskWrite,
                ShutdownReason::TmcBootstrapCh0StatusMaskWriteFailed,
                "TMC4671 ch0 bootstrap: STATUS_MASK write failed",
            ),
            (
                0,
                TmcSafetyBootstrapStage::StatusFlagsRead,
                ShutdownReason::TmcBootstrapCh0StatusFlagsReadFailed,
                "TMC4671 ch0 bootstrap: STATUS_FLAGS read failed",
            ),
            (
                0,
                TmcSafetyBootstrapStage::StatusFlagsClear,
                ShutdownReason::TmcBootstrapCh0StatusFlagsClearFailed,
                "TMC4671 ch0 bootstrap: STATUS_FLAGS clear failed",
            ),
            (
                1,
                TmcSafetyBootstrapStage::AdcVmLimitsWrite,
                ShutdownReason::TmcBootstrapCh1AdcVmLimitsWriteFailed,
                "TMC4671 ch1 bootstrap: ADC_VM_LIMITS write failed",
            ),
            (
                1,
                TmcSafetyBootstrapStage::StatusMaskWrite,
                ShutdownReason::TmcBootstrapCh1StatusMaskWriteFailed,
                "TMC4671 ch1 bootstrap: STATUS_MASK write failed",
            ),
            (
                1,
                TmcSafetyBootstrapStage::StatusFlagsRead,
                ShutdownReason::TmcBootstrapCh1StatusFlagsReadFailed,
                "TMC4671 ch1 bootstrap: STATUS_FLAGS read failed",
            ),
            (
                1,
                TmcSafetyBootstrapStage::StatusFlagsClear,
                ShutdownReason::TmcBootstrapCh1StatusFlagsClearFailed,
                "TMC4671 ch1 bootstrap: STATUS_FLAGS clear failed",
            ),
            (
                0,
                TmcSafetyBootstrapStage::RetainedCriticalFault { flags: 0 },
                ShutdownReason::TmcBootstrapCh0RetainedCriticalFault,
                "TMC4671 ch0 bootstrap: retained critical fault",
            ),
            (
                1,
                TmcSafetyBootstrapStage::RetainedCriticalFault { flags: 0 },
                ShutdownReason::TmcBootstrapCh1RetainedCriticalFault,
                "TMC4671 ch1 bootstrap: retained critical fault",
            ),
        ];

        for (channel, stage, expected_reason, expected_message) in cases {
            let reason = failure(stage).shutdown_reason(channel);
            assert_eq!(reason, expected_reason);
            assert_eq!(reason.message(), expected_message);
        }
        assert_eq!(
            failure(TmcSafetyBootstrapStage::StatusMaskWrite).shutdown_reason(2),
            ShutdownReason::InvalidTmcChannel
        );
    }
}

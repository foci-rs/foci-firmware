//! Phase 1: ADC offset calibration.
//! programs them back into `ADC_I0/I1_SCALE_OFFSET`.

use super::{AdcCalState, CoilCheckState, CoilTestState, EncoderCheckState, InnerPhase};
use crate::commissioning::run_types::{CommissionError, CommissionPhase, InnerSequence};
use crate::commissioning::types::{AdcCalResult, CommissioningBackend, StepResult};
use crate::tmc_register_values::{
    MOTION_STOPPED, PWM_CHOP_CENTERED_FOC, PWM_CHOP_OFF, STEPPER_MOTOR_TYPE_N_POLE_PAIRS,
    adc_i0_scale_offset, adc_i1_scale_offset,
};

const ADC_CALIBRATION_SAMPLES: u16 = 128;

const ADC_CALIBRATION_SETTLE_US: u64 = 250_000;

const ADC_CALIBRATION_SAMPLE_PERIOD_US: u64 = 1_000;

const ADC_OFFSET_MIN: u16 = 30_000;
const ADC_OFFSET_MAX: u16 = 36_000;

async fn adc_calibrate_setup<B: CommissioningBackend>(
    phase: &mut InnerPhase,
    backend: &mut B,
) -> StepResult {
    use foci_tmc4671::registers::{
        ADC_I_SELECT, ADC_I0_SCALE_OFFSET, ADC_I1_SCALE_OFFSET, DSADC_MDEC_B_MDEC_A,
        MODE_RAMP_MODE_MOTION, MOTOR_TYPE_N_POLE_PAIRS, PID_TORQUE_FLUX_TARGET,
        PIDOUT_UQ_UD_LIMITS, PWM_BBM_H_BBM_L, PWM_MAXCNT, PWM_POLARITIES, PWM_SV_CHOP, UQ_UD_EXT,
    };

    let InnerPhase::AdcCalibrate(cal_state) = phase else {
        unreachable!("matched by the dispatcher");
    };
    let AdcCalState::Setup = cal_state else {
        unreachable!("matched by the dispatcher");
    };
    backend.set_enable_pin(false);
    if backend
        .write_register(MODE_RAMP_MODE_MOTION, MOTION_STOPPED)
        .await
        .is_err()
        || backend
            .write_register(PIDOUT_UQ_UD_LIMITS, 1024)
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    match backend.read_register(PIDOUT_UQ_UD_LIMITS).await {
        Ok(1024) => {}
        _ => return super::fail_inner(phase, CommissionError::Spi),
    }

    if backend
        .write_register_verified(PID_TORQUE_FLUX_TARGET, 0)
        .await
        .is_err()
        || backend.write_register_verified(UQ_UD_EXT, 0).await.is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    if backend
        .write_register_verified(PWM_POLARITIES, 0)
        .await
        .is_err()
        || backend
            .write_register_verified(PWM_MAXCNT, u32::from(backend.pwm_maxcnt()))
            .await
            .is_err()
        || backend
            .write_register_verified(PWM_BBM_H_BBM_L, backend.bbm_register())
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }
    if backend
        .write_register(PWM_SV_CHOP, PWM_CHOP_OFF)
        .await
        .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    if backend
        .read_register_verified(MODE_RAMP_MODE_MOTION, MOTION_STOPPED)
        .await
        .is_err()
        || backend
            .read_register_verified(PWM_SV_CHOP, PWM_CHOP_OFF)
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    if backend
        .write_register_verified(DSADC_MDEC_B_MDEC_A, backend.dsadc_mdec_register())
        .await
        .is_err()
        || backend
            .write_register_verified(ADC_I_SELECT, backend.tmc_config().adc_i_select)
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    if backend
        .write_register_verified(MOTOR_TYPE_N_POLE_PAIRS, STEPPER_MOTOR_TYPE_N_POLE_PAIRS)
        .await
        .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }
    backend.store_motor_sentinel(STEPPER_MOTOR_TYPE_N_POLE_PAIRS);

    if backend
        .write_register_verified(ADC_I0_SCALE_OFFSET, adc_i0_scale_offset(0))
        .await
        .is_err()
        || backend
            .write_register_verified(ADC_I1_SCALE_OFFSET, adc_i1_scale_offset(0))
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }
    backend.set_enable_pin(true);

    let Some(deadline) = backend.elapsed_us().checked_add(ADC_CALIBRATION_SETTLE_US) else {
        return super::fail_inner(phase, CommissionError::InvalidSchedule);
    };
    *cal_state = AdcCalState::Settle {
        deadline_us: deadline,
    };
    StepResult::At(deadline)
}

fn adc_calibrate_settle<B: CommissioningBackend>(
    phase: &mut InnerPhase,
    backend: &mut B,
) -> StepResult {
    let InnerPhase::AdcCalibrate(cal_state) = phase else {
        unreachable!("matched by the dispatcher");
    };
    let AdcCalState::Settle { deadline_us } = cal_state else {
        unreachable!("matched by the dispatcher");
    };
    let now_us = backend.elapsed_us();
    if now_us < *deadline_us {
        return StepResult::At(*deadline_us);
    }
    let Some(next_sample_us) = now_us.checked_add(ADC_CALIBRATION_SAMPLE_PERIOD_US) else {
        return super::fail_inner(phase, CommissionError::InvalidSchedule);
    };
    *cal_state = AdcCalState::Sample {
        sum_i0: 0,
        sum_i1: 0,
        count: 0,
        next_sample_us,
    };
    StepResult::At(next_sample_us)
}

async fn adc_calibrate_sample<B: CommissioningBackend>(
    phase: &mut InnerPhase,
    backend: &mut B,
) -> StepResult {
    use foci_tmc4671::registers::ADC_IWY_IUX;

    let InnerPhase::AdcCalibrate(cal_state) = phase else {
        unreachable!("matched by the dispatcher");
    };
    let AdcCalState::Sample {
        sum_i0,
        sum_i1,
        count,
        next_sample_us,
    } = cal_state
    else {
        unreachable!("matched by the dispatcher");
    };
    let now_us = backend.elapsed_us();
    if now_us < *next_sample_us {
        return StepResult::At(*next_sample_us);
    }
    match backend.read_register(ADC_IWY_IUX).await {
        Ok(raw) => {
            let i_ux = i32::from((raw & 0xFFFF) as i16);
            let i_wy = i32::from(((raw >> 16) & 0xFFFF) as i16);
            *sum_i0 += i_ux;
            *sum_i1 += i_wy;
            *count += 1;
        }
        Err(_) => {
            return super::fail_inner(phase, CommissionError::Spi);
        }
    }
    if *count >= ADC_CALIBRATION_SAMPLES {
        *cal_state = AdcCalState::Finalize {
            sum_i0: *sum_i0,
            sum_i1: *sum_i1,
        };
        StepResult::ReadyNow
    } else {
        let next_deadline = match crate::commissioning::schedule::next_grid_deadline(
            *next_sample_us,
            ADC_CALIBRATION_SAMPLE_PERIOD_US,
            now_us,
        ) {
            Ok(deadline) => deadline,
            Err(error) => return super::fail_inner(phase, error),
        };
        *next_sample_us = next_deadline;
        StepResult::At(next_deadline)
    }
}

async fn adc_calibrate_finalize<B: CommissioningBackend>(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    adc_cal: &mut Option<AdcCalResult>,
    selftest_results: &mut crate::selftest::SelftestResults,
    backend: &mut B,
) -> StepResult {
    use foci_tmc4671::registers::{
        ADC_I0_SCALE_OFFSET, ADC_I1_SCALE_OFFSET, MODE_RAMP_MODE_MOTION, PID_TORQUE_FLUX_TARGET,
        PWM_SV_CHOP, UQ_UD_EXT,
    };

    let InnerPhase::AdcCalibrate(cal_state) = phase else {
        unreachable!("matched by the dispatcher");
    };
    let AdcCalState::Finalize { sum_i0, sum_i1 } = cal_state else {
        unreachable!("matched by the dispatcher");
    };
    let n = i32::from(ADC_CALIBRATION_SAMPLES);
    let offset_i0 = (*sum_i0 / n) as i16 as u16;
    let offset_i1 = (*sum_i1 / n) as i16 as u16;

    if !(ADC_OFFSET_MIN..=ADC_OFFSET_MAX).contains(&offset_i0)
        || !(ADC_OFFSET_MIN..=ADC_OFFSET_MAX).contains(&offset_i1)
    {
        if matches!(sequence, InnerSequence::Selftest) {
            selftest_results.set(
                crate::selftest::SelftestStage::AdcCalibration,
                crate::selftest::SelftestStageValue::fail(0),
            );
        }
        return super::fail_inner(phase, CommissionError::AdcFault);
    }

    if matches!(sequence, InnerSequence::Selftest) {
        selftest_results.set(
            crate::selftest::SelftestStage::AdcCalibration,
            crate::selftest::SelftestStageValue::adc_offsets(offset_i0, offset_i1),
        );
    }

    let adc_i0_word = adc_i0_scale_offset(offset_i0);
    let adc_i1_word = adc_i1_scale_offset(offset_i1);
    if backend
        .write_register_verified(ADC_I0_SCALE_OFFSET, adc_i0_word)
        .await
        .is_err()
        || backend
            .write_register_verified(ADC_I1_SCALE_OFFSET, adc_i1_word)
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    if backend
        .write_register(MODE_RAMP_MODE_MOTION, MOTION_STOPPED)
        .await
        .is_err()
        || backend
            .write_register(PID_TORQUE_FLUX_TARGET, 0)
            .await
            .is_err()
        || backend.write_register(UQ_UD_EXT, 0).await.is_err()
        || backend
            .write_register_verified(PWM_SV_CHOP, PWM_CHOP_CENTERED_FOC)
            .await
            .is_err()
    {
        return super::fail_inner(phase, CommissionError::Spi);
    }

    let encoder_count = backend.read_mechanical_encoder_position_counts().await;
    *adc_cal = Some(AdcCalResult {
        adc_i0: offset_i0,
        adc_i1: offset_i1,
        encoder_count,
    });

    match sequence {
        InnerSequence::Calibrate => {
            *phase = InnerPhase::EncoderCheck {
                state: EncoderCheckState::Setup,
            };
            StepResult::PhaseChanged(CommissionPhase::EncoderCheck)
        }
        InnerSequence::Selftest | InnerSequence::Commission => {
            *phase = InnerPhase::CoilCheck {
                state: CoilCheckState::CoilA(CoilTestState::Setup { phase: 0 }),
                coil_a: None,
            };
            StepResult::PhaseChanged(CommissionPhase::CoilCheck)
        }
    }
}

pub(crate) async fn step_adc_calibrate<B: CommissioningBackend>(
    phase: &mut InnerPhase,
    sequence: InnerSequence,
    adc_cal: &mut Option<AdcCalResult>,
    selftest_results: &mut crate::selftest::SelftestResults,
    backend: &mut B,
) -> StepResult {
    let InnerPhase::AdcCalibrate(cal_state) = phase else {
        return StepResult::ReadyNow;
    };

    match cal_state {
        AdcCalState::Setup => adc_calibrate_setup(phase, backend).await,

        AdcCalState::Settle { .. } => adc_calibrate_settle(phase, backend),

        AdcCalState::Sample { .. } => adc_calibrate_sample(phase, backend).await,

        AdcCalState::Finalize { .. } => {
            adc_calibrate_finalize(phase, sequence, adc_cal, selftest_results, backend).await
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission_dispatch::test_support::{MockBackend, SpiOp};
    use crate::commissioning::types::StepResult;

    const ADC_CALIBRATION_MAX_REGISTER_OPS_PER_ARM: usize = 26;

    fn offset_sum(offset: u16) -> i32 {
        i32::from(offset.cast_signed()) * i32::from(ADC_CALIBRATION_SAMPLES)
    }

    fn register_op_count(backend: &MockBackend) -> usize {
        backend
            .spi_log
            .iter()
            .filter(|op| !matches!(op, SpiOp::EnablePin(_)))
            .count()
    }

    #[test]
    fn setup_fails_closed_when_a_pre_enable_write_fails() {
        use foci_tmc4671::registers::*;

        let pre_enable_registers = [
            PID_TORQUE_FLUX_TARGET.addr(),
            UQ_UD_EXT.addr(),
            PWM_POLARITIES.addr(),
            PWM_MAXCNT.addr(),
            PWM_BBM_H_BBM_L.addr(),
            DSADC_MDEC_B_MDEC_A.addr(),
            ADC_I_SELECT.addr(),
            ADC_I0_SCALE_OFFSET.addr(),
            ADC_I1_SCALE_OFFSET.addr(),
        ];

        for addr in pre_enable_registers {
            pollster::block_on(async {
                let mut backend = MockBackend::new();
                backend.fail_on_write = Some(addr);
                let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Setup);
                let mut adc_cal = None;
                let mut selftest_results = crate::selftest::SelftestResults::default();

                let result = step_adc_calibrate(
                    &mut phase,
                    InnerSequence::Calibrate,
                    &mut adc_cal,
                    &mut selftest_results,
                    &mut backend,
                )
                .await;

                assert!(
                    matches!(result, StepResult::InnerFailed(CommissionError::Spi)),
                    "register 0x{addr:02x} write failure must fail the setup arm, got {result:?}"
                );
                assert!(
                    !backend.enable_pin,
                    "register 0x{addr:02x} write failure must not leave the motor enabled"
                );
            });
        }
    }

    #[test]
    fn setup_writes_board_configured_adc_i_select() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.tmc_config.adc_i_select = 0x1234_5678;
            let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Setup);
            let mut adc_cal = None;
            let mut selftest_results = crate::selftest::SelftestResults::default();

            let result = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;

            assert!(matches!(result, StepResult::At(ADC_CALIBRATION_SETTLE_US)));
            assert!(register_op_count(&backend) <= ADC_CALIBRATION_MAX_REGISTER_OPS_PER_ARM);
            assert!(
                backend.spi_log.iter().any(|op| matches!(
                    op,
                    SpiOp::Write(addr, 0x1234_5678)
                        if *addr == foci_tmc4671::registers::ADC_I_SELECT.addr()
                )),
                "ADC setup must use the board-provided ADC_I_SELECT value"
            );
        });
    }

    #[test]
    fn adc_settle_reports_its_deadline_and_arms_the_sample_grid_when_due() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.elapsed_us_value = 100;
            let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Settle {
                deadline_us: 250_000,
            });
            let mut adc_cal = None;
            let mut selftest_results = crate::selftest::SelftestResults::default();

            let early = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;
            assert!(matches!(early, StepResult::At(250_000)));
            assert_eq!(register_op_count(&backend), 0);

            backend.elapsed_us_value = 250_000;
            let due = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;
            assert!(matches!(due, StepResult::At(251_000)));
            assert!(matches!(
                phase,
                InnerPhase::AdcCalibrate(AdcCalState::Sample {
                    next_sample_us: 251_000,
                    ..
                })
            ));
        });
    }

    #[test]
    fn late_adc_offset_sample_reads_once_and_skips_to_the_future_grid() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.elapsed_us_value = 3_500;
            let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Sample {
                sum_i0: 0,
                sum_i1: 0,
                count: 0,
                next_sample_us: 1_000,
            });
            let mut adc_cal = None;
            let mut selftest_results = crate::selftest::SelftestResults::default();

            let result = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;

            assert!(matches!(result, StepResult::At(4_000)));
            assert_eq!(register_op_count(&backend), 1);
            assert!(matches!(
                phase,
                InnerPhase::AdcCalibrate(AdcCalState::Sample {
                    count: 1,
                    next_sample_us: 4_000,
                    ..
                })
            ));
        });
    }

    #[test]
    fn adc_cal_stores_sentinel_after_motor_type_write() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Setup);
            let mut adc_cal = None;
            let mut selftest_results = crate::selftest::SelftestResults::default();

            let result = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;

            assert!(matches!(result, StepResult::At(ADC_CALIBRATION_SETTLE_US)));
            assert_eq!(
                backend.last_motor_sentinel_stored.get(),
                Some((2 << 16) | 50),
            );
        });
    }

    #[test]
    fn finalize_fails_when_programmed_adc_offset_does_not_verify() {
        pollster::block_on(async {
            let mut backend = MockBackend::new();
            backend.read_override = Some((
                foci_tmc4671::registers::ADC_I0_SCALE_OFFSET.addr(),
                (256 << 16) | 32_999,
            ));
            let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Finalize {
                sum_i0: offset_sum(33_000),
                sum_i1: offset_sum(33_100),
            });
            let mut adc_cal = None;
            let mut selftest_results = crate::selftest::SelftestResults::default();

            let result = step_adc_calibrate(
                &mut phase,
                InnerSequence::Calibrate,
                &mut adc_cal,
                &mut selftest_results,
                &mut backend,
            )
            .await;

            assert!(matches!(
                result,
                StepResult::InnerFailed(CommissionError::Spi)
            ));
            assert!(adc_cal.is_none());
        });
    }

    #[test]
    fn finalize_restores_chop_after_the_offsets_and_hands_off_to_the_next_phase() {
        use foci_tmc4671::registers::{ADC_I0_SCALE_OFFSET, ADC_I1_SCALE_OFFSET, PWM_SV_CHOP};

        for (sequence, expected_phase) in [
            (InnerSequence::Calibrate, CommissionPhase::EncoderCheck),
            (InnerSequence::Commission, CommissionPhase::CoilCheck),
            (InnerSequence::Selftest, CommissionPhase::CoilCheck),
        ] {
            pollster::block_on(async {
                let mut backend = MockBackend::new();
                let mut phase = InnerPhase::AdcCalibrate(AdcCalState::Finalize {
                    sum_i0: offset_sum(33_000),
                    sum_i1: offset_sum(33_100),
                });
                let mut adc_cal = None;
                let mut selftest_results = crate::selftest::SelftestResults::default();

                let result = step_adc_calibrate(
                    &mut phase,
                    sequence,
                    &mut adc_cal,
                    &mut selftest_results,
                    &mut backend,
                )
                .await;

                assert!(
                    matches!(result, StepResult::PhaseChanged(phase_id) if phase_id == expected_phase),
                    "{sequence:?}"
                );
                assert!(register_op_count(&backend) <= ADC_CALIBRATION_MAX_REGISTER_OPS_PER_ARM);
                let cal = adc_cal.expect("ADC calibration result should be recorded");
                assert_eq!(cal.adc_i0, 33_000);
                assert_eq!(cal.adc_i1, 33_100);

                let writes: std::vec::Vec<(u8, u32)> = backend
                    .spi_log
                    .iter()
                    .filter_map(|op| match op {
                        SpiOp::Write(addr, value) => Some((*addr, *value)),
                        _ => None,
                    })
                    .collect();
                let last_chop = writes
                    .iter()
                    .rposition(|(addr, _)| *addr == PWM_SV_CHOP.addr())
                    .expect("finalize must write PWM_SV_CHOP");
                assert_eq!(writes[last_chop].1, PWM_CHOP_CENTERED_FOC);
                let last_offset = writes
                    .iter()
                    .rposition(|(addr, _)| {
                        *addr == ADC_I0_SCALE_OFFSET.addr() || *addr == ADC_I1_SCALE_OFFSET.addr()
                    })
                    .expect("finalize must program the offsets");
                assert!(
                    last_offset < last_chop,
                    "chop is restored only after the offsets are programmed"
                );
            });
        }
    }
}

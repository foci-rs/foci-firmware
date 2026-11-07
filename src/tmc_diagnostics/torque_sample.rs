use foci_tmc4671::current_limit::PidTorqueFluxLimit;
use foci_tmc4671::spi::Tmc4671Spi;

use crate::commissioning::encoder_domain::EncoderDomain;
use crate::tmc::{TmcRequest, TmcRequestKind, TorqueSampleKind};
use crate::tmc_register_values::{MOTION_POSITION_ADVANCED_PI, MOTION_TORQUE_ADVANCED_PI};

use super::helpers::{RunnerFailure, checked_delay_ms};
use super::helpers::{clear_current_step_integrators, split_signed_halves};
use super::{
    CURRENT_STEP_STATUS_HOST_LIVENESS, CURRENT_STEP_STATUS_NOT_READY, CURRENT_STEP_STATUS_SPI,
    CurrentTorqueSampleReport, DiagnosticContext, DiagnosticDelay, DiagnosticOutcome,
    DiagnosticReport, empty_current_torque_sample_report,
};

const CURRENT_STEP_SETTLE_MS: u64 = 20;
const OFFSET_RESTORE_RETRIES: usize = 3;

fn handled_torque_sample(report: CurrentTorqueSampleReport) -> DiagnosticOutcome {
    DiagnosticOutcome::Handled(DiagnosticReport::CurrentTorqueSample(report))
}

// `Option::as_deref_mut()` reborrowed inline at each `checked_delay_ms` call
// site, across intervening `.await`s in the same async fn, hits a rustc
// borrow-checker limitation with `&mut dyn Trait` reborrows spanning
// suspension points (verified with a minimal repro outside this crate). An
// explicit, non-generic reborrow function sidesteps it.
fn reborrow_liveness_check<'a>(
    check: &'a mut Option<&mut dyn FnMut() -> bool>,
) -> Option<&'a mut dyn FnMut() -> bool> {
    match check {
        Some(f) => Some(&mut **f),
        None => None,
    }
}

/// Whether the readiness snapshot and runtime allow a current torque sample.
fn current_torque_sample_ready(
    runtime: &crate::tmc_control::TmcControlRuntime,
    readiness: super::DiagnosticReadiness,
) -> bool {
    runtime.is_motor_enabled()
        && runtime.is_calibrated()
        && !readiness.homing_active
        && !readiness.stepper_active
}

/// Read the motion mode and position to restore afterwards, as `(saved_mode, position_actual)`.
async fn read_current_torque_sample_restore_point<B>(
    tmc: &mut Tmc4671Spi<B>,
) -> Result<(u32, u32), ()>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
{
    let saved_mode = tmc
        .read_register(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION)
        .await
        .map_err(|_| ())?;
    let position_actual = tmc
        .read_register(foci_tmc4671::registers::PID_POSITION_ACTUAL)
        .await
        .map_err(|_| ())?;
    Ok((saved_mode, position_actual))
}

/// Phase one: arm the current loop, apply the target, and wait out the sample delay.
///
/// Returns the encoder domain the later phases measure against.
async fn apply_current_torque_sample<B, D>(
    tmc: &mut Tmc4671Spi<B>,
    tmc_state: &'static crate::state::tmc::TmcChannelState,
    delay: &mut D,
    host_liveness_expired: &mut Option<&mut dyn FnMut() -> bool>,
    report: &mut CurrentTorqueSampleReport,
) -> Result<EncoderDomain, RunnerFailure>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    use foci_tmc4671::registers::{
        ABN_DECODER_COUNT, ABN_DECODER_PPR, MODE_RAMP_MODE_MOTION, PID_TORQUE_FLUX_ACTUAL,
        PID_TORQUE_FLUX_TARGET, PIDOUT_UQ_UD_LIMITS,
    };

    tmc.write_register(PID_TORQUE_FLUX_TARGET, 0)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    tmc.write_register(PIDOUT_UQ_UD_LIMITS, u32::from(report.voltage_limit))
        .await
        .map_err(|_| RunnerFailure::Other)?;
    clear_current_step_integrators(tmc)
        .await
        .map_err(|()| RunnerFailure::Other)?;
    crate::tmc_control::interlock::clear_status_flags(tmc, tmc_state)
        .await
        .map_err(|()| RunnerFailure::Other)?;
    tmc.write_register(MODE_RAMP_MODE_MOTION, MOTION_TORQUE_ADVANCED_PI)
        .await
        .map_err(|_| RunnerFailure::Other)?;

    checked_delay_ms(
        delay,
        reborrow_liveness_check(host_liveness_expired),
        CURRENT_STEP_SETTLE_MS,
    )
    .await
    .map_err(|()| RunnerFailure::HostLiveness)?;

    report.encoder_before = tmc
        .read_register(ABN_DECODER_COUNT)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let encoder_counts_per_rev = tmc
        .read_register(ABN_DECODER_PPR)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let encoder_domain =
        EncoderDomain::new(encoder_counts_per_rev).map_err(|_| RunnerFailure::Other)?;

    let before = tmc
        .read_register(PID_TORQUE_FLUX_ACTUAL)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    report.torque_before = crate::tmc::decode_signed_upper_half(before);

    let target_reg = crate::tmc::pack_torque_flux_target(report.target, report.flux_target);
    tmc.write_register(PID_TORQUE_FLUX_TARGET, target_reg)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    checked_delay_ms(
        delay,
        reborrow_liveness_check(host_liveness_expired),
        u64::from(report.sample_delay_ms),
    )
    .await
    .map_err(|()| RunnerFailure::HostLiveness)?;
    Ok(encoder_domain)
}

/// Phase two: sample the chip while the target is applied.
async fn sample_current_torque<B>(
    tmc: &mut Tmc4671Spi<B>,
    report: &mut CurrentTorqueSampleReport,
    encoder_domain: EncoderDomain,
) -> Result<(), RunnerFailure>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
{
    use foci_tmc4671::registers::{
        ABN_DECODER_COUNT, ADC_AGPI_A_RAW_ADC_VM_RAW, INTERIM_FF_TORQUE, INTERIM_FF_VELOCITY,
        INTERIM_FOC_IQ_ID, INTERIM_FOC_UQ_UD, INTERIM_FOC_UQ_UD_LIMITED,
        INTERIM_PID_TORQUE_TARGET_TORQUE_ACTUAL, INTERIM_PIDIN_TARGET_FLUX,
        INTERIM_PIDIN_TARGET_TORQUE, INTERIM_PIDOUT_TARGET_FLUX, INTERIM_PIDOUT_TARGET_TORQUE,
        PID_ERROR_PID_FLUX_ERROR, PID_ERROR_PID_FLUX_ERROR_SUM, PID_ERROR_PID_TORQUE_ERROR,
        PID_ERROR_PID_TORQUE_ERROR_SUM, PID_TORQUE_FLUX_ACTUAL, STATUS_FLAGS,
    };

    report.pidin_target_torque = tmc
        .read_sub_register(INTERIM_PIDIN_TARGET_TORQUE)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.pidin_target_flux = tmc
        .read_sub_register(INTERIM_PIDIN_TARGET_FLUX)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.pidout_target_torque = tmc
        .read_sub_register(INTERIM_PIDOUT_TARGET_TORQUE)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.pidout_target_flux = tmc
        .read_sub_register(INTERIM_PIDOUT_TARGET_FLUX)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    let torque_target_actual = tmc
        .read_sub_register(INTERIM_PID_TORQUE_TARGET_TORQUE_ACTUAL)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    report.pid_torque_target_monitor = crate::tmc::decode_signed_upper_half(torque_target_actual);
    report.torque_error = tmc
        .read_sub_register(PID_ERROR_PID_TORQUE_ERROR)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.flux_error = tmc
        .read_sub_register(PID_ERROR_PID_FLUX_ERROR)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.torque_error_sum = tmc
        .read_sub_register(PID_ERROR_PID_TORQUE_ERROR_SUM)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.flux_error_sum = tmc
        .read_sub_register(PID_ERROR_PID_FLUX_ERROR_SUM)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.status_flags = tmc
        .read_register(STATUS_FLAGS)
        .await
        .map_err(|_| RunnerFailure::Other)?;

    report.encoder_sample = tmc
        .read_register(ABN_DECODER_COUNT)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    report.encoder_delta_sample = encoder_domain
        .delta(
            encoder_domain.count(report.encoder_before),
            encoder_domain.count(report.encoder_sample),
        )
        .map_err(|_| RunnerFailure::Other)?
        .signed_counts();

    let actual = tmc
        .read_register(PID_TORQUE_FLUX_ACTUAL)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (torque, flux) = split_signed_halves(actual);
    report.torque_sample = torque;
    report.flux_sample = flux;

    let iq_id = tmc
        .read_sub_register(INTERIM_FOC_IQ_ID)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (iq, id) = split_signed_halves(iq_id);
    report.iq_sample = iq;
    report.id_sample = id;

    let uq_ud_prelimit = tmc
        .read_sub_register(INTERIM_FOC_UQ_UD)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (uq, ud) = split_signed_halves(uq_ud_prelimit);
    report.uq_prelimit = uq;
    report.ud_prelimit = ud;
    report.ff_velocity = tmc
        .read_sub_register(INTERIM_FF_VELOCITY)
        .await
        .map_err(|_| RunnerFailure::Other)? as i32;
    report.ff_torque = tmc
        .read_sub_register(INTERIM_FF_TORQUE)
        .await
        .map_err(|_| RunnerFailure::Other)? as i16;

    let uq_ud = tmc
        .read_sub_register(INTERIM_FOC_UQ_UD_LIMITED)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (uq, ud) = split_signed_halves(uq_ud);
    report.uq_limited = uq;
    report.ud_limited = ud;

    // TMC4671-LA Rev 1, 02/2024, ADC_RAW_DATA 0x02 selected by
    // ADC_RAW_ADDR 0x03: selector 1 packs ADC_AGPI_A_RAW in
    // bits 31:16 and ADC_VM_RAW in bits 15:0.
    report.adc_vm_raw = tmc
        .read_sub_register(ADC_AGPI_A_RAW_ADC_VM_RAW)
        .await
        .map_err(|_| RunnerFailure::Other)? as u16;
    Ok(())
}

/// Phase three: zero the target, wait out the settle delay, and take the after samples.
async fn release_current_torque_sample<B, D>(
    tmc: &mut Tmc4671Spi<B>,
    delay: &mut D,
    host_liveness_expired: &mut Option<&mut dyn FnMut() -> bool>,
    report: &mut CurrentTorqueSampleReport,
    encoder_domain: EncoderDomain,
) -> Result<(), RunnerFailure>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    use foci_tmc4671::registers::{
        ABN_DECODER_COUNT, PID_TORQUE_FLUX_ACTUAL, PID_TORQUE_FLUX_TARGET,
    };

    tmc.write_register(PID_TORQUE_FLUX_TARGET, 0)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    checked_delay_ms(
        delay,
        reborrow_liveness_check(host_liveness_expired),
        CURRENT_STEP_SETTLE_MS,
    )
    .await
    .map_err(|()| RunnerFailure::HostLiveness)?;

    report.encoder_after = tmc
        .read_register(ABN_DECODER_COUNT)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    report.encoder_delta_after = encoder_domain
        .delta(
            encoder_domain.count(report.encoder_before),
            encoder_domain.count(report.encoder_after),
        )
        .map_err(|_| RunnerFailure::Other)?
        .signed_counts();

    let after = tmc
        .read_register(PID_TORQUE_FLUX_ACTUAL)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    report.torque_after = crate::tmc::decode_signed_upper_half(after);
    Ok(())
}

/// Run the three phases in order, stopping at the first failure.
async fn run_current_torque_sample_work<B, D>(
    tmc: &mut Tmc4671Spi<B>,
    tmc_state: &'static crate::state::tmc::TmcChannelState,
    delay: &mut D,
    host_liveness_expired: &mut Option<&mut dyn FnMut() -> bool>,
    report: &mut CurrentTorqueSampleReport,
) -> Result<(), RunnerFailure>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    let encoder_domain =
        apply_current_torque_sample(tmc, tmc_state, delay, host_liveness_expired, report).await?;
    sample_current_torque(tmc, report, encoder_domain).await?;
    release_current_torque_sample(tmc, delay, host_liveness_expired, report, encoder_domain).await
}

/// Run a current-torque-sample diagnostic request.
pub async fn run_current_torque_sample_request<B, D>(
    req: TmcRequest,
    ctx: DiagnosticContext<'_, B, D>,
) -> DiagnosticOutcome
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    let DiagnosticContext {
        tmc,
        runtime,
        delay,
        readiness,
        mut host_liveness_expired,
        ..
    } = ctx;
    let tmc_state =
        crate::state::tmc::tmc_channel(runtime.channel()).expect("validated TMC channel");

    match req {
        TmcRequest {
            kind:
                TmcRequestKind::CurrentTorqueSampleTest {
                    oid,
                    target,
                    flux_target,
                    sample_delay_ms,
                    voltage_limit,
                },
            ..
        } => {
            let mut report = empty_current_torque_sample_report(
                oid,
                TorqueSampleKind::CurrentTorqueSample,
                0,
                target,
                flux_target,
                sample_delay_ms,
                voltage_limit,
            );
            if !current_torque_sample_ready(runtime, readiness) {
                report.status = CURRENT_STEP_STATUS_NOT_READY;
                return handled_torque_sample(report);
            }

            let Ok((saved_mode, position_actual)) =
                read_current_torque_sample_restore_point(tmc).await
            else {
                report.status = CURRENT_STEP_STATUS_SPI;
                return handled_torque_sample(report);
            };
            let saved_voltage_limit = readiness.saved_voltage_limit;

            let result = run_current_torque_sample_work(
                tmc,
                tmc_state,
                delay,
                &mut host_liveness_expired,
                &mut report,
            )
            .await;
            if let Err(failure) = result {
                report.status = match failure {
                    RunnerFailure::Other => CURRENT_STEP_STATUS_SPI,
                    RunnerFailure::HostLiveness => CURRENT_STEP_STATUS_HOST_LIVENESS,
                };
            }

            super::current_step::restore_current_step(
                tmc,
                saved_voltage_limit,
                position_actual,
                saved_mode,
            )
            .await;

            handled_torque_sample(report)
        }
        req => DiagnosticOutcome::NotDiagnostic(req),
    }
}

/// Run a position torque-offset sample diagnostic request.
pub async fn run_position_torque_offset_sample_request<B, D>(
    req: TmcRequest,
    ctx: DiagnosticContext<'_, B, D>,
) -> DiagnosticOutcome
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    let DiagnosticContext {
        tmc,
        runtime,
        delay,
        readiness,
        mut host_liveness_expired,
        ..
    } = ctx;
    let tmc_state =
        crate::state::tmc::tmc_channel(runtime.channel()).expect("validated TMC channel");

    match req {
        TmcRequest {
            kind:
                TmcRequestKind::PositionTorqueOffsetSampleTest {
                    oid,
                    target,
                    sample_delay_ms,
                    voltage_limit,
                },
            ..
        } => {
            let ready = runtime.is_motor_enabled()
                && runtime.is_calibrated()
                && !readiness.homing_active
                && !readiness.stepper_active;
            let limit = tmc_state.load_current_limit(core::sync::atomic::Ordering::Relaxed);
            let Some(lowered_limit) = offset_sample_limit(limit, target).filter(|_| ready) else {
                return handled_torque_sample(empty_current_torque_sample_report(
                    oid,
                    TorqueSampleKind::PositionTorqueOffset,
                    CURRENT_STEP_STATUS_NOT_READY,
                    target,
                    0,
                    sample_delay_ms,
                    voltage_limit,
                ));
            };

            let saved_mode = match tmc
                .read_register(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION)
                .await
            {
                Ok(value) => value,
                Err(_) => {
                    return handled_torque_sample(empty_current_torque_sample_report(
                        oid,
                        TorqueSampleKind::PositionTorqueOffset,
                        CURRENT_STEP_STATUS_SPI,
                        target,
                        0,
                        sample_delay_ms,
                        voltage_limit,
                    ));
                }
            };
            if saved_mode != MOTION_POSITION_ADVANCED_PI {
                return handled_torque_sample(empty_current_torque_sample_report(
                    oid,
                    TorqueSampleKind::PositionTorqueOffset,
                    CURRENT_STEP_STATUS_NOT_READY,
                    target,
                    0,
                    sample_delay_ms,
                    voltage_limit,
                ));
            }

            let saved_voltage_limit = readiness.saved_voltage_limit;
            let saved_offset = match tmc
                .read_register(foci_tmc4671::registers::PID_TORQUE_FLUX_OFFSET)
                .await
            {
                Ok(value) => value,
                Err(_) => {
                    return handled_torque_sample(empty_current_torque_sample_report(
                        oid,
                        TorqueSampleKind::PositionTorqueOffset,
                        CURRENT_STEP_STATUS_SPI,
                        target,
                        0,
                        sample_delay_ms,
                        voltage_limit,
                    ));
                }
            };

            let mut report = empty_current_torque_sample_report(
                oid,
                TorqueSampleKind::PositionTorqueOffset,
                0,
                target,
                0,
                sample_delay_ms,
                voltage_limit,
            );

            let result: Result<(), RunnerFailure> = async {
                use foci_tmc4671::registers::{
                    ABN_DECODER_COUNT, ABN_DECODER_PPR, ADC_AGPI_A_RAW_ADC_VM_RAW,
                    INTERIM_FF_TORQUE, INTERIM_FF_VELOCITY, INTERIM_FOC_IQ_ID, INTERIM_FOC_UQ_UD,
                    INTERIM_FOC_UQ_UD_LIMITED, INTERIM_PID_TORQUE_TARGET_TORQUE_ACTUAL,
                    INTERIM_PIDIN_TARGET_FLUX, INTERIM_PIDIN_TARGET_TORQUE,
                    INTERIM_PIDOUT_TARGET_FLUX, INTERIM_PIDOUT_TARGET_TORQUE,
                    PID_ERROR_PID_FLUX_ERROR, PID_ERROR_PID_FLUX_ERROR_SUM,
                    PID_ERROR_PID_TORQUE_ERROR, PID_ERROR_PID_TORQUE_ERROR_SUM,
                    PID_TORQUE_FLUX_ACTUAL, PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET,
                    PIDOUT_UQ_UD_LIMITS, STATUS_FLAGS,
                };

                tmc.write_register(PIDOUT_UQ_UD_LIMITS, u32::from(voltage_limit))
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                crate::tmc_control::interlock::clear_status_flags(tmc, tmc_state)
                    .await
                    .map_err(|()| RunnerFailure::Other)?;

                report.encoder_before = tmc
                    .read_register(ABN_DECODER_COUNT)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let encoder_counts_per_rev = tmc
                    .read_register(ABN_DECODER_PPR)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let encoder_domain =
                    EncoderDomain::new(encoder_counts_per_rev).map_err(|_| RunnerFailure::Other)?;

                let before = tmc
                    .read_register(PID_TORQUE_FLUX_ACTUAL)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                report.torque_before = crate::tmc::decode_signed_upper_half(before);

                tmc.write_register(PID_TORQUE_FLUX_LIMITS, lowered_limit.register_value())
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let offset_reg = u32::from(target as u16) << 16;
                tmc.write_register(PID_TORQUE_FLUX_OFFSET, offset_reg)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                checked_delay_ms(
                    delay,
                    reborrow_liveness_check(&mut host_liveness_expired),
                    u64::from(sample_delay_ms),
                )
                .await
                .map_err(|()| RunnerFailure::HostLiveness)?;

                report.pidin_target_torque =
                    tmc.read_sub_register(INTERIM_PIDIN_TARGET_TORQUE)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.pidin_target_flux =
                    tmc.read_sub_register(INTERIM_PIDIN_TARGET_FLUX)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.pidout_target_torque =
                    tmc.read_sub_register(INTERIM_PIDOUT_TARGET_TORQUE)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.pidout_target_flux =
                    tmc.read_sub_register(INTERIM_PIDOUT_TARGET_FLUX)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                let torque_target_actual = tmc
                    .read_sub_register(INTERIM_PID_TORQUE_TARGET_TORQUE_ACTUAL)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                report.pid_torque_target_monitor =
                    crate::tmc::decode_signed_upper_half(torque_target_actual);
                report.torque_error =
                    tmc.read_sub_register(PID_ERROR_PID_TORQUE_ERROR)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.flux_error = tmc
                    .read_sub_register(PID_ERROR_PID_FLUX_ERROR)
                    .await
                    .map_err(|_| RunnerFailure::Other)? as i32;
                report.torque_error_sum =
                    tmc.read_sub_register(PID_ERROR_PID_TORQUE_ERROR_SUM)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.flux_error_sum =
                    tmc.read_sub_register(PID_ERROR_PID_FLUX_ERROR_SUM)
                        .await
                        .map_err(|_| RunnerFailure::Other)? as i32;
                report.status_flags = tmc
                    .read_register(STATUS_FLAGS)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;

                report.encoder_sample = tmc
                    .read_register(ABN_DECODER_COUNT)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                report.encoder_delta_sample = encoder_domain
                    .delta(
                        encoder_domain.count(report.encoder_before),
                        encoder_domain.count(report.encoder_sample),
                    )
                    .map_err(|_| RunnerFailure::Other)?
                    .signed_counts();

                let actual = tmc
                    .read_register(PID_TORQUE_FLUX_ACTUAL)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let (torque, flux) = split_signed_halves(actual);
                report.torque_sample = torque;
                report.flux_sample = flux;

                let iq_id = tmc
                    .read_sub_register(INTERIM_FOC_IQ_ID)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let (iq, id) = split_signed_halves(iq_id);
                report.iq_sample = iq;
                report.id_sample = id;

                let uq_ud_prelimit = tmc
                    .read_sub_register(INTERIM_FOC_UQ_UD)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let (uq, ud) = split_signed_halves(uq_ud_prelimit);
                report.uq_prelimit = uq;
                report.ud_prelimit = ud;
                report.ff_velocity = tmc
                    .read_sub_register(INTERIM_FF_VELOCITY)
                    .await
                    .map_err(|_| RunnerFailure::Other)? as i32;
                report.ff_torque = tmc
                    .read_sub_register(INTERIM_FF_TORQUE)
                    .await
                    .map_err(|_| RunnerFailure::Other)? as i16;

                let uq_ud = tmc
                    .read_sub_register(INTERIM_FOC_UQ_UD_LIMITED)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                let (uq, ud) = split_signed_halves(uq_ud);
                report.uq_limited = uq;
                report.ud_limited = ud;

                // TMC4671-LA Rev 1, 02/2024, ADC_RAW_DATA 0x02 selected by
                // ADC_RAW_ADDR 0x03: selector 1 packs ADC_AGPI_A_RAW in
                // bits 31:16 and ADC_VM_RAW in bits 15:0.
                report.adc_vm_raw = tmc
                    .read_sub_register(ADC_AGPI_A_RAW_ADC_VM_RAW)
                    .await
                    .map_err(|_| RunnerFailure::Other)? as u16;

                tmc.write_register(PID_TORQUE_FLUX_OFFSET, saved_offset)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                checked_delay_ms(
                    delay,
                    reborrow_liveness_check(&mut host_liveness_expired),
                    CURRENT_STEP_SETTLE_MS,
                )
                .await
                .map_err(|()| RunnerFailure::HostLiveness)?;

                report.encoder_after = tmc
                    .read_register(ABN_DECODER_COUNT)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                report.encoder_delta_after = encoder_domain
                    .delta(
                        encoder_domain.count(report.encoder_before),
                        encoder_domain.count(report.encoder_after),
                    )
                    .map_err(|_| RunnerFailure::Other)?
                    .signed_counts();

                let after = tmc
                    .read_register(PID_TORQUE_FLUX_ACTUAL)
                    .await
                    .map_err(|_| RunnerFailure::Other)?;
                report.torque_after = crate::tmc::decode_signed_upper_half(after);
                Ok(())
            }
            .await;

            if let Err(failure) = result {
                report.status = match failure {
                    RunnerFailure::Other => CURRENT_STEP_STATUS_SPI,
                    RunnerFailure::HostLiveness => CURRENT_STEP_STATUS_HOST_LIVENESS,
                };
            }

            let restored = restore_offset_then_limit(tmc, saved_offset, limit).await;
            runtime.invalidate_torque_flux_offset_cache();
            if restored.is_err() {
                report.status = CURRENT_STEP_STATUS_SPI;
                runtime.request_offset_headroom_release(tmc_state);
            }
            let _ = tmc
                .write_register(
                    foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS,
                    saved_voltage_limit,
                )
                .await;
            let _ = tmc
                .write_register(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION, saved_mode)
                .await;

            handled_torque_sample(report)
        }
        req => DiagnosticOutcome::NotDiagnostic(req),
    }
}

/// Limit to run with while `target` is applied as the torque offset, or `None` when
/// `|target|` exceeds `limit`.
fn offset_sample_limit(limit: PidTorqueFluxLimit, target: i16) -> Option<PidTorqueFluxLimit> {
    let lowered = limit.raw().checked_sub(target.unsigned_abs())?;
    Some(
        PidTorqueFluxLimit::new(u32::from(lowered))
            .expect("a lowered validated limit stays in the limit domain"),
    )
}

/// Write the offset back to `saved_offset`, retrying, and only once that write succeeded write
/// the committed `limit`.
///
/// # Errors
///
/// Returns `Err(())` when the offset or limit write failed; the lowered limit is then still
/// applied and the caller must hand recovery to the offset-headroom release path.
async fn restore_offset_then_limit<B>(
    tmc: &mut foci_tmc4671::spi::Tmc4671Spi<B>,
    saved_offset: u32,
    limit: PidTorqueFluxLimit,
) -> Result<(), ()>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
{
    use foci_tmc4671::registers::{PID_TORQUE_FLUX_LIMITS, PID_TORQUE_FLUX_OFFSET};

    let mut retries = 0;
    while tmc
        .write_register(PID_TORQUE_FLUX_OFFSET, saved_offset)
        .await
        .is_err()
    {
        if retries == OFFSET_RESTORE_RETRIES {
            return Err(());
        }
        retries += 1;
    }
    tmc.write_register(PID_TORQUE_FLUX_LIMITS, limit.register_value())
        .await
        .map_err(|_| ())
}

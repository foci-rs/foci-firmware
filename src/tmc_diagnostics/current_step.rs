use foci_tmc4671::spi::Tmc4671Spi;

use crate::commissioning::encoder_domain::EncoderDomain;
use crate::tmc::{CurrentStepAxis, TmcRequest, TmcRequestKind};
use crate::tmc_register_values::{MOTION_POSITION_ADVANCED_PI, MOTION_TORQUE_ADVANCED_PI};

use super::helpers::{RunnerFailure, checked_delay_ms};
use super::helpers::{clear_current_step_integrators, split_signed_halves};
use super::{
    CURRENT_STEP_STATUS_HOST_LIVENESS, CURRENT_STEP_STATUS_NOT_READY, CURRENT_STEP_STATUS_SPI,
    CurrentStepReply, CurrentStepReport, DiagnosticContext, DiagnosticDelay, DiagnosticOutcome,
    DiagnosticReport,
};

const CURRENT_STEP_SETTLE_MS: u64 = 20;

pub(super) fn empty_current_step_report(
    oid: u8,
    status: u8,
    torque_target: i16,
    flux_target: i16,
    duration_ms: u16,
    voltage_limit: u16,
) -> CurrentStepReport {
    CurrentStepReport {
        oid,
        status,
        torque_target,
        flux_target,
        duration_ms,
        voltage_limit,
        torque_before: 0,
        torque_during: 0,
        torque_after: 0,
        flux_during: 0,
        iq_during: 0,
        id_during: 0,
        uq_limited: 0,
        ud_limited: 0,
        encoder_before: 0,
        encoder_after: 0,
        encoder_delta: 0,
        adc_vm_raw: 0,
    }
}

fn handled_current_step(reply: CurrentStepReply, report: CurrentStepReport) -> DiagnosticOutcome {
    DiagnosticOutcome::Handled(DiagnosticReport::CurrentStep { reply, report })
}

fn axis_value(axis: CurrentStepAxis, torque: i16, flux: i16) -> i16 {
    match axis {
        CurrentStepAxis::Torque => torque,
        CurrentStepAxis::Flux => flux,
    }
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

/// The targets and axis a current-step request drives, as opposed to what it reports.
#[derive(Clone, Copy)]
struct CurrentStepDrive {
    torque_target: i16,
    flux_target: i16,
    scalar_axis: CurrentStepAxis,
}

/// A decoded current-step or current-vector-step request.
struct CurrentStepRequest {
    oid: u8,
    reply_torque_target: i16,
    reply_flux_target: i16,
    drive: CurrentStepDrive,
    duration_ms: u16,
    voltage_limit: u16,
    reply: CurrentStepReply,
}

/// Decode the two current-step request kinds into one shape.
///
/// The scalar form reports its target on the requested axis and drives the other axis at zero.
fn decode_current_step_request(kind: TmcRequestKind) -> CurrentStepRequest {
    match kind {
        TmcRequestKind::CurrentStepTest {
            oid,
            axis,
            target,
            duration_ms,
            voltage_limit,
        } => {
            let (drive_torque_target, drive_flux_target) = match axis {
                CurrentStepAxis::Torque => (target, 0),
                CurrentStepAxis::Flux => (0, target),
            };
            CurrentStepRequest {
                oid,
                reply_torque_target: target,
                reply_flux_target: drive_flux_target,
                drive: CurrentStepDrive {
                    torque_target: drive_torque_target,
                    flux_target: drive_flux_target,
                    scalar_axis: axis,
                },
                duration_ms,
                voltage_limit,
                reply: CurrentStepReply::Scalar(axis),
            }
        }
        TmcRequestKind::CurrentVectorStepTest {
            oid,
            torque_target,
            flux_target,
            duration_ms,
            voltage_limit,
        } => CurrentStepRequest {
            oid,
            reply_torque_target: torque_target,
            reply_flux_target: flux_target,
            drive: CurrentStepDrive {
                torque_target,
                flux_target,
                scalar_axis: CurrentStepAxis::Torque,
            },
            duration_ms,
            voltage_limit,
            reply: CurrentStepReply::Vector,
        },
        _ => unreachable!(),
    }
}

/// Whether the readiness snapshot and runtime allow a current step.
fn current_step_ready(
    runtime: &crate::tmc_control::TmcControlRuntime,
    readiness: super::DiagnosticReadiness,
) -> bool {
    runtime.is_motor_enabled()
        && runtime.is_calibrated()
        && !readiness.homing_active
        && !readiness.stepper_active
}

/// Read the motion mode and position to restore afterwards, as `(saved_mode, position_actual)`.
async fn read_current_step_restore_point<B>(tmc: &mut Tmc4671Spi<B>) -> Result<(u32, u32), ()>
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

/// Apply the current step, sample the chip, and release it, filling `report` as it goes.
async fn run_current_step_work<B, D>(
    tmc: &mut Tmc4671Spi<B>,
    delay: &mut D,
    host_liveness_expired: &mut Option<&mut dyn FnMut() -> bool>,
    report: &mut CurrentStepReport,
    drive: CurrentStepDrive,
) -> Result<(), RunnerFailure>
where
    B: embedded_hal_async::spi::SpiDevice<u8>,
    D: DiagnosticDelay,
{
    use foci_tmc4671::registers::{
        ABN_DECODER_COUNT, ABN_DECODER_PPR, ADC_AGPI_A_RAW_ADC_VM_RAW, INTERIM_FOC_IQ_ID,
        INTERIM_FOC_UQ_UD_LIMITED, MODE_RAMP_MODE_MOTION, PID_TORQUE_FLUX_ACTUAL,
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
    let (torque, flux) = split_signed_halves(before);
    report.torque_before = axis_value(drive.scalar_axis, torque, flux);

    let target_reg = crate::tmc::pack_torque_flux_target(drive.torque_target, drive.flux_target);
    tmc.write_register(PID_TORQUE_FLUX_TARGET, target_reg)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    checked_delay_ms(
        delay,
        reborrow_liveness_check(host_liveness_expired),
        u64::from(report.duration_ms),
    )
    .await
    .map_err(|()| RunnerFailure::HostLiveness)?;

    let actual = tmc
        .read_register(PID_TORQUE_FLUX_ACTUAL)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (torque, flux) = split_signed_halves(actual);
    report.torque_during = axis_value(drive.scalar_axis, torque, flux);
    report.flux_during = flux;

    let iq_id = tmc
        .read_sub_register(INTERIM_FOC_IQ_ID)
        .await
        .map_err(|_| RunnerFailure::Other)?;
    let (iq, id) = split_signed_halves(iq_id);
    report.iq_during = iq;
    report.id_during = id;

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
    report.encoder_delta = encoder_domain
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
    let (torque, flux) = split_signed_halves(after);
    report.torque_after = axis_value(drive.scalar_axis, torque, flux);
    Ok(())
}

/// Best-effort return to zero target, the saved voltage limit, position hold and the saved mode.
///
/// Shared by the current-step and current-torque-sample runners, which restore identically.
pub(super) async fn restore_current_step<B>(
    tmc: &mut Tmc4671Spi<B>,
    saved_voltage_limit: u32,
    position_actual: u32,
    saved_mode: u32,
) where
    B: embedded_hal_async::spi::SpiDevice<u8>,
{
    let _ = tmc
        .write_register(foci_tmc4671::registers::PID_TORQUE_FLUX_TARGET, 0)
        .await;
    let _ = tmc
        .write_register(
            foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS,
            saved_voltage_limit,
        )
        .await;
    let _ = tmc
        .write_register(
            foci_tmc4671::registers::PID_POSITION_TARGET,
            position_actual,
        )
        .await;
    let restore_mode = if saved_mode == 0 {
        MOTION_POSITION_ADVANCED_PI
    } else {
        saved_mode
    };
    let _ = tmc
        .write_register(foci_tmc4671::registers::MODE_RAMP_MODE_MOTION, restore_mode)
        .await;
}

/// Run a current-step or current-vector-step diagnostic request.
pub async fn run_current_step_request<B, D>(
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

    match req {
        TmcRequest {
            kind:
                current_step_kind @ (TmcRequestKind::CurrentStepTest { .. }
                | TmcRequestKind::CurrentVectorStepTest { .. }),
            ..
        } => {
            let CurrentStepRequest {
                oid,
                reply_torque_target: torque_target,
                reply_flux_target: flux_target,
                drive,
                duration_ms,
                voltage_limit,
                reply,
            } = decode_current_step_request(current_step_kind);
            let mut report = empty_current_step_report(
                oid,
                0,
                torque_target,
                flux_target,
                duration_ms,
                voltage_limit,
            );
            if !current_step_ready(runtime, readiness) {
                report.status = CURRENT_STEP_STATUS_NOT_READY;
                return handled_current_step(reply, report);
            }

            let Ok((saved_mode, position_actual)) = read_current_step_restore_point(tmc).await
            else {
                report.status = CURRENT_STEP_STATUS_SPI;
                return handled_current_step(reply, report);
            };
            let saved_voltage_limit = readiness.saved_voltage_limit;

            let result =
                run_current_step_work(tmc, delay, &mut host_liveness_expired, &mut report, drive)
                    .await;
            if let Err(failure) = result {
                report.status = match failure {
                    RunnerFailure::Other => CURRENT_STEP_STATUS_SPI,
                    RunnerFailure::HostLiveness => CURRENT_STEP_STATUS_HOST_LIVENESS,
                };
            }

            restore_current_step(tmc, saved_voltage_limit, position_actual, saved_mode).await;

            handled_current_step(reply, report)
        }
        req => DiagnosticOutcome::NotDiagnostic(req),
    }
}

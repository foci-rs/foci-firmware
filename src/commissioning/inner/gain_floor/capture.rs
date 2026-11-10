use foci_tmc4671::registers::{PID_POSITION_ACTUAL, PID_TORQUE_FLUX_ACTUAL, PidTorqueFluxActual};

use crate::commissioning::backend::CommissioningBackend;
use crate::commissioning::run_types::CommissionError;
use crate::commissioning::types::{GainFloorCaptureTiming, NO_DROPPED_SLOT};

const SAMPLE_PERIOD_US: u32 = 60;
pub(crate) const CAPTURE_DURATION_US: u32 = 5_000;
const ANALOG_DEFER_MARGIN_US: u64 = 1_000;
const MAX_SAMPLES: usize = 200;
const MOTION_ABORT_THRESHOLD: u32 = 32_760;
const MAX_OVERRUN_SLOTS: u32 = 8;
const STEP_OVERSHOOT_MAX_PERMILLE: i32 = 1150;

#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub(crate) struct CaptureSample {
    pub t_us: u32,
    pub torque_actual: i16,
    pub flux_actual: i16,
    pub position: i32,
}

pub(crate) type CaptureBuffer = heapless::Vec<CaptureSample, MAX_SAMPLES>;

pub(crate) async fn run_capture<B>(
    backend: &mut B,
    buffer: &mut CaptureBuffer,
    i_target: i16,
    resistance_current_ceiling_count: u16,
    timing: &mut GainFloorCaptureTiming,
) -> Result<(), CommissionError>
where
    B: CommissioningBackend,
{
    buffer.clear();
    let interference_start = backend.interference_snapshot();
    let capture_start = backend.elapsed_us();
    let capture_deadline = capture_start + u64::from(CAPTURE_DURATION_US);
    backend.defer_analog_until(capture_deadline + ANALOG_DEFER_MARGIN_US);
    let mut position_0: Option<i32> = None;
    let mut overrun_slots: u32 = 0;
    let mut first_dropped_slot = NO_DROPPED_SLOT;
    let mut max_lateness_us: u64 = 0;
    let mut max_service_us: u64 = 0;
    let mut max_spi_wall_us: u64 = 0;

    let result = loop {
        let slot_index = buffer.len() as u64 + u64::from(overrun_slots);
        let slot_start = capture_start + slot_index * u64::from(SAMPLE_PERIOD_US);
        if slot_start >= capture_deadline || buffer.len() >= MAX_SAMPLES {
            break Ok(());
        }
        let now = backend.elapsed_us();
        let wait_us = slot_start.saturating_sub(now).min(u64::from(u32::MAX)) as u32;
        if wait_us > 0 {
            backend.delay_us(wait_us).await;
        }

        let t_ready = backend.elapsed_us();
        max_lateness_us = max_lateness_us.max(t_ready.saturating_sub(slot_start));

        let Ok(torque_flux_raw) = backend.read_register(PID_TORQUE_FLUX_ACTUAL).await else {
            break Err(CommissionError::Spi);
        };
        let packed = PidTorqueFluxActual::from(torque_flux_raw);
        let torque_actual = packed.pid_torque_actual();
        let flux_actual = packed.pid_flux_actual();
        if i32::from(torque_actual).unsigned_abs() > u32::from(resistance_current_ceiling_count)
            || i32::from(flux_actual).unsigned_abs() > u32::from(resistance_current_ceiling_count)
        {
            break Err(CommissionError::GainFloorPeakCurrentExceeded);
        }
        if let Err(e) = check_step_overshoot(
            i32::from(torque_actual) * i32::from(i_target.signum()),
            i32::from(i_target.abs()),
        ) {
            break Err(e);
        }

        let Ok(position_raw) = backend.read_register(PID_POSITION_ACTUAL).await else {
            break Err(CommissionError::Spi);
        };

        let slot_deadline = slot_start + u64::from(SAMPLE_PERIOD_US);
        let t_done = backend.elapsed_us();
        max_service_us = max_service_us.max(t_done.saturating_sub(slot_start));
        max_spi_wall_us = max_spi_wall_us.max(t_done.saturating_sub(t_ready));
        let overran = t_done > slot_deadline;

        let position = position_raw.cast_signed();
        let position_0 = *position_0.get_or_insert(position);
        let displacement = position.wrapping_sub(position_0).unsigned_abs();
        if displacement > MOTION_ABORT_THRESHOLD {
            break Err(CommissionError::GainFloorMotionEnvelopeExceeded);
        }
        if overran {
            if overrun_slots == 0 {
                first_dropped_slot = slot_index.min(254) as u8;
            }
            overrun_slots += 1;
            if overrun_slots > MAX_OVERRUN_SLOTS {
                break Err(CommissionError::GainFloorInsufficientCoverage);
            }
            continue;
        }

        let t_us = (slot_start - capture_start) as u32;
        let _ = buffer.push(CaptureSample {
            t_us,
            torque_actual,
            flux_actual,
            position,
        });
    };

    let interference = backend
        .interference_snapshot()
        .delta_since(interference_start);
    backend.set_enable_pin(false);
    backend.defer_analog_until(backend.elapsed_us());

    *timing = GainFloorCaptureTiming {
        dropped_slots: overrun_slots.min(u32::from(u8::MAX)) as u8,
        valid_samples: buffer.len() as u8,
        first_dropped_slot,
        max_lateness_us: max_lateness_us.min(u64::from(u32::MAX)) as u32,
        max_service_us: max_service_us.min(u64::from(u32::MAX)) as u32,
        max_spi_wall_us: max_spi_wall_us.min(u64::from(u32::MAX)) as u32,
        interference,
        ..*timing
    };

    result
}

fn check_step_overshoot(
    peak_along_command: i32,
    target_magnitude: i32,
) -> Result<(), CommissionError> {
    if peak_along_command * 1000 > target_magnitude * STEP_OVERSHOOT_MAX_PERMILLE {
        defmt::warn!(
            "gain-floor step overshoot: torque_actual={} i_target={}",
            peak_along_command,
            target_magnitude
        );
        return Err(CommissionError::GainFloorStepOvershoot);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::capture_interference::InterferenceSnapshot;
    use crate::commission_dispatch::test_support::MockBackend;

    async fn run_capture_untimed(
        backend: &mut MockBackend,
        buffer: &mut CaptureBuffer,
        i_target: i16,
        ceiling: u16,
    ) -> Result<(), CommissionError> {
        run_capture(
            backend,
            buffer,
            i_target,
            ceiling,
            &mut GainFloorCaptureTiming::default(),
        )
        .await
    }

    fn timed_capture(
        backend: &mut MockBackend,
    ) -> (Result<(), CommissionError>, GainFloorCaptureTiming) {
        let mut timing = GainFloorCaptureTiming::default();
        let result = pollster::block_on(run_capture(
            backend,
            &mut CaptureBuffer::new(),
            2000,
            4000,
            &mut timing,
        ));
        (result, timing)
    }

    #[test]
    fn step_overshoot_gate_separates_the_ringing_ladder_runs_from_the_usable_ones() {
        assert_eq!(
            check_step_overshoot(1562, 1280),
            Err(CommissionError::GainFloorStepOvershoot)
        );
        assert_eq!(
            check_step_overshoot(864, 640),
            Err(CommissionError::GainFloorStepOvershoot)
        );
        assert_eq!(check_step_overshoot(1223, 1280), Ok(()));
        assert_eq!(check_step_overshoot(1310, 1280), Ok(()));
    }

    fn pack_torque_flux(flux: i16, torque: i16) -> u32 {
        PidTorqueFluxActual::new()
            .with_pid_flux_actual(flux)
            .with_pid_torque_actual(torque)
            .into()
    }

    #[test]
    fn capture_opens_the_analog_deferral_first_and_closes_it_last() {
        let mut backend = MockBackend::new();
        backend.elapsed_us_value = 10_000;
        backend.advance_elapsed_on_delay = true;
        let (result, _) = timed_capture(&mut backend);
        assert_eq!(result, Ok(()));
        let calls = backend.analog_defer_calls.borrow();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0], 10_000 + u64::from(CAPTURE_DURATION_US) + 1_000);
        assert!(
            calls[1] < calls[0],
            "close must be earlier than the open deadline"
        );
    }

    #[test]
    fn capture_completes_and_produces_expected_slot_count() {
        let mut backend = MockBackend::new();
        let mut buffer = CaptureBuffer::new();
        pollster::block_on(run_capture_untimed(&mut backend, &mut buffer, 2000, 4000))
            .expect("capture should complete cleanly");
        assert_eq!(buffer.len(), 84);
    }

    #[test]
    fn capture_future_does_not_carry_the_sample_buffer() {
        let mut backend = MockBackend::new();
        let mut buffer = CaptureBuffer::new();
        let mut timing = GainFloorCaptureTiming::default();
        let future = run_capture(&mut backend, &mut buffer, 2000, 4000, &mut timing);
        assert!(
            core::mem::size_of_val(&future) < core::mem::size_of::<CaptureBuffer>(),
            "capture future is {} bytes; the buffer must live in the phase state, not the future",
            core::mem::size_of_val(&future)
        );
    }

    #[test]
    fn reused_buffer_is_cleared_before_the_capture_starts() {
        let mut backend = MockBackend::new();
        let mut buffer = CaptureBuffer::new();
        buffer
            .push(CaptureSample {
                t_us: 999,
                torque_actual: 0,
                flux_actual: 0,
                position: 0,
            })
            .unwrap();
        pollster::block_on(run_capture_untimed(&mut backend, &mut buffer, 2000, 4000))
            .expect("capture should complete cleanly");
        assert_eq!(buffer.len(), 84);
        assert_eq!(buffer[0].t_us, 0);
    }

    #[test]
    fn actual_current_containment_trips_on_torque_axis_overcurrent() {
        let mut backend = MockBackend::new();
        let _ = backend
            .registers
            .insert(PID_TORQUE_FLUX_ACTUAL.addr(), pack_torque_flux(0, 200));
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            100,
        ));
        assert_eq!(result, Err(CommissionError::GainFloorPeakCurrentExceeded));
        assert!(!backend.enable_pin, "must de-energize on trip");
    }

    #[test]
    fn actual_current_containment_trips_on_flux_axis_overcurrent() {
        let mut backend = MockBackend::new();
        let _ = backend
            .registers
            .insert(PID_TORQUE_FLUX_ACTUAL.addr(), pack_torque_flux(200, 0));
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            100,
        ));
        assert_eq!(result, Err(CommissionError::GainFloorPeakCurrentExceeded));
    }

    #[test]
    fn motion_abort_trips_on_excessive_displacement() {
        let mut backend = MockBackend::new();
        backend.read_position_actual_sequence.push(0).unwrap();
        backend.read_position_actual_sequence.push(40_000).unwrap();
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            4000,
        ));
        assert_eq!(
            result,
            Err(CommissionError::GainFloorMotionEnvelopeExceeded)
        );
    }

    #[test]
    fn de_energizes_on_every_exit_path() {
        let mut backend = MockBackend::new();
        let _ = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            4000,
        ));
        assert!(!backend.enable_pin);
    }

    #[test]
    fn samples_are_timestamped_from_the_fixed_grid_not_a_sample_counter() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        let mut buffer = CaptureBuffer::new();
        pollster::block_on(run_capture_untimed(&mut backend, &mut buffer, 2000, 4000))
            .expect("valid capture");
        for (i, sample) in buffer.iter().enumerate() {
            assert_eq!(sample.t_us, i as u32 * 60);
        }
        assert!(!backend.delay_us_log.is_empty());
        assert_eq!(backend.delay_us_log.len(), backend.delay_us_log.capacity());
        assert!(backend.delay_us_log.iter().all(|&delay| delay == 60));
    }

    #[test]
    fn late_arrival_that_still_completes_within_budget_does_not_trip() {
        let mut backend = MockBackend::new();
        backend.set_elapsed_us_sequence(&[0, 25, 26, 28]);
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            4000,
        ));
        assert!(
            result.is_ok(),
            "late arrival alone must not trip when reads still complete in time: {result:?}"
        );
    }

    #[test]
    fn slot_overrun_drops_that_sample_and_keeps_the_grid() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.set_elapsed_us_sequence(&[0, 0, 0, 70]);
        let mut buffer = CaptureBuffer::new();
        pollster::block_on(run_capture_untimed(&mut backend, &mut buffer, 2000, 4000))
            .expect("one overrun slot must not fail the capture");
        assert_eq!(buffer.len(), 83);
        assert_eq!(buffer[0].t_us, 60);
        assert!(!backend.enable_pin);
    }

    #[test]
    fn overruns_beyond_the_coverage_bound_fail_the_capture() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.spi_elapsed_step_us = 35;
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            2000,
            4000,
        ));
        assert_eq!(result, Err(CommissionError::GainFloorInsufficientCoverage));
        assert!(!backend.enable_pin, "must de-energize on trip");
    }

    #[test]
    fn overshoot_trips_on_the_slot_that_peaks() {
        let mut backend = MockBackend::new();
        let _ = backend
            .registers
            .insert(PID_TORQUE_FLUX_ACTUAL.addr(), pack_torque_flux(0, 1562));
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            1280,
            4000,
        ));
        assert_eq!(result, Err(CommissionError::GainFloorStepOvershoot));
        assert!(!backend.enable_pin, "must de-energize on trip");
    }

    #[test]
    fn overshoot_in_a_dropped_overrun_slot_still_trips() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.set_elapsed_us_sequence(&[0, 0, 70]);
        backend
            .pid_torque_flux_actual_sequence
            .push(pack_torque_flux(0, 2600))
            .unwrap();
        let (result, timing) = timed_capture(&mut backend);
        assert_eq!(result, Err(CommissionError::GainFloorStepOvershoot));
        assert!(timing.max_lateness_us > 60);
    }

    #[test]
    fn overshooting_torque_read_trips_before_the_position_read_can_fail() {
        let mut backend = MockBackend::new();
        let _ = backend
            .registers
            .insert(PID_TORQUE_FLUX_ACTUAL.addr(), pack_torque_flux(0, 1562));
        backend.fail_on_read = Some(PID_POSITION_ACTUAL.addr());
        let result = pollster::block_on(run_capture_untimed(
            &mut backend,
            &mut CaptureBuffer::new(),
            1280,
            4000,
        ));
        assert_eq!(result, Err(CommissionError::GainFloorStepOvershoot));
    }

    #[test]
    fn torque_read_failure_reports_spi_not_coverage() {
        let mut backend = MockBackend::new();
        backend.fail_on_read = Some(PID_TORQUE_FLUX_ACTUAL.addr());
        let (result, _) = timed_capture(&mut backend);
        assert_eq!(result, Err(CommissionError::Spi));
    }

    #[test]
    fn position_read_failure_reports_spi_not_coverage() {
        let mut backend = MockBackend::new();
        backend.fail_on_read = Some(PID_POSITION_ACTUAL.addr());
        let (result, _) = timed_capture(&mut backend);
        assert_eq!(result, Err(CommissionError::Spi));
    }

    #[test]
    fn clean_capture_reports_no_dropped_slots() {
        let mut backend = MockBackend::new();
        let (result, timing) = timed_capture(&mut backend);
        assert_eq!(result, Ok(()));
        assert_eq!(timing.dropped_slots, 0);
        assert_eq!(timing.valid_samples, 84);
        assert_eq!(timing.first_dropped_slot, NO_DROPPED_SLOT);
    }

    #[test]
    fn overrun_slot_is_counted_and_located() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.set_elapsed_us_sequence(&[0, 0, 0, 70]);
        let (result, timing) = timed_capture(&mut backend);
        assert_eq!(result, Ok(()));
        assert_eq!(timing.dropped_slots, 1);
        assert_eq!(timing.first_dropped_slot, 0);
        assert!(timing.max_service_us >= 70);
    }

    #[test]
    fn coverage_failure_reports_nine_dropped_slots() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.spi_elapsed_step_us = 35;
        let (result, timing) = timed_capture(&mut backend);
        assert_eq!(result, Err(CommissionError::GainFloorInsufficientCoverage));
        assert_eq!(timing.dropped_slots, 9);
    }

    #[test]
    fn spi_wall_and_lateness_are_measured_separately() {
        let mut backend = MockBackend::new();
        backend.advance_elapsed_on_delay = true;
        backend.set_elapsed_us_sequence(&[0, 0, 12, 40]);
        let (result, timing) = timed_capture(&mut backend);
        assert_eq!(result, Ok(()));
        assert_eq!(timing.max_lateness_us, 12);
        assert_eq!(timing.max_spi_wall_us, 28);
    }

    #[test]
    fn interference_is_the_delta_across_the_capture() {
        let mut backend = MockBackend::new();
        backend
            .interference_snapshots
            .push(InterferenceSnapshot {
                usb_spans: 3,
                analog_busy_us: 100,
                ..InterferenceSnapshot::default()
            })
            .unwrap();
        backend
            .interference_snapshots
            .push(InterferenceSnapshot {
                usb_spans: 5,
                analog_busy_us: 180,
                ..InterferenceSnapshot::default()
            })
            .unwrap();
        let (_, timing) = timed_capture(&mut backend);
        assert_eq!(timing.interference.usb_spans, 2);
        assert_eq!(timing.interference.analog_busy_us, 80);
    }
}

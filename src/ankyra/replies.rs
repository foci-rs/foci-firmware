//! `#[klipper_reply]` structs shared by every board.
//!
//! Ankyra derives each wire name from the struct identifier, converting `PascalCase` to
//! `snake_case`. Field declaration order is the wire order; reordering changes the format.

use ankyra::prelude::klipper_reply;

/// `clock` reply — emitted by the `get_clock` handler.
#[klipper_reply]
pub struct Clock {
    /// Low 32 bits of the MCU systick counter.
    pub clock: u32,
}

/// `config` reply — emitted by `get_config` and `finalize_config`.
#[klipper_reply]
pub struct Config {
    pub is_config: bool,
    pub crc: u32,
    pub is_shutdown: bool,
    pub move_count: u16,
}

/// Motion-scale rejection, emitted immediately before shutdown.
#[klipper_reply]
pub struct FociMotionScaleRejected {
    pub oid: u8,
    /// Task stage that detected the rejection (`0` = P2, `1` = P1).
    pub stage: u8,
    /// Cause code from [`crate::motion_scale::MotionScaleRejection`].
    pub reason: u8,
}

/// `endstop_state` reply — emitted by `endstop_home` / `endstop_query_state`.
#[klipper_reply]
pub struct EndstopState {
    pub oid: u8,
    /// Non-zero while the endstop is still arming for a homing move.
    pub homing: u8,
    pub next_clock: u32,
    pub pin_value: u8,
}

/// `analog_in_state` reply — emitted by `query_analog_in`.
#[klipper_reply]
pub struct AnalogInState {
    pub oid: u8,
    pub next_clock: u32,
    pub value: u16,
}

/// `foci_calibrate_result` reply — emitted by the ADC-calibration flow.
#[klipper_reply]
pub struct FociCalibrateResult {
    pub oid: u8,
    /// 0 = success, non-zero = error code.
    pub status: u8,
    pub adc_i0: u16,
    pub adc_i1: u16,
    pub encoder_count: u32,
}

/// Cached `ADC_VM` mode-5 startup offset.
#[klipper_reply]
pub struct FociAdcVmOffsetResult {
    pub oid: u8,
    /// Averaged raw `ADC_VM` offset, valid when `status == 0`.
    pub offset_raw: u16,
    pub sample_count: u8,
    /// Status code (0 = cached offset available, 1 = not ready).
    pub status: u8,
}

/// `foci_commission_phase` reply — emitted by the commissioning engine on
/// every phase transition.
#[klipper_reply]
pub struct FociCommissionPhase {
    pub oid: u8,
    pub phase: u8,
    /// 0 = success, non-zero = error code.
    pub status: u8,
}

/// Structured commissioning diagnostic.
#[klipper_reply]
pub struct FociCommissionDetail {
    pub oid: u8,
    pub phase: u8,
    pub code: u8,
    /// Diagnostic status (0 = measurement, non-zero = failure/rejection).
    pub status: u8,
    pub value0: u32,
    pub value1: u32,
    pub value2: u32,
}

/// Timing quality for one electrical method.
#[klipper_reply]
pub struct FociCommissionTiming {
    pub oid: u8,
    pub method: u8,
    pub status: u8,
    pub requested_period_us: u16,
    pub valid_samples: u16,
    pub missed_samples: u16,
    pub max_consecutive_misses: u8,
    pub max_lateness_us: u32,
    pub max_interval_us: u32,
    pub max_poll_wall_us: u32,
    pub max_spi_wall_us: u32,
}

/// Slot timing margin and interference counters for one gain-floor capture.
///
/// `analog_spans`, `analog_busy_us`, `usb_spans` and `usb_busy_us` are deltas over the capture
/// window.
#[klipper_reply]
pub struct FociGainFloorTiming {
    pub oid: u8,
    /// Position of the capture within the gain-floor run.
    pub capture: u8,
    /// Wire code of the capture outcome.
    pub result: u8,
    /// Slots dropped because their reads finished after the slot deadline.
    pub dropped_slots: u8,
    /// Samples kept in the capture buffer.
    pub valid_samples: u8,
    /// Grid index of the first dropped slot, capped at 254, or 255 when none dropped.
    pub first_dropped_slot: u8,
    /// Largest delay from a slot's scheduled start until the task was ready to read.
    pub max_lateness_us: u32,
    /// Largest time from a slot's scheduled start until both reads completed.
    pub max_service_us: u32,
    /// Largest time spent in the torque and position reads of one slot.
    pub max_spi_wall_us: u32,
    pub analog_spans: u32,
    pub analog_busy_us: u32,
    pub usb_spans: u32,
    pub usb_busy_us: u32,
}

/// `foci_commission_done` reply: terminal commissioning result carrying the measured
/// electrical values and the velocity and position gains `FOCI_SETUP` persists.
#[klipper_reply]
pub struct FociCommissionDone {
    pub oid: u8,
    /// 0 = success, non-zero = error code.
    pub status: u8,
    pub r_count_milli: u32,
    pub l_count_micro: u32,
    pub flux_p: u16,
    pub flux_i: u16,
    pub torque_p: u16,
    pub torque_i: u16,
    pub lambda_us: u32,
    pub theta_e_us: u32,
    /// Source of the accepted `theta_e_us`: 0 = high-rate measurement, 1 =
    /// board-configured fallback.
    pub theta_source: u8,
    /// Closed-loop bandwidth in Hz, capped at `MAX_PHYSICAL_CURRENT_BANDWIDTH_HZ`.
    pub bandwidth_hz: u16,
    pub velocity_p: u16,
    pub velocity_i: u16,
    pub position_p: u16,
    /// Inner-confidence warning bits: 0, 1, 3 model warnings; 5 fallback current gains;
    /// 6 host-default confidence; 2 and 7 reserved.
    pub inner_warning_flags: u8,
    pub timing_summary: u32,
}

/// Identified plant gain of a completed commissioning run, sent just before
/// `foci_commission_done`. `plant_gain_milli` is `accel_per_count * 1000`; 0 means not measured.
#[klipper_reply]
pub struct FociCommissionPlantGain {
    pub oid: u8,
    pub plant_gain_milli: u32,
}

/// Run-level production inductance evidence.
#[klipper_reply]
pub struct FociInductanceRun {
    pub oid: u8,
    pub source: u8,
    pub status: u8,
    /// Warning bitfield.
    pub warning_flags: u16,
    pub ud_count: i16,
    pub realized_frequency_millihz: u32,
    pub elapsed_us: u32,
    pub openloop_phi_delta_counts: u32,
    pub sample_count: u16,
    pub encoder_delta_counts: i32,
    pub status_flags_or: u32,
    /// `OPENLOOP_VELOCITY_ACTUAL` before the open-loop target was rewritten, in rpm.
    pub ramp_entry_velocity: i32,
    /// Time from the enable to the read that saw the open-loop target velocity.
    pub ramp_wait_us: u32,
    /// Open-loop velocity reads taken while waiting for the target.
    pub ramp_polls: u16,
}

/// Rotating-frame current evidence.
#[klipper_reply]
pub struct FociInductanceFrame {
    pub oid: u8,
    pub id_mean_milli_count: i32,
    pub iq_mean_milli_count: i32,
    pub id_rms_milli_count: u32,
    pub iq_rms_milli_count: u32,
    pub drift_permille: u16,
    pub zero_id_mean_milli_count: i32,
    pub zero_iq_mean_milli_count: i32,
}

/// Accepted count-space inductance evidence.
#[klipper_reply]
pub struct FociInductanceEstimate {
    pub oid: u8,
    pub x_average_count_ratio_milli: u32,
    pub x_d_count_ratio_milli: u32,
    pub x_q_count_ratio_milli: u32,
    /// `AC_SALIENCY_*` status code.
    pub saliency_status: u8,
    pub saliency_permille: u16,
    pub x_mag_nominal_count_ratio_milli: u32,
    pub x_mag_shift_minus_permille: u16,
    pub x_mag_shift_plus_permille: u16,
    pub x_mag_vs_quad_permille: u16,
}

/// Run-level current-loop commissioning evidence.
#[klipper_reply]
pub struct FociCurrentLoopRun {
    pub oid: u8,
    pub status: u8,
    /// Stable `CURRENT_GAINS_SOURCE_*` code.
    pub gains_source: u8,
    /// Candidate `CURRENT_GAINS_SOURCE_*` code before validation verdict.
    pub candidate_gains_source: u8,
    /// Stable `AXIS_SPLIT_SOURCE_*` code.
    pub axis_split_source: u8,
    /// Candidate `AXIS_SPLIT_SOURCE_*` code before validation verdict.
    pub candidate_axis_split_source: u8,
    /// Stable `CURRENT_GAINS_TIER_*` code.
    pub gains_tier: u8,
    /// Candidate `CURRENT_GAINS_TIER_*` code before validation verdict.
    pub candidate_gains_tier: u8,
    /// Measured axis split ratio, permille where 1000 = 1.000x.
    pub measured_axis_split_permille: u16,
    pub candidate_measured_axis_split_permille: u16,
    pub applied_axis_split_permille: u16,
    pub candidate_applied_axis_split_permille: u16,
    /// Non-zero when the applied split was clamped below the measured split.
    pub axis_split_clamped: u8,
    pub candidate_axis_split_clamped: u8,
    pub candidate_flux_p: u16,
    pub candidate_flux_i: u16,
    pub candidate_torque_p: u16,
    pub candidate_torque_i: u16,
    pub candidate_attempt: u8,
    /// Bitmask of `CURRENT_VALIDATION_AXIS_*` axes that passed validation.
    pub current_validation_axes: u8,
    pub flux_validation_sample_count: u8,
    pub torque_validation_sample_count: u8,
    /// Non-zero when the section-level retry budget was exhausted.
    pub retry_budget_exhausted: u8,
    /// Stable `CURRENT_LOOP_FAILURE_*` code.
    pub failure_reason: u8,
}

/// Applied filter cutoffs for the commissioned closed-loop current frame.
#[klipper_reply]
pub struct FociCurrentLoopFilters {
    pub oid: u8,
    /// Applied velocity-filter cutoff in Hz (0 = disabled).
    pub velocity_filter_hz: u16,
    /// Applied torque-filter cutoff in Hz (0 = disabled).
    pub torque_filter_hz: u16,
    /// Applied position-filter cutoff in Hz (0 = disabled).
    pub position_filter_hz: u16,
    /// Applied flux-filter cutoff in Hz (0 = disabled).
    pub flux_filter_hz: u16,
}

/// Fast closed-loop entry stability evidence.
#[klipper_reply]
pub struct FociClosedLoopActivation {
    pub oid: u8,
    /// `CLOSED_LOOP_ACTIVATION_STATUS_*`.
    pub entry_status: u8,
    pub position_1: i32,
    pub position_2: i32,
    pub drift_count: u16,
    pub threshold_count: u16,
    /// Non-zero when the check rejected runaway growth.
    pub runaway: u8,
}

/// Sustained current-loop hold evidence.
#[klipper_reply]
pub struct FociCurrentLoopHold {
    pub oid: u8,
    /// Sustained-hold gate status (`HOLD_GATE_STATUS_*`).
    pub hold_status: u8,
    /// Sustained-hold warning bitfield (`HOLD_GATE_WARNING_*`).
    pub warning_flags: u16,
    pub elapsed_us: u32,
    pub requested_sample_period_us: u16,
    pub sample_count: u8,
    pub position_span_count: u16,
    pub position_drift_count: u16,
    pub torque_mean_count: i16,
    pub torque_rms_count: u16,
    pub torque_peak_to_peak_count: u16,
    pub torque_crossing_count: u8,
    pub flux_mean_count: i16,
    pub flux_rms_count: u16,
    pub flux_peak_to_peak_count: u16,
    pub flux_crossing_count: u8,
    /// OR of all sampled TMC4671 `STATUS_FLAGS`.
    pub status_flags_or: u32,
    /// Count of samples with actionable status bits.
    pub actionable_status_count: u8,
}

/// Per-axis, per-delay current validation evidence.
#[klipper_reply]
pub struct FociCurrentValidationAxis {
    pub oid: u8,
    /// Stable `CURRENT_AXIS_*` axis identifier.
    pub axis: u8,
    pub sample_index: u8,
    pub status: u8,
    pub attempt: u8,
    pub target: i16,
    pub sample_delay_ms: u16,
    pub positive_response_permille: u16,
    pub negative_response_permille: u16,
    pub cross_axis_permille: u16,
    pub cross_axis_peak_permille: u16,
    pub voltage_output_permille: u16,
    pub encoder_delta_counts: u16,
    pub positive_encoder_delta_counts: i32,
    pub negative_encoder_delta_counts: i32,
    /// TMC4671 `STATUS_FLAGS` accumulated across the sample.
    pub status_flags_or: u32,
}

/// `foci_dump_done` reply — emitted at the end of a register dump.
#[klipper_reply]
pub struct FociDumpDone {
    pub oid: u8,
}

/// `foci_dump_value` reply — emitted once per register during a dump.
#[klipper_reply]
pub struct FociDumpValue {
    pub oid: u8,
    pub addr: u8,
    pub value: u32,
}

/// MSP stack high-water evidence.
#[klipper_reply]
pub struct FociStackWatermarkResult {
    pub oid: u8,
    pub stack_unused_bytes: u32,
    pub painted_bytes: u32,
    /// Status code (0 = measured, 1 = never painted, 2 = lower bound,
    /// 3 = refused because motion was active).
    pub status: u8,
}

/// Recovered previous-boot fault context.
#[klipper_reply]
pub struct FociLastBootDiagnostic {
    pub oid: u8,
    /// Fault origin: 0 = none, 1 = Rust panic, 2 = `HardFault`.
    pub fault_kind: u8,
    /// Source line of a captured Rust panic, or 0.
    pub line: u32,
    /// Faulting program counter of a captured `HardFault`, or 0.
    pub pc: u32,
    pub file_hash: u32,
}

/// Best-effort detail before fatal shutdown.
#[klipper_reply]
pub struct FociDiagnostic {
    pub fault: u8,
    pub operation: u8,
    /// Stepper or FOCI OID when available, otherwise 255.
    pub oid: u8,
    /// Board-local channel when available, otherwise 255.
    pub channel: u8,
    pub data0: u32,
    pub data1: u32,
}

/// Bounded current-step diagnostic result.
#[klipper_reply]
pub struct FociCurrentStepResult {
    pub oid: u8,
    pub status: u8,
    /// Driven axis: `CurrentStepAxis::as_u8()` of the axis this step targeted.
    pub axis: u8,
    pub target: i16,
    pub torque_before: i16,
    pub torque_during: i16,
    pub torque_after: i16,
    pub flux_during: i16,
    pub iq_during: i16,
    pub id_during: i16,
    pub uq_limited: i16,
    pub ud_limited: i16,
    pub encoder_before: u32,
    pub encoder_after: u32,
    pub adc_vm_raw: u16,
}

/// Bounded current-vector diagnostic.
#[klipper_reply]
pub struct FociCurrentVectorStepResult {
    pub oid: u8,
    pub status: u8,
    pub torque_target: i16,
    pub flux_target: i16,
    pub torque_before: i16,
    pub torque_during: i16,
    pub torque_after: i16,
    pub flux_during: i16,
    pub iq_during: i16,
    pub id_during: i16,
    pub uq_limited: i16,
    pub ud_limited: i16,
    pub encoder_before: u32,
    pub encoder_after: u32,
    pub adc_vm_raw: u16,
}

/// Non-terminal PID monitor fragment.
#[klipper_reply]
pub struct FociCurrentTorqueSamplePidResult {
    pub oid: u8,
    pub report_seq: u8,
    pub pidin_target_torque: i32,
    pub pidin_target_flux: i32,
    pub pidout_target_torque: i32,
    pub pidout_target_flux: i32,
    pub pid_torque_target_monitor: i16,
    pub torque_error: i32,
    pub flux_error: i32,
    pub torque_error_sum: i32,
    pub flux_error_sum: i32,
}

/// Torque-pulse sample terminal result.
#[klipper_reply]
pub struct FociCurrentTorqueSampleResult {
    pub oid: u8,
    pub report_seq: u8,
    /// Which torque-sample diagnostic produced this report: `TorqueSampleKind::as_u8()`.
    pub kind: u8,
    pub status: u8,
    pub target: i16,
    pub flux_target: i16,
    pub sample_delay_ms: u16,
    /// Temporary `PIDOUT_UQ_UD_LIMITS` used during the diagnostic.
    pub voltage_limit: u16,
    pub torque_before: i16,
    pub torque_sample: i16,
    pub torque_after: i16,
    pub flux_sample: i16,
    pub iq_sample: i16,
    pub id_sample: i16,
    pub uq_limited: i16,
    pub ud_limited: i16,
    pub adc_vm_raw: u16,
    pub status_flags: u32,
}

/// Non-terminal encoder/prelimit/feedforward fragment.
#[klipper_reply]
pub struct FociCurrentTorqueSampleDetailResult {
    pub oid: u8,
    pub report_seq: u8,
    pub encoder_before: u32,
    pub encoder_sample: u32,
    pub encoder_after: u32,
    pub encoder_delta_sample: i32,
    pub encoder_delta_after: i32,
    pub uq_prelimit: i16,
    pub ud_prelimit: i16,
    pub ff_velocity: i32,
    pub ff_torque: i16,
}

/// Bounded open-loop voltage diagnostic terminal.
#[klipper_reply]
pub struct FociVoltageStepResult {
    pub oid: u8,
    pub report_seq: u8,
    pub status: u8,
    /// Requested signed q-axis voltage component for `UQ_UD_EXT`.
    pub uq_ext: i16,
    /// Requested signed d-axis voltage component for `UQ_UD_EXT`.
    pub ud_ext: i16,
    pub sample_delay_ms: u16,
    pub torque_before: i16,
    pub torque_sample: i16,
    pub torque_after: i16,
    pub flux_sample: i16,
    pub iq_sample: i16,
    pub id_sample: i16,
    pub uq_limited: i16,
    pub ud_limited: i16,
    pub adc_vm_raw: u16,
    pub status_flags: u32,
}

/// Non-terminal encoder fragment.
#[klipper_reply]
pub struct FociVoltageStepDetailResult {
    pub oid: u8,
    pub report_seq: u8,
    pub encoder_before: u32,
    pub encoder_sample: u32,
    pub encoder_after: u32,
}

/// Board/profile constants for display.
#[klipper_reply]
pub struct FociResistanceProfile {
    pub oid: u8,
    /// `PWM_MAXCNT` register value used during the sweep.
    pub pwm_maxcnt: u16,
    pub bbm_h: u8,
    pub bbm_l: u8,
    /// `DSADC_MDEC_A` decimation/filter setting.
    pub dsadc_mdec_a: u16,
    /// `DSADC_MDEC_B` decimation/filter setting.
    pub dsadc_mdec_b: u16,
    pub linear_current_threshold_count: u16,
    pub encoder_move_warn_counts: u16,
    /// `STATUS_FLAGS` bitmask that raises the warning flag during a window.
    pub status_flags_warn_mask: u32,
    /// Non-zero when the board's scale metadata has been validated.
    pub scale_metadata_validated: u8,
}

/// Per-run status, warnings, and readbacks.
#[klipper_reply]
pub struct FociResistanceRun {
    pub oid: u8,
    pub status: u8,
    pub selected_r_count_slope_milli: i32,
    pub gain_path_count_slope_milli: i32,
    /// Run-level warning bitfield.
    pub warning_flags: u32,
    /// `STATUS_FLAGS` accumulated (OR) across the run.
    pub status_flags_or: u32,
    pub peak_abs_current_count: u16,
    pub max_abs_steady_mean_current_count: u16,
    pub current_ceiling_count: u16,
    /// Non-zero when sample-level containment synchronously tripped the power stage.
    pub power_stage_tripped: u8,
    /// `PWM_MAXCNT` readback captured during the run.
    pub pwm_maxcnt_readback: u16,
    /// Packed `PWM_BBM_H_BBM_L` readback captured during the run.
    pub bbm_readback: u16,
    /// Packed `DSADC_MDEC_B_MDEC_A` readback captured during the run.
    pub dsadc_mdec_readback: u32,
    /// `PWM_SV_CHOP` readback captured during the run.
    pub pwm_sv_chop_readback: u32,
}

/// Per-electrical-axis fit result.
#[klipper_reply]
pub struct FociResistanceAxis {
    pub oid: u8,
    pub electrical_axis: u8,
    pub phi_e_ext: u16,
    pub r_count_slope_milli: i32,
    pub intercept_count: i32,
    pub rmse_permille: u16,
    /// Bitmask of points selected for the production linear-region fit.
    pub selected_mask: u16,
    /// Bitmask of points excluded from the fit.
    pub excluded_point_mask: u16,
    pub selected_count: u8,
    pub signed_count_slope_milli: i32,
    pub signed_asymmetry_permille: u16,
    pub drift_permille: u16,
    /// Per-axis warning bitfield.
    pub warning_flags: u32,
}

#[cfg(test)]
mod resistance_reply_size_tests {
    use super::FociResistanceRun;
    use ankyra::ScratchOutput;
    use ankyra::encoding::Writable;

    #[test]
    fn resistance_run_current_evidence_has_stable_wire_order() {
        let reply = FociResistanceRun {
            oid: 1,
            status: 2,
            selected_r_count_slope_milli: 3,
            gain_path_count_slope_milli: 4,
            warning_flags: 5,
            status_flags_or: 6,
            peak_abs_current_count: 7,
            max_abs_steady_mean_current_count: 8,
            current_ceiling_count: 9,
            power_stage_tripped: 10,
            pwm_maxcnt_readback: 11,
            bbm_readback: 12,
            dsadc_mdec_readback: 13,
            pwm_sv_chop_readback: 14,
        };
        let mut scratch = ScratchOutput::<64>::new();

        reply.write(&mut scratch);

        assert_eq!(
            scratch.result(),
            &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14]
        );
    }
}

/// Bounded stepper runtime diagnostic.
#[klipper_reply]
pub struct FociStepperEvent {
    pub reason: u8,
    pub channel: u8,
    pub position: i32,
    pub clock: u32,
    /// Non-zero when the board believes the step timer is active.
    pub timer_active: u8,
    /// Board-local queue length, or 65535 when unknown.
    pub queue_len: u16,
    pub direction: u8,
    pub data0: u32,
    pub data1: u32,
}

/// Step queue/execution counters.
#[klipper_reply]
pub struct FociStepperStatsResult {
    pub oid: u8,
    pub channel: u8,
    pub position: i32,
    pub queued_segments: u32,
    pub queued_steps: u32,
    pub loaded_segments: u32,
    pub loaded_steps: u32,
    pub discarded_segments: u32,
    pub discarded_steps: u32,
    /// Non-zero when the board believes the step timer is active.
    pub timer_active: u8,
    pub queue_len: u16,
    pub oversize_frame_drops: u32,
}

/// Step execution counters.
#[klipper_reply]
pub struct FociStepperExecStatsResult {
    pub oid: u8,
    pub executed_pos_steps: u32,
    pub executed_neg_steps: u32,
    pub physical_pos_pulses: u32,
    pub physical_neg_pulses: u32,
    /// Configured logical planner steps per mechanical revolution, or zero when unconfigured.
    pub planner_steps_per_rev: u32,
    /// Configured encoder pulses per mechanical revolution, or zero when unconfigured.
    pub encoder_ppr: u32,
    pub queue_empty_count: u32,
    pub missed_deadline_count: u32,
}

/// First-step timing counters.
#[klipper_reply]
pub struct FociStepperTimingStatsResult {
    pub oid: u8,
    pub channel: u8,
    pub activation_count: u32,
    /// TIM5 clock when the step timer was most recently armed.
    pub last_activation_clock: u32,
    /// TIM5 clock when the first segment of the last activation loaded.
    pub first_load_now: u32,
    pub first_load_scheduled: u32,
    pub first_load_compare: u32,
    pub first_load_lead_ticks: i32,
    pub first_load_compare_delay_ticks: i32,
    pub first_step_clock: u32,
    pub first_step_delay_ticks: i32,
}

/// Physical stop/reset counters.
#[klipper_reply]
pub struct FociStepperStopStatsResult {
    pub oid: u8,
    pub channel: u8,
    pub stop_count: u32,
    pub stop_drained_segments: u32,
    pub stop_drained_steps: u32,
    pub reset_count: u32,
    pub reset_drained_segments: u32,
    pub reset_drained_steps: u32,
    pub last_stop_reason: u8,
    pub last_stop_remaining_events: u32,
    pub last_stop_queue_len: u16,
    pub last_stop_drained_segments: u32,
    pub last_stop_drained_steps: u32,
}

/// `foci_selftest_done` reply — emitted at the end of a self-test run.
#[klipper_reply]
pub struct FociSelftestDone {
    pub oid: u8,
    /// 0 = success, non-zero = error code.
    pub status: u8,
}

/// `foci_selftest_result` reply — emitted once per self-test stage
/// carrying the per-stage measurement.
#[klipper_reply]
pub struct FociSelftestResult {
    pub oid: u8,
    pub stage: u8,
    /// Status code for this stage (0 = success, non-zero = error code).
    pub status: u8,
    pub value: u32,
}

/// Live device-wide trace mode, sent after a `foci_set_trace_mode` request resolves.
#[klipper_reply]
pub struct FociTraceModeState {
    pub oid: u8,
    /// Wire byte of the live `TraceMode`.
    pub mode: u8,
}

/// Outcome of the most recent homing mode.
#[klipper_reply]
pub struct FociStallResult {
    pub oid: u8,
    /// 1 if the stall latch set during the most recent homing mode.
    pub latched: u8,
    pub peak_error_units: u32,
    /// Detector tick at which the latch set, 0 if it never did.
    pub trigger_tick: u32,
    /// 1 while the homing clamp overrides the run-current limit.
    pub clamp_active: u8,
    /// Which check latched: 0 = none, 1 = ceiling, 2 = margin.
    pub trigger_path: u8,
    /// Largest error-minus-baseline observed while the baseline was valid,
    /// in TMC position units. 0 if the baseline never warmed up.
    pub peak_margin_delta_units: u32,
}

/// Echo of a completed SPI transfer.
#[klipper_reply]
pub struct SpiTransferResponse<'a> {
    pub oid: u8,
    pub response: &'a [u8],
}

/// Periodic MCU heartbeat; must be a reply so klippy's `stats` response handler fires.
#[klipper_reply]
pub struct Stats {
    pub count: u32,
    pub sum: u32,
    pub sumsq: u32,
}

/// Current commanded stepper position.
#[klipper_reply]
pub struct StepperPosition {
    pub oid: u8,
    pub pos: i32,
}

/// Value read from a TMC4671 register.
#[klipper_reply]
pub struct TmcRegisterValue {
    pub oid: u8,
    pub addr: u8,
    pub value: u32,
}

/// `trsync_state` reply — emitted by the trigger subsystem as trsync
/// snapshots are drained.
#[klipper_reply]
pub struct TrsyncState {
    pub oid: u8,
    /// Non-zero while the trsync can still fire its trigger.
    pub can_trigger: u8,
    /// Reason code captured when the trsync transitioned out of
    /// `can_trigger`.
    pub trigger_reason: u8,
    pub clock: u32,
}

/// High/low 64-bit systick reading.
#[klipper_reply]
pub struct Uptime {
    /// High 32 bits of the MCU systick counter.
    pub high: u32,
    /// Low 32 bits of the MCU systick counter.
    pub clock: u32,
}

#[cfg(test)]
mod commission_done_wire_tests {
    #[test]
    fn foci_commission_plant_gain_wire_format_matches_the_host_reply_contract() {
        let reply = super::__ankyra_descriptor_FociCommissionPlantGain();

        assert_eq!(
            reply.message_format(),
            "foci_commission_plant_gain oid=%c plant_gain_milli=%u"
        );
    }

    #[test]
    fn foci_commission_done_wire_format_matches_the_host_reply_contract() {
        let reply = super::__ankyra_descriptor_FociCommissionDone();

        assert_eq!(reply.protocol_name(), "foci_commission_done");
        assert_eq!(
            reply.message_format(),
            "foci_commission_done oid=%c status=%c r_count_milli=%u l_count_micro=%u flux_p=%hu \
             flux_i=%hu torque_p=%hu torque_i=%hu lambda_us=%u theta_e_us=%u theta_source=%c \
             bandwidth_hz=%hu velocity_p=%hu velocity_i=%hu position_p=%hu inner_warning_flags=%c \
             timing_summary=%u"
        );
    }
}

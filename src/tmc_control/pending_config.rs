//! Connect-time TMC configuration drain.
//!
//! Config-time setters record their value and set a `config_apply_pending` bit; this module
//! owns the drain that pushes that recorded state to the chip.

use embedded_hal_async::spi::SpiDevice;
use foci_tmc4671::spi::Tmc4671Spi;

use crate::pid::InnerLoopGains;
use crate::state::tmc::TmcChannelState;
use crate::tmc_control::filters::{BiquadFilterTarget, apply_drained_filter_keeping_newer_update};
use crate::trace::control_state::AppliedRequest;

/// Where the pending-config drain publishes state that must only be updated
/// after a confirmed successful write.
pub struct PendingConfigSink<'a> {
    /// Where confirmed inner gains are published after a successful write.
    pub stored_inner_gains: &'a mut Option<InnerLoopGains>,
}

/// Which recorded configuration item the pending-config drain failed on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, defmt::Format)]
pub enum PendingConfigItem {
    /// `PIDOUT_UQ_UD_LIMITS`.
    VoltageLimit,
    /// `PID_TORQUE_FLUX_LIMITS`.
    Current,
    /// `ABN_DECODER_MODE`.
    EncoderDir,
    /// Flux and torque PI gains.
    InnerGains,
    /// Velocity and position PI gains.
    OuterGains,
    /// Biquad feedback filters.
    Filters,
}

fn claim(tmc_state: &TmcChannelState, bit: u8) {
    tmc_state
        .host_config
        .config_apply_pending
        .fetch_and(!bit, core::sync::atomic::Ordering::AcqRel);
}

fn release(tmc_state: &TmcChannelState, bit: u8) {
    tmc_state
        .host_config
        .config_apply_pending
        .fetch_or(bit, core::sync::atomic::Ordering::Relaxed);
}

/// Drain configuration recorded by config-time setters, if any is pending.
///
/// Each pending item is applied and cleared independently; a failed item stays pending for the
/// next tick. A recorded filter cutoff of `0` disables that filter.
///
/// # Errors
///
/// Returns the [`PendingConfigItem`] that failed, so the caller can name it
/// before shutting the MCU down.
///
/// # Panics
///
/// Panics if a future branch returns success while leaving an observed item
/// unapplied -- a firmware bug, not a runtime condition.
pub async fn drain_pending_config<B>(
    tmc: &mut Tmc4671Spi<B>,
    tmc_state: &TmcChannelState,
    tmc_config: crate::config::TmcConfig,
    sink: PendingConfigSink<'_>,
) -> Result<(), PendingConfigItem>
where
    B: SpiDevice<u8>,
{
    use crate::state::tmc::{
        FILTER_TOUCHED_FLUX, FILTER_TOUCHED_POSITION, FILTER_TOUCHED_TORQUE,
        FILTER_TOUCHED_VELOCITY, PENDING_ACCEL_FEEDFORWARD, PENDING_CURRENT, PENDING_ENCODER_DIR,
        PENDING_FILTERS, PENDING_INNER_GAINS, PENDING_OUTER_GAINS, PENDING_VELOCITY_FEEDFORWARD,
        PENDING_VOLTAGE_LIMIT,
    };
    use core::sync::atomic::Ordering::{AcqRel, Relaxed};

    let pending = tmc_state.host_config.config_apply_pending.load(Relaxed);
    if pending == 0 {
        return Ok(());
    }
    let mut handled = 0u8;

    if (pending & PENDING_VOLTAGE_LIMIT) != 0 {
        claim(tmc_state, PENDING_VOLTAGE_LIMIT);
        let voltage_limit = tmc_state.host_config.voltage_limit_cfg.load(Relaxed);
        if crate::tmc_control::request_writes::apply_set_voltage_limit(
            tmc,
            tmc_state,
            voltage_limit,
        )
        .await
        .is_err()
        {
            release(tmc_state, PENDING_VOLTAGE_LIMIT);
            return Err(PendingConfigItem::VoltageLimit);
        }
        tmc_state.control_state.record(AppliedRequest::VoltageLimit);
        handled |= PENDING_VOLTAGE_LIMIT;
    }

    if (pending & PENDING_CURRENT) != 0 {
        claim(tmc_state, PENDING_CURRENT);
        let run_current_ma = tmc_state.host_config.run_current_ma_cfg.load(Relaxed);
        if crate::tmc_control::request_writes::apply_set_current(
            tmc,
            tmc_state,
            run_current_ma,
            tmc_config.current_scale_ma_per_lsb,
        )
        .await
        .is_err()
        {
            release(tmc_state, PENDING_CURRENT);
            return Err(PendingConfigItem::Current);
        }
        tmc_state.control_state.record(AppliedRequest::RunCurrent);
        handled |= PENDING_CURRENT;
    }

    if (pending & PENDING_ENCODER_DIR) != 0 {
        claim(tmc_state, PENDING_ENCODER_DIR);
        if let Some(invert) = tmc_state.host_config.encoder_invert_cfg.load(Relaxed)
            && crate::tmc_control::request_writes::apply_set_encoder_dir(tmc, tmc_state, invert)
                .await
                .is_err()
        {
            release(tmc_state, PENDING_ENCODER_DIR);
            return Err(PendingConfigItem::EncoderDir);
        }
        handled |= PENDING_ENCODER_DIR;
    }

    if (pending & PENDING_INNER_GAINS) != 0 {
        claim(tmc_state, PENDING_INNER_GAINS);
        let Ok(gains) = tmc_state.host_config.load_pending_inner_gains(Relaxed) else {
            release(tmc_state, PENDING_INNER_GAINS);
            return Err(PendingConfigItem::InnerGains);
        };
        let status = crate::tmc_control::helpers::apply_live_inner_gains(
            sink.stored_inner_gains,
            tmc_state,
            tmc,
            gains,
        )
        .await;
        if !status.all_ok() {
            release(tmc_state, PENDING_INNER_GAINS);
            return Err(PendingConfigItem::InnerGains);
        }
        tmc_state.control_state.record(AppliedRequest::InnerGains);
        handled |= PENDING_INNER_GAINS;
    }

    if (pending & PENDING_OUTER_GAINS) != 0 {
        claim(tmc_state, PENDING_OUTER_GAINS);
        let Ok(gains) = tmc_state.host_config.load_pending_outer_gains(Relaxed) else {
            release(tmc_state, PENDING_OUTER_GAINS);
            return Err(PendingConfigItem::OuterGains);
        };
        let status =
            crate::tmc_control::helpers::apply_live_outer_gains(tmc_state, tmc, gains).await;
        if !status.all_ok() {
            release(tmc_state, PENDING_OUTER_GAINS);
            return Err(PendingConfigItem::OuterGains);
        }
        tmc_state.control_state.record(AppliedRequest::OuterGains);
        handled |= PENDING_OUTER_GAINS;
    }

    if (pending & PENDING_VELOCITY_FEEDFORWARD) != 0 {
        claim(tmc_state, PENDING_VELOCITY_FEEDFORWARD);
        let ff = &tmc_state.feedforward;
        ff.velocity_feedforward
            .store(ff.pending_velocity_feedforward.load(Relaxed), Relaxed);
        ff.velocity_feedforward_gain_permille.store(
            ff.pending_velocity_feedforward_gain_permille.load(Relaxed),
            Relaxed,
        );
        tmc_state
            .control_state
            .record(AppliedRequest::VelocityFeedforward);
        handled |= PENDING_VELOCITY_FEEDFORWARD;
    }

    if (pending & PENDING_ACCEL_FEEDFORWARD) != 0 {
        claim(tmc_state, PENDING_ACCEL_FEEDFORWARD);
        let ff = &tmc_state.feedforward;
        ff.accel_feedforward
            .store(ff.pending_accel_feedforward.load(Relaxed), Relaxed);
        ff.accel_feedforward_accel_gain_permille.store(
            ff.pending_accel_feedforward_accel_gain_permille
                .load(Relaxed),
            Relaxed,
        );
        ff.accel_feedforward_decel_gain_permille.store(
            ff.pending_accel_feedforward_decel_gain_permille
                .load(Relaxed),
            Relaxed,
        );
        tmc_state
            .control_state
            .record(AppliedRequest::AccelFeedforward);
        handled |= PENDING_ACCEL_FEEDFORWARD;
    }

    if (pending & PENDING_FILTERS) != 0 {
        claim(tmc_state, PENDING_FILTERS);
        let claimed = tmc_state.host_config.filters_touched.swap(0, AcqRel);
        for (target, loaded) in [
            (
                BiquadFilterTarget::Velocity,
                tmc_state.host_config.velocity_filter_hz.load(Relaxed),
            ),
            (
                BiquadFilterTarget::Torque,
                tmc_state.host_config.torque_filter_hz.load(Relaxed),
            ),
            (
                BiquadFilterTarget::Position,
                tmc_state.host_config.position_filter_hz.load(Relaxed),
            ),
            (
                BiquadFilterTarget::Flux,
                tmc_state.host_config.flux_filter_hz.load(Relaxed),
            ),
        ] {
            if apply_drained_filter_keeping_newer_update(
                tmc,
                tmc_state,
                target,
                loaded,
                tmc_config.pwm_maxcnt,
            )
            .await
            .is_err()
            {
                tmc_state
                    .host_config
                    .filters_touched
                    .fetch_or(claimed, Relaxed);
                release(tmc_state, PENDING_FILTERS);
                return Err(PendingConfigItem::Filters);
            }
        }
        for (bit, request) in [
            (FILTER_TOUCHED_VELOCITY, AppliedRequest::VelocityFilter),
            (FILTER_TOUCHED_TORQUE, AppliedRequest::TorqueFilter),
            (FILTER_TOUCHED_POSITION, AppliedRequest::PositionFilter),
            (FILTER_TOUCHED_FLUX, AppliedRequest::FluxFilter),
        ] {
            if (claimed & bit) != 0 {
                tmc_state.control_state.record(request);
            }
        }
        handled |= PENDING_FILTERS;
    }

    assert!(
        handled == pending,
        "FATAL: drain_pending_config reported success with items it never \
         applied; every observed bit must be written or fail"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tmc_control::test_spi::MockRawSpi;
    use foci_firmware_macros::fixture_test;
    use foci_tmc4671::spi::Tmc4671Spi;

    fn tmc_state() -> &'static crate::state::tmc::TmcChannelState {
        crate::state::tmc::tmc_channel0()
    }

    #[fixture_test]
    fn drain_pending_config_with_only_filters_does_not_write_voltage_limit() {
        use core::sync::atomic::Ordering::Relaxed;

        pollster::block_on(async {
            use foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS;
            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(Some(100), Relaxed);
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .position_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .flux_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_FILTERS, Relaxed);

            let raw_spi = MockRawSpi::default();
            let mut tmc = Tmc4671Spi::new(raw_spi);

            let mut config = crate::config::TmcConfig::default_for_test();
            config.pwm_maxcnt = 4095;
            let mut stored_inner_gains = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            let raw_spi = tmc.into_inner();
            let has_voltage_limit_write = raw_spi
                .writes
                .iter()
                .any(|w| !w.is_empty() && w[0] == (PIDOUT_UQ_UD_LIMITS.addr() | 0x80));

            assert!(
                !has_voltage_limit_write,
                "drain_pending_config should not write PIDOUT_UQ_UD_LIMITS \
                 when only PENDING_FILTERS bit is set"
            );

            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .position_filter_hz
                .store(None, Relaxed);
            tmc_state().host_config.flux_filter_hz.store(None, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_current_bit_writes_the_converted_torque_flux_limit() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS;

        pollster::block_on(async {
            let mut config = crate::config::TmcConfig::default_for_test();
            config.pwm_maxcnt = 4095;
            config.current_scale_ma_per_lsb = 1.155;

            tmc_state()
                .host_config
                .run_current_ma_cfg
                .store(1500, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_CURRENT, Relaxed);

            let raw_spi = MockRawSpi::default();
            let mut tmc = Tmc4671Spi::new(raw_spi);

            let mut stored_inner_gains = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            let expected = crate::commissioning::current_limit::current_limit_from_run_ma(
                1500,
                config.current_scale_ma_per_lsb,
            )
            .expect("test scale should produce a valid limit")
            .register_value();

            let raw_spi = tmc.into_inner();
            let frame = |value: u32| -> std::vec::Vec<u8> {
                let bytes = value.to_be_bytes();
                std::vec![
                    PID_TORQUE_FLUX_LIMITS.addr() | 0x80,
                    bytes[0],
                    bytes[1],
                    bytes[2],
                    bytes[3]
                ]
            };
            assert!(
                raw_spi.writes.contains(&frame(expected)),
                "expected a PID_TORQUE_FLUX_LIMITS write of {expected}, got {:?}",
                raw_spi.writes
            );
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_CURRENT,
                0,
                "current bit should be cleared after a successful apply"
            );

            tmc_state().host_config.run_current_ma_cfg.store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_applies_the_newer_current_when_a_setter_races_the_apply() {
        use core::sync::atomic::Ordering::{Relaxed, Release};
        use foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS;

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();
            let limit_for = |run_ma: u32| {
                crate::commissioning::current_limit::current_limit_from_run_ma(
                    run_ma,
                    config.current_scale_ma_per_lsb,
                )
                .expect("test scale should produce a valid limit")
                .register_value()
            };

            tmc_state()
                .host_config
                .run_current_ma_cfg
                .store(1500, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_CURRENT, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .race_pending_config_on_write(PID_TORQUE_FLUX_LIMITS.addr(), || {
                    tmc_state()
                        .host_config
                        .run_current_ma_cfg
                        .store(900, Relaxed);
                    tmc_state()
                        .host_config
                        .config_apply_pending
                        .fetch_or(crate::state::tmc::PENDING_CURRENT, Release);
                });
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            assert_ne!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_CURRENT,
                0,
                "a setter racing the apply must keep its bit set so the next \
                 drain applies the newer current instead of losing it"
            );

            let mut tmc = Tmc4671Spi::new(crate::tmc_control::test_spi::RuntimeMockSpi::default());
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("the retry pass should succeed");

            let spi = tmc.into_inner();
            assert!(
                spi.writes
                    .contains(&(PID_TORQUE_FLUX_LIMITS.addr(), limit_for(900))),
                "the next drain must write the run current the racing setter \
                 recorded, not the one it replaced: {:?}",
                spi.writes
            );
            assert!(
                !spi.writes
                    .contains(&(PID_TORQUE_FLUX_LIMITS.addr(), limit_for(1500))),
                "the replaced run current must not reach the chip again"
            );
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_CURRENT,
                0,
                "the retry pass drains the bit once nothing races it"
            );

            tmc_state().host_config.run_current_ma_cfg.store(0, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_encoder_dir_bit_writes_abn_decoder_mode() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::ABN_DECODER_MODE;

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();

            tmc_state()
                .host_config
                .encoder_invert_cfg
                .store(Some(true), Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_ENCODER_DIR, Relaxed);

            let raw_spi = MockRawSpi::default();
            let mut tmc = Tmc4671Spi::new(raw_spi);

            let mut stored_inner_gains = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            let mode = 1u32 << 12;
            let raw_spi = tmc.into_inner();
            let frame = |value: u32| -> std::vec::Vec<u8> {
                let bytes = value.to_be_bytes();
                std::vec![
                    ABN_DECODER_MODE.addr() | 0x80,
                    bytes[0],
                    bytes[1],
                    bytes[2],
                    bytes[3]
                ]
            };
            assert!(
                raw_spi.writes.contains(&frame(mode)),
                "expected an ABN_DECODER_MODE write of {mode:#x}, got {:?}",
                raw_spi.writes
            );
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_ENCODER_DIR,
                0,
                "encoder-dir bit should be cleared after a successful apply"
            );

            tmc_state()
                .host_config
                .encoder_invert_cfg
                .store(None, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_inner_gains_bit_publishes_into_sink_on_success() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::{PID_FLUX_P_FLUX_I, PID_TORQUE_P_TORQUE_I};

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();

            tmc_state().arming.mark_pi_representation_established();
            let gains = InnerLoopGains {
                flux_p: crate::pid::p_gain(11),
                flux_i: crate::pid::i_gain(12),
                torque_p: crate::pid::p_gain(13),
                torque_i: crate::pid::i_gain(14),
            };
            tmc_state()
                .host_config
                .store_pending_inner_gains(gains, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_INNER_GAINS, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12);
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            let spi = tmc.into_inner();
            assert!(spi.attempted_write_to(PID_FLUX_P_FLUX_I));
            assert!(spi.attempted_write_to(PID_TORQUE_P_TORQUE_I));
            assert_eq!(stored_inner_gains, Some(gains));
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_INNER_GAINS,
                0,
                "inner-gains bit should be cleared after a successful apply"
            );

            tmc_state().arming.clear_pi_representation_established();
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_inner_gains_bit_leaves_sink_untouched_on_write_failure() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PID_FLUX_P_FLUX_I;

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();

            tmc_state().arming.mark_pi_representation_established();
            let previous = InnerLoopGains {
                flux_p: crate::pid::p_gain(1),
                flux_i: crate::pid::i_gain(2),
                torque_p: crate::pid::p_gain(3),
                torque_i: crate::pid::i_gain(4),
            };
            let requested = InnerLoopGains {
                flux_p: crate::pid::p_gain(11),
                flux_i: crate::pid::i_gain(12),
                torque_p: crate::pid::p_gain(13),
                torque_i: crate::pid::i_gain(14),
            };
            tmc_state()
                .host_config
                .store_pending_inner_gains(requested, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_INNER_GAINS, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12)
                .fail_writes_to(PID_FLUX_P_FLUX_I.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains = Some(previous);
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::InnerGains),
                "a failed inner-gain write must name the inner-gains item"
            );
            assert_eq!(stored_inner_gains, Some(previous));
            assert_ne!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_INNER_GAINS,
                0,
                "inner-gains bit should stay set for retry after a failed apply"
            );

            tmc_state().arming.clear_pi_representation_established();
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_outer_gains_bit_publishes_on_success() {
        use crate::pid::OuterLoopGains;
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::{PID_POSITION_P_POSITION_I, PID_VELOCITY_P_VELOCITY_I};

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();

            tmc_state().arming.mark_pi_representation_established();
            let gains = OuterLoopGains {
                position_p: crate::pid::p_gain(11),
                position_i: crate::pid::i_gain(12),
                velocity_p: crate::pid::p_gain(13),
                velocity_i: crate::pid::i_gain(14),
            };
            tmc_state()
                .host_config
                .store_pending_outer_gains(gains, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_OUTER_GAINS, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12);
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await
            .expect("apply should succeed");

            let spi = tmc.into_inner();
            assert!(spi.attempted_write_to(PID_VELOCITY_P_VELOCITY_I));
            assert!(spi.attempted_write_to(PID_POSITION_P_POSITION_I));
            assert_eq!(tmc_state().host_config.load_outer_gains(Relaxed), Ok(gains));
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_OUTER_GAINS,
                0,
                "outer-gains bit should be cleared after a successful apply"
            );

            tmc_state().arming.clear_pi_representation_established();
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_with_outer_gains_bit_leaves_outer_gains_unchanged_on_write_failure() {
        use crate::pid::OuterLoopGains;
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PID_VELOCITY_P_VELOCITY_I;

        pollster::block_on(async {
            let config = crate::config::TmcConfig::default_for_test();

            tmc_state().arming.mark_pi_representation_established();
            let previous = OuterLoopGains {
                position_p: crate::pid::p_gain(1),
                position_i: crate::pid::i_gain(2),
                velocity_p: crate::pid::p_gain(3),
                velocity_i: crate::pid::i_gain(4),
            };
            let requested = OuterLoopGains {
                position_p: crate::pid::p_gain(11),
                position_i: crate::pid::i_gain(12),
                velocity_p: crate::pid::p_gain(13),
                velocity_i: crate::pid::i_gain(14),
            };
            tmc_state().host_config.store_outer_gains(previous, Relaxed);
            tmc_state()
                .host_config
                .store_pending_outer_gains(requested, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_OUTER_GAINS, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .with_read(foci_tmc4671::registers::ADVANCED_PI_REPRESENT_P_Q8_8_I_Q4_12)
                .fail_writes_to(PID_VELOCITY_P_VELOCITY_I.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::OuterGains),
                "a failed outer-gain write must name the outer-gains item"
            );
            assert_eq!(
                tmc_state().host_config.load_outer_gains(Relaxed),
                Ok(previous),
                "load_outer_gains must stay untouched after a failed apply"
            );
            assert_ne!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_OUTER_GAINS,
                0,
                "outer-gains bit should stay set for retry after a failed apply"
            );

            tmc_state().arming.clear_pi_representation_established();
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
            tmc_state()
                .host_config
                .store_outer_gains(crate::pid::DEFAULT_OUTER_GAINS, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_names_the_voltage_limit_item_on_write_failure() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS;

        pollster::block_on(async {
            tmc_state()
                .host_config
                .voltage_limit_cfg
                .store(8_000, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_VOLTAGE_LIMIT, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .fail_writes_to(PIDOUT_UQ_UD_LIMITS.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                crate::config::TmcConfig::default_for_test(),
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::VoltageLimit),
                "a failed voltage-limit write must name the voltage-limit item"
            );

            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_names_the_current_item_on_write_failure() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PID_TORQUE_FLUX_LIMITS;

        pollster::block_on(async {
            tmc_state()
                .host_config
                .run_current_ma_cfg
                .store(1500, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_CURRENT, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .fail_writes_to(PID_TORQUE_FLUX_LIMITS.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                crate::config::TmcConfig::default_for_test(),
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::Current),
                "a failed current write must name the current item"
            );

            tmc_state().host_config.run_current_ma_cfg.store(0, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_names_the_encoder_dir_item_on_write_failure() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::ABN_DECODER_MODE;

        pollster::block_on(async {
            tmc_state()
                .host_config
                .encoder_invert_cfg
                .store(Some(true), Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_ENCODER_DIR, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .fail_writes_to(ABN_DECODER_MODE.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                crate::config::TmcConfig::default_for_test(),
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::EncoderDir),
                "a failed encoder-direction write must name the encoder-direction item"
            );

            tmc_state()
                .host_config
                .encoder_invert_cfg
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_names_the_filters_item_on_write_failure() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::CONFIG_BIQUAD_V_A_1;

        pollster::block_on(async {
            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(Some(100), Relaxed);
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .position_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .flux_filter_hz
                .store(Some(0), Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_FILTERS, Relaxed);

            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .fail_writes_to(CONFIG_BIQUAD_V_A_1.data.addr());
            let mut tmc = Tmc4671Spi::new(spi);

            let mut config = crate::config::TmcConfig::default_for_test();
            config.pwm_maxcnt = 4095;
            let mut stored_inner_gains: Option<InnerLoopGains> = None;
            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                config,
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(
                result,
                Err(PendingConfigItem::Filters),
                "a failed filter write must name the filters item"
            );

            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .position_filter_hz
                .store(None, Relaxed);
            tmc_state().host_config.flux_filter_hz.store(None, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    async fn drain_with(
        spi: crate::tmc_control::test_spi::RuntimeMockSpi,
    ) -> (
        Result<(), PendingConfigItem>,
        crate::tmc_control::test_spi::RuntimeMockSpi,
    ) {
        let mut tmc = Tmc4671Spi::new(spi);
        let mut config = crate::config::TmcConfig::default_for_test();
        config.pwm_maxcnt = 4095;
        let mut stored_inner_gains = None;
        let result = drain_pending_config(
            &mut tmc,
            tmc_state(),
            config,
            PendingConfigSink {
                stored_inner_gains: &mut stored_inner_gains,
            },
        )
        .await;
        (result, tmc.into_inner())
    }

    fn drain_control_state() -> std::vec::Vec<crate::trace::control_state::ControlStateHeader> {
        let record = &tmc_state().control_state;
        let mut headers = std::vec::Vec::new();
        while let Some(header) = record.pending_header() {
            headers.push(header);
            record.pop_pending();
        }
        headers
    }

    fn control_state_sequence() -> u32 {
        tmc_state().control_state.snapshot_header().change_sequence
    }

    fn applied_kinds_and_sequences() -> std::vec::Vec<(AppliedRequest, u32)> {
        drain_control_state()
            .iter()
            .map(|h| (h.applied_request, h.change_sequence))
            .collect()
    }

    #[fixture_test]
    fn drain_applies_pending_velocity_feedforward_and_records_it() {
        use crate::trace::control_state::AppliedRequest;
        use core::sync::atomic::Ordering::Relaxed;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .feedforward
                .pending_velocity_feedforward
                .store(true, Relaxed);
            tmc_state()
                .feedforward
                .pending_velocity_feedforward_gain_permille
                .store(1_300, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_VELOCITY_FEEDFORWARD, Relaxed);

            let (result, _) = drain_with(Default::default()).await;

            assert_eq!(result, Ok(()));
            assert!(tmc_state().feedforward.velocity_feedforward.load(Relaxed));
            assert_eq!(
                tmc_state()
                    .feedforward
                    .velocity_feedforward_gain_permille
                    .load(Relaxed),
                1_300
            );
            assert_eq!(
                applied_kinds_and_sequences(),
                [(AppliedRequest::VelocityFeedforward, before + 1)]
            );
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed),
                0
            );
        });
    }

    #[fixture_test]
    fn drain_applies_pending_accel_feedforward_and_records_it() {
        use crate::trace::control_state::AppliedRequest;
        use core::sync::atomic::Ordering::Relaxed;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .feedforward
                .pending_accel_feedforward
                .store(true, Relaxed);
            tmc_state()
                .feedforward
                .pending_accel_feedforward_accel_gain_permille
                .store(700, Relaxed);
            tmc_state()
                .feedforward
                .pending_accel_feedforward_decel_gain_permille
                .store(300, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_ACCEL_FEEDFORWARD, Relaxed);

            let (result, _) = drain_with(Default::default()).await;

            assert_eq!(result, Ok(()));
            assert!(tmc_state().feedforward.accel_feedforward.load(Relaxed));
            assert_eq!(
                tmc_state()
                    .feedforward
                    .accel_feedforward_accel_gain_permille
                    .load(Relaxed),
                700
            );
            assert_eq!(
                tmc_state()
                    .feedforward
                    .accel_feedforward_decel_gain_permille
                    .load(Relaxed),
                300
            );
            assert_eq!(
                applied_kinds_and_sequences(),
                [(AppliedRequest::AccelFeedforward, before + 1)]
            );
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed),
                0
            );
        });
    }

    fn set_filter_bits(touched: u8) {
        use core::sync::atomic::Ordering::Relaxed;

        tmc_state()
            .host_config
            .filters_touched
            .store(touched, Relaxed);
        tmc_state()
            .host_config
            .config_apply_pending
            .store(crate::state::tmc::PENDING_FILTERS, Relaxed);
    }

    #[fixture_test]
    fn drain_records_one_entry_per_touched_filter_in_fixed_order() {
        use crate::trace::control_state::AppliedRequest;
        use core::sync::atomic::Ordering::Relaxed;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .host_config
                .flux_filter_hz
                .store(Some(500), Relaxed);
            tmc_state()
                .host_config
                .position_filter_hz
                .store(Some(50), Relaxed);
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(Some(2_000), Relaxed);
            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(Some(100), Relaxed);
            set_filter_bits(0b1111);

            let (result, _) = drain_with(Default::default()).await;

            assert_eq!(result, Ok(()));
            assert_eq!(
                applied_kinds_and_sequences(),
                [
                    (AppliedRequest::VelocityFilter, before + 1),
                    (AppliedRequest::TorqueFilter, before + 2),
                    (AppliedRequest::PositionFilter, before + 3),
                    (AppliedRequest::FluxFilter, before + 4),
                ],
                "one entry per filter, velocity first and flux last"
            );
            assert_eq!(tmc_state().host_config.filters_touched.load(Relaxed), 0);
        });
    }

    #[fixture_test]
    fn failed_filter_write_restores_the_claimed_mask_and_the_retry_records_it() {
        use crate::trace::control_state::AppliedRequest;
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::CONFIG_BIQUAD_V_A_1;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .host_config
                .torque_filter_hz
                .store(Some(2_000), Relaxed);
            set_filter_bits(0b0010);

            let (result, _) = drain_with(
                crate::tmc_control::test_spi::RuntimeMockSpi::default()
                    .fail_writes_to(CONFIG_BIQUAD_V_A_1.data.addr()),
            )
            .await;

            assert_eq!(result, Err(PendingConfigItem::Filters));
            assert_eq!(
                tmc_state().host_config.filters_touched.load(Relaxed),
                0b0010
            );
            assert_eq!(control_state_sequence(), before);
            assert_eq!(drain_control_state(), []);

            let (result, _) = drain_with(Default::default()).await;

            assert_eq!(result, Ok(()));
            assert_eq!(
                applied_kinds_and_sequences(),
                [(AppliedRequest::TorqueFilter, before + 1)]
            );
            assert_eq!(tmc_state().host_config.filters_touched.load(Relaxed), 0);
        });
    }

    #[fixture_test]
    fn filter_update_inside_its_own_apply_window_is_kept_and_applied_next_drain() {
        use core::sync::atomic::Ordering::{Relaxed, Release};
        use foci_tmc4671::registers::CONFIG_BIQUAD_V_A_1;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .host_config
                .velocity_filter_hz
                .store(Some(100), Relaxed);
            set_filter_bits(0b0001);

            let raced = std::rc::Rc::new(core::cell::Cell::new(false));
            let flag = raced.clone();
            let spi = crate::tmc_control::test_spi::RuntimeMockSpi::default()
                .race_pending_config_on_write(CONFIG_BIQUAD_V_A_1.data.addr(), move || {
                    if !flag.replace(true) {
                        tmc_state()
                            .host_config
                            .velocity_filter_hz
                            .store(Some(200), Relaxed);
                        tmc_state()
                            .host_config
                            .filters_touched
                            .fetch_or(0b0001, Release);
                        tmc_state()
                            .host_config
                            .config_apply_pending
                            .fetch_or(crate::state::tmc::PENDING_FILTERS, Release);
                    }
                });

            let (result, _) = drain_with(spi).await;

            assert_eq!(result, Ok(()));
            assert!(raced.get(), "the race must have fired");
            assert_eq!(
                tmc_state().host_config.velocity_filter_hz.load(Relaxed),
                Some(200)
            );
            assert_eq!(
                applied_kinds_and_sequences(),
                [(AppliedRequest::VelocityFilter, before + 1)]
            );
            assert_eq!(
                tmc_state().host_config.filters_touched.load(Relaxed),
                0b0001
            );
            assert_ne!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_FILTERS,
                0
            );

            let (result, spi) = drain_with(Default::default()).await;

            assert_eq!(result, Ok(()));
            assert_eq!(
                applied_kinds_and_sequences(),
                [(AppliedRequest::VelocityFilter, before + 2)]
            );
            assert_eq!(tmc_state().host_config.filters_touched.load(Relaxed), 0);
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed)
                    & crate::state::tmc::PENDING_FILTERS,
                0
            );
            let newer = crate::biquad::butterworth_lowpass(
                200,
                4095,
                crate::tmc_control::filters::cutoff_ceiling_hz(BiquadFilterTarget::Velocity),
            )
            .expect("200 Hz is a valid velocity cutoff");
            let velocity_a_1 = spi
                .writes
                .iter()
                .position(|&(addr, value)| {
                    addr == CONFIG_BIQUAD_V_A_1.addr.addr()
                        && value == u32::from(CONFIG_BIQUAD_V_A_1.sub_addr)
                })
                .expect("the second drain writes the velocity filter");
            assert_eq!(spi.writes[velocity_a_1 + 1].1, newer.a_1 as u32);
            assert_eq!(
                tmc_state().host_config.velocity_filter_hz.load(Relaxed),
                Some(200)
            );
        });
    }

    #[fixture_test]
    fn drain_failure_records_nothing_for_the_failed_item() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::PIDOUT_UQ_UD_LIMITS;

        pollster::block_on(async {
            drain_control_state();
            let before = control_state_sequence();
            tmc_state()
                .host_config
                .voltage_limit_cfg
                .store(8_000, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_VOLTAGE_LIMIT, Relaxed);

            let (result, _) = drain_with(
                crate::tmc_control::test_spi::RuntimeMockSpi::default()
                    .fail_writes_to(PIDOUT_UQ_UD_LIMITS.addr()),
            )
            .await;

            assert_eq!(result, Err(PendingConfigItem::VoltageLimit));
            assert_eq!(control_state_sequence(), before);
            assert!(!tmc_state().control_state.is_dirty());

            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }

    #[fixture_test]
    fn drain_pending_config_clears_the_encoder_dir_bit_when_no_direction_is_recorded() {
        use core::sync::atomic::Ordering::Relaxed;
        use foci_tmc4671::registers::ABN_DECODER_MODE;

        pollster::block_on(async {
            tmc_state()
                .host_config
                .encoder_invert_cfg
                .store(None, Relaxed);
            tmc_state()
                .host_config
                .config_apply_pending
                .store(crate::state::tmc::PENDING_ENCODER_DIR, Relaxed);
            let mut tmc = Tmc4671Spi::new(MockRawSpi::default());
            let mut stored_inner_gains = None;

            let result = drain_pending_config(
                &mut tmc,
                tmc_state(),
                crate::config::TmcConfig::default_for_test(),
                PendingConfigSink {
                    stored_inner_gains: &mut stored_inner_gains,
                },
            )
            .await;

            assert_eq!(result, Ok(()));
            assert_eq!(
                tmc_state().host_config.config_apply_pending.load(Relaxed),
                0,
                "nothing to write is itself a drained item; leaving the bit set \
                 strands it and misreports the drain as incomplete"
            );
            let spi = tmc.into_inner();
            assert!(
                !spi.writes
                    .iter()
                    .any(|frame| frame[0] & 0x7F == ABN_DECODER_MODE.addr()),
                "with no recorded direction there is nothing to write"
            );

            tmc_state()
                .host_config
                .config_apply_pending
                .store(0, Relaxed);
        });
    }
}

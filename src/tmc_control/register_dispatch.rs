//! Board-agnostic handler for TMC requests that need no main-loop state.
//!
//! Boards select the TMC device and call [`handle_tmc_request`] with their reply sender, their
//! delay and a channel policy. Requests the main loop owns (enable, commissioning, self test and
//! the active diagnostics) only log here.

use ::ankyra::SendReply;
use embedded_hal::spi::SpiDevice as BlockingSpiDevice;
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::spi::SpiDevice as AsyncSpiDevice;
use foci_tmc4671::spi::Tmc4671Spi;

use crate::ankyra::replies;
use crate::config::TmcConfig;
use crate::diagnostic::{FaultClass, operation};
use crate::state::tmc::tmc_channel;
use crate::tmc::{TmcRequest, TmcRequestKind};
use crate::tmc_control::dispatch::{
    RegisterRequestError, SharedTmcDispatch, apply_shared_tmc_request,
};

/// Reply payloads the TMC request handler sends.
pub trait TmcDispatchSender:
    SendReply<replies::FociDiagnostic>
    + SendReply<replies::FociDumpValue>
    + SendReply<replies::FociDumpDone>
    + SendReply<replies::TmcRegisterValue>
{
}

impl<S> TmcDispatchSender for S where
    S: SendReply<replies::FociDiagnostic>
        + SendReply<replies::FociDumpValue>
        + SendReply<replies::FociDumpDone>
        + SendReply<replies::TmcRegisterValue>
{
}

/// Which TMC channels a board accepts before the request reaches shared dispatch.
pub trait TmcChannelPolicy {
    /// Return whether `channel` addresses a TMC this board drives.
    fn accepts_channel(&self, channel: u8) -> bool;
}

/// Single-channel boards: only channel 0 is accepted, whatever the firmware state tables hold.
pub struct SingleTmcChannel;

impl TmcChannelPolicy for SingleTmcChannel {
    fn accepts_channel(&self, channel: u8) -> bool {
        channel == 0
    }
}

/// Multi-channel boards: any channel the firmware state tables know is accepted.
pub struct AnyTmcChannel;

impl TmcChannelPolicy for AnyTmcChannel {
    fn accepts_channel(&self, _channel: u8) -> bool {
        true
    }
}

/// Board-owned collaborators of [`handle_tmc_request`].
pub struct TmcDispatchEnv<'a, S, D, P> {
    /// Board TMC configuration (current scale and PWM count).
    pub config: &'a TmcConfig,
    /// Reply sender for diagnostics, register reads and dump values.
    pub sender: &'a mut S,
    /// Cooperative delay used to let the USB task drain between dump replies.
    pub delay: &'a mut D,
    /// Channel acceptance policy.
    pub policy: &'a P,
}

fn report_invalid_channel<S: SendReply<replies::FociDiagnostic>>(sender: &mut S, channel: u8) {
    ::ankyra::klipper_reply_from!(
        sender,
        replies::FociDiagnostic,
        fault: u8 = FaultClass::InvalidChannel as u8,
        operation: u8 = operation::TMC_CONTROL,
        oid: u8 = 255,
        channel: u8 = channel,
        data0: u32 = 0,
        data1: u32 = 0,
    );
}

fn send_dump_value<S: SendReply<replies::FociDumpValue>>(
    sender: &mut S,
    oid: u8,
    addr: u8,
    value: u32,
) {
    ::ankyra::klipper_reply_from!(
        sender,
        replies::FociDumpValue,
        oid: u8 = oid,
        addr: u8 = addr,
        value: u32 = value,
    );
}

/// Handle a TMC request that does not require main-loop state (`motor_enabled`, `enable_pin`).
///
/// `SetEnable`, `Init` and `TestSpin` are handled inline by the board's `tmc_control` main loop.
/// Returns `Ok(())` on success or the reason the caller should enter shutdown.
pub async fn handle_tmc_request<S, Spi, D, P>(
    req: TmcRequest,
    tmc: &mut Tmc4671Spi<Spi>,
    env: &mut TmcDispatchEnv<'_, S, D, P>,
) -> Result<(), RegisterRequestError>
where
    S: TmcDispatchSender,
    Spi: AsyncSpiDevice<u8> + BlockingSpiDevice<u8>,
    D: DelayNs,
    P: TmcChannelPolicy,
{
    let channel = req.channel;
    let Some(tmc_state) = tmc_channel(channel).filter(|_| env.policy.accepts_channel(channel))
    else {
        defmt::error!("Invalid TMC channel {}", channel);
        report_invalid_channel(env.sender, channel);
        return Err(RegisterRequestError::Other);
    };

    let kind = req.kind;
    match apply_shared_tmc_request(
        &kind,
        tmc,
        tmc_state,
        env.config.current_scale_ma_per_lsb,
        env.config.pwm_maxcnt,
    )
    .await?
    {
        SharedTmcDispatch::Handled => return Ok(()),
        SharedTmcDispatch::Unhandled => {}
    }

    match kind {
        #[cfg(feature = "dev")]
        TmcRequestKind::Write { addr, value } => {
            let result = match foci_tmc4671::registers::AnyRegister::from_addr(addr) {
                foci_tmc4671::registers::AnyRegister::Limit(_) => {
                    let Ok(limit) = foci_tmc4671::current_limit::PidTorqueFluxLimit::new(value)
                    else {
                        defmt::error!("TMC4671 limit write rejected: value={:#x}", value);
                        return Ok(());
                    };
                    tmc.write_torque_flux_limit(limit).await
                }
                foci_tmc4671::registers::AnyRegister::Status(_) => {
                    defmt::error!(
                        "TMC4671 STATUS_FLAGS write rejected: clears go through the interlock"
                    );
                    return Ok(());
                }
                foci_tmc4671::registers::AnyRegister::Generic(reg) => {
                    tmc.write_register(reg, value).await
                }
            };
            if result.is_err() {
                defmt::error!("TMC4671 SPI write failed: addr={:#04x}", addr);
            }
        }
        #[cfg(feature = "dev")]
        TmcRequestKind::Read { oid, addr } => {
            let reg = foci_tmc4671::registers::AnyRegister::from_addr(addr);
            match tmc.read_register(reg).await {
                Ok(value) => {
                    ::ankyra::klipper_reply_from!(
                        &mut *env.sender,
                        replies::TmcRegisterValue,
                        oid: u8 = oid,
                        addr: u8 = addr,
                        value: u32 = value,
                    );
                }
                Err(_) => {
                    defmt::error!("TMC4671 SPI read failed: addr={:#04x}", addr);
                }
            }
        }
        #[cfg(feature = "diagnostics")]
        TmcRequestKind::CurrentStepTest { .. } => {
            defmt::warn!("handle_tmc_request: CurrentStepTest handled by main loop");
        }
        #[cfg(feature = "diagnostics")]
        TmcRequestKind::CurrentVectorStepTest { .. } => {
            defmt::warn!("handle_tmc_request: CurrentVectorStepTest handled by main loop");
        }
        #[cfg(feature = "diagnostics")]
        TmcRequestKind::CurrentTorqueSampleTest { .. } => {
            defmt::warn!("handle_tmc_request: CurrentTorqueSampleTest handled by main loop");
        }
        #[cfg(feature = "diagnostics")]
        TmcRequestKind::PositionTorqueOffsetSampleTest { .. } => {
            defmt::warn!("handle_tmc_request: PositionTorqueOffsetSampleTest handled by main loop");
        }
        #[cfg(feature = "diagnostics")]
        TmcRequestKind::VoltageStepTest { .. } => {
            defmt::warn!("handle_tmc_request: VoltageStepTest handled by main loop");
        }
        TmcRequestKind::SelfTest { .. } => {
            defmt::warn!("handle_tmc_request: SelfTest handled by main loop");
        }
        TmcRequestKind::DumpRegisters { oid } => {
            for &addr in crate::dump::DUMP_REGISTERS {
                env.delay.delay_ms(1).await;

                let reg = foci_tmc4671::registers::AnyRegister::from_addr(addr);
                let value = if let Ok(v) = tmc.read_register_blocking(reg) {
                    v
                } else {
                    defmt::error!("TMC4671 SPI read failed: addr={:#04x}", addr);
                    0
                };
                send_dump_value(env.sender, oid, addr, value);
            }
            for &(synthetic_addr, sub_reg) in crate::dump::DUMP_SUB_REGISTERS {
                env.delay.delay_ms(1).await;

                let value = if let Ok(v) = tmc.read_sub_register_blocking(sub_reg) {
                    v
                } else {
                    defmt::error!(
                        "TMC4671 sub-register read failed: addr={:#04x}",
                        synthetic_addr
                    );
                    0
                };
                send_dump_value(env.sender, oid, synthetic_addr, value);
            }
            let clamp_values = crate::dump::clamp_dump_values(
                tmc_state.feedforward.velocity_clamp_latched(),
                tmc_state.feedforward.velocity_clamp_count(),
            );
            for &(addr, value) in &clamp_values {
                env.delay.delay_ms(1).await;

                send_dump_value(env.sender, oid, addr, value);
            }
            env.delay.delay_ms(1).await;
            ::ankyra::klipper_reply_from!(
                &mut *env.sender,
                replies::FociDumpDone,
                oid: u8 = oid,
            );
        }
        TmcRequestKind::SetPidGains { .. } => {
            defmt::warn!("handle_tmc_request: SetPidGains handled by main loop");
        }
        TmcRequestKind::SetEnable(_) => {
            defmt::warn!("handle_tmc_request: SetEnable handled by main loop");
        }
        TmcRequestKind::Calibrate { .. } => {
            defmt::warn!("handle_tmc_request: Calibrate handled by main loop");
        }
        TmcRequestKind::SetPositionGains { .. } => {
            defmt::warn!("handle_tmc_request: SetPositionGains handled by main loop");
        }
        TmcRequestKind::Commission { .. } => {
            defmt::warn!("handle_tmc_request: Commission handled by main loop");
        }
        #[cfg(feature = "dev")]
        TmcRequestKind::Init => {
            defmt::warn!("handle_tmc_request: Init handled by main loop");
        }
        #[cfg(feature = "dev")]
        TmcRequestKind::TestSpin { .. } => {
            defmt::warn!("handle_tmc_request: TestSpin handled by main loop");
        }
        _ => {
            defmt::error!("handle_tmc_request: unhandled request kind after shared dispatch");
            unreachable!("shared TMC dispatch coverage mismatch");
        }
    }
    Ok(())
}

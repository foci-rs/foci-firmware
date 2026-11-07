use ::ankyra::SendReply;
use embedded_hal_async::delay::DelayNs;
use foci_tmc4671::spi::Tmc4671Spi;

use super::dispatch::RegisterRequestError;
use super::register_dispatch::{
    AnyTmcChannel, SingleTmcChannel, TmcChannelPolicy, TmcDispatchEnv, handle_tmc_request,
};
use super::test_spi::{RuntimeMockSpi, TEST_CONFIG};
use crate::ankyra::replies::{FociDiagnostic, FociDumpDone, FociDumpValue, TmcRegisterValue};
use crate::diagnostic::{FaultClass, operation};
use crate::dump::{DUMP_REGISTERS, DUMP_SUB_REGISTERS};
use crate::tmc::{TmcRequest, TmcRequestKind};

#[derive(Debug, PartialEq, Eq)]
enum Sent {
    Diagnostic {
        fault: u8,
        operation: u8,
        oid: u8,
        channel: u8,
    },
    DumpValue {
        oid: u8,
    },
    DumpDone {
        oid: u8,
    },
}

#[derive(Default)]
struct RecordingSender {
    sent: std::vec::Vec<Sent>,
}

impl SendReply<FociDiagnostic> for RecordingSender {
    fn send(&mut self, payload: FociDiagnostic) {
        self.sent.push(Sent::Diagnostic {
            fault: payload.fault,
            operation: payload.operation,
            oid: payload.oid,
            channel: payload.channel,
        });
    }
}

impl SendReply<FociDumpValue> for RecordingSender {
    fn send(&mut self, payload: FociDumpValue) {
        self.sent.push(Sent::DumpValue { oid: payload.oid });
    }
}

impl SendReply<FociDumpDone> for RecordingSender {
    fn send(&mut self, payload: FociDumpDone) {
        self.sent.push(Sent::DumpDone { oid: payload.oid });
    }
}

impl SendReply<TmcRegisterValue> for RecordingSender {
    fn send(&mut self, _payload: TmcRegisterValue) {}
}

#[derive(Default)]
struct RecordingDelay {
    millis: std::vec::Vec<u32>,
}

impl DelayNs for RecordingDelay {
    async fn delay_ns(&mut self, _ns: u32) {}

    async fn delay_ms(&mut self, ms: u32) {
        self.millis.push(ms);
    }
}

struct Outcome {
    result: Result<(), RegisterRequestError>,
    sent: std::vec::Vec<Sent>,
    delays: std::vec::Vec<u32>,
    spi_touched: bool,
}

fn run<P: TmcChannelPolicy>(channel: u8, kind: TmcRequestKind, policy: &P) -> Outcome {
    let mut tmc = Tmc4671Spi::new(RuntimeMockSpi::default());
    let mut sender = RecordingSender::default();
    let mut delay = RecordingDelay::default();
    let result = {
        let mut env = TmcDispatchEnv {
            config: &TEST_CONFIG,
            sender: &mut sender,
            delay: &mut delay,
            policy,
        };
        pollster::block_on(handle_tmc_request(
            TmcRequest::new(channel, kind),
            &mut tmc,
            &mut env,
        ))
    };
    let bus = tmc.into_inner();
    Outcome {
        result,
        sent: sender.sent,
        delays: delay.millis,
        spi_touched: !bus.read_requests.is_empty() || !bus.write_attempts.is_empty(),
    }
}

fn invalid_channel_diagnostic(channel: u8) -> Sent {
    Sent::Diagnostic {
        fault: FaultClass::InvalidChannel as u8,
        operation: operation::TMC_CONTROL,
        oid: 255,
        channel,
    }
}

fn dump(oid: u8) -> TmcRequestKind {
    TmcRequestKind::DumpRegisters { oid }
}

#[test]
fn dump_sends_every_value_then_done_and_yields_before_each_reply() {
    let outcome = run(0, dump(7), &SingleTmcChannel);

    let values = DUMP_REGISTERS.len() + DUMP_SUB_REGISTERS.len() + 2;
    assert_eq!(outcome.result, Ok(()));
    assert_eq!(outcome.sent.len(), values + 1);
    assert!(
        outcome.sent[..values]
            .iter()
            .all(|sent| *sent == Sent::DumpValue { oid: 7 })
    );
    assert_eq!(outcome.sent[values], Sent::DumpDone { oid: 7 });
    assert_eq!(outcome.delays, std::vec![1; values + 1]);
}

#[test]
fn single_channel_policy_rejects_channel_one_before_touching_the_bus() {
    let outcome = run(1, dump(7), &SingleTmcChannel);

    assert_eq!(outcome.result, Err(RegisterRequestError::Other));
    assert_eq!(outcome.sent, [invalid_channel_diagnostic(1)]);
    assert!(outcome.delays.is_empty());
    assert!(!outcome.spi_touched);
}

#[test]
fn any_channel_policy_accepts_channel_one_that_the_state_tables_hold() {
    let outcome = run(1, dump(7), &AnyTmcChannel);

    assert_eq!(outcome.result, Ok(()));
    assert_eq!(outcome.sent.last(), Some(&Sent::DumpDone { oid: 7 }));
}

#[test]
fn both_policies_reject_a_channel_the_state_tables_do_not_hold() {
    let single = run(2, dump(7), &SingleTmcChannel);
    let any = run(2, dump(7), &AnyTmcChannel);

    for outcome in [single, any] {
        assert_eq!(outcome.result, Err(RegisterRequestError::Other));
        assert_eq!(outcome.sent, [invalid_channel_diagnostic(2)]);
        assert!(!outcome.spi_touched);
    }
}

#[test]
fn a_request_the_main_loop_owns_is_not_handled_here() {
    let outcome = run(0, TmcRequestKind::SelfTest { oid: 3 }, &SingleTmcChannel);

    assert_eq!(outcome.result, Ok(()));
    assert!(outcome.sent.is_empty());
}

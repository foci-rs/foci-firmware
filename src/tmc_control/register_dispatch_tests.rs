use core::cell::RefCell;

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
use crate::dump::{DUMP_REGISTERS, DUMP_SUB_REGISTERS, clamp_dump_values};
use crate::state::tmc::tmc_channel;
use crate::tmc::{TmcRequest, TmcRequestKind};

#[derive(Debug, PartialEq, Eq)]
enum Event {
    Delay(u32),
    Diagnostic {
        fault: u8,
        operation: u8,
        oid: u8,
        channel: u8,
    },
    DumpValue {
        oid: u8,
        addr: u8,
        value: u32,
    },
    DumpDone {
        oid: u8,
    },
}

type EventLog = RefCell<std::vec::Vec<Event>>;

struct RecordingSender<'a> {
    log: &'a EventLog,
}

impl SendReply<FociDiagnostic> for RecordingSender<'_> {
    fn send(&mut self, payload: FociDiagnostic) {
        self.log.borrow_mut().push(Event::Diagnostic {
            fault: payload.fault,
            operation: payload.operation,
            oid: payload.oid,
            channel: payload.channel,
        });
    }
}

impl SendReply<FociDumpValue> for RecordingSender<'_> {
    fn send(&mut self, payload: FociDumpValue) {
        self.log.borrow_mut().push(Event::DumpValue {
            oid: payload.oid,
            addr: payload.addr,
            value: payload.value,
        });
    }
}

impl SendReply<FociDumpDone> for RecordingSender<'_> {
    fn send(&mut self, payload: FociDumpDone) {
        self.log
            .borrow_mut()
            .push(Event::DumpDone { oid: payload.oid });
    }
}

impl SendReply<TmcRegisterValue> for RecordingSender<'_> {
    fn send(&mut self, _payload: TmcRegisterValue) {}
}

struct RecordingDelay<'a> {
    log: &'a EventLog,
}

impl DelayNs for RecordingDelay<'_> {
    async fn delay_ns(&mut self, _ns: u32) {}

    async fn delay_ms(&mut self, ms: u32) {
        self.log.borrow_mut().push(Event::Delay(ms));
    }
}

struct Outcome {
    result: Result<(), RegisterRequestError>,
    events: std::vec::Vec<Event>,
    spi_touched: bool,
}

fn run<P: TmcChannelPolicy>(
    channel: u8,
    kind: TmcRequestKind,
    spi: RuntimeMockSpi,
    policy: &P,
) -> Outcome {
    let log = EventLog::default();
    let mut tmc = Tmc4671Spi::new(spi);
    let mut sender = RecordingSender { log: &log };
    let mut delay = RecordingDelay { log: &log };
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
        events: log.into_inner(),
        spi_touched: !bus.read_requests.is_empty() || !bus.write_attempts.is_empty(),
    }
}

fn invalid_channel_diagnostic(channel: u8) -> Event {
    Event::Diagnostic {
        fault: FaultClass::InvalidChannel as u8,
        operation: operation::TMC_CONTROL,
        oid: 255,
        channel,
    }
}

fn dump(oid: u8) -> TmcRequestKind {
    TmcRequestKind::DumpRegisters { oid }
}

fn distinct_reads() -> RuntimeMockSpi {
    let mut spi = RuntimeMockSpi::default();
    for index in 0..(DUMP_REGISTERS.len() + DUMP_SUB_REGISTERS.len()) as u32 {
        spi = spi.with_read(1000 + index);
    }
    spi
}

#[test]
fn dump_interleaves_a_yield_before_every_reply_and_sends_the_values_read() {
    let oid = 7;
    let outcome = run(0, dump(oid), distinct_reads(), &SingleTmcChannel);

    let state = tmc_channel(0).expect("channel 0 state exists");
    let clamp = clamp_dump_values(
        state.feedforward.velocity_clamp_latched(),
        state.feedforward.velocity_clamp_count(),
    );
    let mut expected = std::vec::Vec::new();
    for (index, &addr) in DUMP_REGISTERS.iter().enumerate() {
        expected.push(Event::Delay(1));
        expected.push(Event::DumpValue {
            oid,
            addr,
            value: 1000 + index as u32,
        });
    }
    for (index, &(addr, _)) in DUMP_SUB_REGISTERS.iter().enumerate() {
        expected.push(Event::Delay(1));
        expected.push(Event::DumpValue {
            oid,
            addr,
            value: 1000 + (DUMP_REGISTERS.len() + index) as u32,
        });
    }
    for &(addr, value) in &clamp {
        expected.push(Event::Delay(1));
        expected.push(Event::DumpValue { oid, addr, value });
    }
    expected.push(Event::Delay(1));
    expected.push(Event::DumpDone { oid });

    assert_eq!(outcome.result, Ok(()));
    assert_eq!(outcome.events, expected);
}

#[test]
fn single_channel_policy_rejects_channel_one_before_touching_the_bus() {
    let outcome = run(1, dump(7), RuntimeMockSpi::default(), &SingleTmcChannel);

    assert_eq!(outcome.result, Err(RegisterRequestError::Other));
    assert_eq!(outcome.events, [invalid_channel_diagnostic(1)]);
    assert!(!outcome.spi_touched);
}

#[test]
fn any_channel_policy_accepts_channel_one_that_the_state_tables_hold() {
    let outcome = run(1, dump(7), RuntimeMockSpi::default(), &AnyTmcChannel);

    assert_eq!(outcome.result, Ok(()));
    assert_eq!(outcome.events.last(), Some(&Event::DumpDone { oid: 7 }));
}

#[test]
fn both_policies_reject_a_channel_the_state_tables_do_not_hold() {
    let single = run(2, dump(7), RuntimeMockSpi::default(), &SingleTmcChannel);
    let any = run(2, dump(7), RuntimeMockSpi::default(), &AnyTmcChannel);

    for outcome in [single, any] {
        assert_eq!(outcome.result, Err(RegisterRequestError::Other));
        assert_eq!(outcome.events, [invalid_channel_diagnostic(2)]);
        assert!(!outcome.spi_touched);
    }
}

#[test]
fn a_request_the_main_loop_owns_is_not_handled_here() {
    let outcome = run(
        0,
        TmcRequestKind::SelfTest { oid: 3 },
        RuntimeMockSpi::default(),
        &SingleTmcChannel,
    );

    assert_eq!(outcome.result, Ok(()));
    assert!(outcome.events.is_empty());
}

//! Shared Ankyra USB transport adapter.

use core::marker::PhantomData;

use ankyra::{ScratchOutput, TransportOutput};

/// Board-local USB transmit sink used by [`AnkyraUsbTransport`].
pub trait UsbTx {
    fn write(data: &[u8]);
}

/// Board-local wake signal used by [`AnkyraUsbTransport`].
pub trait UsbWake {
    fn wake();
}

/// Board hook that keeps `Transport::receive` from running while a frame is composed and pushed.
///
/// A frame carries the sequence number current when it is composed. If `receive` advances the
/// sequence and pushes its acknowledgement before an earlier-composed frame reaches the TX ring,
/// that frame goes out with a stale sequence number and the host discards it whole as invalid
/// bytes. Implementations must block the execution context that runs `receive` for the duration
/// of `f`; contexts above it may still run, since they never advance the sequence.
pub trait ReceiveExclusion {
    /// Run `f` with `Transport::receive` held off.
    fn exclude_receive<R>(f: impl FnOnce() -> R) -> R;
}

/// Zero-sized marker for the hook types; a function pointer keeps the transport `Send + Sync`.
type HookMarker<Tx, Wake, Exclusion> = PhantomData<fn() -> (Tx, Wake, Exclusion)>;

/// An Ankyra [`TransportOutput`] backed by board-provided USB TX, wake and receive-exclusion
/// hooks.
pub struct AnkyraUsbTransport<Tx, Wake, Exclusion> {
    _marker: HookMarker<Tx, Wake, Exclusion>,
}

impl<Tx, Wake, Exclusion> AnkyraUsbTransport<Tx, Wake, Exclusion> {
    /// Create a transport adapter.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            _marker: PhantomData,
        }
    }
}

impl<Tx, Wake, Exclusion> Default for AnkyraUsbTransport<Tx, Wake, Exclusion> {
    fn default() -> Self {
        Self::new()
    }
}

impl<Tx, Wake, Exclusion> TransportOutput for AnkyraUsbTransport<Tx, Wake, Exclusion>
where
    Tx: UsbTx,
    Wake: UsbWake,
    Exclusion: ReceiveExclusion,
{
    type Output = ScratchOutput;

    fn output(&self, f: impl FnOnce(&mut Self::Output)) {
        Exclusion::exclude_receive(|| {
            let mut scratch = ScratchOutput::new();
            f(&mut scratch);
            Tx::write(scratch.result());
        });
        Wake::wake();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use ankyra::OutputBuffer;
    use std::sync::{Mutex, MutexGuard, OnceLock};
    use std::vec::Vec;

    static TEST_LOCK: Mutex<()> = Mutex::new(());
    static WRITES: OnceLock<Mutex<Vec<Vec<u8>>>> = OnceLock::new();
    static WAKES: OnceLock<Mutex<u32>> = OnceLock::new();

    struct RecordingTx;

    impl UsbTx for RecordingTx {
        fn write(data: &[u8]) {
            writes()
                .lock()
                .expect("writes mutex is available")
                .push(data.to_vec());
        }
    }

    struct RecordingWake;

    std::thread_local! {
        static RECEIVE_HELD: core::cell::Cell<bool> = const { core::cell::Cell::new(false) };
        static DEFERRED_RECEIVE: core::cell::Cell<Option<fn()>> = const { core::cell::Cell::new(None) };
    }

    /// Models interrupt masking: a receive that arrives while the exclusion is held runs on
    /// release instead of preempting.
    struct ModelExclusion;

    impl ReceiveExclusion for ModelExclusion {
        fn exclude_receive<R>(f: impl FnOnce() -> R) -> R {
            RECEIVE_HELD.with(|held| held.set(true));
            let result = f();
            RECEIVE_HELD.with(|held| held.set(false));
            if let Some(receive) = DEFERRED_RECEIVE.with(core::cell::Cell::take) {
                receive();
            }
            result
        }
    }

    type ModelTransport = AnkyraUsbTransport<RecordingTx, RecordingWake, ModelExclusion>;

    const ACK: u8 = 0xA5;

    fn receive_pushes_ack() {
        ModelTransport::new().output(|output| output.output(&[ACK]));
    }

    /// Stand-in for `usb_task` preempting the current context to run `receive`.
    fn receive_preempts() {
        if RECEIVE_HELD.with(core::cell::Cell::get) {
            DEFERRED_RECEIVE.with(|deferred| deferred.set(Some(receive_pushes_ack)));
        } else {
            receive_pushes_ack();
        }
    }

    impl UsbWake for RecordingWake {
        fn wake() {
            let mut wakes = wakes().lock().expect("wakes mutex is available");
            *wakes += 1;
        }
    }

    fn writes() -> &'static Mutex<Vec<Vec<u8>>> {
        WRITES.get_or_init(|| Mutex::new(Vec::new()))
    }

    fn wakes() -> &'static Mutex<u32> {
        WAKES.get_or_init(|| Mutex::new(0))
    }

    fn reset() {
        writes().lock().expect("writes mutex is available").clear();
        *wakes().lock().expect("wakes mutex is available") = 0;
    }

    fn capture_writes() -> MutexGuard<'static, Vec<Vec<u8>>> {
        writes().lock().expect("writes mutex is available")
    }

    #[test]
    fn receive_arriving_mid_compose_pushes_its_ack_after_the_frame() {
        let _guard = TEST_LOCK.lock().expect("transport test lock is available");
        reset();

        ModelTransport::new().output(|output| {
            output.output(&[0x10]);
            receive_preempts();
            output.output(&[0x20]);
        });

        let writes = capture_writes();
        assert_eq!(writes.as_slice(), &[std::vec![0x10, 0x20], std::vec![ACK]]);
    }

    #[test]
    fn transport_writes_encoded_bytes_and_wakes_usb_task() {
        let _guard = TEST_LOCK.lock().expect("transport test lock is available");
        reset();

        let transport = ModelTransport::new();
        transport.output(|output| output.output(&[0x10, 0x20, 0x30]));

        let wake_count = *wakes().lock().expect("wakes mutex is available");
        assert_eq!(wake_count, 1);
        let writes = capture_writes();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].as_slice(), &[0x10, 0x20, 0x30]);
    }

    #[test]
    fn default_transport_has_same_behavior() {
        let _guard = TEST_LOCK.lock().expect("transport test lock is available");
        reset();

        let transport = ModelTransport::default();
        transport.output(|output| output.output(&[0xAB]));

        let wake_count = *wakes().lock().expect("wakes mutex is available");
        assert_eq!(wake_count, 1);
        let writes = capture_writes();
        assert_eq!(writes.len(), 1);
        assert_eq!(writes[0].as_slice(), &[0xAB]);
    }
}

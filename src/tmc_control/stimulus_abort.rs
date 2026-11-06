//! Stop-before-restore step shared by the shutdown and cancel safe-state paths.

use crate::commissioning::backend::CommissioningBackend;

/// Halt the step-queue stimulus and clear the feedforward opt-in.
///
/// Must be the first effect at every call site, so no queued segment keeps pulsing a channel
/// whose driver is about to be cut.
pub(crate) fn abort_stimulus<B: CommissioningBackend>(backend: &mut B) {
    backend.stimulus_stop();
    backend.set_stimulus_feedforward(false);
}

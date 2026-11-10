//! Production pending-config drain for the shared commissioning backend.
//!
//! The drain applies recorded configuration through the request writers, which belong to this
//! module tree, so the `CommissionPendingConfig` impl lives here instead of beside the backend.

use embedded_hal_async::spi::SpiDevice;

use crate::commissioning::backend::{
    CommissionBackendHooks, CommissionPendingConfig, SharedCommissioningBackend,
};
use crate::commissioning::pending_config::{PendingConfigItem, PendingConfigSink};

impl<Spi, Pin, Hooks> CommissionPendingConfig for SharedCommissioningBackend<'_, Spi, Pin, Hooks>
where
    Spi: SpiDevice<u8>,
    Hooks: CommissionBackendHooks,
{
    async fn drain_pending_config(
        &mut self,
        sink: PendingConfigSink<'_>,
    ) -> Result<(), PendingConfigItem> {
        crate::tmc_control::pending_config::drain_pending_config(
            self.tmc,
            self.tmc_state,
            *Hooks::commission_tmc_config(),
            sink,
        )
        .await
    }
}

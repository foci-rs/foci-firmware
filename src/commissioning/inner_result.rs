//! Per-phase evidence groups held by [`InnerResult`](crate::commissioning::types::InnerResult).

use crate::commissioning::types::AdcResidualEvidence;

/// Encoder-alignment evidence with the ADC residual blocks sampled around it.
#[derive(Debug, Clone, defmt::Format)]
pub struct EncoderAlignmentEvidence {
    /// Folded residual of the aligned encoder count modulo one electrical revolution.
    pub electrical_residual_counts: u16,
    pub stability_counts: u16,
    pub movement_counts: u16,
    pub min_movement_counts: u16,
    pub counts_per_electrical_rev: u16,
    pub adc_residual_chop0: AdcResidualEvidence,
    pub adc_residual_chop7: AdcResidualEvidence,
}

impl EncoderAlignmentEvidence {
    /// Evidence for a run that never reached encoder alignment.
    pub const EMPTY: Self = Self {
        electrical_residual_counts: 0,
        stability_counts: 0,
        movement_counts: 0,
        min_movement_counts: 0,
        counts_per_electrical_rev: 0,
        adc_residual_chop0: AdcResidualEvidence::EMPTY,
        adc_residual_chop7: AdcResidualEvidence::EMPTY,
    };
}

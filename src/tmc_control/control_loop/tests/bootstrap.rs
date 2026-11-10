use foci_tmc4671::registers::{ADC_VM_LIMITS, STATUS_MASK};

use super::*;
use crate::shutdown::ShutdownReason;

for_each_n!(run_with_no_events_bootstraps_every_channel_once, {
    let _guard = lock_and_reset();
    let mut board = MockBoard::<N>::new();
    board.script_wait(None);
    let mut drivers = new_drivers();
    let mut control = control_loop(board, &mut drivers);

    poll_until_blocked(&mut control);

    let board = &control.board;
    let expected_adc: std::vec::Vec<_> = (0..N as u8).map(|ch| (ch, u32::MAX)).collect();
    let expected_mask: std::vec::Vec<_> = (0..N as u8).map(|ch| (ch, 1 << 26)).collect();
    assert_eq!(board.spi_writes_to(ADC_VM_LIMITS.addr()), expected_adc);
    assert_eq!(board.spi_writes_to(STATUS_MASK.addr()), expected_mask);
    let bootstrap_channels = board
        .events()
        .iter()
        .take_while(|event| matches!(event, BoardEvent::Channel(_)))
        .count();
    assert_eq!(bootstrap_channels, N);
    for ch in 0..N as u8 {
        let writes = board.spi_writes_on(ch);
        assert_eq!(writes[..bootstrap_writes().len()], bootstrap_writes());
    }
});

for_each_n!(
    run_with_a_missing_device_enters_the_invalid_channel_shutdown,
    {
        let _guard = lock_and_reset();
        let missing = N - 1;
        let mut board = MockBoard::<N>::new();
        board.remove_device(missing);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        let board = &control.board;
        let expected_adc: std::vec::Vec<_> = (0..missing as u8).map(|ch| (ch, u32::MAX)).collect();
        assert_eq!(board.spi_writes_to(ADC_VM_LIMITS.addr()), expected_adc);
        assert!(
            board
                .events()
                .contains(&BoardEvent::EnterShutdown(ShutdownKind::InvalidChannel(
                    missing as u8
                )))
        );
    }
);

for_each_n!(
    run_with_a_failed_bootstrap_enters_the_stage_shutdown_and_bootstraps_the_next_channel,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.fail_adc_vm_limits_write(0);
        let mut drivers = new_drivers();
        let mut control = control_loop(board, &mut drivers);

        poll_until_blocked(&mut control);

        let board = &control.board;
        assert!(
            board
                .events()
                .contains(&BoardEvent::EnterShutdown(ShutdownKind::Reason(
                    ShutdownReason::TmcBootstrapCh0AdcVmLimitsWriteFailed
                )))
        );
        let expected_mask: std::vec::Vec<_> = (1..N as u8).map(|ch| (ch, 1 << 26)).collect();
        assert_eq!(board.spi_writes_to(STATUS_MASK.addr()), expected_mask);
    }
);

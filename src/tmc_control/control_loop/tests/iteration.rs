use super::*;

for_each_n!(
    service_trace_runs_first_each_iteration_even_with_maintenance_disarmed,
    {
        let _guard = lock_and_reset();
        let mut board = MockBoard::<N>::new();
        board.script_wait(None);
        let mut control = control_loop(board);

        poll_until_blocked(&mut control);

        let iterations: std::vec::Vec<_> = control.board.events()[N..]
            .split_inclusive(|event| matches!(event, BoardEvent::Wait(..)))
            .collect();
        assert_eq!(iterations.len(), 2);
        for iteration in iterations {
            assert_eq!(iteration[0], BoardEvent::ServiceTrace);
            for ch in 0..N as u8 {
                assert_eq!(
                    iteration[1 + usize::from(ch)],
                    BoardEvent::EmitControlStateFrame(ch)
                );
            }
            assert!(matches!(iteration.last(), Some(BoardEvent::Wait(..))));
        }
    }
);

//! Kani bounded-model-checking harnesses for the engine (plain-only).
//!
//! These live OUTSIDE engine.rs because engine.rs is a verus-strip mirror of
//! ../src/engine.rs (see the banner there). Keeping the BMC harnesses here
//! means a strip regen of engine.rs can never wipe them, and engine.rs stays
//! a faithful 1:1 mirror of its Verus source. Declared from lib.rs.
#![cfg(kani)]

use crate::engine::*;

/// CFDP-P01: transaction count never exceeds MAX_TRANSACTIONS
#[kani::proof]
fn verify_transaction_bounded() {
    let mut table = TransactionTable::new();
    let file_size: u32 = kani::any();
    let max_retransmit: u32 = kani::any();
    let id = table.begin_send(file_size, 0xC0FF_EE00, max_retransmit);
    assert!(id.is_some());
    assert!(table.count as usize <= MAX_TRANSACTIONS);
}

/// CFDP-P02: state transitions are valid (state never becomes an invalid value)
#[kani::proof]
fn verify_state_valid() {
    let mut table = TransactionTable::new();
    let file_size: u32 = kani::any();
    let max_retransmit: u32 = kani::any();
    let id = table
        .begin_send(file_size, 0xC0FF_EE00, max_retransmit)
        .unwrap();

    // Drive one ACK transition
    let result = table.process_ack(id);
    assert!(result.action_count as usize <= MAX_ACTIONS);

    let state = table.get_state(id).unwrap();
    assert!(
        state == TransactionState::Idle
            || state == TransactionState::MetadataSent
            || state == TransactionState::DataSending
            || state == TransactionState::EofSent
            || state == TransactionState::Finished
            || state == TransactionState::Cancelled
    );
}

/// CFDP-P03: no panics for any symbolic input
#[kani::proof]
fn verify_no_panic() {
    let mut table = TransactionTable::new();
    let file_size: u32 = kani::any();
    let max_retransmit: u32 = kani::any();
    if let Some(id) = table.begin_send(file_size, 0xC0FF_EE00, max_retransmit) {
        let _ = table.process_ack(id);
        let _ = table.tick(id);
        let _ = table.get_state(id);
    }
}

/// CFDP-P05: over any sequence of five events (ACK, tick, NAK, or a Finished
/// report with a symbolic checksum), a send enters Finished only on the step
/// that delivered a Finished report whose checksum equals the file checksum
/// given to begin_send. A mismatching report in EofSent cancels it. Covers
/// check that both the matching finish and the mismatch cancel are reached.
#[kani::proof]
#[kani::unwind(6)]
fn verify_finished_needs_matching_checksum() {
    let mut table = TransactionTable::new();
    let file_checksum: u32 = kani::any();
    let id = table.begin_send(4, file_checksum, 1).unwrap();
    let mut step = 0;
    while step < 5 {
        let before = table.get_state(id).unwrap();
        let ev: u8 = kani::any();
        let reported: u32 = kani::any();
        let mut finished_report = false;
        match ev % 4 {
            0 => {
                table.process_ack(id);
            }
            1 => {
                table.tick(id);
            }
            2 => {
                table.process_nak(id, 0, 1);
            }
            _ => {
                table.process_finished(id, reported);
                finished_report = true;
            }
        }
        let after = table.get_state(id).unwrap();
        if after == TransactionState::Finished && before != TransactionState::Finished {
            assert!(finished_report && reported == file_checksum);
            kani::cover!(true, "finished on a matching checksum");
        }
        if finished_report && before == TransactionState::EofSent && reported != file_checksum {
            assert_eq!(after, TransactionState::Cancelled);
            kani::cover!(true, "mismatch cancelled");
        }
        step += 1;
    }
}

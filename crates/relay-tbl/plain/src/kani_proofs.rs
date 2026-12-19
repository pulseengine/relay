//! Kani bounded-model-checking harnesses for the engine (plain-only).
//!
//! These live OUTSIDE engine.rs because engine.rs is a verus-strip mirror of
//! ../src/engine.rs (see the banner there). Keeping the BMC harnesses here
//! means a strip regen of engine.rs can never wipe them, and engine.rs stays
//! a faithful 1:1 mirror of its Verus source. Declared from lib.rs.
#![cfg(kani)]

use crate::engine::*;

/// TBL-P01: register always succeeds until table is full
#[kani::proof]
fn verify_register_bounded() {
    let mut reg = TableRegistry::new();
    let name_hash: u32 = kani::any();
    let size: u32 = kani::any();
    kani::assume(size <= MAX_TABLE_SIZE as u32);
    let result = reg.register(name_hash, size);
    assert_eq!(result, TblResult::Success);
    assert_eq!(reg.table_count, 1);
}

/// TBL-P02: no panics for any symbolic input
#[kani::proof]
fn verify_no_panic() {
    let mut reg = TableRegistry::new();
    let name_hash: u32 = kani::any();
    let size: u32 = kani::any();
    let _ = reg.register(name_hash, size);
    let _ = reg.get_active(name_hash);
    let _ = reg.activate(name_hash);
    let data: [u8; 4] = [kani::any(), kani::any(), kani::any(), kani::any()];
    let _ = reg.load(name_hash, &data);
}

/// TBL-P06/P07: load alone never validates; activation succeeds exactly when
/// the preceding validate succeeded; and a buffer retired by activate cannot
/// be swapped back without a fresh validate. Symbolic table contents and a
/// symbolic expected CRC, so both the match and the mismatch path are explored
/// (the covers check that neither is vacuous).
#[kani::proof]
#[kani::unwind(10)]
fn verify_activate_needs_matching_validate() {
    let mut reg = TableRegistry::new();
    let h: u32 = kani::any();
    let _ = reg.register(h, 4);
    let data: [u8; 4] = kani::any();
    assert_eq!(reg.load(h, &data), TblResult::Success);
    assert_eq!(reg.activate(h), TblResult::ValidationFailed);

    let expected: u32 = kani::any();
    let v = reg.validate(h, expected);
    kani::cover!(v == TblResult::Success, "validate matched");
    kani::cover!(v == TblResult::ValidationFailed, "validate mismatched");
    let a = reg.activate(h);
    assert_eq!(a == TblResult::Success, v == TblResult::Success);
    if a == TblResult::Success {
        kani::cover!(true, "activated after a match");
        assert_eq!(reg.activate(h), TblResult::ValidationFailed);
    }
}

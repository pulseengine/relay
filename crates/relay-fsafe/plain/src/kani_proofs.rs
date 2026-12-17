//! Kani bounded-model-checking harnesses for relay-fsafe (plain-only sibling).
#![cfg(kani)]

use crate::*;

fn any_triggers() -> Triggers {
    Triggers {
        rc_loss: kani::any(),
        datalink_loss: kani::any(),
        geofence_breach: kani::any(),
        position_loss: kani::any(),
        low_battery: kani::any(),
        critical_battery: kani::any(),
        offboard_stale: kani::any(),
    }
}

/// FSAFE-K01 — the arbiter is total: ANY trigger combination against ANY
/// latched state yields a defined action, no panic.
#[kani::proof]
fn verify_evaluate_total() {
    let mut a = FailsafeArbiter::new();
    if kani::any() {
        a.evaluate(any_triggers());
    }
    let act = a.evaluate(any_triggers());
    kani::cover!(act == FailsafeAction::None, "K01: quiet cycle reachable");
    kani::cover!(act == FailsafeAction::Land, "K01: Land reachable");
}

/// FSAFE-K02 — most-severe-wins: the action is at least as severe as the action
/// mapped to EACH active trigger (a quiet trigger never masks a loud one).
#[kani::proof]
fn verify_most_severe_wins() {
    let mut a = FailsafeArbiter::new();
    let t = any_triggers();
    let act = a.evaluate(t);
    kani::cover!(t.offboard_stale && !t.rc_loss, "K02: Hold branch reachable");
    kani::cover!(t.rc_loss && !t.position_loss, "K02: Rtl branch reachable");
    kani::cover!(
        t.critical_battery && t.rc_loss,
        "K02: Land over Rtl reachable"
    );
    if t.offboard_stale {
        assert!(act >= FailsafeAction::Hold);
    }
    if t.rc_loss || t.datalink_loss || t.geofence_breach || t.low_battery {
        assert!(act >= FailsafeAction::Rtl);
    }
    if t.position_loss || t.critical_battery {
        assert!(act >= FailsafeAction::Land);
    }
}

/// FSAFE-K03 — latching: the action is monotone non-decreasing across two
/// arbitrary cycles (a momentary trigger is never silently downgraded).
#[kani::proof]
fn verify_latch_monotone() {
    let mut a = FailsafeArbiter::new();
    let first = a.evaluate(any_triggers());
    let second = a.evaluate(any_triggers());
    kani::cover!(first == FailsafeAction::Land, "K03: latched Land reachable");
    kani::cover!(second > first, "K03: escalation reachable");
    assert!(second >= first);
}

/// FSAFE-K04 — NO BLIND RTL: whenever position is lost this cycle, the action is
/// at least `Land` and therefore NEVER `Rtl` (you cannot return to launch with
/// no position fix to navigate home), for any prior latched state.
#[kani::proof]
fn verify_no_blind_rtl() {
    let mut a = FailsafeArbiter::new();
    // Arbitrary prior history, then a cycle with position lost.
    let prior = a.evaluate(any_triggers());
    kani::cover!(
        prior == FailsafeAction::Rtl,
        "K04: prior Rtl latch reachable"
    );
    let mut t = any_triggers();
    t.position_loss = true;
    let act = a.evaluate(t);
    assert!(act >= FailsafeAction::Land);
    assert!(act != FailsafeAction::Rtl);
}

fn any_obligation() -> Obligation {
    Obligation {
        min_n: kani::any(),
        max_n: kani::any(),
        min_e: kani::any(),
        max_e: kani::any(),
        min_d: kani::any(),
        max_d: kani::any(),
        low_batt_mv: kani::any(),
        critical_batt_mv: kani::any(),
    }
}

/// Upper bound `lo + w` for any non-negative width `w`, saturated at i32::MAX: every
/// `hi >= lo` is reachable (choose `w = hi - lo`, at most u32::MAX), so a
/// valid box is built without a `kani::assume`.
fn at_or_above(lo: i32) -> i32 {
    let w: u32 = kani::any();
    (lo as i64 + w as i64).min(i32::MAX as i64) as i32
}

/// Every valid obligation, by construction (min <= max per axis,
/// critical <= low), with no `kani::assume`.
fn any_valid_obligation() -> Obligation {
    let min_n: i32 = kani::any();
    let min_e: i32 = kani::any();
    let min_d: i32 = kani::any();
    let critical: u32 = kani::any();
    let headroom: u32 = kani::any();
    Obligation {
        min_n,
        max_n: at_or_above(min_n),
        min_e,
        max_e: at_or_above(min_e),
        min_d,
        max_d: at_or_above(min_d),
        low_batt_mv: critical.saturating_add(headroom),
        critical_batt_mv: critical,
    }
}

fn any_authority() -> Authority {
    if kani::any() {
        Authority::Explicit
    } else {
        Authority::None
    }
}

/// OBL-K01 — tighten is free, relax needs authority: an update without
/// explicit authority leaves an active obligation at least as strict as the
/// one before it, and any valid tightening is applied whatever the authority.
#[kani::proof]
fn verify_relax_needs_authority() {
    let init = any_valid_obligation();
    let mut s = ObligationStore::new(init).unwrap();
    let new = any_obligation();
    let auth = any_authority();
    kani::cover!(
        init.is_valid(),
        "OBL-K01: valid initial obligation reachable"
    );
    kani::cover!(
        auth == Authority::None && new.is_valid() && !new.at_least_as_strict_as(&init),
        "OBL-K01: unauthorized valid relax reachable"
    );
    kani::cover!(
        new.is_valid() && new.at_least_as_strict_as(&init) && new != init,
        "OBL-K01: strict tightening reachable"
    );
    let r = s.update(new, auth);
    kani::cover!(
        auth == Authority::Explicit
            && r == UpdateResult::Applied
            && !new.at_least_as_strict_as(&init),
        "OBL-K01: authorized relax applied"
    );
    if auth == Authority::None {
        assert!(s.active().at_least_as_strict_as(&init));
    }
    if new.is_valid() && new.at_least_as_strict_as(&init) {
        assert!(r == UpdateResult::Applied);
        assert!(s.active() == new);
    }
}

/// OBL-K02 — invalid never applies: a malformed obligation is never
/// installed, with or without authority; the active one stays valid.
#[kani::proof]
fn verify_invalid_never_applies() {
    let init = any_valid_obligation();
    let mut s = ObligationStore::new(init).unwrap();
    let new = any_obligation();
    let auth = any_authority();
    kani::cover!(
        init.is_valid(),
        "OBL-K02: valid initial obligation reachable"
    );
    kani::cover!(
        !new.is_valid() && auth == Authority::Explicit,
        "OBL-K02: invalid update with authority reachable"
    );
    let r = s.update(new, auth);
    if !new.is_valid() {
        assert!(r == UpdateResult::RejectedInvalid);
        assert!(s.active() == init);
    }
    assert!(s.active().is_valid());
}

/// OBL-K03 — stale evidence falls back, never drops: with the lease expired
/// the arbiter acts at least `Land` (never `Rtl`) for any other triggers and
/// any prior latch, the obligation is unchanged, and once the lease is
/// renewed a position outside it is still reported as a breach.
#[kani::proof]
fn verify_stale_evidence_falls_back() {
    let init = any_valid_obligation();
    let s = ObligationStore::new(init).unwrap();
    let now: u64 = kani::any();
    let ev = Evidence {
        n: kani::any(),
        e: kani::any(),
        d: kani::any(),
        battery_mv: kani::any(),
        // Any expiry at or before `now`: exactly the stale leases.
        expires_at: now.saturating_sub(kani::any()),
    };
    kani::cover!(
        init.is_valid() && !ev.is_fresh(now),
        "OBL-K03: valid obligation with stale lease reachable"
    );
    kani::cover!(
        now < u64::MAX && !init.contains(ev.n, ev.e, ev.d),
        "OBL-K03: renewed-lease breach branch reachable"
    );
    kani::cover!(
        now < u64::MAX && init.contains(ev.n, ev.e, ev.d),
        "OBL-K03: renewed-lease inside branch reachable"
    );
    let mut a = FailsafeArbiter::new();
    let prior = a.evaluate(any_triggers());
    kani::cover!(
        prior == FailsafeAction::Rtl,
        "OBL-K03: prior Rtl latch reachable"
    );
    let mut t = any_triggers();
    obligation_triggers(&s, &ev, now).apply(&mut t);
    let act = a.evaluate(t);
    assert!(act >= FailsafeAction::Land);
    assert!(act != FailsafeAction::Rtl);
    assert!(s.active() == init);
    let renewed = Evidence {
        expires_at: now.saturating_add(1),
        ..ev
    };
    if now < u64::MAX {
        let ft = obligation_triggers(&s, &renewed, now);
        assert!(ft.geofence_breach == !init.contains(ev.n, ev.e, ev.d));
        assert!(!ft.position_loss);
    }
}

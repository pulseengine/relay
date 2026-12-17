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

// GENERATORS IN PLACE OF `kani::assume` (the trust ledger lets the assume
// total only shrink). Each is a pure map whose image is EXACTLY the set the
// assume allowed; OBL-GEN below proves both directions for every input.

/// Box axis: `hi = lo + w`, computed in i64 (no overflow: |lo| < 2^31,
/// w < 2^32) and clamped at i32::MAX. Image = { hi : lo <= hi <= i32::MAX }.
fn hi_from(lo: i32, w: u32) -> i32 {
    (lo as i64 + w as i64).min(i32::MAX as i64) as i32
}

/// Battery: `low = critical + headroom`, saturating at u32::MAX.
/// Image = { low : critical <= low }.
fn low_from(critical: u32, headroom: u32) -> u32 {
    critical.saturating_add(headroom)
}

/// Lease: `expires_at = now - k`, saturating at 0.
/// Image = { e : e <= now } = exactly the stale leases (`!(now < e)`).
fn stale_expiry(now: u64, k: u64) -> u64 {
    now.saturating_sub(k)
}

/// Every valid obligation, by construction (min <= max per axis,
/// critical <= low). Covers mark each boundary of the generated range.
fn any_valid_obligation() -> Obligation {
    let min_n: i32 = kani::any();
    let min_e: i32 = kani::any();
    let min_d: i32 = kani::any();
    let critical: u32 = kani::any();
    let o = Obligation {
        min_n,
        max_n: hi_from(min_n, kani::any()),
        min_e,
        max_e: hi_from(min_e, kani::any()),
        min_d,
        max_d: hi_from(min_d, kani::any()),
        low_batt_mv: low_from(critical, kani::any()),
        critical_batt_mv: critical,
    };
    kani::cover!(o.max_n == o.min_n, "GEN: max == min (empty width)");
    kani::cover!(
        o.max_n == i32::MAX && o.min_n < i32::MAX,
        "GEN: max at the i32 limit"
    );
    kani::cover!(
        o.min_n == i32::MIN && o.max_n == i32::MAX,
        "GEN: full i32 span (width > i32::MAX)"
    );
    kani::cover!(o.low_batt_mv == o.critical_batt_mv, "GEN: low == critical");
    kani::cover!(
        o.low_batt_mv == u32::MAX && o.critical_batt_mv < u32::MAX,
        "GEN: low at the u32 limit"
    );
    o
}

/// OBL-GEN — each generator's image equals the set the replaced assume
/// allowed. Sound: every output is in the set. Complete: every member is the
/// output for an explicit witness. Over all inputs, no assume.
#[kani::proof]
fn verify_generators_equal_assumed_sets() {
    // Box axis: the assumed set was { (lo, hi) : lo <= hi }.
    let lo: i32 = kani::any();
    let hi: i32 = kani::any();
    let w: u32 = kani::any();
    assert!(hi_from(lo, w) >= lo);
    if lo <= hi {
        assert!(hi_from(lo, (hi as i64 - lo as i64) as u32) == hi);
    }
    // Battery: the assumed set was { (critical, low) : critical <= low }.
    let c: u32 = kani::any();
    let l: u32 = kani::any();
    let h: u32 = kani::any();
    assert!(low_from(c, h) >= c);
    if c <= l {
        assert!(low_from(c, l - c) == l);
    }
    // Lease: the assumed set was { (e, now) : !(now < e) }.
    let now: u64 = kani::any();
    let e: u64 = kani::any();
    let k: u64 = kani::any();
    assert!(!(now < stale_expiry(now, k)));
    if !(now < e) {
        assert!(stale_expiry(now, now - e) == e);
    }
    kani::cover!(lo <= hi, "OBL-GEN: box witness branch reachable");
    kani::cover!(c <= l, "OBL-GEN: battery witness branch reachable");
    kani::cover!(!(now < e), "OBL-GEN: lease witness branch reachable");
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
        // Any expiry at or before `now`: exactly the stale leases (OBL-GEN).
        expires_at: stale_expiry(now, kani::any()),
    };
    kani::cover!(ev.expires_at == now, "OBL-K03: expiry == now (boundary)");
    kani::cover!(
        ev.expires_at == 0 && now == u64::MAX,
        "OBL-K03: oldest expiry at the u64 limit"
    );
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

//! Obligations and the evidence that discharges them (safety handshakes).
//!
//! An [`Obligation`] is what the vehicle must keep true in flight: a geofence
//! box and the battery thresholds below which it must return or land. The
//! failsafe arbiter enforces an obligation through its triggers; this module
//! owns how an obligation may CHANGE and what happens when the evidence that
//! it holds goes stale.
//!
//! Verified properties (Kani, in `kani_proofs.rs`):
//!  * **OBL-K01 tighten is free, relax needs authority** — an update without
//!    [`Authority::Explicit`] is applied only when the new obligation is at
//!    least as strict as the active one; a tightening is applied with or
//!    without authority.
//!  * **OBL-K02 invalid never applies** — a malformed obligation (a box with
//!    min > max, or critical above low) is never installed.
//!  * **OBL-K03 stale evidence falls back, never drops** — when the evidence
//!    lease has expired, the triggers report position loss (so the arbiter
//!    acts at least `Land`), and the active obligation is unchanged: once the
//!    lease is renewed a breach of it is still reported.
//!
//! In relay the obligation is installed only while disarmed (falcon-core
//! `configure_supervisor` checks `rebuild_permitted`), so in-flight updates do
//! not occur today; these rules are the contract any in-flight updater must
//! meet.

/// What a vehicle must keep true: a geofence box in centimetres (NED, the same
/// integer convention as relay-lc's `Geofence`) and battery thresholds in mV.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Obligation {
    pub min_n: i32,
    pub max_n: i32,
    pub min_e: i32,
    pub max_e: i32,
    pub min_d: i32,
    pub max_d: i32,
    /// Below this the vehicle returns to launch.
    pub low_batt_mv: u32,
    /// Below this the vehicle lands; must not exceed `low_batt_mv`.
    pub critical_batt_mv: u32,
}

impl Obligation {
    /// Well-formed: a non-empty box and critical ≤ low.
    pub fn is_valid(&self) -> bool {
        self.min_n <= self.max_n
            && self.min_e <= self.max_e
            && self.min_d <= self.max_d
            && self.critical_batt_mv <= self.low_batt_mv
    }

    /// True when `self` is at least as strict as `other`: its box lies inside
    /// `other`'s and its battery thresholds are no lower.
    pub fn at_least_as_strict_as(&self, other: &Obligation) -> bool {
        self.min_n >= other.min_n
            && self.max_n <= other.max_n
            && self.min_e >= other.min_e
            && self.max_e <= other.max_e
            && self.min_d >= other.min_d
            && self.max_d <= other.max_d
            && self.low_batt_mv >= other.low_batt_mv
            && self.critical_batt_mv >= other.critical_batt_mv
    }

    /// The position (cm, NED) lies inside the box (bounds inclusive).
    pub fn contains(&self, n: i32, e: i32, d: i32) -> bool {
        n >= self.min_n
            && n <= self.max_n
            && e >= self.min_e
            && e <= self.max_e
            && d >= self.min_d
            && d <= self.max_d
    }
}

/// Who stands behind an update. Relaxing an obligation needs `Explicit`; the
/// caller supplies it only from an authenticated operator command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Authority {
    None,
    Explicit,
}

/// The outcome of [`ObligationStore::update`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UpdateResult {
    /// The new obligation is active.
    Applied,
    /// The update would relax the obligation and carried no authority.
    RejectedRelax,
    /// The new obligation is malformed.
    RejectedInvalid,
}

/// The active obligation. It changes only through [`update`](Self::update).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ObligationStore {
    active: Obligation,
}

impl ObligationStore {
    /// `None` when `initial` is malformed.
    pub fn new(initial: Obligation) -> Option<Self> {
        if initial.is_valid() {
            Some(Self { active: initial })
        } else {
            None
        }
    }

    pub fn active(&self) -> Obligation {
        self.active
    }

    /// Install `new` if it is valid and either at least as strict as the
    /// active obligation or backed by explicit authority.
    pub fn update(&mut self, new: Obligation, authority: Authority) -> UpdateResult {
        if !new.is_valid() {
            return UpdateResult::RejectedInvalid;
        }
        if !new.at_least_as_strict_as(&self.active) && authority != Authority::Explicit {
            return UpdateResult::RejectedRelax;
        }
        self.active = new;
        UpdateResult::Applied
    }
}

/// Position evidence held under a lease: valid while `now < expires_at`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Evidence {
    pub n: i32,
    pub e: i32,
    pub d: i32,
    pub battery_mv: u32,
    /// Time (any monotonic unit, same as `now`) at which the lease expires.
    pub expires_at: u64,
}

impl Evidence {
    pub fn is_fresh(&self, now: u64) -> bool {
        now < self.expires_at
    }
}

/// The arbiter triggers that the active obligation and its evidence raise.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ObligationTriggers {
    pub geofence_breach: bool,
    pub low_battery: bool,
    pub critical_battery: bool,
    /// The evidence lease has expired: the obligation cannot be shown to
    /// hold, so the arbiter treats it as position loss (≥ `Land`).
    pub position_loss: bool,
}

/// Check the active obligation against the evidence at time `now`. Stale
/// evidence raises `position_loss` and nothing else; the obligation itself is
/// read, never changed.
pub fn obligation_triggers(store: &ObligationStore, ev: &Evidence, now: u64) -> ObligationTriggers {
    if !ev.is_fresh(now) {
        return ObligationTriggers {
            position_loss: true,
            ..ObligationTriggers::default()
        };
    }
    let o = store.active();
    ObligationTriggers {
        geofence_breach: !o.contains(ev.n, ev.e, ev.d),
        low_battery: ev.battery_mv < o.low_batt_mv,
        critical_battery: ev.battery_mv < o.critical_batt_mv,
        position_loss: false,
    }
}

impl ObligationTriggers {
    /// Merge into the arbiter's triggers (OR; never clears another monitor's).
    pub fn apply(self, t: &mut crate::Triggers) {
        t.geofence_breach |= self.geofence_breach;
        t.low_battery |= self.low_battery;
        t.critical_battery |= self.critical_battery;
        t.position_loss |= self.position_loss;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{FailsafeAction, FailsafeArbiter, Triggers};

    fn base() -> Obligation {
        Obligation {
            min_n: -10_000,
            max_n: 10_000,
            min_e: -10_000,
            max_e: 10_000,
            min_d: -5_000,
            max_d: 0,
            low_batt_mv: 14_000,
            critical_batt_mv: 13_200,
        }
    }

    fn ev(n: i32, expires_at: u64) -> Evidence {
        Evidence {
            n,
            e: 0,
            d: -200,
            battery_mv: 15_000,
            expires_at,
        }
    }

    #[test]
    fn tightening_applies_without_authority() {
        let mut s = ObligationStore::new(base()).unwrap();
        let tighter = Obligation {
            max_n: 5_000,
            ..base()
        };
        assert_eq!(s.update(tighter, Authority::None), UpdateResult::Applied);
        assert_eq!(s.active(), tighter);
    }

    #[test]
    fn relaxing_needs_authority() {
        let mut s = ObligationStore::new(base()).unwrap();
        let looser = Obligation {
            max_n: 20_000,
            ..base()
        };
        assert_eq!(
            s.update(looser, Authority::None),
            UpdateResult::RejectedRelax
        );
        assert_eq!(s.active(), base());
        assert_eq!(s.update(looser, Authority::Explicit), UpdateResult::Applied);
        assert_eq!(s.active(), looser);
    }

    #[test]
    fn lowering_a_battery_threshold_is_a_relax() {
        let mut s = ObligationStore::new(base()).unwrap();
        let looser = Obligation {
            low_batt_mv: 13_500,
            ..base()
        };
        assert_eq!(
            s.update(looser, Authority::None),
            UpdateResult::RejectedRelax
        );
    }

    #[test]
    fn invalid_never_applies() {
        let mut s = ObligationStore::new(base()).unwrap();
        let bad = Obligation {
            min_n: 1,
            max_n: 0,
            ..base()
        };
        assert_eq!(
            s.update(bad, Authority::Explicit),
            UpdateResult::RejectedInvalid
        );
        assert!(ObligationStore::new(bad).is_none());
    }

    #[test]
    fn stale_lease_lands_and_keeps_the_obligation() {
        let s = ObligationStore::new(base()).unwrap();
        // Outside the fence but stale: fallback is position loss, not RTL.
        let stale = obligation_triggers(&s, &ev(50_000, 100), 100);
        assert!(stale.position_loss);
        let mut t = Triggers::default();
        stale.apply(&mut t);
        assert_eq!(FailsafeArbiter::new().evaluate(t), FailsafeAction::Land);
        // Lease renewed: the same obligation still reports the breach.
        let fresh = obligation_triggers(&s, &ev(50_000, 200), 100);
        assert!(fresh.geofence_breach);
        assert!(!fresh.position_loss);
    }

    #[test]
    fn fresh_inside_raises_nothing() {
        let s = ObligationStore::new(base()).unwrap();
        assert_eq!(
            obligation_triggers(&s, &ev(0, 200), 100),
            ObligationTriggers::default()
        );
    }
}

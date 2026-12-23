//! Relay control allocator — X-config quadcopter mixer.
//!
//! Maps the body-frame torque + collective-thrust command to four
//! per-motor PWM values for the falcon-quad airframe. Last stage of
//! the inner control cascade:
//!
//! ```text
//!  τ_body, T ──► [relay-mix-quad] ──► [m1, m2, m3, m4]  (each ∈ [0, 1])
//! ```
//!
//! ## Airframe convention
//!
//! Motors numbered 1–4 clockwise from front-right, viewed from above:
//!
//! ```text
//!         (front)
//!     M4         M1
//!       \       /
//!        \  +x /
//!      --- center --- +y
//!        /     \
//!       /       \
//!     M3         M2
//!         (back)
//! ```
//!
//! Spin directions, seen from above: M1, M3 CW; M2, M4 CCW. This is not
//! PX4's layout, neither in numbers nor in directions; see the motor
//! table below. Check every motor of a real frame against that table.
//! Diagonal pairs share spin direction so net yaw reaction is zero
//! at hover.
//!
//! ## Mixer matrix
//!
//! Each motor's PWM contribution per body-frame command:
//!
//! | motor | thrust | roll  | pitch | yaw   | spin |
//! |-------|--------|-------|-------|-------|------|
//! | M1    | +1     | -1    | +1    | -1    | CW   |
//! | M2    | +1     | -1    | -1    | +1    | CCW  |
//! | M3    | +1     | +1    | -1    | -1    | CW   |
//! | M4    | +1     | +1    | +1    | +1    | CCW  |
//!
//! Roll convention: +roll about +x (forward) means right wing down →
//! right-side motors (M1, M2) thrust less, left-side (M3, M4) more.
//!
//! Pitch convention: +pitch about +y (right) means nose up → front
//! motors (M1, M4) thrust more, back motors (M2, M3) less.
//!
//! Yaw convention: +yaw about +z (down NED) = clockwise viewed from
//! above. CW motors (M1, M3) spin less, CCW (M2, M4) more so that the
//! net reaction torque on the airframe spins it +yaw.
//!
//! ## Verified properties (v0.4 surrogates for SWREQ-FALCON-MIX-P*)
//!
//! - **MIX-P01** (Drake-derivation precedent): the matrix was derived
//!   from first-principles in the airframe convention above. v0.5
//!   formalises this via a Drake MultibodyPlant export. *Test:
//!   `mix_p01_zero_command_gives_thrust_only`.*
//! - **MIX-P02** (no-negative-thrust): every PWM output is clamped to
//!   `[0, 1]`. *Test: `mix_p02_outputs_in_unit_interval`.*
//! - **MIX-P03** (saturation handling): when the un-saturated sum
//!   would exceed `[0, 1]`, an order-preserving scale is applied to
//!   keep the relative torque ratios intact (thrust first, yaw
//!   sacrificed last). *Test:
//!   `mix_p03_saturation_preserves_torque_direction_sign`.*
//! - **MIX-P04** (per-variant motor count): falcon-quad exports 4
//!   motors. Other airframes live in separate crates. *Test: the
//!   `Motors4` return type is a `[f32; 4]`.*

#![no_std]
#![forbid(unsafe_code)]

/// Per-motor mixer signs. Each row is `[thrust, roll, pitch, yaw]`.
const MIXER_X: [[f32; 4]; 4] = [
    [1.0, -1.0, 1.0, -1.0], // M1 front-right, CW
    [1.0, -1.0, -1.0, 1.0], // M2 back-right, CCW
    [1.0, 1.0, -1.0, -1.0], // M3 back-left, CW
    [1.0, 1.0, 1.0, 1.0],   // M4 front-left, CCW
];

/// X-config quad mixer state. Stateless on its own — the struct
/// carries last-output bookkeeping for diagnostics.
#[derive(Clone, Copy, Debug, Default)]
pub struct QuadMixer {
    last_motors: [f32; 4],
    /// Torque scale actually applied by the last `mix_thrust_floor`, in
    /// [0, 1]. 1.0 means the commanded torque was delivered in full.
    ///
    /// WHY IT IS RECORDED (#270). The mix is thrust-priority: when the
    /// collective leaves too little headroom the torque is scaled down and the
    /// vehicle receives `s * torque`. A rate controller with an observer
    /// (relay-adrc's ESO) that is not told `s` integrates a torque that was
    /// never applied, its disturbance estimate winds up, and it answers with
    /// MORE torque — which saturates harder. Measured on the gz plant as a
    /// rail-to-rail 3.5 Hz limit cycle latching within one second of takeoff
    /// and never recovering. Reporting `s` is what makes anti-windup possible
    /// in the layer above; THIS TYPE DOES NOT ACT ON IT.
    ///
    /// ONLY TWO MIXES SET IT, and the omissions are deliberate.
    /// `mix_thrust_floor` writes the uniform scale it applied — one number for
    /// all three axes, which a scalar can represent. `mix_rotor_out` writes 1.0
    /// to mean NOT MODELLED, because its degraded allocation is a rank-3 solve
    /// rather than a scale. Those are the two `falcon-core` calls, so the field
    /// is always meaningful on the flight path.
    ///
    /// The remaining mixes leave it untouched ON PURPOSE. `mix_priority`
    /// (MIX-P06) gives up authority per-axis in priority order — yaw first,
    /// then roll/pitch — so no single number describes what it delivered, and
    /// writing one would be wrong for two axes. A caller that uses those mixes
    /// must not read this field; it would see whatever the last
    /// `mix_thrust_floor` or `mix_rotor_out` left.
    last_torque_scale: f32,
}

impl QuadMixer {
    pub const fn new() -> Self {
        Self {
            last_motors: [0.0; 4],
            last_torque_scale: 1.0,
        }
    }

    pub fn last_motors(&self) -> [f32; 4] {
        self.last_motors
    }

    /// Map (torque_body, thrust) to per-motor PWM values clamped to
    /// `[0, 1]`. `torque_body` units are roll/pitch/yaw torque
    /// normalised to `[-1, +1]` (controller-output magnitudes).
    /// `thrust` is the collective thrust command in `[0, 1]`.
    ///
    /// The output is clipped to `[0, 1]` per motor. If the raw mix
    /// produces any value above 1.0, the entire bus is shifted down
    /// by the excess (preserves the relative roll/pitch/yaw axes,
    /// sacrifices some collective thrust). If any value is below 0
    /// after that, the negative motors are clamped to 0 (sacrifices
    /// some torque authority on those axes). This is the standard
    /// "priority-preserving" mixer behaviour PX4 uses.
    pub fn mix(&mut self, torque_body: [f32; 3], thrust: f32) -> [f32; 4] {
        let t = sanitise(thrust);
        let r = sanitise(torque_body[0]);
        let p = sanitise(torque_body[1]);
        let y = sanitise(torque_body[2]);

        let mut m = [0.0_f32; 4];
        for i in 0..4 {
            let row = &MIXER_X[i];
            m[i] = row[0] * t + row[1] * r + row[2] * p + row[3] * y;
        }

        // Step 1: if any motor exceeds 1.0, subtract the excess from
        // every motor so the maximum is exactly 1.0. Preserves the
        // relative torque ratios; sacrifices collective thrust.
        let mut max = m[0];
        for &v in &m[1..] {
            if v > max {
                max = v;
            }
        }
        if max > 1.0 {
            let excess = max - 1.0;
            for v in m.iter_mut() {
                *v -= excess;
            }
        }

        // Step 2: clamp to [0, 1]. Negative motors are clipped (lose
        // some torque authority, but motors can't push reverse).
        for v in m.iter_mut() {
            if *v < 0.0 || !v.is_finite() {
                *v = 0.0;
            } else if *v > 1.0 {
                *v = 1.0;
            }
        }
        self.last_motors = m;
        m
    }

    /// v0.19.8 — **thrust-priority** mixer with a guaranteed thrust
    /// floor (MIX-P05). Where `mix` sacrifices *collective thrust* to
    /// preserve torque ratios when motors saturate, `mix_thrust_floor`
    /// does the opposite: it scales the *torque* command down by a
    /// single factor `s ∈ [0, 1]` so every motor stays in
    /// `[floor, 1]`, leaving the collective thrust untouched.
    ///
    /// This matters for closed-loop hover against a real-physics sim:
    /// the gz bench (v0.19.7) showed that the attitude-priority `mix`
    /// lets the rate-loop's torque steal thrust near saturation,
    /// driving an altitude limit cycle. Reserving the thrust floor
    /// decouples attitude from altitude.
    ///
    /// Because each torque column of `MIXER_X` is zero-sum
    /// (roll/pitch/yaw each have two `+1` and two `−1` entries), a
    /// uniform torque scale leaves the per-motor mean — i.e. the
    /// collective thrust — exactly equal to `thrust`. So scaling
    /// torque costs attitude authority, never lift.
    ///
    /// Invariant (MIX-P05, proved in the verus tree + Kani harness):
    /// for `thrust ∈ [floor, 1]` and `floor ∈ [0, 1]`, every output
    /// motor is in `[floor, 1]` ⊆ `[0, 1]` and finite.
    pub fn mix_thrust_floor(&mut self, torque_body: [f32; 3], thrust: f32, floor: f32) -> [f32; 4] {
        let t = clamp01(sanitise(thrust));
        let floor = clamp01(sanitise(floor));
        // Collective base; if thrust is below the floor we can't
        // honour the floor without inventing lift, so the base is
        // max(t, floor) — the mixer never commands less collective
        // than the floor.
        let base = if t < floor { floor } else { t };
        let r = sanitise(torque_body[0]);
        let p = sanitise(torque_body[1]);
        let y = sanitise(torque_body[2]);

        // Per-motor torque delta (no thrust term). Sanitised: an
        // overflow to ±inf or a +inf+(−inf)=NaN in the sum would
        // otherwise poison the scale division below. `sanitise` maps
        // any non-finite delta to 0 (that motor contributes no
        // torque), keeping the whole computation total. (Kani found
        // this: extreme finite r/p/y can overflow the intermediate.)
        let mut d = [0.0_f32; 4];
        for i in 0..4 {
            let row = &MIXER_X[i];
            d[i] = sanitise(row[1] * r + row[2] * p + row[3] * y);
        }

        // Largest torque scale s ∈ [0, 1] keeping base + s·d[i] in
        // [floor, 1] for every motor. d[i] > 0 risks the 1.0 ceiling;
        // d[i] < 0 risks the floor.
        const EPS: f32 = 1.0e-6;
        let mut s = 1.0_f32;
        for &di in &d {
            if di > EPS {
                let lim = (1.0 - base) / di;
                if lim < s {
                    s = lim;
                }
            } else if di < -EPS {
                let lim = (base - floor) / (-di);
                if lim < s {
                    s = lim;
                }
            }
        }
        if s < 0.0 || !s.is_finite() {
            s = 0.0;
        }

        let mut m = [0.0_f32; 4];
        for i in 0..4 {
            // Final clamp to [floor, 1] makes the MIX-P05 floor a HARD
            // guarantee by construction (the s bound targets it; this
            // clamp closes any float-rounding gap). `clamp_floor` is
            // total over all f32 (NaN → floor), so the output is
            // always finite and in [floor, 1].
            m[i] = clamp_floor(base + s * d[i], floor);
        }
        self.last_motors = m;
        self.last_torque_scale = s;
        m
    }

    /// Torque scale applied by the last `mix_thrust_floor`, in [0, 1]. See the
    /// field's own comment for why it exists and why `mix_priority` does not
    /// set it.
    pub fn last_torque_scale(&self) -> f32 {
        self.last_torque_scale
    }

    /// **Priority desaturation** mix (MIX-P06): thrust ≻ roll/pitch ≻ yaw.
    /// Like `mix_thrust_floor` it reserves the collective floor, but when
    /// saturated it gives up authority IN PRIORITY ORDER — yaw first, then
    /// roll/pitch — instead of scaling all torque uniformly. This is the
    /// PX4/ArduPilot production policy and the v0.25 fix for the yaw
    /// instability corrupting roll/pitch: when the (weak, lag-prone) yaw
    /// loop demands torque that would saturate a motor, yaw is sacrificed
    /// so roll/pitch (and thus tilt, and thus position-hold) stay intact.
    ///
    /// Invariant (same as MIX-P05): for `floor ∈ [0,1]` and any torque,
    /// every output motor ∈ `[floor, 1]` and finite — the final
    /// `clamp_floor` makes it a hard guarantee.
    pub fn mix_priority(&mut self, torque_body: [f32; 3], thrust: f32, floor: f32) -> [f32; 4] {
        let t = clamp01(sanitise(thrust));
        let floor = clamp01(sanitise(floor));
        let base = if t < floor { floor } else { t };
        let r = sanitise(torque_body[0]);
        let p = sanitise(torque_body[1]);
        let y = sanitise(torque_body[2]);

        // Split the per-motor delta into yaw vs roll/pitch groups.
        let mut dy = [0.0_f32; 4];
        let mut drp = [0.0_f32; 4];
        for i in 0..4 {
            let row = &MIXER_X[i];
            dy[i] = sanitise(row[3] * y);
            drp[i] = sanitise(row[1] * r + row[2] * p);
        }

        // 1. YAW deprioritised: largest sy ∈ [0,1] keeping
        //    base + drp[i] + sy·dy[i] ∈ [floor,1] (roll/pitch + thrust
        //    preserved). If roll/pitch alone already saturates, sy → 0.
        let base_rp = [base + drp[0], base + drp[1], base + drp[2], base + drp[3]];
        let sy = scale_to_fit(&base_rp, &dy, floor);
        // 2. ROLL/PITCH next: scale to fit with the reduced yaw applied.
        let base_y = [
            base + sy * dy[0],
            base + sy * dy[1],
            base + sy * dy[2],
            base + sy * dy[3],
        ];
        let srp = scale_to_fit(&base_y, &drp, floor);

        let mut m = [0.0_f32; 4];
        for i in 0..4 {
            m[i] = clamp_floor(base + srp * drp[i] + sy * dy[i], floor);
        }
        self.last_motors = m;
        m
    }

    /// **Airmode** mix (MIX-P07): preserve the full ATTITUDE differential
    /// (roll/pitch/yaw) by shifting the whole COLLECTIVE up/down to fit
    /// `[idle, 1]`, sacrificing thrust rather than attitude authority — the
    /// PX4 airmode policy. Only if the attitude differential itself is
    /// wider than the available range `(1 − idle)` is the torque scaled
    /// down (uniformly, ratios preserved). The v0.25 fix for the yaw axis:
    /// the hard-floor mixers scaled yaw → 0 exactly when a yaw correction
    /// pushed a motor low; airmode keeps the yaw differential and moves
    /// collective instead.
    ///
    /// Invariant (same family as MIX-P05/P06): every motor ∈ `[idle, 1]`
    /// and finite for ANY input (final `clamp_floor`).
    pub fn mix_airmode(&mut self, torque_body: [f32; 3], thrust: f32, idle: f32) -> [f32; 4] {
        let t = clamp01(sanitise(thrust));
        let idle = clamp01(sanitise(idle));
        let r = sanitise(torque_body[0]);
        let p = sanitise(torque_body[1]);
        let y = sanitise(torque_body[2]);

        // Per-motor attitude differential (no thrust term).
        let mut d = [0.0_f32; 4];
        for i in 0..4 {
            let row = &MIXER_X[i];
            d[i] = sanitise(row[1] * r + row[2] * p + row[3] * y);
        }
        let (mut dmin, mut dmax) = (d[0], d[0]);
        for &di in &d[1..] {
            if di < dmin {
                dmin = di;
            }
            if di > dmax {
                dmax = di;
            }
        }

        // If the differential spread exceeds the available range, scale the
        // whole torque down (preserving roll/pitch/yaw ratios). Guard the
        // divisor finite + bounded-away-from-zero so the quotient is total.
        let span = 1.0 - idle;
        let range = sanitise(dmax - dmin); // finite (sanitise NaN/∞ → 0)
        let mut s = 1.0_f32;
        if range.is_finite() && range > 1e-6 && range > span {
            s = span / range;
        }
        if !s.is_finite() || s < 0.0 {
            s = 0.0;
        }
        for di in d.iter_mut() {
            *di *= s;
        }

        // m = collective + scaled differential, then shift collective so
        // the lowest motor sits at idle (and the highest ≤ 1).
        let mut m = [t + d[0], t + d[1], t + d[2], t + d[3]];
        let (mut lo, mut hi) = (m[0], m[0]);
        for &v in &m[1..] {
            if v < lo {
                lo = v;
            }
            if v > hi {
                hi = v;
            }
        }
        let shift = if lo < idle {
            idle - lo
        } else if hi > 1.0 {
            -(hi - 1.0)
        } else {
            0.0
        };
        for mi in m.iter_mut() {
            *mi = clamp_floor(*mi + shift, idle);
        }
        self.last_motors = m;
        m
    }

    /// **Reconfigured allocator for SINGLE-ROTOR FAILURE** (MIX-P08, v0.26).
    /// On loss of rotor `failed` (0..4) a quad is rank-deficient — full
    /// attitude is unrecoverable (Mueller & D'Andrea, *Relaxed hover
    /// solutions*), so **yaw is RELINQUISHED** and only thrust + roll +
    /// pitch are allocated over the three healthy rotors; the failed rotor
    /// is pinned to 0. The reduced-attitude (S²) controller upstream accepts
    /// the residual spin about the near-vertical primary axis.
    ///
    /// Invariant (MIX-P08, same family as MIX-P05/06/07): for ANY input and
    /// ANY `failed < 4`, the failed rotor is exactly 0 and every HEALTHY
    /// rotor ∈ `[floor, 1]` and finite. `failed ≥ 4` ⇒ no failure (all four
    /// allocated normally, all ∈ `[floor, 1]`).
    pub fn mix_rotor_out(
        &mut self,
        failed: usize,
        torque_body: [f32; 3],
        thrust: f32,
        floor: f32,
    ) -> [f32; 4] {
        // DECLARED AT THE TOP so every exit path is covered — this function has
        // two returns, and a future third must not silently inherit a stale
        // scale from an earlier `mix_thrust_floor`. The degraded allocation is
        // a rank-3 solve, not a uniform scale, so its delivered fraction is NOT
        // MODELLED; 1.0 is the "no information" value and preserves the
        // pre-#270 behaviour exactly on the rotor-out path. The fix is scoped to
        // the normal path, which is where the limit cycle was measured.
        self.last_torque_scale = 1.0;
        let t = clamp01(sanitise(thrust));
        let floor = clamp01(sanitise(floor));
        // Bound the (normalised) torque command: real controller output is
        // |τ| ≲ 1, but this keeps the 3×3 Cramer solve below f32 overflow so a
        // pathological huge input cannot make `det3` reach ∞ and thence
        // ∞−∞ = NaN (MIX-P08 Kani: "NaN on division"). Well outside any real
        // command, so it never bites in flight.
        const TAU_BOUND: f32 = 8.0;
        let r = sanitise(torque_body[0]).clamp(-TAU_BOUND, TAU_BOUND);
        let p = sanitise(torque_body[1]).clamp(-TAU_BOUND, TAU_BOUND);
        // yaw = torque_body[2] is RELINQUISHED — never allocated.

        if failed >= 4 {
            // No failure: allocate thrust + roll + pitch over all four (no
            // yaw), clamped to [floor, 1] — the zero-sum torque columns keep
            // the collective decoupled, so no parasitic moment arises here.
            let mut m = [0.0_f32; 4];
            for i in 0..4 {
                let row = &MIXER_X[i];
                m[i] = clamp_floor(sanitise(t + row[1] * r + row[2] * p), floor);
            }
            self.last_motors = m;
            return m;
        }

        // RANK-3 allocation over the three HEALTHY rotors (v1.114). Reusing
        // the 4-rotor rows with one rotor zeroed breaks the zero-sum of each
        // torque column, so the collective leaks into roll/pitch — a
        // parasitic moment ≈ `collective` toward the dead corner that the
        // reduced-attitude law can only fight from a growing tilt (proven by
        // `rotor_out_parasitic_moment_diagnostic`; it is what tipped the gz
        // recovery into a flip). Instead SOLVE the 3×3 system for the healthy
        // commands that produce exactly (collective, roll, pitch), yaw free:
        // this kills the diagonal-opposite rotor and drives the through-CoM
        // pair — pure lift, zero parasitic tilt, controlled yaw spin.
        let h = [(failed + 1) % 4, (failed + 2) % 4, (failed + 3) % 4];
        // Collective SUM target over the healthy rotors: 3·t keeps the
        // average healthy command at the per-rotor baseline `t` and — unlike
        // targeting the full 4·t hover collective — leaves every healthy
        // rotor headroom to swing for ROLL/PITCH authority rather than
        // pinning them saturated (attitude authority > altitude hold in a
        // rotor-out; the residual lift deficit is an honest controlled
        // descent the altitude loop rides down).
        let c = 3.0 * t;
        let a = [
            [1.0, 1.0, 1.0],
            [MIXER_X[h[0]][1], MIXER_X[h[1]][1], MIXER_X[h[2]][1]],
            [MIXER_X[h[0]][2], MIXER_X[h[1]][2], MIXER_X[h[2]][2]],
        ];
        // Split the allocation into a pure-COLLECTIVE base and a
        // zero-collective MOMENT delta (the solve is linear, so
        // `solve(c,r,p) = solve(c,0,0) + solve(0,r,p)`). The delta's
        // collective row is 0, so it never disturbs total lift — it only
        // redistributes for roll/pitch. Under saturation we then scale the
        // delta (not the base) so MOMENT DIRECTION and COLLECTIVE are both
        // preserved and a naive clamp cannot flip a moment's sign (the same
        // priority the nominal `mix_thrust_floor` gives collective over
        // torque). Singular/degenerate solve ⇒ safe zero allocation.
        let mut base = [0.0_f32; 4];
        let mut delta = [0.0_f32; 4];
        if let (Some(b), Some(d)) = (solve3(a, [c, 0.0, 0.0]), solve3(a, [0.0, r, p])) {
            for k in 0..3 {
                base[h[k]] = b[k];
                delta[h[k]] = d[k];
            }
        }
        let s = scale_to_fit(&base, &delta, floor);
        let mut m = [0.0_f32; 4];
        for i in 0..4 {
            if i != failed {
                m[i] = clamp_floor(sanitise(base[i] + s * delta[i]), floor);
            }
        }
        // failed rotor stays 0 (never allocated).
        self.last_motors = m;
        m
    }
}

/// Determinant of a 3×3 matrix (row-major), by cofactor expansion.
#[inline]
fn det3(a: [[f32; 3]; 3]) -> f32 {
    a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
}

/// Solve `A·x = rhs` (3×3) by Cramer's rule. Returns `None` when `A` is
/// singular or non-finite (|det| below eps) so the caller can fall back to a
/// safe zero allocation rather than emit NaNs. Used by the rotor-out
/// allocator to map (collective, roll, pitch) onto the healthy rotors.
#[inline]
fn solve3(a: [[f32; 3]; 3], rhs: [f32; 3]) -> Option<[f32; 3]> {
    let det = det3(a);
    if !det.is_finite() || libm_fabsf(det) < 1.0e-6 {
        return None;
    }
    let mut x = [0.0_f32; 3];
    for k in 0..3 {
        let mut ak = a;
        for (row, rk) in ak.iter_mut().zip(rhs.iter()) {
            row[k] = *rk;
        }
        x[k] = det3(ak) / det;
    }
    Some(x)
}

/// `|x|` without pulling a math crate into this `no_std` leaf (the sign bit
/// mask is exact and branch-free — this stays on the verified floor).
#[inline]
fn libm_fabsf(x: f32) -> f32 {
    f32::from_bits(x.to_bits() & 0x7fff_ffff)
}

/// Clamp `x` into `[lo, 1]`. Total over all f32: NaN and values below
/// `lo` map to `lo`, values above 1 map to 1. `lo` is assumed in
/// `[0, 1]` (the caller passes a sanitised + clamped floor).
#[inline]
fn clamp_floor(x: f32, lo: f32) -> f32 {
    if !x.is_finite() || x < lo {
        lo
    } else if x > 1.0 {
        1.0
    } else {
        x
    }
}

#[inline]
fn clamp01(x: f32) -> f32 {
    // Behaviour-identical to the manual form (NaN → NaN); the mixer
    // sanitises before this so NaN does not reach it.
    x.clamp(0.0, 1.0)
}

#[inline]
fn sanitise(x: f32) -> f32 {
    if !x.is_finite() { 0.0 } else { x }
}

/// Largest scale `s ∈ [0,1]` keeping `base[i] + s·delta[i] ∈ [floor,1]`
/// for every motor (the per-group desaturation step). Returns 0 if a
/// constraint is already violated at s=0 or the result is non-finite.
///
/// The Kani contract below is proven for ALL finite inputs by
/// `verify_scale_to_fit_contract`, and `verify_mix_priority_bound` uses
/// the proven contract in place of this body (#429): the precondition is
/// checked at each call site, the postcondition is what the caller gets.
#[cfg_attr(
    kani,
    kani::requires(
        base.iter().all(|b| b.is_finite())
            && delta.iter().all(|d| d.is_finite())
            && floor.is_finite()
    )
)]
#[cfg_attr(kani, kani::ensures(|s: &f32| s.is_finite() && *s >= 0.0 && *s <= 1.0))]
fn scale_to_fit(base: &[f32; 4], delta: &[f32; 4], floor: f32) -> f32 {
    const EPS: f32 = 1.0e-6;
    let mut s = 1.0_f32;
    for i in 0..4 {
        let di = delta[i];
        let b = base[i];
        if di > EPS {
            let lim = (1.0 - b) / di;
            if lim < s {
                s = lim;
            }
        } else if di < -EPS {
            let lim = (b - floor) / (-di);
            if lim < s {
                s = lim;
            }
        }
    }
    if s < 0.0 || !s.is_finite() { 0.0 } else { s }
}

/// Sum the per-axis torque produced by a motor-command vector,
/// using the same mixer matrix in reverse. Useful for verifying
/// MIX-P03 in tests — given a motor command, what torque ratio
/// did the airframe actually experience? Sign per axis only.
pub fn motors_to_torque_signs(motors: [f32; 4]) -> [f32; 3] {
    let mut t = [0.0_f32; 3];
    for i in 0..4 {
        t[0] += MIXER_X[i][1] * motors[i];
        t[1] += MIXER_X[i][2] * motors[i];
        t[2] += MIXER_X[i][3] * motors[i];
    }
    t
}

/// Maximum rotor count the airframe-agnostic allocator supports.
pub const MAX_ROTORS: usize = 8;

/// Airframe-agnostic control allocator (v0.34 — the "build into any drone"
/// seam). Holds an N×4 mixing matrix — rows are rotors, columns are the
/// `[thrust, roll, pitch, yaw]` effectiveness of each rotor — plus an active
/// rotor count `n`. The control stack above it is unchanged; only the matrix
/// (= the airframe geometry) changes between quad / hexa / coax.
///
/// The allocation is the SAME two-step algorithm the hardwired
/// [`QuadMixer::mix`] is verified for, generalized to `n` rotors: compute the
/// per-rotor command from the matrix, subtract any over-unity excess from all
/// rotors (preserving torque ratios, sacrificing collective thrust), then
/// clamp to `[0, 1]`. Unused rows (i ≥ n) are zero, so they stay 0 ∈ [0,1].
#[derive(Clone, Copy)]
pub struct MixerN {
    mix: [[f32; 4]; MAX_ROTORS],
    n: usize,
}

impl MixerN {
    /// Build from an explicit matrix + active count (`n` clamped to MAX).
    pub const fn new(mix: [[f32; 4]; MAX_ROTORS], n: usize) -> Self {
        let n = if n > MAX_ROTORS { MAX_ROTORS } else { n };
        MixerN { mix, n }
    }

    /// Active rotor count.
    pub fn n(&self) -> usize {
        self.n
    }

    /// Quad-X — bit-identical to the hardwired `MIXER_X` (the equivalence the
    /// generalization is gated on: same drone, same numbers).
    pub fn quad_x() -> Self {
        let mut mix = [[0.0_f32; 4]; MAX_ROTORS];
        let mut i = 0;
        while i < 4 {
            mix[i] = MIXER_X[i];
            i += 1;
        }
        MixerN { mix, n: 4 }
    }

    /// Hexa-X — 6 rotors at 60° spacing, alternating CW/CCW spin (the
    /// Betaflight/PX4 HEX_X layout), derived from geometry.
    pub fn hexa_x() -> Self {
        // Rotors every 60° from +30° (so none sits on the roll/pitch axis),
        // alternating spin. (angle from +x toward +y, ccw?)
        Self::from_geometry(&[
            (deg(30.0), true),
            (deg(90.0), false),
            (deg(150.0), true),
            (deg(210.0), false),
            (deg(270.0), true),
            (deg(330.0), false),
        ])
    }

    /// Derive the mixing matrix from rotor geometry: each rotor is `(angle
    /// from +x toward +y in rad, ccw?)`. thrust = 1; roll = −sin θ; pitch =
    /// cos θ; yaw = +1 if ccw else −1. The roll/pitch columns are normalized
    /// so the peak |·| over rotors is 1 — matching the hand-tuned `MIXER_X`
    /// scale, so `from_geometry(quad-X angles)` reproduces it.
    pub fn from_geometry(rotors: &[(f32, bool)]) -> Self {
        let n = if rotors.len() > MAX_ROTORS {
            MAX_ROTORS
        } else {
            rotors.len()
        };
        let mut mix = [[0.0_f32; 4]; MAX_ROTORS];
        // First pass: raw roll/pitch, track peaks for normalization.
        let mut peak_r = 0.0_f32;
        let mut peak_p = 0.0_f32;
        for (i, &(theta, _)) in rotors.iter().take(n).enumerate() {
            let roll = -relay_math::sinf(theta);
            let pitch = relay_math::cosf(theta);
            mix[i][1] = roll;
            mix[i][2] = pitch;
            if roll.abs() > peak_r {
                peak_r = roll.abs();
            }
            if pitch.abs() > peak_p {
                peak_p = pitch.abs();
            }
        }
        let sr = if peak_r > 1e-6 { 1.0 / peak_r } else { 1.0 };
        let sp = if peak_p > 1e-6 { 1.0 / peak_p } else { 1.0 };
        for (i, &(_, ccw)) in rotors.iter().take(n).enumerate() {
            mix[i][0] = 1.0; // thrust
            mix[i][1] *= sr;
            mix[i][2] *= sp;
            mix[i][3] = if ccw { 1.0 } else { -1.0 }; // yaw
        }
        MixerN { mix, n }
    }

    /// Allocate `n` rotor commands ∈ [0,1] from a body torque + collective
    /// thrust. Same algorithm as [`QuadMixer::mix`], generalized.
    pub fn mix(&self, torque_body: [f32; 3], thrust: f32) -> [f32; MAX_ROTORS] {
        let t = sanitise(thrust);
        let r = sanitise(torque_body[0]);
        let p = sanitise(torque_body[1]);
        let y = sanitise(torque_body[2]);

        let mut m = [0.0_f32; MAX_ROTORS];
        for (mi, row) in m.iter_mut().zip(self.mix.iter()) {
            *mi = sanitise(row[0] * t + row[1] * r + row[2] * p + row[3] * y);
        }

        // Step 1: de-saturate — if any rotor exceeds 1, subtract the excess
        // from all rotors (preserve torque ratios, sacrifice collective).
        let mut max = m[0];
        for &v in &m[1..] {
            if v > max {
                max = v;
            }
        }
        if max > 1.0 {
            let excess = max - 1.0;
            for v in m.iter_mut() {
                *v -= excess;
            }
        }

        // Step 2: clamp to [0,1] (motors can't push reverse; NaN → 0).
        for v in m.iter_mut() {
            *v = clamp01(*v);
        }
        m
    }

    /// Forward effectiveness — the wrench `[thrust, roll, pitch, yaw]` actually
    /// produced by a set of rotor commands: `wrench = Mᵀ·motors` (each rotor's
    /// contribution summed). The dual of [`mix`] (which maps wrench → motors);
    /// the round-trip realises a commanded wrench up to per-axis effectiveness
    /// (the closed-loop hexa/quad demo uses this as the plant's input map).
    pub fn achieved_wrench(&self, motors: &[f32; MAX_ROTORS]) -> [f32; 4] {
        let mut w = [0.0_f32; 4];
        for (row, &mi) in self.mix.iter().zip(motors.iter()) {
            let mi = sanitise(mi);
            for k in 0..4 {
                w[k] += row[k] * mi;
            }
        }
        w
    }
}

#[inline]
fn deg(d: f32) -> f32 {
    d * core::f32::consts::PI / 180.0
}

// ─── Kani bounded-model-checking harnesses ──────────────────────────
//
// The mixer is f32-based, so the verified-engine pattern's integer-only
// Verus track can't discharge its bounds (Verus is used for the i32/i64
// engines precisely because SMT float reasoning is impractical there).
// Kani (CBMC) bit-blasts floats, so it is the correct mechanical oracle
// for the MIX-P05 thrust-floor *bound* invariant. Run: `cargo kani`.
#[cfg(kani)]
mod kani_proofs {
    use super::*;

    /// MIX-P05: thrust-floor invariant. For any finite torque and a
    /// thrust ≥ floor (floor ∈ [0, 1]), every motor output lands in
    /// `[floor, 1]` and is finite — the rate loop can never starve a
    /// motor below the reserved floor. (Hard guarantee via
    /// `clamp_floor`; this harness proves it over the float domain.)
    #[kani::proof]
    fn verify_mix_thrust_floor_bound() {
        let floor: f32 = kani::any();
        kani::assume(floor.is_finite() && floor >= 0.0 && floor <= 1.0);
        let thrust: f32 = kani::any();
        kani::assume(thrust.is_finite());
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        kani::assume(r.is_finite() && p.is_finite() && y.is_finite());

        let mut m = QuadMixer::new();
        let out = m.mix_thrust_floor([r, p, y], thrust, floor);
        for &v in out.iter() {
            assert!(v.is_finite());
            assert!(v >= floor);
            assert!(v <= 1.0);
        }
    }

    /// MIX-P05 corollary: even with non-finite (NaN/inf) inputs the
    /// output stays finite + in `[floor, 1]` — total, panic-free.
    #[kani::proof]
    fn verify_mix_thrust_floor_total() {
        let floor: f32 = kani::any();
        kani::assume(floor.is_finite() && floor >= 0.0 && floor <= 1.0);
        let thrust: f32 = kani::any();
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        let mut m = QuadMixer::new();
        let out = m.mix_thrust_floor([r, p, y], thrust, floor);
        for &v in out.iter() {
            assert!(v.is_finite());
            assert!(v >= floor);
            assert!(v <= 1.0);
        }
    }

    /// `scale_to_fit`'s contract, for ALL finite `base`, `delta`, `floor`:
    /// the scale is finite and in `[0, 1]`, and no operation in the body
    /// produces NaN. Kani's float checks on the four divisions live here.
    #[kani::proof_for_contract(super::scale_to_fit)]
    fn verify_scale_to_fit_contract() {
        let base: [f32; 4] = kani::any();
        let delta: [f32; 4] = kani::any();
        let floor: f32 = kani::any();
        let _ = super::scale_to_fit(&base, &delta, floor);
    }

    /// MIX-P06: the priority-desaturation mix holds the SAME bound — every
    /// motor ∈ [floor,1] and finite for ANY (incl. non-finite) input.
    ///
    /// Compositional (#429). Monolithic, this harness was one ~800k-clause
    /// instance whose second solve stalled for 43–126 min on CI runners
    /// while passing in seconds elsewhere — a solver heavy tail, seven times
    /// in about 31 hours. `stub_verified` replaces both `scale_to_fit` calls
    /// with its contract proven in `verify_scale_to_fit_contract`: Kani
    /// ASSERTS the precondition (finite arguments) at each call site and
    /// assumes only the proven postcondition. The bound is therefore shown
    /// for every scale in `[0, 1]`, a superset of what `scale_to_fit` returns,
    /// in about half the clauses. Needs Kani's unstable `function-contracts`
    /// and `stubbing` features, enabled for this crate in its Cargo.toml.
    #[kani::proof]
    #[kani::stub_verified(super::scale_to_fit)]
    fn verify_mix_priority_bound() {
        let floor: f32 = kani::any();
        kani::assume(floor.is_finite() && floor >= 0.0 && floor <= 1.0);
        let thrust: f32 = kani::any();
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        let mut m = QuadMixer::new();
        let out = m.mix_priority([r, p, y], thrust, floor);
        for &v in out.iter() {
            assert!(v.is_finite());
            assert!(v >= floor);
            assert!(v <= 1.0);
        }
    }

    /// MIX-P07: airmode mix holds the bound — every motor ∈ [idle,1] and
    /// finite for ANY (incl. non-finite) input.
    #[kani::proof]
    fn verify_mix_airmode_bound() {
        let idle: f32 = kani::any();
        kani::assume(idle.is_finite() && idle >= 0.0 && idle <= 1.0);
        let thrust: f32 = kani::any();
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        let mut m = QuadMixer::new();
        let out = m.mix_airmode([r, p, y], thrust, idle);
        for &v in out.iter() {
            assert!(v.is_finite());
            assert!(v >= idle);
            assert!(v <= 1.0);
        }
    }

    /// MIX-P08 (v0.26): the reconfigured single-rotor-out allocator. For
    /// ANY input and ANY failed index < 4, the failed rotor is EXACTLY 0
    /// and every healthy rotor ∈ [floor,1] and finite — the bounded
    /// actuator contract still holds after reconfiguration. (The
    /// rank-deficiency is handled upstream by relinquishing yaw; here we
    /// prove the allocator output set stays safe.)
    #[kani::proof]
    fn verify_mix_rotor_out_bound() {
        let failed: usize = kani::any();
        kani::assume(failed < 4);
        let floor: f32 = kani::any();
        kani::assume(floor.is_finite() && floor >= 0.0 && floor <= 1.0);
        let thrust: f32 = kani::any();
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        let mut m = QuadMixer::new();
        let out = m.mix_rotor_out(failed, [r, p, y], thrust, floor);
        for i in 0..4 {
            assert!(out[i].is_finite());
            if i == failed {
                assert!(out[i] == 0.0); // failed rotor pinned OFF
            } else {
                assert!(out[i] >= floor); // healthy rotors stay in [floor,1]
                assert!(out[i] <= 1.0);
            }
        }
    }

    /// MIX-P09 (airframe-agnostic): for ANY mixing matrix (any airframe) and
    /// ANY finite torque/thrust, every rotor command the generic allocator
    /// emits is finite and in [0,1] — the "build into any drone" bound. The
    /// final clamp01 is split from the matrix arithmetic so this is a
    /// comparison-only proof.
    #[kani::proof]
    fn verify_mixern_outputs_in_unit_interval() {
        let mut mat = [[0.0_f32; 4]; MAX_ROTORS];
        let mut i = 0;
        while i < MAX_ROTORS {
            let mut j = 0;
            while j < 4 {
                let e: f32 = kani::any();
                kani::assume(e.is_finite() && e >= -8.0 && e <= 8.0);
                mat[i][j] = e;
                j += 1;
            }
            i += 1;
        }
        let n: usize = kani::any();
        kani::assume(n <= MAX_ROTORS);
        let mixer = MixerN::new(mat, n);
        // Realistic command domain (the controller never emits 1e38-scale
        // torque/thrust): bound the magnitudes so the matrix multiply cannot
        // overflow to ±∞ (and thence ∞−∞ = NaN). Within this the bound holds.
        let thrust: f32 = kani::any();
        let r: f32 = kani::any();
        let p: f32 = kani::any();
        let y: f32 = kani::any();
        kani::assume(thrust.is_finite() && thrust.abs() <= 1.0e3);
        kani::assume(r.is_finite() && r.abs() <= 1.0e3);
        kani::assume(p.is_finite() && p.abs() <= 1.0e3);
        kani::assume(y.is_finite() && y.abs() <= 1.0e3);
        let out = mixer.mix([r, p, y], thrust);
        let mut k = 0;
        while k < MAX_ROTORS {
            assert!(out[k].is_finite());
            assert!(out[k] >= 0.0 && out[k] <= 1.0);
            k += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// MIX-P06: under saturation, the priority mix preserves roll/pitch
    /// authority by sacrificing yaw — vs the uniform-scale mix which cuts
    /// both. This is what protects tilt/position-hold from the weak yaw
    /// loop (the v0.25 fix).
    #[test]
    fn mix_p06_priority_preserves_roll_over_yaw() {
        let torque = [0.3, 0.0, 0.8]; // big yaw + moderate roll
        let (thrust, floor) = (0.7_f32, 0.3_f32);
        let prio = QuadMixer::new().mix_priority(torque, thrust, floor);
        let uni = QuadMixer::new().mix_thrust_floor(torque, thrust, floor);
        for &v in prio.iter() {
            assert!(v >= floor - 1e-6 && v <= 1.0 + 1e-6, "bound: {v}");
        }
        let roll_prio = motors_to_torque_signs(prio)[0].abs();
        let roll_uni = motors_to_torque_signs(uni)[0].abs();
        assert!(
            roll_prio >= roll_uni - 1e-6,
            "priority should preserve >= roll than uniform: {roll_prio} vs {roll_uni}"
        );
    }

    /// Without saturation, the priority mix passes the full torque through
    /// (yaw not sacrificed when there's headroom).
    #[test]
    fn mix_p06_no_saturation_passthrough() {
        let torque = [0.05, 0.05, 0.05];
        let out = QuadMixer::new().mix_priority(torque, 0.6, 0.3);
        let tq = motors_to_torque_signs(out);
        // all three axes retain their commanded sign (non-zero).
        assert!(
            tq[2].abs() > 1e-3,
            "yaw preserved when unsaturated: {:?}",
            tq
        );
    }

    /// MIX-P07: airmode preserves the YAW differential where the priority
    /// mixer sacrifices it — under a saturating yaw command, airmode keeps
    /// more yaw torque (it moves collective instead of scaling yaw to 0).
    #[test]
    fn mix_p07_airmode_preserves_yaw_vs_floor() {
        let torque = [0.0, 0.0, 0.6]; // pure yaw, would push motors below floor
        let (thrust, idle) = (0.55_f32, 0.2_f32);
        let air = QuadMixer::new().mix_airmode(torque, thrust, idle);
        let prio = QuadMixer::new().mix_priority(torque, thrust, idle);
        for &v in air.iter() {
            assert!(v >= idle - 1e-6 && v <= 1.0 + 1e-6, "airmode bound: {v}");
        }
        let yaw_air = motors_to_torque_signs(air)[2].abs();
        let yaw_prio = motors_to_torque_signs(prio)[2].abs();
        assert!(
            yaw_air >= yaw_prio - 1e-6,
            "airmode should preserve >= yaw than priority: {yaw_air} vs {yaw_prio}"
        );
        assert!(
            yaw_air > 1e-3,
            "airmode keeps real yaw authority: {yaw_air}"
        );
    }

    /// MIX-P08 (v0.26): single-rotor-out allocator pins the failed rotor to
    /// 0, keeps the healthy three in [floor,1], and relinquishes yaw (a yaw
    /// command does not change the healthy outputs).
    #[test]
    fn mix_p08_rotor_out_pins_failed_and_bounds_healthy() {
        let (thrust, floor) = (0.6_f32, 0.15_f32);
        for failed in 0..4 {
            let out = QuadMixer::new().mix_rotor_out(failed, [0.1, -0.1, 0.5], thrust, floor);
            assert_eq!(
                out[failed], 0.0,
                "failed rotor {failed} must be OFF: {out:?}"
            );
            for (i, &v) in out.iter().enumerate() {
                if i != failed {
                    assert!(
                        v >= floor && v <= 1.0,
                        "healthy rotor {i} out of [floor,1]: {v}"
                    );
                }
            }
            // Yaw is relinquished: the same command with a different yaw must
            // produce identical healthy outputs.
            let out_noyaw =
                QuadMixer::new().mix_rotor_out(failed, [0.1, -0.1, -9.0], thrust, floor);
            for i in 0..4 {
                assert!(
                    (out[i] - out_noyaw[i]).abs() < 1e-6,
                    "yaw should not affect rotor {i}"
                );
            }
        }
    }

    #[test]
    fn mix_p01_zero_command_gives_thrust_only() {
        let mut m = QuadMixer::new();
        let r = m.mix([0.0, 0.0, 0.0], 0.5);
        for v in r.iter() {
            assert!(
                (v - 0.5).abs() < 1.0e-6,
                "all motors should equal thrust at zero torque, got {:?}",
                r
            );
        }
    }

    #[test]
    fn mix_p02_outputs_in_unit_interval() {
        // Throw arbitrary commands at it; every output stays in [0, 1].
        let mut mixer = QuadMixer::new();
        for &t in &[0.0_f32, 0.1, 0.5, 0.9, 1.0, 1.5, -0.5] {
            for &r in &[-1.0_f32, -0.5, 0.0, 0.5, 1.0] {
                let m = mixer.mix([r, r, r], t);
                for v in m.iter() {
                    assert!(
                        (0.0..=1.0).contains(v),
                        "motor out of bounds: t={} r={} -> {:?}",
                        t,
                        r,
                        m
                    );
                }
            }
        }
    }

    #[test]
    fn mix_p03_pure_roll_drives_diagonal_motor_pairs_opposite() {
        // +roll command (right wing down) → right-side motors (M1, M2)
        // less thrust than left-side (M3, M4).
        let mut m = QuadMixer::new();
        let r = m.mix([0.5, 0.0, 0.0], 0.5);
        assert!(
            r[0] < r[2],
            "M1 (right) must be less than M3 (left): {:?}",
            r
        );
        assert!(
            r[1] < r[3],
            "M2 (right) must be less than M4 (left): {:?}",
            r
        );
    }

    #[test]
    fn mix_p03_pure_pitch_drives_front_and_back_motors_opposite() {
        // +pitch (nose up) → front motors (M1, M4) more, back (M2, M3) less.
        let mut m = QuadMixer::new();
        let r = m.mix([0.0, 0.5, 0.0], 0.5);
        assert!(
            r[0] > r[1],
            "M1 (front) must be greater than M2 (back): {:?}",
            r
        );
        assert!(
            r[3] > r[2],
            "M4 (front) must be greater than M3 (back): {:?}",
            r
        );
    }

    #[test]
    fn mix_p03_pure_yaw_drives_cw_and_ccw_pairs_opposite() {
        // +yaw (rotate CW from above) → CW motors (M1, M3) less, CCW (M2, M4) more.
        let mut m = QuadMixer::new();
        let r = m.mix([0.0, 0.0, 0.5], 0.5);
        assert!(r[0] < r[1], "CW M1 must be less than CCW M2: {:?}", r);
        assert!(r[2] < r[3], "CW M3 must be less than CCW M4: {:?}", r);
    }

    #[test]
    fn high_thrust_with_torque_saturates_gracefully() {
        // Thrust near max with a torque command would push some motor
        // above 1.0. Mixer must shift the bus down, not clip torque.
        let mut m = QuadMixer::new();
        let r = m.mix([0.5, 0.0, 0.0], 1.0);
        // Maximum motor must be 1.0 (the excess was absorbed).
        let max = r.iter().fold(0.0_f32, |a, &v| a.max(v));
        assert!((max - 1.0).abs() < 1.0e-6 || max <= 1.0);
        // Direction sign preserved: M3 still > M1 (left > right).
        assert!(r[2] > r[0]);
    }

    #[test]
    fn nan_input_does_not_propagate() {
        let mut m = QuadMixer::new();
        let r = m.mix([f32::NAN, 0.0, 0.0], 0.5);
        for v in r.iter() {
            assert!(v.is_finite(), "NaN propagated: {:?}", r);
        }
        let r2 = m.mix([0.0, 0.0, 0.0], f32::NAN);
        for v in r2.iter() {
            assert!(v.is_finite());
        }
    }

    #[test]
    fn negative_thrust_clipped_to_zero() {
        let mut m = QuadMixer::new();
        let r = m.mix([0.0, 0.0, 0.0], -0.5);
        for v in r.iter() {
            assert_eq!(*v, 0.0, "negative thrust should clip to 0, got {:?}", r);
        }
    }

    #[test]
    fn mix_p08_rotor_out_zero_torque_has_no_parasitic_moment() {
        // MIX-P08 (v1.114): the rank-3 rotor-out allocator must NOT inject a
        // parasitic roll/pitch moment at zero commanded torque. The naive
        // "zero the failed rotor, keep the 4-rotor rows" allocation produced
        // roll≈+collective / pitch≈−collective toward the dead corner (the
        // gz-flip cause); the solved allocation produces ~0.
        let mut m = QuadMixer::new();
        let thrust = 0.585_f32; // gz hover collective
        for failed in 0..4 {
            let motors = m.mix_rotor_out(failed, [0.0, 0.0, 0.0], thrust, 0.0);
            assert_eq!(motors[failed], 0.0, "failed rotor {failed} must be OFF");
            let tq = motors_to_torque_signs(motors);
            assert!(
                libm_fabsf(tq[0]) < 1.0e-3 && libm_fabsf(tq[1]) < 1.0e-3,
                "parasitic moment for failed={failed}: motors={motors:?} \
                 roll={} pitch={}",
                tq[0],
                tq[1],
            );
        }
    }

    #[test]
    fn mix_p08_rotor_out_preserves_moment_direction() {
        // The solved allocation realises the COMMANDED roll/pitch when
        // feasible, and under saturation produces `s·(roll,pitch)` for some
        // `s ∈ [0,1]` — same DIRECTION, never overshooting or flipping sign
        // (the base+delta / scale_to_fit split, mirroring `mix_thrust_floor`).
        let mut m = QuadMixer::new();
        let thrust = 0.5_f32;
        let (rc, pc) = (0.1_f32, -0.08_f32);
        for failed in 0..4 {
            let motors = m.mix_rotor_out(failed, [rc, pc, 0.3], thrust, 0.0);
            let tq = motors_to_torque_signs(motors);
            // Parallel to the command (produced × command = 0) ⇒ direction kept.
            let cross = tq[0] * pc - tq[1] * rc;
            assert!(
                libm_fabsf(cross) < 1.0e-3,
                "failed={failed}: produced moment ({},{}) not parallel to \
                 command ({rc},{pc}) — motors={motors:?}",
                tq[0],
                tq[1],
            );
            // No overshoot on either axis, and correct sign.
            assert!(
                tq[0] * rc >= -1.0e-6 && libm_fabsf(tq[0]) <= libm_fabsf(rc) + 1.0e-3,
                "failed={failed}: roll {} overshoots/flips command {rc}",
                tq[0],
            );
            assert!(
                tq[1] * pc >= -1.0e-6 && libm_fabsf(tq[1]) <= libm_fabsf(pc) + 1.0e-3,
                "failed={failed}: pitch {} overshoots/flips command {pc}",
                tq[1],
            );
        }
    }

    #[test]
    fn mix_p08_rotor_out_small_command_is_exact() {
        // A small command in a FEASIBLE direction (the yaw spin rotates the
        // 3-rotor authority cone, so only one side is reachable at a time)
        // must be realised EXACTLY (s=1). failed=0 loses M0(FR); the naturally
        // -off rotor is M2(BL), and a +roll/−pitch command raises it, staying
        // interior.
        let mut m = QuadMixer::new();
        let motors = m.mix_rotor_out(0, [0.05, -0.05, 0.2], 0.5, 0.0);
        let tq = motors_to_torque_signs(motors);
        assert!(
            libm_fabsf(tq[0] - 0.05) < 1.0e-3 && libm_fabsf(tq[1] + 0.05) < 1.0e-3,
            "small feasible command not exact: produced roll={} pitch={} \
             (motors={motors:?})",
            tq[0],
            tq[1],
        );
    }

    #[test]
    fn mix_p05_thrust_floor_never_starves_collective() {
        // Aggressive torque at hover thrust: attitude-priority `mix`
        // would steal thrust; `mix_thrust_floor` keeps every motor
        // ≥ floor.
        let mut m = QuadMixer::new();
        let floor = 0.4_f32;
        let out = m.mix_thrust_floor([1.0, 1.0, 0.5], 0.5, floor);
        for v in out.iter() {
            assert!(*v >= floor - 1.0e-6, "motor below floor: {:?}", out);
            assert!(*v <= 1.0 + 1.0e-6, "motor above 1: {:?}", out);
        }
    }

    #[test]
    fn mix_p05_collective_preserved_under_pure_torque() {
        // Torque columns are zero-sum → mean motor (collective) equals
        // thrust regardless of torque magnitude.
        let mut m = QuadMixer::new();
        for &thr in &[0.4_f32, 0.5, 0.7] {
            for &tq in &[0.0_f32, 0.3, 1.0, 5.0] {
                let out = m.mix_thrust_floor([tq, 0.0, 0.0], thr, 0.3);
                let mean = (out[0] + out[1] + out[2] + out[3]) / 4.0;
                assert!(
                    (mean - thr.max(0.3)).abs() < 1.0e-5,
                    "collective drifted: thr={thr} tq={tq} mean={mean} out={out:?}"
                );
            }
        }
    }

    #[test]
    fn mix_p05_direction_preserved() {
        // Scaling torque preserves its sign/direction (just smaller).
        let mut m = QuadMixer::new();
        let out = m.mix_thrust_floor([0.5, 0.0, 0.0], 0.5, 0.3);
        assert!(out[2] > out[0], "left>right roll dir lost: {:?}", out);
        assert!(out[3] > out[1], "left>right roll dir lost: {:?}", out);
    }

    // ── v0.34 airframe-agnostic allocator ────────────────────────────────

    /// The generic allocator configured for quad-X is BIT-IDENTICAL to the
    /// hardwired QuadMixer — the equivalence the generalization is gated on.
    #[test]
    fn mixern_quad_x_equals_hardwired() {
        let genx = MixerN::quad_x();
        assert_eq!(genx.n(), 4);
        let cases = [
            ([0.0, 0.0, 0.0], 0.5),
            ([0.2, -0.1, 0.05], 0.6),
            ([-0.3, 0.3, -0.2], 0.8),
            ([0.9, 0.9, 0.9], 0.9), // saturating
        ];
        for (tau, thr) in cases {
            let g = genx.mix(tau, thr);
            let h = QuadMixer::new().mix(tau, thr);
            for i in 0..4 {
                assert_eq!(g[i], h[i], "rotor {i} differs: gen {g:?} vs hw {h:?}");
            }
        }
    }

    /// from_geometry(quad-X angles) reproduces the hand-tuned MIXER_X matrix.
    #[test]
    #[allow(clippy::needless_range_loop)] // index used in failure messages
    fn mixern_from_geometry_reproduces_quad_matrix() {
        let g = MixerN::from_geometry(&[
            (deg(45.0), false),  // front-right CW
            (deg(135.0), true),  // back-right CCW
            (deg(225.0), false), // back-left CW
            (deg(315.0), true),  // front-left CCW
        ]);
        for i in 0..4 {
            for j in 0..4 {
                assert!(
                    (g.mix[i][j] - MIXER_X[i][j]).abs() < 1e-5,
                    "entry [{i}][{j}]: {} vs {}",
                    g.mix[i][j],
                    MIXER_X[i][j]
                );
            }
        }
    }

    /// Hexa-X: at zero torque every one of the 6 rotors carries the same
    /// (collective) command — rotational symmetry of a balanced airframe.
    #[test]
    #[allow(clippy::needless_range_loop)] // index used in failure messages
    fn mixern_hexa_zero_torque_is_uniform() {
        let h = MixerN::hexa_x();
        assert_eq!(h.n(), 6);
        let out = h.mix([0.0, 0.0, 0.0], 0.5);
        for i in 0..6 {
            assert!((out[i] - 0.5).abs() < 1e-4, "rotor {i} = {} ≠ 0.5", out[i]);
        }
        // rotors 6,7 are inactive → zero.
        assert_eq!(out[6], 0.0);
        assert_eq!(out[7], 0.0);
    }

    /// Hexa-X resolves a pure yaw command using its 6 rotors (CW vs CCW
    /// split), staying in [0,1].
    #[test]
    #[allow(clippy::needless_range_loop)] // index used in failure messages
    fn mixern_hexa_yaw_uses_spin_split() {
        let h = MixerN::hexa_x();
        let out = h.mix([0.0, 0.0, 0.15], 0.5);
        // CCW rotors (yaw col +1) rise, CW (−1) fall; all bounded.
        for i in 0..6 {
            assert!(
                out[i] >= 0.0 && out[i] <= 1.0,
                "rotor {i} out of range: {}",
                out[i]
            );
        }
        // net yaw sign preserved: hexa CCW rotors are 0,2,4 (yaw col +1),
        // CW are 1,3,5 (−1); a +yaw command biases the CCW group up.
        let ccw = (out[0] + out[2] + out[4]) / 3.0;
        let cw = (out[1] + out[3] + out[5]) / 3.0;
        assert!(
            ccw > cw,
            "positive yaw should bias CCW rotors up: ccw {ccw} cw {cw}"
        );
    }

    use proptest::prelude::*;

    proptest! {
        /// MIX-P09: the generic allocator is total — any airframe matrix and
        /// any commands give finite rotor outputs in [0,1].
        #[test]
        fn mixern_outputs_bounded(
            entries in proptest::collection::vec(-8.0_f32..8.0, 32),
            n in 0usize..=MAX_ROTORS,
            tau in proptest::array::uniform3(-5.0_f32..5.0),
            thrust in -2.0_f32..2.0,
        ) {
            let mut mat = [[0.0_f32; 4]; MAX_ROTORS];
            for i in 0..MAX_ROTORS {
                for j in 0..4 {
                    mat[i][j] = entries[i * 4 + j];
                }
            }
            let mixer = MixerN::new(mat, n);
            let out = mixer.mix(tau, thrust);
            for v in out {
                prop_assert!(v.is_finite() && (0.0..=1.0).contains(&v));
            }
        }
    }

    proptest! {
        /// MIX-P05: for thrust ∈ [floor, 1], every motor stays in
        /// [floor, 1] under any finite torque — the thrust floor holds.
        #[test]
        fn mix_p05_property_floor_holds(
            floor in 0.0_f32..0.8,
            extra in 0.0_f32..0.2,
            roll in -5.0_f32..5.0,
            pitch in -5.0_f32..5.0,
            yaw in -5.0_f32..5.0,
        ) {
            let thrust = (floor + extra).min(1.0);
            let mut m = QuadMixer::new();
            let out = m.mix_thrust_floor([roll, pitch, yaw], thrust, floor);
            for v in out.iter() {
                prop_assert!(v.is_finite());
                prop_assert!(*v >= floor - 1.0e-4, "below floor {floor}: {out:?}");
                prop_assert!(*v <= 1.0 + 1.0e-4, "above 1: {out:?}");
            }
        }

        /// Outputs always in [0, 1] for any finite input.
        #[test]
        fn mix_p02_property(
            thrust in -2.0_f32..2.0,
            roll in -2.0_f32..2.0,
            pitch in -2.0_f32..2.0,
            yaw in -2.0_f32..2.0,
        ) {
            let mut m = QuadMixer::new();
            let r = m.mix([roll, pitch, yaw], thrust);
            for v in r.iter() {
                prop_assert!((0.0..=1.0).contains(v));
                prop_assert!(v.is_finite());
            }
        }

        /// MIX-P03: signs of torque-direction preserved under
        /// saturation (when at most one axis commanded).
        #[test]
        fn mix_p03_property_single_axis(
            roll in -0.5_f32..0.5,
            thrust in 0.3_f32..0.7,
        ) {
            let mut m = QuadMixer::new();
            let out = m.mix([roll, 0.0, 0.0], thrust);
            // Effective roll torque sign should match input sign.
            let t = motors_to_torque_signs(out);
            if roll > 0.05 {
                prop_assert!(t[0] > 0.0, "roll positive but t[0]={}", t[0]);
            } else if roll < -0.05 {
                prop_assert!(t[0] < 0.0);
            }
        }
    }
}

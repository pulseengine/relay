//! Kani proofs for the reference-vector codec and checker (REFVEC-P01,
//! obligations RV-01..RV-06 on relay#376).
//!
//! Records are proved one at a time over their exact length, plus one harness
//! with a symbolic length; the CRC itself is outside the proofs (its value is a
//! symbolic `digest_ok`) and is covered by relay-primitives and the file tests.
//! Finiteness and equality are judged here on integers, not by the checker's
//! own `is_finite` / `to_bits` calls.

use crate::refvec::*;

fn finite(bits: u32) -> bool {
    (bits >> 23) & 0xff != 0xff
}

fn bits_at(b: &[u8], at: usize) -> u32 {
    (b[at] as u32) | (b[at + 1] as u32) << 8 | (b[at + 2] as u32) << 16 | (b[at + 3] as u32) << 24
}

/// RV-01: total for every byte string up to one record, and a success never
/// claims more bytes than it was given.
#[kani::proof]
#[kani::unwind(82)]
fn parse_is_total_for_any_length() {
    let buf: [u8; 1 + 72] = kani::any();
    // Every length 0..=73: no assume, the u8 range covers the modulus.
    let len = kani::any::<u8>() as usize % (buf.len() + 1);
    let r = parse_record(&buf[..len]);
    if let Ok((_, used)) = r {
        assert!(used >= 1 && used <= len);
    }
    kani::cover!(r.is_ok(), "a short record parses");
    kani::cover!(len == buf.len(), "the longest input is tried");
    kani::cover!(
        r == Err(RefVecError::Truncated),
        "a short record is refused"
    );
    kani::cover!(
        matches!(r, Err(RefVecError::UnknownKind { .. })),
        "an unknown kind is refused"
    );
}

/// RV-01, RV-03: a full tick record parses without panic, and only if all 16
/// nav slots and, after a control tick, all 5 control floats are finite.
#[kani::proof]
#[kani::unwind(24)]
fn a_parsed_tick_holds_only_finite_outputs() {
    let mut buf: [u8; 1 + TICK_LEN] = kani::any();
    buf[0] = 1;
    let r = parse_record(&buf);
    if r.is_ok() {
        let slot = kani::any::<u8>() as usize % 16;
        assert!(finite(bits_at(&buf, 1 + 86 + slot * 4)));
        if buf[1 + 150] == 1 {
            let m = kani::any::<u8>() as usize % 4;
            assert!(finite(bits_at(&buf, 1 + 151 + m * 4)));
            assert!(finite(bits_at(&buf, 1 + 168)));
        }
    }
    kani::cover!(r.is_ok() && buf[1 + 150] == 1, "a control tick parses");
    kani::cover!(r.is_ok() && buf[1 + 150] == 0, "a keep-warm tick parses");
    kani::cover!(
        matches!(r, Err(RefVecError::NonFinite { .. })),
        "a non-finite output is refused"
    );
}

/// RV-02: any other layout version is refused as exactly that, whatever the
/// rest of the header holds.
#[kani::proof]
#[kani::unwind(34)]
fn another_layout_is_refused_first() {
    let mut h: [u8; FILE_HEADER_LEN] = kani::any();
    h[..4].copy_from_slice(&MAGIC);
    let layout = u16::from_le_bytes([h[4], h[5]]);
    let r = decode_header(&h);
    if layout != 1 {
        assert!(r == Err(RefVecError::BadLayout { got: layout }));
    }
    if let Ok(d) = &r {
        assert!(d.ticks >= 2000);
    }
    kani::cover!(layout != 1, "another layout is tried");
    kani::cover!(r.is_ok(), "a header of this layout decodes");
}

/// RV-03, RV-04 for nav-state: `Match` iff every slot is finite and identical;
/// any non-finite slot on either side is `NonFinite`.
#[kani::proof]
#[kani::unwind(18)]
fn nav_match_means_identical_finite_bits() {
    let e: [u32; 16] = kani::any();
    let a: [u32; 16] = kani::any();
    let r = check_nav(&e.map(f32::from_bits), &a.map(f32::from_bits));
    let mut all_finite = true;
    let mut same = true;
    for i in 0..16 {
        all_finite &= finite(e[i]) && finite(a[i]);
        same &= e[i] == a[i];
    }
    assert!(matches!(r, Err(RefVecError::NonFinite { .. })) == !all_finite);
    assert!((r == Ok(Verdict::Match)) == (all_finite && same));
    if let Ok(Verdict::Diff { slot }) = r {
        assert!(slot < 16 && e[slot] != a[slot]);
    }
    kani::cover!(r == Ok(Verdict::Match), "a match");
    kani::cover!(matches!(r, Ok(Verdict::Diff { .. })), "a difference");
    kani::cover!(r.is_err(), "a non-finite slot");
}

/// RV-03, RV-04 for control-output.
#[kani::proof]
#[kani::unwind(6)]
fn control_match_means_identical_finite_bits() {
    let e: [u32; 5] = kani::any();
    let a: [u32; 5] = kani::any();
    let (ef, af): (bool, bool) = (kani::any(), kani::any());
    let (er, ar): (u8, u8) = (kani::any(), kani::any());
    let out = |b: &[u32; 5], flying, failed_rotor| ControlOutput {
        motors: [
            f32::from_bits(b[0]),
            f32::from_bits(b[1]),
            f32::from_bits(b[2]),
            f32::from_bits(b[3]),
        ],
        flying,
        max_motor: f32::from_bits(b[4]),
        failed_rotor,
    };
    let r = check_control(&out(&e, ef, er), &out(&a, af, ar));
    let mut all_finite = true;
    let mut same = ef == af && er == ar;
    for i in 0..5 {
        all_finite &= finite(e[i]) && finite(a[i]);
        same &= e[i] == a[i];
    }
    assert!(matches!(r, Err(RefVecError::NonFinite { .. })) == !all_finite);
    assert!((r == Ok(Verdict::Match)) == (all_finite && same));
    kani::cover!(r == Ok(Verdict::Match), "a match");
    kani::cover!(
        matches!(r, Ok(Verdict::Diff { slot: 6 })),
        "only the rotor differs"
    );
    kani::cover!(r.is_err(), "a non-finite slot");
}

/// RV-05: from any state a tick is accepted iff it is the next index and the
/// declared count is not used up; a refusal changes nothing.
#[kani::proof]
fn a_tick_is_accepted_only_in_sequence() {
    let before = Progress {
        seen: kani::any(),
        want: kani::any(),
    };
    let got: u32 = kani::any();
    let mut p = before;
    let r = p.tick(got);
    assert!(r.is_ok() == (got == before.seen && before.seen < before.want));
    assert!(p.want == before.want);
    if r.is_ok() {
        assert!(p.seen == got + 1);
    } else {
        assert!(p == before);
    }
    kani::cover!(r.is_ok(), "a tick is accepted");
    kani::cover!(
        r == Err(RefVecError::ExtraTick),
        "a surplus tick is refused"
    );
    kani::cover!(
        matches!(r, Err(RefVecError::BadTick { .. })),
        "an out-of-order tick is refused"
    );
}

/// RV-06: complete iff the count, the digest and the end all agree.
#[kani::proof]
fn complete_only_with_every_tick_and_the_digest() {
    let p = Progress {
        seen: kani::any(),
        want: kani::any(),
    };
    let digest_ok: bool = kani::any();
    let trailing: usize = kani::any();
    let r = p.finish(digest_ok, trailing);
    assert!(r.is_ok() == (p.seen == p.want && digest_ok && trailing == 0));
    kani::cover!(r.is_ok(), "a complete file");
    kani::cover!(r == Err(RefVecError::BadDigest), "a bad digest");
    kani::cover!(
        matches!(r, Err(RefVecError::MissingTicks { .. })),
        "missing ticks"
    );
}

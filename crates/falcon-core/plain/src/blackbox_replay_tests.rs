extern crate std;
use super::blackbox_backend::*;
use super::*;
use relay_log::blackbox::{BlockLog, REC_TICK, TICK_MAX, TickRecord, scan};
use std::vec::Vec;

struct VecLog(Vec<u8>);
impl BlockLog for VecLog {
    fn append(&mut self, r: &[u8]) -> Result<(), relay_log::blackbox::MediaRejected> {
        self.0.extend_from_slice(r);
        Ok(())
    }
}

fn fly_and_log(n_ticks: usize) -> (Vec<TickRecord>, f32) {
    let dt = 0.004f32;
    let level = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut plant = SimBackend::new(level, dt).with_pathology(Pathology {
        gyro_white: 0.004,
        gps_noise: 0.08,
        ..Default::default()
    });
    plant.baro_enabled = true;
    plant.baro_noise = 0.05;
    plant.rot_drag = 0.02;
    let mut core = FlightCore::new(0.5, 1.0 / dt);
    core.set_altitude(-2.0);
    let mut b = LoggingBackend::new(&mut plant, VecLog(Vec::new()), TICK_MAX);
    for _ in 0..n_ticks {
        core.step(&mut b);
        let est = core.state();
        let cov = core.cov_summary();
        b.finish_tick(&est, cov);
    }
    assert_eq!(b.writer.dropped, 0, "no silent budget drops in the fixture");
    let bytes = b.writer.into_inner().0;
    let mut ticks = Vec::new();
    let (cnt, used) = scan(&bytes, |r| {
        assert_eq!(r.rec_type, REC_TICK);
        ticks.push(TickRecord::decode(r.payload).expect("total decode"));
    });
    assert_eq!(cnt, n_ticks);
    assert_eq!(used, bytes.len());
    (ticks, dt)
}

/// LOG-P03's oracle: the PRODUCTION core, replayed from a recorded log,
/// reproduces the logged estimator trajectory f32-BIT-EXACTLY. Every
/// recorded flight is thereby a regression fixture — an estimator change
/// that alters any replayed state is a measured diff, not an opinion.
#[test]
fn blackbox_replay_reproduces_estimator_bit_exactly() {
    let (ticks, dt) = fly_and_log(1500);
    let mut replayed = FlightCore::new(0.5, 1.0 / dt);
    replayed.set_altitude(-2.0);
    let mut rb = ReplayBackend::new(&ticks, dt);
    let mut checked = 0usize;
    while !rb.done() {
        replayed.step(&mut rb);
        let est = replayed.state();
        let t = rb.current().unwrap();
        assert_eq!(
            est.q.map(f32::to_bits),
            t.est_q.map(f32::to_bits),
            "q tick {checked}"
        );
        assert_eq!(
            est.v.map(f32::to_bits),
            t.est_v.map(f32::to_bits),
            "v tick {checked}"
        );
        assert_eq!(
            est.p.map(f32::to_bits),
            t.est_p.map(f32::to_bits),
            "p tick {checked}"
        );
        assert_eq!(
            replayed.cov_summary().map(f32::to_bits),
            t.cov.map(f32::to_bits),
            "cov tick {checked}"
        );
        rb.advance();
        checked += 1;
    }
    assert_eq!(checked, 1500);
    // Determinism: a SECOND replay of the same log is identical too.
    let mut again = FlightCore::new(0.5, 1.0 / dt);
    again.set_altitude(-2.0);
    let mut rb2 = ReplayBackend::new(&ticks, dt);
    for t in &ticks {
        again.step(&mut rb2);
        assert_eq!(again.state().p.map(f32::to_bits), t.est_p.map(f32::to_bits));
        rb2.advance();
    }
}

/// Every output a tick record carries, as bits: q, v, p, cov, motors.
fn recorded_bits(t: &TickRecord) -> [u32; 17] {
    let mut out = [0; 17];
    let all = t.est_q.iter().chain(&t.est_v).chain(&t.est_p);
    for (o, v) in out.iter_mut().zip(all.chain(&t.cov).chain(&t.motors)) {
        *o = v.to_bits();
    }
    out
}

/// Replay `ticks` into a fresh core; the first (tick, slot) that differs.
fn first_difference(ticks: &[TickRecord]) -> Option<(usize, usize)> {
    let dt = 0.004f32;
    // `1.0 / dt`, not 250.0: the two differ in f32, and the recorder used this.
    let mut core = FlightCore::new(0.5, 1.0 / dt);
    core.set_altitude(-2.0);
    let mut rb = ReplayBackend::new(ticks, dt);
    for (i, t) in ticks.iter().enumerate() {
        core.step(&mut rb);
        let est = core.state();
        let now = TickRecord {
            est_q: est.q,
            est_v: est.v,
            est_p: est.p,
            cov: core.cov_summary(),
            motors: rb.motors,
            ..*t
        };
        let (now, logged) = (recorded_bits(&now), recorded_bits(t));
        if let Some(slot) = (0..17).find(|&s| now[s] != logged[s]) {
            return Some((i, slot));
        }
        rb.advance();
    }
    None
}

/// The committed fixture. A missing or damaged file fails: a gate without its
/// reference has checked nothing.
fn golden_ticks() -> Vec<TickRecord> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests-data/golden-v1118.bblog");
    let bytes = std::fs::read(path).expect("the golden log is committed and must be readable");
    let mut ticks = Vec::new();
    let (_, used) = scan(&bytes, |r| {
        if r.rec_type == REC_TICK {
            ticks.push(TickRecord::decode(r.payload).expect("golden decodes"));
        }
    });
    assert_eq!(used, bytes.len(), "golden log has a torn tail");
    assert_eq!(ticks.len(), 500, "golden log length");
    ticks
}

/// GOLDEN-LOG regression gate: replay the checked-in fixture recorded on
/// a past build; the core must still reproduce ITS logged estimator state,
/// covariance summary and motor commands bit-exactly. A behavior change fails
/// here until the golden is DELIBERATELY regenerated (run the ignored
/// `regen_golden_log` and commit the diff — a reviewed act, per LOG-P03).
#[test]
fn golden_log_replay_regression() {
    assert_eq!(
        first_difference(&golden_ticks()),
        None,
        "(tick, slot of q v p cov motors) changed vs the golden log — if intended, regenerate deliberately"
    );
}

/// The gate can fail in every slot: one ULP at the first, middle and last tick
/// is reported at exactly that tick and slot.
#[test]
fn golden_log_gate_sees_one_ulp_in_every_slot() {
    let golden = golden_ticks();
    for at in [0, 250, 499] {
        for slot in 0..17 {
            let mut bad = golden.clone();
            let t = &mut bad[at];
            let v = match slot {
                0..4 => &mut t.est_q[slot],
                4..7 => &mut t.est_v[slot - 4],
                7..10 => &mut t.est_p[slot - 7],
                10..13 => &mut t.cov[slot - 10],
                _ => &mut t.motors[slot - 13],
            };
            *v = f32::from_bits(v.to_bits() ^ 1);
            assert_eq!(first_difference(&bad), Some((at, slot)));
        }
    }
}

/// LOG-P02's full record set on the SUPERVISED stack: a boot record
/// (param snapshot), per-tick records via the LoggingBackend, and EVENT
/// records on every mode transition — all scanning back intact.
#[test]
fn supervised_flight_logs_boot_ticks_and_events() {
    use relay_fsm::Event;
    use relay_log::blackbox::{REC_BOOT, REC_EVENT, encode_boot, encode_event};
    let dt = 0.002f32;
    let level = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut plant = SimBackend::new(level, dt);
    plant.ground_contact = true;
    let mut sup = FlightSupervisor::new([0.0, 0.0, 0.0], 50.0, 2.0, 14.0);
    let mut b = LoggingBackend::new(&mut plant, VecLog(Vec::new()), 256);
    // Boot record: schema version + a representative param snapshot.
    let mut buf = [0u8; 128];
    let n = encode_boot(&mut buf, 1, &[(*b"MC_ROLL_P\0\0\0\0\0\0\0", 6.5)]).unwrap();
    b.writer.begin_tick();
    b.writer.append(&buf[..n]);
    sup.command(Event::Arm, true, true);
    sup.command(Event::RequestTakeoff, true, true);
    let mut last_mode = sup.mode();
    // 8000 steps @ 2 ms = 16 s — enough for Takeoff → Loiter (the same
    // horizon the supervised-landing siblings use).
    for _ in 0..8000 {
        sup.step(&mut b);
        let est = sup.state();
        b.finish_tick(&est, [0.0; 3]);
        if sup.mode() != last_mode {
            last_mode = sup.mode();
            let mut eb = [0u8; 16];
            let n = encode_event(&mut eb, last_mode as u8, 0.0);
            b.writer.append(&eb[..n]);
        }
    }
    let bytes = b.writer.into_inner().0;
    let (mut boots, mut ticks, mut events) = (0, 0, 0);
    let (_, used) = scan(&bytes, |r| match r.rec_type {
        REC_BOOT => boots += 1,
        REC_TICK => ticks += 1,
        REC_EVENT => events += 1,
        _ => {}
    });
    assert_eq!(used, bytes.len(), "no torn tail");
    assert_eq!(boots, 1);
    assert_eq!(ticks, 8000);
    assert!(
        events >= 1,
        "mode transitions must appear as events (got {events})"
    );
}

/// Writes the golden fixture (deliberate, reviewed regeneration only).
#[test]
#[ignore]
fn regen_golden_log() {
    let dt = 0.004f32;
    let level = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut plant = SimBackend::new(level, dt).with_pathology(Pathology {
        gyro_white: 0.004,
        gps_noise: 0.08,
        ..Default::default()
    });
    plant.baro_enabled = true;
    plant.baro_noise = 0.05;
    plant.rot_drag = 0.02;
    let mut core = FlightCore::new(0.5, 1.0 / dt);
    core.set_altitude(-2.0);
    let mut b = LoggingBackend::new(&mut plant, VecLog(Vec::new()), TICK_MAX);
    for _ in 0..500 {
        core.step(&mut b);
        let est = core.state();
        let cov = core.cov_summary();
        b.finish_tick(&est, cov);
    }
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/tests-data");
    std::fs::create_dir_all(dir).unwrap();
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests-data/golden-v1118.bblog");
    std::fs::write(path, &b.writer.inner().0).unwrap();
    std::eprintln!("golden written: {path}");
}

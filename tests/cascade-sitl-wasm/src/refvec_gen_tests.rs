use super::*;
use crate::refvec_wasm::{WasmControl, WasmEstimator};

fn ticks(file: &[u8]) -> Vec<Tick> {
    let mut r = Reader::open(file).unwrap();
    let mut out = Vec::new();
    while let Some(rec) = r.next_record().unwrap() {
        if let Record::Tick(t) = rec {
            out.push(t);
        }
    }
    out
}

/// Rewrite every record through `edit` (None drops it) and reseal, so only the
/// replay can notice the change.
fn rewrite(file: &[u8], mut edit: impl FnMut(Record) -> Option<Record>) -> Vec<u8> {
    let mut r = Reader::open(file).unwrap();
    let mut out = encode_header(r.header()).to_vec();
    let mut b = [0; MAX_RECORD_LEN];
    while let Some(rec) = r.next_record().unwrap() {
        if let Some(rec) = edit(rec) {
            let n = encode_record(&mut b, &rec);
            out.extend_from_slice(&b[..n]);
        }
    }
    let t = encode_trailer(&out);
    out.extend_from_slice(&t);
    out
}

/// RV-11: the file alone reproduces both streams, each half on its own, and
/// recording is deterministic.
#[test]
fn each_half_replays_from_the_file_alone() {
    for s in SCENARIOS {
        let f = record(s, [0; 32]);
        assert_eq!(f, record(s, [0; 32]), "{s:?} is not deterministic");
        let e = replay_estimator(&f, &mut NativeEstimator::default()).unwrap();
        let c = replay_control(&f, &mut NativeControl::default()).unwrap();
        println!("{s:?}: nav ticks_compared={e} control ticks_compared={c} diffs=0");
        assert!(e >= 2000);
    }
}

/// RV-10: the vectors move. A hover-only file fails this.
#[test]
fn every_published_slot_is_excited() {
    for s in SCENARIOS {
        let t = ticks(&record(s, [0; 32]));
        for slot in 0..16 {
            let first = t[0].nav[slot].to_bits();
            assert!(
                t.iter().any(|t| t.nav[slot].to_bits() != first),
                "{s:?}: {} never changes",
                NAV_FIELDS[slot]
            );
        }
        let c: Vec<_> = t.iter().filter_map(|t| t.control).collect();
        assert!(
            c.iter().any(|c| c.motors[0] != c.motors[1]),
            "{s:?}: motors equal"
        );
        assert!(
            t.iter().any(|t| t.in_flight == Some(true)),
            "{s:?}: never in flight"
        );
        assert!(
            t.iter().any(|t| t.control.is_none()),
            "{s:?}: never kept warm"
        );
        assert!(t.iter().any(|t| t.nav[9] < -1.5), "{s:?}: never climbed");
        let isolated = c.iter().any(|c| c.failed_rotor == 0);
        assert_eq!(isolated, s == Scenario::RotorOut, "{s:?}: rotor isolation");
    }
    let t = ticks(&record(Scenario::Mission, [0; 32]));
    assert!(
        t.iter().any(|t| t.nav[7] > 2.0),
        "the follow target was not flown"
    );
}

/// RV-09: one ULP in any slot, or one flag, at the first, middle and last tick
/// of every stream is reported. Counted, so a skipped case is visible.
#[test]
fn every_one_ulp_change_is_killed() {
    let (mut planted, mut killed) = (0, 0);
    let ulp = |v: &mut f32| *v = f32::from_bits(v.to_bits() ^ 1);
    for s in SCENARIOS {
        let f = record(s, [0; 32]);
        let t = ticks(&f);
        let pick = |v: Vec<u32>| [v[0], v[v.len() / 2], v[v.len() - 1]];
        for at in pick(t.iter().map(|t| t.tick).collect()) {
            for slot in 0..16 {
                let bad = rewrite(&f, |mut r| {
                    if let Record::Tick(t) = &mut r {
                        if t.tick == at {
                            ulp(&mut t.nav[slot]);
                        }
                    }
                    Some(r)
                });
                planted += 1;
                let e = replay_estimator(&bad, &mut NativeEstimator::default());
                killed += e.is_err_and(|e| {
                    e.to_string() == format!("tick {at}: nav-state {} differs", NAV_FIELDS[slot])
                }) as u32;
            }
        }
        for at in pick(
            t.iter()
                .filter(|t| t.control.is_some())
                .map(|t| t.tick)
                .collect(),
        ) {
            for slot in 0..7 {
                let bad = rewrite(&f, |mut r| {
                    if let Record::Tick(Tick {
                        tick,
                        control: Some(c),
                        ..
                    }) = &mut r
                    {
                        if *tick == at {
                            match slot {
                                0..4 => ulp(&mut c.motors[slot]),
                                4 => c.flying = !c.flying,
                                5 => ulp(&mut c.max_motor),
                                _ => c.failed_rotor = if c.failed_rotor == 1 { 2 } else { 1 },
                            }
                        }
                    }
                    Some(r)
                });
                planted += 1;
                let e = replay_control(&bad, &mut NativeControl::default());
                killed += e.is_err_and(|e| {
                    e.to_string()
                        == format!("tick {at}: control-output {} differs", CONTROL_FIELDS[slot])
                }) as u32;
            }
        }
    }
    println!("planted={planted} killed={killed}");
    assert_eq!((planted, killed), (3 * 3 * (16 + 7), planted));
}

/// RV-11 control: without its side calls the file no longer reproduces the
/// control stream.
#[test]
fn a_file_without_the_side_calls_diverges() {
    let f = record(Scenario::Mission, [0; 32]);
    for (name, drop) in [
        (
            "set-position",
            (|r| matches!(r, Record::SetPosition(_))) as fn(&Record) -> bool,
        ),
        ("set-landing", |r| matches!(r, Record::SetLanding(_))),
        ("calibration", |r| {
            matches!(r, Record::ControlCalibration(_))
        }),
        ("configure", |r| matches!(r, Record::ControlConfigure(_))),
    ] {
        let bad = rewrite(&f, |r| (!drop(&r)).then_some(r));
        assert_ne!(bad, f, "{name}: nothing to drop");
        assert!(
            replay_control(&bad, &mut NativeControl::default()).is_err(),
            "{name} dropped and not noticed"
        );
    }
}

/// RV-07: the deployed halves reproduce every recorded bit. Needs the built
/// components; scripts/split-differential.sh runs it.
#[test]
#[ignore = "needs CASCADE_ESTIMATOR_WASM and CASCADE_CONTROL_WASM"]
fn wasm_halves_replay_every_vector() {
    let env = |k: &str| std::env::var(k).unwrap_or_else(|_| panic!("{k} is not set"));
    let (est, ctl) = (env("CASCADE_ESTIMATOR_WASM"), env("CASCADE_CONTROL_WASM"));
    let mut cfg = wasmtime::Config::new();
    cfg.wasm_component_model(true);
    let engine = wasmtime::Engine::new(&cfg).unwrap();
    let mut total = 0;
    for s in SCENARIOS {
        let f = record(s, [0; 32]);
        total += replay_estimator(&f, &mut WasmEstimator::load(&engine, &est).unwrap()).unwrap();
        replay_control(&f, &mut WasmControl::load(&engine, &ctl).unwrap()).unwrap();

        // Control: one ULP in the last tick of each stream, through the same
        // components, must be reported.
        let last = Reader::open(&f).unwrap().header().ticks - 1;
        let bad = rewrite(&f, |mut r| {
            if let Record::Tick(t) = &mut r {
                if t.tick == last {
                    t.nav[0] = f32::from_bits(t.nav[0].to_bits() ^ 1);
                }
            }
            Some(r)
        });
        let e = replay_estimator(&bad, &mut WasmEstimator::load(&engine, &est).unwrap());
        assert!(e.is_err(), "{s:?}: a planted nav change was not reported");
        let last = ticks(&f)
            .iter()
            .rfind(|t| t.control.is_some())
            .unwrap()
            .tick;
        let bad = rewrite(&f, |mut r| {
            if let Record::Tick(Tick {
                tick,
                control: Some(c),
                ..
            }) = &mut r
            {
                if *tick == last {
                    c.motors[0] = f32::from_bits(c.motors[0].to_bits() ^ 1);
                }
            }
            Some(r)
        });
        let e = replay_control(&bad, &mut WasmControl::load(&engine, &ctl).unwrap());
        assert!(e.is_err(), "{s:?}: a planted motor change was not reported");
    }
    println!("ticks_compared={total} diffs=0");
    assert!(total >= 6000);
}

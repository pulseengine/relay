use super::*;
use crate::refvec_wasm::{WasmControl, WasmEstimator};
use falcon_core::blackbox_backend::ReplayBackend;
use falcon_core::FlightCore;
use relay_log::blackbox::{scan, TickRecord, REC_TICK};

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

/// The v1.118 flight log, 500 ticks of hover. falcon-core's
/// `golden_log_replay_regression` shows that the one-piece core reproduces it.
fn old_log() -> Vec<TickRecord> {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../crates/falcon-core/tests-data/golden-v1118.bblog"
    );
    let bytes = std::fs::read(path).expect("the old log is committed and must be readable");
    let mut out = Vec::new();
    let (_, used) = scan(&bytes, |r| {
        if r.rec_type == REC_TICK {
            out.push(TickRecord::decode(r.payload).expect("the old log decodes"));
        }
    });
    assert_eq!(
        (used, out.len()),
        (bytes.len(), 500),
        "the old log is whole"
    );
    out
}

/// Feed `core_log` to the one-piece core and `split_log` to the two halves;
/// the first tick at which the nav-state or a motor command differs.
fn first_split_difference(
    core_log: &[TickRecord],
    split_log: &[TickRecord],
    est: &mut dyn EstimatorHalf,
    ctl: &mut dyn ControlHalf,
) -> Option<usize> {
    let dt = 0.004f32;
    // As the recorder of the old log set it up.
    let mut core = FlightCore::new(0.5, 1.0 / dt);
    core.set_altitude(-2.0);
    ctl.set_position([0.0, 0.0, -2.0]).unwrap();
    let mut core_in = ReplayBackend::new(core_log, dt);
    let mut split_in = ReplayBackend::new(split_log, dt);
    let mut flying = false;
    for i in 0..core_log.len() {
        core.step(&mut core_in);
        let f = to_wire(&SeamFrame::read(&mut split_in));
        let nav = est.tick(&f, Some(flying)).unwrap();
        let out = ctl.tick(&nav, &f).unwrap();
        flying = out.flying;
        if nav.map(f32::to_bits) != nav_array(&core.state()).map(f32::to_bits)
            || out.motors.map(f32::to_bits) != core_in.motors.map(f32::to_bits)
        {
            return Some(i);
        }
        core_in.advance();
        split_in.advance();
    }
    None
}

/// The old log's inputs as the seam carries them: without the barometer.
fn old_log_at_the_seam() -> Vec<TickRecord> {
    let mut log = old_log();
    assert!(log.iter().all(|t| t.baro.is_some() && t.pos.is_some()));
    log.iter_mut().for_each(|t| t.baro = None);
    log
}

/// RV-08: on the inputs of the old log the two halves compute what the
/// one-piece core computes, bit for bit. The seam carries no barometer, so both
/// sides fly without it, and the logged OUTPUTS are not reproduced here.
#[test]
fn the_halves_match_the_core_on_the_old_log() {
    let log = old_log_at_the_seam();
    let diff = |core: &[TickRecord], split: &[TickRecord]| {
        let (mut e, mut c) = (NativeEstimator::default(), NativeControl::default());
        first_split_difference(core, split, &mut e, &mut c)
    };
    assert_eq!(diff(&log, &log), None);
    // Controls: the barometer on one side only, and 0.001 rad/s more on one
    // gyro axis at the first, a middle and the last tick. (The last bit of a
    // gyro value is too small a change: it can round away.)
    assert_eq!(diff(&old_log(), &log), Some(0));
    for at in [0, 250, 499] {
        let mut bad = log.clone();
        bad[at].gyro[0] += 0.001;
        assert_eq!(diff(&log, &bad), Some(at), "gyro changed at tick {at}");
    }
}

/// RV-08 for the deployed halves; scripts/split-differential.sh runs it.
#[test]
#[ignore = "needs CASCADE_ESTIMATOR_WASM and CASCADE_CONTROL_WASM"]
fn wasm_halves_match_the_core_on_the_old_log() {
    let env = |k: &str| std::env::var(k).unwrap_or_else(|_| panic!("{k} is not set"));
    let (est, ctl) = (env("CASCADE_ESTIMATOR_WASM"), env("CASCADE_CONTROL_WASM"));
    let mut cfg = wasmtime::Config::new();
    cfg.wasm_component_model(true);
    let engine = wasmtime::Engine::new(&cfg).unwrap();
    let diff = |core: &[TickRecord], split: &[TickRecord]| {
        let mut e = WasmEstimator::load(&engine, &est).unwrap();
        let mut c = WasmControl::load(&engine, &ctl).unwrap();
        first_split_difference(core, split, &mut e, &mut c)
    };
    let log = old_log_at_the_seam();
    assert_eq!(diff(&log, &log), None);
    let mut bad = log.clone();
    bad[499].gyro[0] += 0.001;
    assert_eq!(diff(&log, &bad), Some(499));
}

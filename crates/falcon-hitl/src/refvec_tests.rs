extern crate std;
use super::*;
use std::{vec, vec::Vec};

const N: u32 = MIN_TICKS;

fn header(ticks: u32) -> FileHeader {
    FileHeader {
        scenario: 3,
        ticks,
        component_sha256: [0xA5; 32],
    }
}

fn control() -> ControlOutput {
    ControlOutput {
        motors: [0.5, 0.25, 2.0, 4.0],
        flying: true,
        max_motor: 4.0,
        failed_rotor: 0xFF,
    }
}

fn tick(i: u32) -> Tick {
    let mut nav = [0.0; 16];
    for (k, v) in nav.iter_mut().enumerate() {
        *v = i as f32 + k as f32 * 0.125;
    }
    Tick {
        tick: i,
        in_flight: [None, Some(false), Some(true)][i as usize % 3],
        sensors: WireSensorFrame {
            imu: [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            dt_s: 0.004,
            position_ned: (i % 5 == 0).then_some([1.0, -2.0, 3.0]),
            motor_rpm: Some([1, -2, 3, -4]),
            battery_v: Some(16.8),
            ..Default::default()
        },
        nav,
        control: (i % 4 != 0).then(control),
    }
}

fn push(out: &mut Vec<u8>, r: &Record) {
    let mut b = [0; MAX_RECORD_LEN];
    let n = encode_record(&mut b, r);
    out.extend_from_slice(&b[..n]);
}

fn seal(mut body: Vec<u8>) -> Vec<u8> {
    let t = encode_trailer(&body);
    body.extend_from_slice(&t);
    body
}

fn side_calls() -> Vec<Record> {
    let cal = WireCalibration {
        gyro_bias: [0.1, 0.2, 0.3],
        accel_bias: [0.4, 0.5, 0.6],
        accel_scale: [1.0, 1.1, 1.2],
        mag_offset: [7.0, 8.0, 9.0],
        mag_scale: [1.3, 1.4, 1.5],
        mag_offdiag: [0.01, 0.02, 0.03],
    };
    vec![
        Record::EstimatorConfigure(None),
        Record::EstimatorConfigure(Some([1.0, 2.0, 3.0])),
        Record::ControlConfigure(None),
        Record::ControlConfigure(Some([1.0, 2.0, 3.0, 4.0, 5.0])),
        Record::EstimatorCalibration(cal),
        Record::ControlCalibration(cal),
        Record::SetPosition([1.0, 2.0, -3.0]),
        Record::SetLanding(true),
        Record::SetLanding(false),
        Record::RearmFdi,
    ]
}

/// Header, the side calls, then `ticks` ticks. Returns the unsealed body and
/// every record boundary.
fn body(declared: u32, ticks: u32) -> (Vec<u8>, Vec<usize>, Vec<Record>) {
    let mut out = encode_header(&header(declared)).to_vec();
    let mut cuts = vec![out.len()];
    let mut records = side_calls();
    records.extend((0..ticks).map(|i| Record::Tick(tick(i))));
    for r in &records {
        push(&mut out, r);
        cuts.push(out.len());
    }
    (out, cuts, records)
}

fn read_all(buf: &[u8]) -> Result<Vec<Record>, RefVecError> {
    let mut r = Reader::open(buf)?;
    let mut out = Vec::new();
    while let Some(x) = r.next_record()? {
        out.push(x);
    }
    Ok(out)
}

#[test]
fn a_file_reads_back_as_written() {
    let (b, _, records) = body(N, N);
    assert_eq!(read_all(&seal(b)).unwrap(), records);
}

/// RV-13: bytes written by hand from the layout table, not by the encoder.
#[test]
fn hand_written_bytes_decode_to_the_named_fields() {
    let mut h = vec![b'F', b'R', b'V', b'C', 1, 0, 9, 0, 0xD0, 0x07, 0, 0];
    h.extend(0u8..32);
    let got = decode_header(&h).unwrap();
    assert_eq!((got.scenario, got.ticks), (9, 2000));
    assert_eq!(got.component_sha256[31], 31);
    assert_eq!(encode_header(&got).to_vec(), h);

    let mut b = vec![1u8]; // kind: tick
    b.extend([0x02, 0x01, 0, 0]); // tick 258
    b.push(2); // in-flight = some(true)
    let mut sensor = [0u8; 81];
    sensor[26..28].copy_from_slice(&[0x80, 0x3F]); // dt-s = 1.0
    sensor[76] = 1; // battery-v present
    sensor[79..81].copy_from_slice(&[0x00, 0x40]); // battery-v = 2.0
    b.extend(sensor);
    // nav-state: qw=1 qx=2 qy=3 qz=4 vel=5,6,7 pos=8,9,10 bg=11,12,13 ba=14,15,16
    for top in [
        0x3F80u16, 0x4000, 0x4040, 0x4080, 0x40A0, 0x40C0, 0x40E0, 0x4100, 0x4110, 0x4120, 0x4130,
        0x4140, 0x4150, 0x4160, 0x4170, 0x4180,
    ] {
        b.extend([0, 0, top as u8, (top >> 8) as u8]);
    }
    b.push(1); // flight-control.tick
    for top in [0x3F00u16, 0x3F80, 0x4000, 0x4080] {
        b.extend([0, 0, top as u8, (top >> 8) as u8]); // m1..m4 = 0.5 1 2 4
    }
    b.push(1); // flying
    b.extend([0, 0, 0x80, 0x40]); // max-motor = 4
    b.push(3); // failed-rotor
    assert_eq!(b.len(), 1 + TICK_LEN);

    let (Parsed::Call(Record::Tick(t)), 174) = parse_record(&b).unwrap() else {
        panic!("not a tick of 174 bytes");
    };
    assert_eq!((t.tick, t.in_flight), (258, Some(true)));
    assert_eq!((t.sensors.dt_s, t.sensors.battery_v), (1.0, Some(2.0)));
    assert_eq!(t.nav, core::array::from_fn(|i| i as f32 + 1.0));
    let c = t.control.unwrap();
    assert_eq!(c.motors, [0.5, 1.0, 2.0, 4.0]);
    assert_eq!((c.flying, c.max_motor, c.failed_rotor), (true, 4.0, 3));
    let mut again = Vec::new();
    push(&mut again, &Record::Tick(t));
    assert_eq!(again, b);
}

/// Field names of `record name { .. }` in the WIT, comments skipped.
fn wit_fields(name: &str) -> Vec<std::string::String> {
    let wit = include_str!("../../../wit/falcon-cascade/cascade.wit");
    let start = wit.find(&std::format!("record {name} {{")).unwrap();
    let rec = &wit[start..];
    rec[rec.find('{').unwrap() + 1..rec.find('}').unwrap()]
        .lines()
        .filter(|l| !l.trim_start().starts_with("//"))
        .flat_map(|l| l.split(','))
        .filter_map(|f| f.split_once(':'))
        .map(|(n, _)| n.trim().into())
        .collect()
}

/// RV-13: slot order is the WIT's order.
#[test]
fn slot_names_follow_the_wit_records() {
    assert_eq!(wit_fields("nav-state"), NAV_FIELDS);
    let mut control = wit_fields("control-output");
    assert_eq!(control.pop().as_deref(), Some("status"));
    control.extend(wit_fields("control-status"));
    assert_eq!(control, CONTROL_FIELDS);
    assert_eq!(
        wit_fields("estimator-config"),
        ["pos-var", "process-floor-vel", "process-floor-pos"]
    );
    assert_eq!(
        wit_fields("control-config"),
        [
            "hover-thrust",
            "altitude-kp",
            "altitude-kd",
            "altitude-ki",
            "position-ki"
        ]
    );
}

/// RV-06: cut at every record boundary and at every byte of the last two
/// records; none of the prefixes is a complete file.
#[test]
fn every_truncation_is_refused() {
    let (b, mut cuts, _) = body(N, N);
    let full = seal(b);
    cuts.extend(full.len() - 1 - TRAILER_LEN - MAX_RECORD_LEN..full.len());
    cuts.extend(0..FILE_HEADER_LEN);
    for cut in cuts {
        assert_eq!(
            read_all(&full[..cut]),
            Err(RefVecError::Truncated),
            "cut {cut}"
        );
    }
}

/// RV-06: a short or long file with a VALID trailer is still refused.
#[test]
fn resealed_files_with_the_wrong_tick_count_are_refused() {
    let (b, _, _) = body(N, N - 1);
    assert_eq!(
        read_all(&seal(b)),
        Err(RefVecError::MissingTicks {
            seen: N - 1,
            want: N
        })
    );
    let (b, _, _) = body(N, N + 1);
    assert_eq!(read_all(&seal(b)), Err(RefVecError::ExtraTick));
    let (b, _, _) = body(N - 1, N - 1);
    assert_eq!(
        read_all(&seal(b)),
        Err(RefVecError::TooFewTicks { got: N - 1 })
    );
}

#[test]
fn damage_and_trailing_bytes_are_refused() {
    let (b, _, _) = body(N, N);
    let good = seal(b);
    // The low mantissa byte of the first tick's qw: still a finite, valid file.
    let first_tick = good.len() - 1 - TRAILER_LEN - N as usize * MAX_RECORD_LEN;
    let mut bad = good.clone();
    bad[first_tick + 1 + NAV_AT] ^= 1;
    assert_eq!(read_all(&bad), Err(RefVecError::BadDigest));
    let mut long = good;
    long.push(0);
    assert_eq!(read_all(&long), Err(RefVecError::TrailingBytes));
}

#[test]
fn a_skipped_or_repeated_tick_is_refused() {
    for (second, want) in [(0, 1), (2, 1)] {
        let mut b = encode_header(&header(N)).to_vec();
        push(&mut b, &Record::Tick(tick(0)));
        push(&mut b, &Record::Tick(tick(second)));
        assert_eq!(
            read_all(&b),
            Err(RefVecError::BadTick { got: second, want })
        );
    }
}

#[test]
fn another_layout_version_is_refused() {
    let mut h = encode_header(&header(N));
    h[4] = 2;
    h[8..].fill(0xFF);
    assert_eq!(decode_header(&h), Err(RefVecError::BadLayout { got: 2 }));
}

#[test]
fn keep_warm_carries_no_output() {
    let mut b = Vec::new();
    push(&mut b, &Record::Tick(tick(0)));
    assert_eq!(b[1 + CONTROL_AT], 0);
    b[1 + FAILED_ROTOR_AT] = 1;
    assert_eq!(
        parse_record(&b),
        Err(RefVecError::BadByte {
            offset: FAILED_ROTOR_AT,
            got: 1
        })
    );
}

/// One ULP, a sign of zero, or a flag in each slot in turn is a `Diff` there.
#[test]
fn every_single_slot_change_is_named() {
    let nav = tick(1).nav;
    assert_eq!(check_nav(&nav, &nav), Ok(Verdict::Match));
    for slot in 0..16 {
        let mut a = nav;
        a[slot] = f32::from_bits(a[slot].to_bits() + 1);
        assert_eq!(check_nav(&nav, &a), Ok(Verdict::Diff { slot }));
        a[slot] = f32::NAN;
        assert_eq!(
            check_nav(&nav, &a),
            Err(RefVecError::NonFinite { offset: slot })
        );
    }
    assert_eq!(
        check_nav(&[0.0; 16], &[-0.0; 16]),
        Ok(Verdict::Diff { slot: 0 })
    );

    let c = control();
    assert_eq!(check_control(&c, &c), Ok(Verdict::Match));
    for slot in 0..7 {
        let mut a = c;
        match slot {
            0..4 => a.motors[slot] = f32::from_bits(a.motors[slot].to_bits() + 1),
            4 => a.flying = !a.flying,
            5 => a.max_motor = f32::from_bits(a.max_motor.to_bits() + 1),
            _ => a.failed_rotor = 2,
        }
        assert_eq!(check_control(&c, &a), Ok(Verdict::Diff { slot }));
    }
}

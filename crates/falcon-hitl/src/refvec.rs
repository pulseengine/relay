//! Per-tick reference vectors at the estimator/control partition seam
//! (SWREQ-FALCON-REFVEC-P01, relay#376): the file codec and the checker.
//!
//! An integrator replays its own build of either partition against one file
//! per scenario and compares bit patterns. The file is the ordered log of
//! every call the `cascade-split` orchestrator makes into the two partitions,
//! so it is enough on its own: inputs, side calls and expected outputs.
//!
//! ONE RECORD PER TICK, because the orchestrator makes exactly one
//! `estimator.tick` and then exactly one `flight-control.tick` OR `keep-warm`,
//! on the same frame (falcon-core `split.rs`, `step` / `step_estimate_only`).
//! The nav-state in the record is both the estimator's expected output and the
//! control half's input, so each partition can be replayed alone.
//!
//! ## Layout 1 (little-endian, packed, no padding)
//!
//! Header, 44 bytes:
//!
//! | offset | size | field |
//! |---|---|---|
//! | 0 | 4 | magic `FRVC` |
//! | 4 | 2 | layout version, u16 |
//! | 6 | 1 | scenario id, u8 |
//! | 7 | 1 | reserved, 0 |
//! | 8 | 4 | tick count N, u32, at least 2000 |
//! | 12 | 32 | sha256 of the `cascade-split` component that produced the file |
//!
//! Then records: one kind byte and a payload of the kind's fixed length.
//!
//! | kind | call | payload |
//! |---|---|---|
//! | 1 | one tick | 173, below |
//! | 2 | `estimator.configure` | presence u8, pos-var, process-floor-vel, process-floor-pos |
//! | 3 | `flight-control.configure` | presence u8, hover-thrust, altitude-kp, -kd, -ki, position-ki |
//! | 4 | `estimator.configure-calibration` | 18 f32, the wire binding's `Calibration` payload |
//! | 5 | `flight-control.configure-calibration` | the same 18 f32 |
//! | 6 | `flight-control.set-position` | 3 f32 NED |
//! | 7 | `flight-control.set-landing` | u8, 0 or 1 |
//! | 8 | `flight-control.rearm-fdi` | empty |
//! | 127 | trailer, last in the file | CRC-32 (IEEE) of every byte before this record |
//!
//! Tick payload, 173 bytes:
//!
//! | offset | size | field |
//! |---|---|---|
//! | 0 | 4 | tick index, u32, from 0 |
//! | 4 | 1 | `in-flight`: 0 none, 1 some(false), 2 some(true) |
//! | 5 | 81 | `sensor-frame`, the wire binding's `Sensor` payload |
//! | 86 | 64 | expected `nav-state`, 16 f32 in WIT order |
//! | 150 | 1 | control call: 0 `keep-warm`, 1 `tick` |
//! | 151 | 16 | expected m1..m4, f32 |
//! | 167 | 1 | expected `flying`, 0 or 1 |
//! | 168 | 4 | expected `max-motor`, f32 |
//! | 172 | 1 | expected `failed-rotor`, 0..=3 or 0xFF |
//!
//! After `keep-warm` there is no output, and bytes 151..173 are zero. An absent
//! optional configuration has zero value bytes. A non-finite f32 anywhere is an
//! error, never a match. The CRC detects damage, not tampering: authenticity is
//! the release signature's job.

use crate::wire::{
    self, CALIBRATION_PAYLOAD_LEN, HEADER_LEN as WIRE_HEADER_LEN, SENSOR_PAYLOAD_LEN,
    WireCalibration, WireError, WireSensorFrame,
};
use relay_primitives::crc32::crc32_compute;

pub const MAGIC: [u8; 4] = *b"FRVC";
/// Bumped on any change to the bytes above.
pub const LAYOUT_VERSION: u16 = 1;
pub const FILE_HEADER_LEN: usize = 44;
/// REFVEC-P01's floor: a shorter scenario is refused, not merely discouraged.
pub const MIN_TICKS: u32 = 2000;

pub const TICK_LEN: usize = 173;
pub const EST_CONFIG_LEN: usize = 1 + 3 * 4;
pub const CTL_CONFIG_LEN: usize = 1 + 5 * 4;
pub const SET_POSITION_LEN: usize = 12;
pub const TRAILER_LEN: usize = 4;

const SENSOR_AT: usize = 5;
const NAV_AT: usize = SENSOR_AT + SENSOR_PAYLOAD_LEN;
const CONTROL_AT: usize = NAV_AT + 64;
const MOTORS_AT: usize = CONTROL_AT + 1;
const FLYING_AT: usize = MOTORS_AT + 16;
const MAX_MOTOR_AT: usize = FLYING_AT + 1;
const FAILED_ROTOR_AT: usize = MAX_MOTOR_AT + 4;

const K_TICK: u8 = 1;
const K_EST_CONFIG: u8 = 2;
const K_CTL_CONFIG: u8 = 3;
const K_EST_CAL: u8 = 4;
const K_CTL_CAL: u8 = 5;
const K_SET_POSITION: u8 = 6;
const K_SET_LANDING: u8 = 7;
const K_REARM_FDI: u8 = 8;
const K_TRAILER: u8 = 127;

/// `nav-state` slot names, in WIT order: the index a [`Verdict::Diff`] reports.
pub const NAV_FIELDS: [&str; 16] = [
    "qw", "qx", "qy", "qz", "vel-n", "vel-e", "vel-d", "pos-n", "pos-e", "pos-d", "bgx", "bgy",
    "bgz", "bax", "bay", "baz",
];
/// `control-output` slot names, flattened in WIT order.
pub const CONTROL_FIELDS: [&str; 7] = [
    "m1",
    "m2",
    "m3",
    "m4",
    "flying",
    "max-motor",
    "failed-rotor",
];

/// Why a file, a record or a comparison was refused. None of these is a match.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RefVecError {
    /// The file or record ends before its fixed length.
    Truncated,
    BadMagic,
    BadLayout {
        got: u16,
    },
    /// The reserved header byte is not zero.
    BadReserved,
    TooFewTicks {
        got: u32,
    },
    UnknownKind {
        got: u8,
    },
    /// An f32 is NaN or infinite. `offset` is the record's payload offset, or
    /// the slot index when the caller's own output is the bad value.
    NonFinite {
        offset: usize,
    },
    /// A discriminant or boolean byte is out of range, or a byte that must be
    /// zero is not.
    BadByte {
        offset: usize,
        got: u8,
    },
    /// The embedded `Sensor` or `Calibration` payload is invalid.
    Payload(WireError),
    /// A tick index that is not the previous one plus 1 (the first is 0).
    BadTick {
        got: u32,
        want: u32,
    },
    /// More ticks than the header declares.
    ExtraTick,
    /// The trailer arrived before the declared number of ticks.
    MissingTicks {
        seen: u32,
        want: u32,
    },
    BadDigest,
    /// Bytes after the trailer.
    TrailingBytes,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct FileHeader {
    pub scenario: u8,
    pub ticks: u32,
    pub component_sha256: [u8; 32],
}

/// `control-output`, flattened. `failed_rotor` keeps the seam's encoding.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ControlOutput {
    pub motors: [f32; 4],
    pub flying: bool,
    pub max_motor: f32,
    pub failed_rotor: u8,
}

/// One orchestrator tick: the frame both halves saw and what each returned.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Tick {
    pub tick: u32,
    pub in_flight: Option<bool>,
    pub sensors: WireSensorFrame,
    pub nav: [f32; 16],
    /// `None` when the control half was only kept warm.
    pub control: Option<ControlOutput>,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Record {
    Tick(Tick),
    EstimatorConfigure(Option<[f32; 3]>),
    ControlConfigure(Option<[f32; 5]>),
    EstimatorCalibration(WireCalibration),
    ControlCalibration(WireCalibration),
    SetPosition([f32; 3]),
    SetLanding(bool),
    RearmFdi,
}

/// The result of comparing two finite outputs by bit pattern.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    Match,
    /// The first slot whose bits differ; see [`NAV_FIELDS`], [`CONTROL_FIELDS`].
    Diff {
        slot: usize,
    },
}

// ── checking ─────────────────────────────────────────────────────────────

/// `to_bits`, never `f32 ==`: -0.0 and 0.0 are different outputs.
fn first_diff(expected: &[f32], actual: &[f32]) -> Result<Option<usize>, RefVecError> {
    let mut diff = None;
    for (slot, (e, a)) in expected.iter().zip(actual).enumerate() {
        if !e.is_finite() || !a.is_finite() {
            return Err(RefVecError::NonFinite { offset: slot });
        }
        if diff.is_none() && e.to_bits() != a.to_bits() {
            diff = Some(slot);
        }
    }
    Ok(diff)
}

pub fn check_nav(expected: &[f32; 16], actual: &[f32; 16]) -> Result<Verdict, RefVecError> {
    Ok(match first_diff(expected, actual)? {
        None => Verdict::Match,
        Some(slot) => Verdict::Diff { slot },
    })
}

pub fn check_control(
    expected: &ControlOutput,
    actual: &ControlOutput,
) -> Result<Verdict, RefVecError> {
    let motors = first_diff(&expected.motors, &actual.motors)?;
    let max_motor = first_diff(&[expected.max_motor], &[actual.max_motor])
        .map_err(|_| RefVecError::NonFinite { offset: 5 })?;
    let slot = if motors.is_some() {
        motors
    } else if expected.flying != actual.flying {
        Some(4)
    } else if max_motor.is_some() {
        Some(5)
    } else if expected.failed_rotor != actual.failed_rotor {
        Some(6)
    } else {
        None
    };
    Ok(slot.map_or(Verdict::Match, |slot| Verdict::Diff { slot }))
}

// ── decoding ─────────────────────────────────────────────────────────────

fn le4(p: &[u8], at: usize) -> [u8; 4] {
    [p[at], p[at + 1], p[at + 2], p[at + 3]]
}

fn f32_at(p: &[u8], offset: usize) -> Result<f32, RefVecError> {
    let v = f32::from_le_bytes(le4(p, offset));
    if v.is_finite() {
        Ok(v)
    } else {
        Err(RefVecError::NonFinite { offset })
    }
}

fn f32s<const N: usize>(p: &[u8], at: usize) -> Result<[f32; N], RefVecError> {
    let mut out = [0.0; N];
    for (i, v) in out.iter_mut().enumerate() {
        *v = f32_at(p, at + i * 4)?;
    }
    Ok(out)
}

fn bool_at(p: &[u8], offset: usize) -> Result<bool, RefVecError> {
    match p[offset] {
        0 => Ok(false),
        1 => Ok(true),
        got => Err(RefVecError::BadByte { offset, got }),
    }
}

fn zeros(p: &[u8], from: usize) -> Result<(), RefVecError> {
    for (i, &got) in p[from..].iter().enumerate() {
        if got != 0 {
            return Err(RefVecError::BadByte {
                offset: from + i,
                got,
            });
        }
    }
    Ok(())
}

fn optional<const N: usize>(p: &[u8]) -> Result<Option<[f32; N]>, RefVecError> {
    if bool_at(p, 0)? {
        Ok(Some(f32s(p, 1)?))
    } else {
        zeros(p, 1)?;
        Ok(None)
    }
}

fn decode_tick(p: &[u8]) -> Result<Tick, RefVecError> {
    let in_flight = match p[4] {
        0 => None,
        1 => Some(false),
        2 => Some(true),
        got => return Err(RefVecError::BadByte { offset: 4, got }),
    };
    let sensors = wire::decode_sensor_frame(&p[SENSOR_AT..NAV_AT]).map_err(RefVecError::Payload)?;
    let nav = f32s(p, NAV_AT)?;
    let control = if bool_at(p, CONTROL_AT)? {
        let failed_rotor = p[FAILED_ROTOR_AT];
        if failed_rotor > 3 && failed_rotor != 0xFF {
            return Err(RefVecError::BadByte {
                offset: FAILED_ROTOR_AT,
                got: failed_rotor,
            });
        }
        Some(ControlOutput {
            motors: f32s(p, MOTORS_AT)?,
            flying: bool_at(p, FLYING_AT)?,
            max_motor: f32_at(p, MAX_MOTOR_AT)?,
            failed_rotor,
        })
    } else {
        zeros(p, MOTORS_AT)?;
        None
    };
    Ok(Tick {
        tick: u32::from_le_bytes(le4(p, 0)),
        in_flight,
        sensors,
        nav,
        control,
    })
}

const fn payload_len(kind: u8) -> Option<usize> {
    Some(match kind {
        K_TICK => TICK_LEN,
        K_EST_CONFIG => EST_CONFIG_LEN,
        K_CTL_CONFIG => CTL_CONFIG_LEN,
        K_EST_CAL | K_CTL_CAL => CALIBRATION_PAYLOAD_LEN,
        K_SET_POSITION => SET_POSITION_LEN,
        K_SET_LANDING => 1,
        K_REARM_FDI => 0,
        K_TRAILER => TRAILER_LEN,
        _ => return None,
    })
}

/// A parsed record: a call, or the trailer's CRC.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum Parsed {
    Call(Record),
    Trailer(u32),
}

/// Parse the record at the start of `buf`; returns it and its length.
pub(crate) fn parse_record(buf: &[u8]) -> Result<(Parsed, usize), RefVecError> {
    let Some((&kind, rest)) = buf.split_first() else {
        return Err(RefVecError::Truncated);
    };
    let len = payload_len(kind).ok_or(RefVecError::UnknownKind { got: kind })?;
    let p = rest.get(..len).ok_or(RefVecError::Truncated)?;
    let cal = || wire::decode_calibration(p).map_err(RefVecError::Payload);
    let record = match kind {
        K_TICK => Record::Tick(decode_tick(p)?),
        K_EST_CONFIG => Record::EstimatorConfigure(optional(p)?),
        K_CTL_CONFIG => Record::ControlConfigure(optional(p)?),
        K_EST_CAL => Record::EstimatorCalibration(cal()?),
        K_CTL_CAL => Record::ControlCalibration(cal()?),
        K_SET_POSITION => Record::SetPosition(f32s(p, 0)?),
        K_SET_LANDING => Record::SetLanding(bool_at(p, 0)?),
        K_REARM_FDI => Record::RearmFdi,
        _ => return Ok((Parsed::Trailer(u32::from_le_bytes(le4(p, 0))), 1 + len)),
    };
    Ok((Parsed::Call(record), 1 + len))
}

/// Magic and layout are judged before any other byte is read.
pub fn decode_header(buf: &[u8]) -> Result<FileHeader, RefVecError> {
    let h = buf.get(..FILE_HEADER_LEN).ok_or(RefVecError::Truncated)?;
    if h[..4] != MAGIC {
        return Err(RefVecError::BadMagic);
    }
    let layout = u16::from_le_bytes([h[4], h[5]]);
    if layout != LAYOUT_VERSION {
        return Err(RefVecError::BadLayout { got: layout });
    }
    if h[7] != 0 {
        return Err(RefVecError::BadReserved);
    }
    let ticks = u32::from_le_bytes(le4(h, 8));
    if ticks < MIN_TICKS {
        return Err(RefVecError::TooFewTicks { got: ticks });
    }
    let mut component_sha256 = [0; 32];
    component_sha256.copy_from_slice(&h[12..FILE_HEADER_LEN]);
    Ok(FileHeader {
        scenario: h[6],
        ticks,
        component_sha256,
    })
}

/// Tick accounting, apart from the bytes so it can be proved over every count.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) struct Progress {
    pub(crate) seen: u32,
    pub(crate) want: u32,
}

impl Progress {
    pub(crate) fn tick(&mut self, got: u32) -> Result<(), RefVecError> {
        if got != self.seen {
            return Err(RefVecError::BadTick {
                got,
                want: self.seen,
            });
        }
        if self.seen >= self.want {
            return Err(RefVecError::ExtraTick);
        }
        self.seen += 1;
        Ok(())
    }

    pub(crate) fn finish(&self, digest_ok: bool, trailing: usize) -> Result<(), RefVecError> {
        if self.seen != self.want {
            return Err(RefVecError::MissingTicks {
                seen: self.seen,
                want: self.want,
            });
        }
        if !digest_ok {
            return Err(RefVecError::BadDigest);
        }
        if trailing != 0 {
            return Err(RefVecError::TrailingBytes);
        }
        Ok(())
    }
}

/// Reads one file in call order.
///
/// `Ok(None)` is the ONLY report of a complete file: every declared tick seen,
/// the CRC right and nothing after the trailer. A caller that stops earlier, or
/// on an error, has not checked the scenario.
#[derive(Clone, Debug)]
pub struct Reader<'a> {
    buf: &'a [u8],
    at: usize,
    header: FileHeader,
    progress: Progress,
}

impl<'a> Reader<'a> {
    pub fn open(buf: &'a [u8]) -> Result<Self, RefVecError> {
        let header = decode_header(buf)?;
        Ok(Self {
            buf,
            at: FILE_HEADER_LEN,
            header,
            progress: Progress {
                seen: 0,
                want: header.ticks,
            },
        })
    }

    pub fn header(&self) -> &FileHeader {
        &self.header
    }

    /// The next call, or `Ok(None)` at a complete end. An error does not
    /// advance, so every later call repeats it.
    pub fn next_record(&mut self) -> Result<Option<Record>, RefVecError> {
        let (parsed, len) = parse_record(&self.buf[self.at..])?;
        match parsed {
            Parsed::Trailer(crc) => {
                let digest_ok = crc32_compute(&self.buf[..self.at]) == crc;
                self.progress
                    .finish(digest_ok, self.buf.len() - self.at - len)?;
                Ok(None)
            }
            Parsed::Call(record) => {
                if let Record::Tick(t) = &record {
                    self.progress.tick(t.tick)?;
                }
                self.at += len;
                Ok(Some(record))
            }
        }
    }
}

// ── encoding (the generator's side) ──────────────────────────────────────

pub fn encode_header(h: &FileHeader) -> [u8; FILE_HEADER_LEN] {
    let mut out = [0; FILE_HEADER_LEN];
    out[..4].copy_from_slice(&MAGIC);
    out[4..6].copy_from_slice(&LAYOUT_VERSION.to_le_bytes());
    out[6] = h.scenario;
    out[8..12].copy_from_slice(&h.ticks.to_le_bytes());
    out[12..].copy_from_slice(&h.component_sha256);
    out
}

fn put_f32s(out: &mut [u8], at: usize, vs: &[f32]) {
    for (i, v) in vs.iter().enumerate() {
        out[at + i * 4..at + i * 4 + 4].copy_from_slice(&v.to_le_bytes());
    }
}

/// Longest record, kind byte included.
pub const MAX_RECORD_LEN: usize = 1 + TICK_LEN;

/// Encode `r` at the start of `out`; returns its length.
///
/// Encodes whatever it is given, non-finite values included: the reader refuses
/// them, so a generator must read back what it wrote.
pub fn encode_record(out: &mut [u8; MAX_RECORD_LEN], r: &Record) -> usize {
    *out = [0; MAX_RECORD_LEN];
    let (kind, p) = out.split_at_mut(1);
    let (k, len) = match r {
        Record::Tick(t) => {
            p[..4].copy_from_slice(&t.tick.to_le_bytes());
            p[4] = t.in_flight.map_or(0, |f| 1 + f as u8);
            let mut s = [0; WIRE_HEADER_LEN + SENSOR_PAYLOAD_LEN];
            wire::encode_sensor_frame(&mut s, 0, &t.sensors);
            p[SENSOR_AT..NAV_AT].copy_from_slice(&s[WIRE_HEADER_LEN..]);
            put_f32s(p, NAV_AT, &t.nav);
            if let Some(c) = &t.control {
                p[CONTROL_AT] = 1;
                put_f32s(p, MOTORS_AT, &c.motors);
                p[FLYING_AT] = c.flying as u8;
                put_f32s(p, MAX_MOTOR_AT, &[c.max_motor]);
                p[FAILED_ROTOR_AT] = c.failed_rotor;
            }
            (K_TICK, TICK_LEN)
        }
        Record::EstimatorConfigure(c) => {
            if let Some(c) = c {
                p[0] = 1;
                put_f32s(p, 1, c);
            }
            (K_EST_CONFIG, EST_CONFIG_LEN)
        }
        Record::ControlConfigure(c) => {
            if let Some(c) = c {
                p[0] = 1;
                put_f32s(p, 1, c);
            }
            (K_CTL_CONFIG, CTL_CONFIG_LEN)
        }
        Record::EstimatorCalibration(c) | Record::ControlCalibration(c) => {
            let mut s = [0; WIRE_HEADER_LEN + CALIBRATION_PAYLOAD_LEN];
            wire::encode_calibration(&mut s, 0, c);
            p[..CALIBRATION_PAYLOAD_LEN].copy_from_slice(&s[WIRE_HEADER_LEN..]);
            let k = if matches!(r, Record::EstimatorCalibration(_)) {
                K_EST_CAL
            } else {
                K_CTL_CAL
            };
            (k, CALIBRATION_PAYLOAD_LEN)
        }
        Record::SetPosition(v) => {
            put_f32s(p, 0, v);
            (K_SET_POSITION, SET_POSITION_LEN)
        }
        Record::SetLanding(on) => {
            p[0] = *on as u8;
            (K_SET_LANDING, 1)
        }
        Record::RearmFdi => (K_REARM_FDI, 0),
    };
    kind[0] = k;
    1 + len
}

/// The trailer for `body`, the file's header and every record so far.
pub fn encode_trailer(body: &[u8]) -> [u8; 1 + TRAILER_LEN] {
    let mut out = [K_TRAILER; 1 + TRAILER_LEN];
    out[1..].copy_from_slice(&crc32_compute(body).to_le_bytes());
    out
}

#[cfg(test)]
#[path = "refvec_tests.rs"]
mod tests;

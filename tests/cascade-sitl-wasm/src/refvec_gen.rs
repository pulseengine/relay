//! Reference vectors at the estimator/control partition seam
//! (SWREQ-FALCON-REFVEC-P01, relay#376): record, then replay.
//!
//! RECORD. The supervisor host of the flight program flies three scenarios over
//! `SplitCore<Recorder>`. The recorder implements `PartitionSeam` with the real
//! native partitions and logs every call that crosses the seam, in order, with
//! what each half returned (`falcon_hitl::refvec`, layout 1).
//!
//! REPLAY. Each half is driven from the file alone, the other half absent:
//! natively on every `cargo test`, and as the deployed `cascade-estimator` /
//! `cascade-control` components in scripts/split-differential.sh. A tick passes
//! only if every output slot has identical bits.

use std::cell::RefCell;

use anyhow::{bail, ensure, Result};
use falcon_core::host::{SupervisorConfig, SupervisorHost, VehicleConfig, VehicleTuning};
use falcon_core::relay_calib::CalParams;
use falcon_core::relay_fsm::{Event, Mode};
use falcon_core::split::{
    self, ControlStatus, ControlTuning, EstimatorHealth, EstimatorTuning, FrameBackend,
    PartitionSeam, SeamFrame, SplitCore,
};
use falcon_core::{CascadePartition, EstimatorPartition, ImuSample, NavState};
use falcon_hitl::refvec::{
    check_control, check_nav, encode_header, encode_record, encode_trailer, ControlOutput,
    FileHeader, Reader, Record, Tick, Verdict, CONTROL_FIELDS, MAX_RECORD_LEN, NAV_FIELDS,
};
use falcon_hitl::wire::{WireCalibration, WireSensorFrame};

use crate::physics::{MockPhysics, Physics};

// ── conversions, field for field ─────────────────────────────────────────

fn nav_array(n: &NavState) -> [f32; 16] {
    let mut out = [0.0; 16];
    out[..4].copy_from_slice(&n.q);
    out[4..7].copy_from_slice(&n.v);
    out[7..10].copy_from_slice(&n.p);
    out[10..13].copy_from_slice(&n.b_g);
    out[13..].copy_from_slice(&n.b_a);
    out
}

fn nav_state(a: &[f32; 16]) -> NavState {
    NavState {
        q: [a[0], a[1], a[2], a[3]],
        v: [a[4], a[5], a[6]],
        p: [a[7], a[8], a[9]],
        b_g: [a[10], a[11], a[12]],
        b_a: [a[13], a[14], a[15]],
    }
}

fn to_wire(f: &SeamFrame) -> WireSensorFrame {
    let (a, g) = (f.imu.accel, f.imu.gyro);
    WireSensorFrame {
        imu: [a[0], a[1], a[2], g[0], g[1], g[2]],
        dt_s: f.dt,
        position_ned: f.position,
        mag_body: f.mag,
        heading_rad: f.heading,
        motor_rpm: f.motor_rpm,
        battery_v: f.battery_v,
    }
}

fn from_wire(w: &WireSensorFrame) -> SeamFrame {
    SeamFrame {
        imu: ImuSample {
            accel: [w.imu[0], w.imu[1], w.imu[2]],
            gyro: [w.imu[3], w.imu[4], w.imu[5]],
        },
        dt: w.dt_s,
        position: w.position_ned,
        mag: w.mag_body,
        heading: w.heading_rad,
        motor_rpm: w.motor_rpm,
        battery_v: w.battery_v,
    }
}

fn cal_to_wire(c: &CalParams) -> WireCalibration {
    WireCalibration {
        gyro_bias: c.gyro_bias,
        accel_bias: c.accel_bias,
        accel_scale: c.accel_scale,
        mag_offset: c.mag_offset,
        mag_scale: c.mag_scale,
        mag_offdiag: c.mag_offdiag,
    }
}

fn cal_from_wire(c: &WireCalibration) -> CalParams {
    CalParams {
        gyro_bias: c.gyro_bias,
        accel_bias: c.accel_bias,
        accel_scale: c.accel_scale,
        mag_offset: c.mag_offset,
        mag_scale: c.mag_scale,
        mag_offdiag: c.mag_offdiag,
    }
}

// ── the two halves, as a replay sees them ────────────────────────────────

pub trait EstimatorHalf {
    fn configure(&mut self, cfg: Option<[f32; 3]>) -> Result<()>;
    fn configure_calibration(&mut self, c: &WireCalibration) -> Result<()>;
    fn tick(&mut self, f: &WireSensorFrame, in_flight: Option<bool>) -> Result<[f32; 16]>;
}

pub trait ControlHalf {
    fn configure(&mut self, cfg: Option<[f32; 5]>) -> Result<()>;
    fn configure_calibration(&mut self, c: &WireCalibration) -> Result<()>;
    fn set_position(&mut self, ned: [f32; 3]) -> Result<()>;
    fn set_landing(&mut self, on: bool) -> Result<()>;
    fn rearm_fdi(&mut self) -> Result<()>;
    fn tick(&mut self, nav: &[f32; 16], f: &WireSensorFrame) -> Result<ControlOutput>;
    fn keep_warm(&mut self, f: &WireSensorFrame) -> Result<()>;
}

pub struct NativeEstimator(EstimatorPartition);
pub struct NativeControl(CascadePartition);

impl Default for NativeEstimator {
    fn default() -> Self {
        Self(split::new_estimator())
    }
}
impl Default for NativeControl {
    fn default() -> Self {
        Self(split::new_control())
    }
}

impl EstimatorHalf for NativeEstimator {
    fn configure(&mut self, cfg: Option<[f32; 3]>) -> Result<()> {
        *self = Self::default();
        if let Some([pos_var, process_floor_vel, process_floor_pos]) = cfg {
            let t = EstimatorTuning {
                pos_var,
                process_floor_vel,
                process_floor_pos,
            };
            split::apply_estimator_tuning(&mut self.0, &t);
        }
        Ok(())
    }
    fn configure_calibration(&mut self, c: &WireCalibration) -> Result<()> {
        split::estimator_set_calibration(&mut self.0, cal_from_wire(c));
        Ok(())
    }
    fn tick(&mut self, f: &WireSensorFrame, in_flight: Option<bool>) -> Result<[f32; 16]> {
        let nav = split::estimator_tick(&mut self.0, &from_wire(f), in_flight);
        Ok(nav_array(&nav))
    }
}

impl ControlHalf for NativeControl {
    fn configure(&mut self, cfg: Option<[f32; 5]>) -> Result<()> {
        *self = Self::default();
        if let Some([hover_thrust, altitude_kp, altitude_kd, altitude_ki, position_ki]) = cfg {
            let t = ControlTuning {
                hover_thrust,
                altitude_kp,
                altitude_kd,
                altitude_ki,
                position_ki,
            };
            split::apply_control_tuning(&mut self.0, &t);
        }
        Ok(())
    }
    fn configure_calibration(&mut self, c: &WireCalibration) -> Result<()> {
        split::control_set_calibration(&mut self.0, cal_from_wire(c));
        Ok(())
    }
    fn set_position(&mut self, ned: [f32; 3]) -> Result<()> {
        self.0.set_position(ned);
        Ok(())
    }
    fn set_landing(&mut self, on: bool) -> Result<()> {
        self.0.set_landing(on);
        Ok(())
    }
    fn rearm_fdi(&mut self) -> Result<()> {
        split::control_rearm_fdi(&mut self.0);
        Ok(())
    }
    fn tick(&mut self, nav: &[f32; 16], f: &WireSensorFrame) -> Result<ControlOutput> {
        let motors = split::control_tick(&mut self.0, &nav_state(nav), &from_wire(f));
        let s = split::control_status(&self.0);
        Ok(ControlOutput {
            motors,
            flying: s.flying,
            max_motor: s.max_motor,
            failed_rotor: s.failed_rotor.map_or(0xFF, |i| i as u8),
        })
    }
    fn keep_warm(&mut self, f: &WireSensorFrame) -> Result<()> {
        self.0.keep_warm(from_wire(f).imu);
        Ok(())
    }
}

// ── recording ────────────────────────────────────────────────────────────

#[derive(Default)]
struct Log {
    records: Vec<Record>,
    ticks: u32,
}

thread_local! {
    /// Outside the recorder, because `SupervisorHost` replaces its core with
    /// `P::default()` on every rebuild and the log must survive that.
    static LOG: RefCell<Log> = RefCell::default();
}

fn log(r: Record) {
    LOG.with_borrow_mut(|l| {
        if let Record::Tick(_) = r {
            l.ticks += 1;
        }
        l.records.push(r);
    });
}

#[derive(Default)]
struct Recorder {
    est: NativeEstimator,
    ctl: NativeControl,
    /// The estimator's half of a tick, until the control half's call ends it.
    open: Option<Tick>,
}

impl Recorder {
    fn close(&mut self, control: Option<ControlOutput>) {
        let t = self
            .open
            .take()
            .expect("a control call follows an estimator tick");
        log(Record::Tick(Tick { control, ..t }));
    }
}

impl PartitionSeam for Recorder {
    fn reset_partitions(&mut self, tuning: Option<&VehicleTuning>) {
        let e = tuning.map(|t| {
            let t = split::estimator_tuning(t);
            [t.pos_var, t.process_floor_vel, t.process_floor_pos]
        });
        let c = tuning.map(|t| {
            let t = split::control_tuning(t);
            [
                t.hover_thrust,
                t.altitude_kp,
                t.altitude_kd,
                t.altitude_ki,
                t.position_ki,
            ]
        });
        self.est.configure(e).expect("native");
        self.ctl.configure(c).expect("native");
        log(Record::EstimatorConfigure(e));
        log(Record::ControlConfigure(c));
    }
    fn estimator_tick(&mut self, f: &SeamFrame, in_flight: Option<bool>) -> NavState {
        assert!(self.open.is_none(), "one control call per estimator tick");
        let sensors = to_wire(f);
        let nav = self.est.tick(&sensors, in_flight).expect("native");
        self.open = Some(Tick {
            tick: LOG.with_borrow(|l| l.ticks),
            in_flight,
            sensors,
            nav,
            control: None,
        });
        nav_state(&nav)
    }
    fn estimator_nav(&self) -> NavState {
        self.est.0.state()
    }
    fn estimator_health(&self) -> EstimatorHealth {
        split::estimator_health(&self.est.0)
    }
    fn control_tick(&mut self, nav: &NavState, f: &SeamFrame) -> [f32; 4] {
        let nav = nav_array(nav);
        // The layout carries one nav per tick because these are the same bits.
        let open = self.open.as_ref().expect("after an estimator tick");
        assert_eq!(open.nav.map(f32::to_bits), nav.map(f32::to_bits));
        let o = self.ctl.tick(&nav, &to_wire(f)).expect("native");
        self.close(Some(o));
        o.motors
    }
    fn control_keep_warm(&mut self, imu: ImuSample) {
        self.ctl.0.keep_warm(imu);
        self.close(None);
    }
    fn control_set_position(&mut self, ned: [f32; 3]) {
        self.ctl.set_position(ned).expect("native");
        log(Record::SetPosition(ned));
    }
    fn control_set_landing(&mut self, on: bool) {
        self.ctl.set_landing(on).expect("native");
        log(Record::SetLanding(on));
    }
    fn control_rearm_fdi(&mut self) {
        self.ctl.rearm_fdi().expect("native");
        log(Record::RearmFdi);
    }
    fn control_status(&self) -> ControlStatus {
        split::control_status(&self.ctl.0)
    }
    fn estimator_set_calibration(&mut self, c: CalParams) {
        let w = cal_to_wire(&c);
        self.est.configure_calibration(&w).expect("native");
        log(Record::EstimatorCalibration(w));
    }
    fn estimator_calibration(&self) -> CalParams {
        split::estimator_calibration(&self.est.0)
    }
    fn control_set_calibration(&mut self, c: CalParams) {
        let w = cal_to_wire(&c);
        self.ctl.configure_calibration(&w).expect("native");
        log(Record::ControlCalibration(w));
    }
}

// ── scenarios ────────────────────────────────────────────────────────────

/// Values are file-visible (the header's scenario id); do not renumber.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Scenario {
    /// Takeoff, loiter, a moving follow target, return, landing, ground.
    Mission = 0,
    /// Takeoff, loiter, a dead rotor: isolation and landing in place.
    RotorOut = 1,
    /// Takeoff and loiter on a noisy IMU, then terminated in the air.
    Terminate = 2,
}

pub const SCENARIOS: [Scenario; 3] = [Scenario::Mission, Scenario::RotorOut, Scenario::Terminate];

const DT: f32 = 0.004;
const CRUISE_M: f32 = 2.0;
const GYRO_BIAS: [f32; 3] = [0.002, -0.0015, 0.001];
/// Ticks in loiter before the scenario's event.
const SETTLE: u32 = 400;
/// Ticks in Mission, and on the ground or falling, before the end.
const FOLLOW: u32 = 2000;
const TAIL: u32 = 400;
/// A scenario that has not ended by now is stuck, not long.
const BUDGET: u32 = 20_000;

/// Fly `s` and return its file. Panics if a phase is never reached, so a
/// scenario cannot quietly shrink to a hover.
pub fn record(s: Scenario, component_sha256: [u8; 32]) -> Vec<u8> {
    LOG.set(Log::default());
    let mut host: SupervisorHost<SplitCore<Recorder>> = SupervisorHost::new();
    host.configure_vehicle(VehicleConfig {
        hover_thrust: 0.49,
        loop_rate_hz: 1.0 / DT,
        pos_var: 0.02,
        process_floor_vel: 0.001,
        process_floor_pos: 0.001,
        altitude_kp: 0.05,
        altitude_kd: 0.30,
        altitude_ki: 0.0,
        position_ki: 0.02,
    });
    host.configure_calibration(CalParams {
        gyro_bias: GYRO_BIAS,
        accel_bias: [0.0; 3],
        accel_scale: [1.0; 3],
        mag_offset: [0.0; 3],
        mag_scale: [1.0; 3],
        mag_offdiag: [0.01, -0.02, 0.005],
    });
    host.configure_supervisor(SupervisorConfig {
        home: [0.0; 3],
        fence_radius: 100.0,
        cruise_alt: CRUISE_M,
        low_batt_v: 14.0,
    });

    let mut plant = MockPhysics::at_rest();
    plant.set_ground_contact(true);
    let noise = if s == Scenario::Terminate { 0.02 } else { 0.0 };
    let mut mode = Mode::Disarmed;
    let (mut in_mode, mut tail) = (0u32, None);
    let mut event_done = false;
    for tick in 0..BUDGET {
        match mode {
            Mode::Disarmed if !event_done => host.command(Event::Arm, true, true),
            Mode::Armed => host.command(Event::RequestTakeoff, true, true),
            Mode::Loiter if in_mode == SETTLE && !event_done => {
                event_done = true;
                match s {
                    Scenario::Mission => host.command(Event::RequestMission, true, true),
                    Scenario::RotorOut => plant.fail_rotor(0),
                    Scenario::Terminate => host.command(Event::Terminate, true, true),
                }
            }
            Mode::Mission if in_mode == FOLLOW => host.command(Event::RequestRtl, true, true),
            _ => {}
        }
        let t = tick as f32 * DT;
        // Read by the supervisor only in Mission.
        let target = [
            3.0 + 1.5 * (0.6 * t).sin(),
            1.0 - (0.6 * t).cos(),
            -CRUISE_M,
        ];
        let (m, pos) = plant.measure(noise);
        let mut gyro = m.gyro_body;
        for (g, b) in gyro.iter_mut().zip(GYRO_BIAS) {
            *g += b;
        }
        let mut b = FrameBackend::new(SeamFrame {
            imu: ImuSample {
                accel: m.accel_body,
                gyro,
            },
            dt: DT,
            position: (tick % 50 == 0).then_some(pos),
            mag: plant.mag_body_ned(),
            heading: plant.heading_ned(),
            motor_rpm: plant.motor_rpm(),
            battery_v: Some(16.8),
        });
        let now = host.step(target, &mut b).mode();
        plant.step(b.motors, DT);
        in_mode = if now == mode { in_mode + 1 } else { 0 };
        mode = now;

        let ended = event_done && matches!(mode, Mode::Disarmed | Mode::Terminated);
        if ended && tail.is_none() {
            tail = Some(tick + TAIL);
        }
        if tail == Some(tick) {
            return encode(s, component_sha256);
        }
    }
    panic!("{s:?} did not finish in {BUDGET} ticks (mode {mode:?}, event done: {event_done})");
}

fn encode(s: Scenario, component_sha256: [u8; 32]) -> Vec<u8> {
    let Log { records, ticks } = LOG.take();
    let mut out = encode_header(&FileHeader {
        scenario: s as u8,
        ticks,
        component_sha256,
    })
    .to_vec();
    let mut b = [0; MAX_RECORD_LEN];
    for r in &records {
        let n = encode_record(&mut b, r);
        out.extend_from_slice(&b[..n]);
    }
    let trailer = encode_trailer(&out);
    out.extend_from_slice(&trailer);
    out
}

// ── replay ───────────────────────────────────────────────────────────────

/// Both return the number of outputs compared; any difference is an error.
pub fn replay_estimator(file: &[u8], h: &mut dyn EstimatorHalf) -> Result<u32> {
    let mut r = Reader::open(file).map_err(refused)?;
    let mut compared = 0;
    while let Some(rec) = r.next_record().map_err(refused)? {
        match rec {
            Record::EstimatorConfigure(c) => h.configure(c)?,
            Record::EstimatorCalibration(c) => h.configure_calibration(&c)?,
            Record::Tick(t) => {
                let got = h.tick(&t.sensors, t.in_flight)?;
                if let Verdict::Diff { slot } = check_nav(&t.nav, &got).map_err(refused)? {
                    bail!("tick {}: nav-state {} differs", t.tick, NAV_FIELDS[slot]);
                }
                compared += 1;
            }
            _ => {}
        }
    }
    ensure!(
        compared == r.header().ticks,
        "estimator compared {compared} ticks"
    );
    Ok(compared)
}

pub fn replay_control(file: &[u8], h: &mut dyn ControlHalf) -> Result<u32> {
    let mut r = Reader::open(file).map_err(refused)?;
    let mut compared = 0;
    while let Some(rec) = r.next_record().map_err(refused)? {
        match rec {
            Record::ControlConfigure(c) => h.configure(c)?,
            Record::ControlCalibration(c) => h.configure_calibration(&c)?,
            Record::SetPosition(p) => h.set_position(p)?,
            Record::SetLanding(on) => h.set_landing(on)?,
            Record::RearmFdi => h.rearm_fdi()?,
            Record::Tick(t) => {
                let Some(want) = t.control else {
                    h.keep_warm(&t.sensors)?;
                    continue;
                };
                let got = h.tick(&t.nav, &t.sensors)?;
                if let Verdict::Diff { slot } = check_control(&want, &got).map_err(refused)? {
                    bail!(
                        "tick {}: control-output {} differs",
                        t.tick,
                        CONTROL_FIELDS[slot]
                    );
                }
                compared += 1;
            }
            _ => {}
        }
    }
    ensure!(compared > 0, "no control tick in the file");
    Ok(compared)
}

fn refused(e: falcon_hitl::refvec::RefVecError) -> anyhow::Error {
    anyhow::anyhow!("reference vector refused: {e:?}")
}

#[cfg(test)]
#[path = "refvec_gen_tests.rs"]
mod tests;

//! The two partition halves as the deployed components, for the replay in
//! `refvec_gen`. Empty linker: neither may need WASI or any host function.

use anyhow::{Context, Result};
use falcon_hitl::refvec::ControlOutput;
use falcon_hitl::wire::{WireCalibration, WireSensorFrame};
use wasmtime::component::{Component, Linker};
use wasmtime::{Engine, Store};

use crate::refvec_gen::{ControlHalf, EstimatorHalf};

mod est {
    wasmtime::component::bindgen!({
        inline: r#"
            package host:refvec-estimator;
            world half { export pulseengine:falcon-cascade/estimator@0.13.0; }
        "#,
        path: "../../wit/falcon-cascade",
    });
}
mod ctl {
    wasmtime::component::bindgen!({
        inline: r#"
            package host:refvec-control;
            world half { export pulseengine:falcon-cascade/flight-control@0.13.0; }
        "#,
        path: "../../wit/falcon-cascade",
    });
}

/// Each `bindgen!` has its own copy of the seam records, so the conversions are
/// generated per module rather than written twice.
macro_rules! seam_types {
    ($m:ident) => {
        impl From<[f32; 3]> for $m::pulseengine::falcon_cascade::types::Vec3 {
            fn from([x, y, z]: [f32; 3]) -> Self {
                Self { x, y, z }
            }
        }
        impl From<&WireSensorFrame> for $m::pulseengine::falcon_cascade::types::SensorFrame {
            fn from(f: &WireSensorFrame) -> Self {
                use $m::pulseengine::falcon_cascade::types::{ImuSample, RotorRpm};
                let [ax, ay, az, gx, gy, gz] = f.imu;
                Self {
                    imu: ImuSample {
                        ax,
                        ay,
                        az,
                        gx,
                        gy,
                        gz,
                    },
                    dt_s: f.dt_s,
                    position_ned: f.position_ned.map(Into::into),
                    mag_body: f.mag_body.map(Into::into),
                    heading_rad: f.heading_rad,
                    motor_rpm: f
                        .motor_rpm
                        .map(|[m1, m2, m3, m4]| RotorRpm { m1, m2, m3, m4 }),
                    battery_v: f.battery_v,
                }
            }
        }
        impl From<&WireCalibration> for $m::pulseengine::falcon_cascade::types::CalibrationParams {
            fn from(c: &WireCalibration) -> Self {
                Self {
                    gyro_bias: c.gyro_bias.into(),
                    accel_bias: c.accel_bias.into(),
                    accel_scale: c.accel_scale.into(),
                    mag_offset: c.mag_offset.into(),
                    mag_scale: c.mag_scale.into(),
                    mag_offdiag: c.mag_offdiag.into(),
                }
            }
        }
    };
}
seam_types!(est);
seam_types!(ctl);

pub struct WasmEstimator(Store<()>, est::Half);
pub struct WasmControl(Store<()>, ctl::Half);

fn load(engine: &Engine, path: &str) -> Result<Component> {
    Component::from_file(engine, path)
        .map_err(anyhow::Error::from)
        .with_context(|| format!("loading {path}"))
}

impl WasmEstimator {
    pub fn load(engine: &Engine, path: &str) -> Result<Self> {
        let mut store = Store::new(engine, ());
        let half = est::Half::instantiate(&mut store, &load(engine, path)?, &Linker::new(engine))
            .map_err(anyhow::Error::from)?;
        Ok(Self(store, half))
    }
}
impl WasmControl {
    pub fn load(engine: &Engine, path: &str) -> Result<Self> {
        let mut store = Store::new(engine, ());
        let half = ctl::Half::instantiate(&mut store, &load(engine, path)?, &Linker::new(engine))
            .map_err(anyhow::Error::from)?;
        Ok(Self(store, half))
    }
}

impl EstimatorHalf for WasmEstimator {
    fn configure(&mut self, cfg: Option<[f32; 3]>) -> Result<()> {
        let cfg = cfg.map(|[pos_var, process_floor_vel, process_floor_pos]| {
            est::pulseengine::falcon_cascade::types::EstimatorConfig {
                pos_var,
                process_floor_vel,
                process_floor_pos,
            }
        });
        let e = self.1.pulseengine_falcon_cascade_estimator();
        Ok(e.call_configure(&mut self.0, cfg)?)
    }
    fn configure_calibration(&mut self, c: &WireCalibration) -> Result<()> {
        let e = self.1.pulseengine_falcon_cascade_estimator();
        Ok(e.call_configure_calibration(&mut self.0, c.into())?)
    }
    fn tick(&mut self, f: &WireSensorFrame, in_flight: Option<bool>) -> Result<[f32; 16]> {
        let e = self.1.pulseengine_falcon_cascade_estimator();
        let n = e.call_tick(&mut self.0, f.into(), in_flight)?;
        Ok([
            n.qw, n.qx, n.qy, n.qz, n.vel_n, n.vel_e, n.vel_d, n.pos_n, n.pos_e, n.pos_d, n.bgx,
            n.bgy, n.bgz, n.bax, n.bay, n.baz,
        ])
    }
}

impl ControlHalf for WasmControl {
    fn configure(&mut self, cfg: Option<[f32; 5]>) -> Result<()> {
        let cfg = cfg.map(
            |[hover_thrust, altitude_kp, altitude_kd, altitude_ki, position_ki]| {
                ctl::pulseengine::falcon_cascade::types::ControlConfig {
                    hover_thrust,
                    altitude_kp,
                    altitude_kd,
                    altitude_ki,
                    position_ki,
                }
            },
        );
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_configure(&mut self.0, cfg)?)
    }
    fn configure_calibration(&mut self, cal: &WireCalibration) -> Result<()> {
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_configure_calibration(&mut self.0, cal.into())?)
    }
    fn set_position(&mut self, ned: [f32; 3]) -> Result<()> {
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_set_position(&mut self.0, ned.into())?)
    }
    fn set_landing(&mut self, on: bool) -> Result<()> {
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_set_landing(&mut self.0, on)?)
    }
    fn rearm_fdi(&mut self) -> Result<()> {
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_rearm_fdi(&mut self.0)?)
    }
    fn tick(&mut self, nav: &[f32; 16], f: &WireSensorFrame) -> Result<ControlOutput> {
        let [qw, qx, qy, qz, vel_n, vel_e, vel_d, pos_n, pos_e, pos_d, bgx, bgy, bgz, bax, bay, baz] =
            *nav;
        let nav = ctl::pulseengine::falcon_cascade::types::NavState {
            qw,
            qx,
            qy,
            qz,
            vel_n,
            vel_e,
            vel_d,
            pos_n,
            pos_e,
            pos_d,
            bgx,
            bgy,
            bgz,
            bax,
            bay,
            baz,
        };
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        let o = c.call_tick(&mut self.0, nav, f.into())?;
        Ok(ControlOutput {
            motors: [o.m1, o.m2, o.m3, o.m4],
            flying: o.status.flying,
            max_motor: o.status.max_motor,
            failed_rotor: o.status.failed_rotor,
        })
    }
    fn keep_warm(&mut self, f: &WireSensorFrame) -> Result<()> {
        let frame: ctl::pulseengine::falcon_cascade::types::SensorFrame = f.into();
        let c = self.1.pulseengine_falcon_cascade_flight_control();
        Ok(c.call_keep_warm(&mut self.0, frame.imu)?)
    }
}

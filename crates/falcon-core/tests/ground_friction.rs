//! THE SIMULATED GROUND HOLDS A STANDING VEHICLE.
//!
//! A vehicle standing in the wind stays where it is and level, up to the
//! friction limit.

use falcon_core::relay_fsm::{Event, Mode};
use falcon_core::{FlightBackend, FlightSupervisor, GROUND_FRICTION, SimBackend};

const DT: f32 = 0.001;
const LEVEL: [[f32; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn standing(wind: f32) -> SimBackend {
    let mut p = SimBackend::new(LEVEL, DT);
    p.ground_contact = true;
    p.wind = [0.0, wind, 0.0];
    p
}

/// Estimated minus true thrust axis, along the wind.
fn tilt_error(sup: &FlightSupervisor, p: &SimBackend) -> f32 {
    let q = sup.state().q;
    (2.0 * (q[2] * q[3] - q[0] * q[1]) - p.r[1][2]).abs()
}

#[test]
fn a_vehicle_standing_in_the_wind_stays_put_and_level() {
    for wind in [0.0, 5.0, 12.0] {
        let mut p = standing(wind);
        let mut sup = FlightSupervisor::new([0.0; 3], 50.0, 5.0, 14.0);
        sup.command(Event::Arm, true, true);
        for _ in 0..10_000 {
            sup.step(&mut p);
        }
        assert_eq!(sup.mode(), Mode::Armed);
        assert_eq!(p.pos, [0.0; 3], "{wind} m/s");
        assert!(tilt_error(&sup, &p) < 1e-4, "{wind} m/s");

        sup.command(Event::RequestTakeoff, true, true);
        while p.pos[2] > -1.0 {
            sup.step(&mut p);
        }
        // Measured 0.00001 at 5 m/s.
        assert!(tilt_error(&sup, &p) < 0.002, "{}", tilt_error(&sup, &p));
    }
}

/// The ground holds only up to the friction limit. The wind force on this
/// vehicle is 0.15 m/s2 per m/s of wind.
#[test]
fn a_force_above_the_friction_limit_moves_the_vehicle() {
    let limit = GROUND_FRICTION * 9.81 / 0.15;
    let drift = |wind| {
        let mut p = standing(wind);
        for _ in 0..2_000 {
            p.write_motors(&[0.0; 4]);
        }
        p.pos[1]
    };
    assert_eq!(drift(0.95 * limit), 0.0);
    assert!(drift(1.05 * limit) > 0.1);
}

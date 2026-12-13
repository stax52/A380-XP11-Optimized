//! The ND chrono for the native NDs (FlyByWire's `ND/Chrono.tsx`, which only the
//! Chromium ND has). The glareshield CHRONO button sends
//! `H:A32NX_EFIS_{L,R}_CHRONO_PUSHED`; each press goes hidden -> running ->
//! stopped -> hidden, and a new run starts from zero. The time counts the
//! simulator's time step and, like Chrono.tsx, ignores a step of 60 s or more
//! (a time jump).
//!
//! Published for the C++ ND (`a380-displays/displays/nd/nd.cpp`, `chrono`) as
//! `L:A32NX_XP_ND_{L,R}_CHRONO_STATE` (0 hidden, 1 running, 2 stopped) and
//! `L:A32NX_XP_ND_{L,R}_CHRONO_ELAPSED` (seconds, at most 99 h 59 min).

use std::sync::Mutex;

use systems::simulation::{SimulatorReaderWriter, VariableIdentifier};

const SIDES: [(&str, &str, &str); 2] = [
    ("A32NX_EFIS_L_CHRONO_PUSHED", "A32NX_XP_ND_L_CHRONO_STATE", "A32NX_XP_ND_L_CHRONO_ELAPSED"),
    ("A32NX_EFIS_R_CHRONO_PUSHED", "A32NX_XP_ND_R_CHRONO_STATE", "A32NX_XP_ND_R_CHRONO_ELAPSED"),
];

const MAX_ELAPSED_S: f64 = 359_940.;

#[derive(Default, Clone, Copy, Debug, PartialEq)]
struct Side {
    state: u8,
    elapsed: f64,
}

impl Side {
    fn push(&mut self) {
        *self = match self.state {
            0 => Side { state: 1, elapsed: 0. },
            1 => Side { state: 2, ..*self },
            _ => Side::default(),
        };
    }

    fn advance(&mut self, delta: f64) {
        if self.state == 1 && delta > 0. && delta < 60. {
            self.elapsed = (self.elapsed + delta).min(MAX_ELAPSED_S);
        }
    }
}

struct Chrono {
    sides: [Side; 2],
    ids: Option<[(VariableIdentifier, VariableIdentifier); 2]>,
}

static CHRONO: Mutex<Chrono> = Mutex::new(Chrono { sides: [Side { state: 0, elapsed: 0. }; 2], ids: None });

/// Once a frame, with the frame's cockpit H: events (names without `H:`).
pub(crate) fn tick(vars: &mut crate::Vars, delta: f64, h_events: &[String]) {
    let mut c = CHRONO.lock().unwrap_or_else(|e| e.into_inner());
    let ids = *c.ids.get_or_insert_with(|| {
        SIDES.map(|(_, state, elapsed)| (vars.add(state.to_string(), crate::NAMED), vars.add(elapsed.to_string(), crate::NAMED)))
    });
    for (i, (event, _, _)) in SIDES.iter().enumerate() {
        let side = &mut c.sides[i];
        side.advance(delta);
        for _ in h_events.iter().filter(|e| e.trim_start_matches("H:") == *event) {
            side.push();
        }
        vars.write(&ids[i].0, side.state as f64);
        vars.write(&ids[i].1, side.elapsed.floor());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_press_starts_the_next_stops_and_the_third_hides() {
        let mut s = Side::default();
        s.push();
        s.advance(1.5);
        s.advance(2.0);
        assert_eq!(s, Side { state: 1, elapsed: 3.5 });
        s.push();
        s.advance(10.);
        assert_eq!(s, Side { state: 2, elapsed: 3.5 });
        s.push();
        assert_eq!(s, Side::default());
        s.push();
        assert_eq!(s, Side { state: 1, elapsed: 0. });
    }

    #[test]
    fn time_jumps_and_pauses_do_not_count() {
        let mut s = Side::default();
        s.push();
        s.advance(0.);
        s.advance(120.);
        s.advance(-1.);
        s.advance(0.25);
        assert_eq!(s.elapsed, 0.25);
    }

    #[test]
    fn it_stops_at_99_hours_59_minutes() {
        let mut s = Side { state: 1, elapsed: MAX_ELAPSED_S - 1. };
        s.advance(30.);
        assert_eq!(s.elapsed, MAX_ELAPSED_S);
    }
}

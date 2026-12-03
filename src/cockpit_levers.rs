//! The sidesticks and the speedbrake lever, drawn where FlyByWire's systems
//! put them (A32NX_Interior_Sidestick.xml, A32NX_Interior_Handling.xml
//! FBW_HANDLING_Lever_Spoilers_Template).

use systems::simulation::{SimulatorReaderWriter, VariableIdentifier, VariableRegistry};

use crate::throttle::Cockpit;
use crate::xp::{DataRef, Xplm};
use crate::Vars;

const STICK_X: &str = "fbw/cockpit/yoke_lever_stick1_l_r";
const STICK_Y: &str = "fbw/cockpit/yoke_lever_stick_fore1_aft";
const SPEEDBRAKE: &str = "fbw/cockpit/lever_speed_brake";
/// X-Plane's documented joystick axis-assignment function for Speedbrakes.
const AXIS_SPEEDBRAKES: usize = 14;
const AXIS_MOVE_EPSILON: f64 = 1e-4;

/// Only an actual movement is treated as an input. At aircraft load an
/// assigned hardware axis can still hold an outdated position; do not use
/// that first reading to unexpectedly deploy the spoilers.
fn moved_axis(previous: &mut Option<f64>, current: Option<f64>) -> Option<f64> {
    let current = current.filter(|v| v.is_finite())?.clamp(0., 1.);
    let moved = previous.is_some_and(|last| (current - last).abs() > AXIS_MOVE_EPSILON);
    *previous = Some(current);
    moved.then_some(current)
}
/// The F/O's sidestick: X-Plane has one joystick, the captain's, and the real sticks are not coupled.
const FO_STICK: [&str; 2] = ["fbw/cockpit/yoke_lever_stick2_l_r", "fbw/cockpit/yoke_lever_stick_fore2_aft"];

pub fn sidestick_fraction(position: f64) -> f64 {
    ((position + 1.) / 2.).clamp(0., 1.)
}

pub fn speedbrake_fraction(armed: bool, handle: f64) -> f64 {
    if armed {
        0.
    } else {
        ((1. + 2. * handle) / 3.).clamp(0., 1.)
    }
}

pub fn xplane_speedbrake_for_lever(fraction: f64) -> f64 {
    if fraction < 1. / 6. {
        -0.5
    } else {
        ((3. * fraction - 1.) / 2.).clamp(0., 1.)
    }
}

pub struct CockpitLevers {
    stick_x: VariableIdentifier,
    stick_y: VariableIdentifier,
    handle: VariableIdentifier,
    armed: VariableIdentifier,
    sticks: [Cockpit; 2],
    speedbrake: Cockpit,
    xplane_speedbrake: Option<DataRef>,
    legacy_speedbrake: Option<DataRef>,
    speedbrake_axis_avail: Option<DataRef>,
    speedbrake_axis_value: Option<DataRef>,
    last_speedbrake_axis: Option<f64>,
    fo_stick: [Option<DataRef>; 2],
    ticks: u32,
}

impl CockpitLevers {
    pub fn new(vars: &mut Vars, xplm: &Xplm) -> Self {
        Self {
            stick_x: vars.get("SIDESTICK_POSITION_X".into()),
            stick_y: vars.get("SIDESTICK_POSITION_Y".into()),
            handle: vars.get("SPOILERS_HANDLE_POSITION".into()),
            armed: vars.get("SPOILERS_ARMED".into()),
            sticks: [Cockpit::new(STICK_X), Cockpit::new(STICK_Y)],
            speedbrake: Cockpit::new(SPEEDBRAKE),
            xplane_speedbrake: xplm.find("sim/cockpit2/controls/speedbrake_ratio"),
            legacy_speedbrake: if crate::xp11_shim::is_xp11() { xplm.find("sim/flightmodel/controls/sbrkrqst") } else { None },
            speedbrake_axis_avail: xplm.find("sim/joystick/joy_mapped_axis_avail"),
            speedbrake_axis_value: xplm.find("sim/joystick/joy_mapped_axis_value"),
            last_speedbrake_axis: None,
            fo_stick: [None; 2],
            ticks: 0,
        }
    }

    pub fn update(&mut self, vars: &mut Vars, xplm: &Xplm) -> Option<f64> {
        self.ticks = self.ticks.wrapping_add(1);
        let look = self.ticks % 60 == 1;
        let stick = [vars.read(&self.stick_x), vars.read(&self.stick_y)];
        for (lever, position) in self.sticks.iter_mut().zip(stick) {
            if look || lever.dataref.is_some() {
                lever.write(xplm, sidestick_fraction(position) as f32);
            }
        }
        for (d, name) in self.fo_stick.iter_mut().zip(FO_STICK) {
            if d.is_none() && look {
                *d = xplm.find(name);
            }
            if let Some(d) = *d {
                if xplm.get_f(d) != 0.5 {
                    xplm.set_f(d, 0.5);
                }
            }
        }
        // XP11's stock speedbrake dataref is not always driven when another
        // plugin owns the control surfaces. Read the mapped physical axis
        // directly and mirror only *movement* onto the native handle, which
        // the PRIM computers read on their next tick.
        let [direct] = crate::xp11_axes::read(xplm, [AXIS_SPEEDBRAKES]);
        let physical_move = if direct.is_some() {
            moved_axis(&mut self.last_speedbrake_axis, direct)
        } else { match (self.speedbrake_axis_avail, self.speedbrake_axis_value) {
            (Some(a), Some(v)) => {
                let mut avail = [0 as std::os::raw::c_int; AXIS_SPEEDBRAKES + 1];
                let mut raw = [0f32; AXIS_SPEEDBRAKES + 1];
                xplm.get_vi(a, &mut avail);
                xplm.get_vf(v, &mut raw);
                if avail[AXIS_SPEEDBRAKES] != 0 {
                    moved_axis(&mut self.last_speedbrake_axis, Some(raw[AXIS_SPEEDBRAKES] as f64))
                } else {
                    self.last_speedbrake_axis = None;
                    None
                }
            }
            _ => None,
        }};
        if self.ticks % 300 == 1 { crate::log(&format!("XP11 controls: speedbrake physical assignment={direct:?}, moved={physical_move:?}")); }
        let dragged = if look || self.speedbrake.dataref.is_some() { self.speedbrake.moved(xplm) } else { None };
        let request = physical_move.or_else(|| dragged.map(|v| xplane_speedbrake_for_lever(v as f64)));
        if let Some(ratio) = request {
            for d in [self.xplane_speedbrake, self.legacy_speedbrake].into_iter().flatten() {
                xplm.set_f(d, ratio as f32);
            }
            let (armed, handle) = crate::prim::SimReadings::spoilers_from_xplane(ratio);
            self.speedbrake.write(xplm, speedbrake_fraction(armed, handle) as f32);
            return Some(ratio);
        }
        let native = self.legacy_speedbrake.or(self.xplane_speedbrake).map(|d| xplm.get_f(d) as f64);
        if look || self.speedbrake.dataref.is_some() {
            let armed = vars.read(&self.armed) != 0.;
            self.speedbrake.write(xplm, speedbrake_fraction(armed, vars.read(&self.handle)) as f32);
        }
        if crate::xp11_shim::is_xp11() { native } else { None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hardware_speedbrake_only_changes_after_physical_movement() {
        let mut previous = None;
        assert_eq!(moved_axis(&mut previous, Some(0.6)), None);
        assert_eq!(moved_axis(&mut previous, Some(0.6)), None);
        assert_eq!(moved_axis(&mut previous, Some(0.95)), Some(0.95));
        assert_eq!(moved_axis(&mut previous, Some(f64::NAN)), None);
        assert_eq!(moved_axis(&mut previous, None), None);
        assert_eq!(moved_axis(&mut previous, Some(0.0)), Some(0.0));
    }

    #[test]
    fn the_sidestick_sits_mid_clip_when_centred() {
        assert_eq!(sidestick_fraction(0.), 0.5);
        assert_eq!(sidestick_fraction(-1.), 0.);
        assert_eq!(sidestick_fraction(1.), 1.);
        assert_eq!(sidestick_fraction(3.), 1.);
    }

    #[test]
    fn the_speedbrake_lever_has_armed_retracted_and_full_positions() {
        assert_eq!(speedbrake_fraction(true, 0.7), 0.);
        assert!((speedbrake_fraction(false, 0.) - 1. / 3.).abs() < 1e-12);
        assert_eq!(speedbrake_fraction(false, 1.), 1.);
    }

    #[test]
    fn dragging_the_speedbrake_lever_reaches_x_planes_handle_and_back() {
        assert_eq!(xplane_speedbrake_for_lever(0.), -0.5);
        for handle in [0., 0.25, 0.5, 1.] {
            let back = xplane_speedbrake_for_lever(speedbrake_fraction(false, handle));
            assert!((back - handle).abs() < 1e-12, "{handle} -> {back}");
        }
    }
}

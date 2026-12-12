//! Cockpit clicks `sound_triggers.txt` leaves out.
//!
//! The converter writes `sound_triggers.txt` from the MSFS model behaviour
//! templates it can expand, and most switches click from it (2275 triggers on
//! 11 December). Three groups stayed silent on that flight:
//!
//! - Switches set up through FlyByWire's own templates with the sound given
//!   on the instance (`FBW_Airbus_LIGHTING_Switch_Light_Landing_Template`,
//!   `..._Wing_`, `..._Beacon_`, Asobo's logo template): LAND L, WING, BEACON
//!   and LOGO were clicked 36 times and never sounded, while STROBE, NOSE,
//!   RWY TURN OFF, NAV and the signs, set up through templates the converter
//!   does expand, clicked. [`XML_CLICKS`] is every `UseTemplate` in the
//!   cockpit behaviour XML (`A380_Cockpit_Behavior.xml`, `behaviour/*.xml`)
//!   that names an `ANIM_NAME` and a literal `WWISE_EVENT`/`_1`/`_2`; the ones
//!   no trigger covers are watched here with [`Settle`].
//! - Other cockpit commands with no trigger at all (the RMP NAV selector on
//!   that flight): [`default_event`] picks the click by the control's kind.
//! - The FCU knobs: their push/pull animations have no trigger, and turning
//!   them only clicked when the rotation animation happened to cross one
//!   point of its travel (3 clicks for the whole flight's ALT changes).
//!   `afs_events` hands each detent and each push or pull here instead
//!   ([`fcu_event`]), as ToLiss's FCU clicks once per detent.

/// `(ANIM_NAME, event as the value rises, event as it falls)`, from
/// FlyByWire's cockpit behaviour XML (see the module doc).
pub const XML_CLICKS: &[(&str, &str, &str)] = &[
    ("KNOB_AUTOPILOT_SELECTOR_ALT", "lswitch", "lswitch"),
    ("KNOB_CHRONO_RUN", "smallknob", "smallknob"),
    ("KNOB_FCU_SELECTOR_ALT", "lswitch", "lswitch"),
    ("KNOB_OVHD_AUDIOSWITCH", "turnknob", "turnknob"),
    ("SWITCH_GLARESHIELD_CS_OIT_SIDE", "lswitch", "lswitch"),
    ("SWITCH_GLARESHIELD_FO_OIT_SIDE", "lswitch", "lswitch"),
    ("SWITCH_LAPTOP_CS_POWER", "lswitch", "lswitch"),
    ("SWITCH_LAPTOP_FO_POWER", "lswitch", "lswitch"),
    ("SWITCH_OVHD_DLS", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EVAC_CAPT", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_BEACON", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_LANDL", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_LOGO", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_NAVLOGO", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_NOSE", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_RWY", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_STROBE", "lswitch", "lswitch"),
    ("SWITCH_OVHD_EXTLT_WING", "lswitch", "lswitch"),
    ("SWITCH_OVHD_INTLT_ANNLT", "lswitch", "lswitch"),
    ("SWITCH_OVHD_INTLT_EMEREXIT", "lswitch", "lswitch"),
    ("SWITCH_OVHD_INTLT_NOSMOKING", "lswitch", "lswitch"),
    ("SWITCH_OVHD_INTLT_SEATBELT", "lswitch", "lswitch"),
    ("SWITCH_OVHD_INTLT_STORM", "lswitch", "lswitch"),
];

/// A value counts as moved once it settles this far from where it last clicked.
const SETTLE_STEP: f64 = 0.05;

/// Clicks once a cockpit animation value has moved and come to rest: a
/// switch flipped in one tick clicks on the next, one animated over several
/// ticks clicks once at the end, a three-position switch clicks at each stop.
/// The first reading only sets the start, so a loaded state is silent.
#[derive(Clone, Debug, Default)]
pub struct Settle {
    rest: Option<f64>,
    previous: Option<f64>,
}

impl Settle {
    /// `Some(true)` when the value has come to rest higher than it last
    /// rested, `Some(false)` lower, else `None`.
    pub fn step(&mut self, value: f64) -> Option<bool> {
        if !value.is_finite() {
            return None;
        }
        let previous = self.previous.replace(value);
        let Some(rest) = self.rest else {
            self.rest = Some(value);
            return None;
        };
        let still = previous.is_some_and(|p| (p - value).abs() < 1e-6);
        if still && (value - rest).abs() >= SETTLE_STEP {
            self.rest = Some(value);
            return Some(value > rest);
        }
        None
    }
}

/// The command suffixes the converted cockpit puts after a control's name.
const SUFFIXES: &[&str] = &["_up", "_down", "_click", "_left", "_right", "_push", "_pull", "_inc", "_dec", "_toggle"];

/// `fbw/cockpit/SWITCH_X_up` -> `fbw/cockpit/SWITCH_X`.
pub fn control_of(command: &str) -> &str {
    SUFFIXES.iter().find_map(|s| command.strip_suffix(s)).unwrap_or(command)
}

/// The click for a cockpit command no trigger covers, by the kind of control
/// its name says it is, as `(on press, on release)`; `None` for things that
/// are not switches (tables, doors, windows have their own sounds) and for
/// the FCU's knobs, which [`fcu_event`] handles.
pub fn default_event(command: &str) -> Option<(&'static str, Option<&'static str>)> {
    let name = control_of(command).rsplit('/').next()?;
    if name.ends_with("_CLICK") || name.starts_with("KNOB_FCU_") || name.starts_with("PUSH_KNOB_FCU_") {
        return None;
    }
    if name.starts_with("SWITCH_") {
        Some(("lswitch", None))
    } else if name.starts_with("KNOB_") {
        Some(("turnknob", None))
    } else if name.starts_with("PUSH_") {
        Some(("pb1on", Some("pb1off")))
    } else {
        None
    }
}

/// Which FCU knob clicked: each turning knob has its own rate limit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FcuKnob {
    Spd,
    Hdg,
    Alt,
    Vs,
    Baro(usize),
}

/// Turning a detent, or pushing or pulling the knob.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FcuAction {
    Turn,
    PushPull,
}

/// The click for one FCU knob action: a detent of turning is `QNHknob`, the
/// sound the converter already gives the knobs' rotation; a push or pull is
/// `pulloutknob`.
pub fn fcu_event(action: FcuAction) -> &'static str {
    match action {
        FcuAction::Turn => "QNHknob",
        FcuAction::PushPull => "pulloutknob",
    }
}

/// The FCU knobs' rotation animations. Each detent moves one of these
/// whatever sent it (a command, a script's key event, a hardware binding),
/// so they are watched too, through the same per-knob limit as the events:
/// the ALT knob sent no command at all on the 11 December flight.
pub const FCU_ROTATIONS: &[(&str, FcuKnob)] = &[
    ("fbw/cockpit/KNOB_FCU_SPEED", FcuKnob::Spd),
    ("fbw/cockpit/KNOB_FCU_HDG", FcuKnob::Hdg),
    ("fbw/cockpit/KNOB_FCU_ALT", FcuKnob::Alt),
    ("fbw/cockpit/KNOB_FCU_UPDN", FcuKnob::Vs),
    ("fbw/cockpit/KNOB_EFIS_CS_BARO1", FcuKnob::Baro(0)),
    ("fbw/cockpit/KNOB_EFIS_FO_BARO1", FcuKnob::Baro(1)),
];

/// The rotation animations whose one-point trigger the per-detent click
/// replaces, so a detent never clicks twice.
pub fn is_fcu_rotation(dataref: &str) -> bool {
    FCU_ROTATIONS.iter().any(|(d, _)| *d == dataref)
}

/// A knob's detents closer together than this click once: the event and the
/// animation of one detent reach here a tick apart, and a fast spin is a
/// rattle, not a machine gun.
pub const KNOB_CLICK_GAP_S: f64 = 0.06;

/// The `XML_CLICKS` entries no trigger covers, as `(dataref, rising, falling)`.
pub fn uncovered<'a>(covered: impl Fn(&str) -> bool) -> Vec<(String, &'static str, &'static str)> {
    XML_CLICKS
        .iter()
        .map(|(anim, up, down)| (format!("fbw/cockpit/{anim}"), *up, *down))
        .filter(|(dataref, _, _)| !covered(dataref))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_silent_light_switches_are_in_the_table() {
        for anim in ["SWITCH_OVHD_EXTLT_LANDL", "SWITCH_OVHD_EXTLT_WING", "SWITCH_OVHD_EXTLT_BEACON", "SWITCH_OVHD_EXTLT_LOGO"] {
            let row = XML_CLICKS.iter().find(|(a, _, _)| *a == anim).unwrap_or_else(|| panic!("{anim}"));
            assert_eq!((row.1, row.2), ("lswitch", "lswitch"));
        }
    }

    #[test]
    fn only_switches_no_trigger_covers_are_watched() {
        let covered = |d: &str| d.ends_with("EXTLT_STROBE") || d.ends_with("EXTLT_NOSE");
        let watched = uncovered(covered);
        assert!(watched.iter().any(|(d, _, _)| d == "fbw/cockpit/SWITCH_OVHD_EXTLT_LANDL"));
        assert!(!watched.iter().any(|(d, _, _)| d.ends_with("EXTLT_STROBE")));
        assert_eq!(watched.len(), XML_CLICKS.len() - 2);
    }

    #[test]
    fn a_switch_clicks_once_it_comes_to_rest_and_never_on_the_first_reading() {
        let mut s = Settle::default();
        assert_eq!(s.step(1.), None, "loaded state");
        assert_eq!(s.step(1.), None);
        assert_eq!(s.step(0.), None, "moving");
        assert_eq!(s.step(0.), Some(false), "at rest, lower");
        assert_eq!(s.step(0.), None, "once");
        // An animated travel clicks once, at its end.
        for v in [0.2, 0.5, 0.8, 1.0] {
            assert_eq!(s.step(v), None);
        }
        assert_eq!(s.step(1.0), Some(true));
        // A three-position switch clicks at each stop.
        let mut s = Settle::default();
        s.step(0.);
        s.step(0.5);
        assert_eq!(s.step(0.5), Some(true));
        s.step(1.);
        assert_eq!(s.step(1.), Some(true));
        // Jitter is not a click.
        s.step(1.02);
        assert_eq!(s.step(1.02), None);
        assert_eq!(s.step(f64::NAN), None);
    }

    #[test]
    fn uncovered_commands_click_by_their_kind() {
        assert_eq!(control_of("fbw/cockpit/SWITCH_OVHD_EXTLT_LANDL_up"), "fbw/cockpit/SWITCH_OVHD_EXTLT_LANDL");
        assert_eq!(control_of("fbw/cockpit/PUSH_FCU_LOC_click"), "fbw/cockpit/PUSH_FCU_LOC");
        assert_eq!(default_event("fbw/cockpit/KNOB_RMP_3_NAV_SEL_down"), Some(("turnknob", None)));
        assert_eq!(default_event("fbw/cockpit/SWITCH_OVHD_EXTLT_LANDL_up"), Some(("lswitch", None)));
        assert_eq!(default_event("fbw/cockpit/PUSH_OVHD_ELEC_GEN2_click"), Some(("pb1on", Some("pb1off"))));
        assert_eq!(default_event("fbw/cockpit/A380_CPT_TABLE_CLICK_click"), None, "has its own sound");
        assert_eq!(default_event("fbw/cockpit/KNOB_FCU_ALT_up"), None, "the FCU's own path");
        assert_eq!(default_event("fbw/cockpit/lever_speed_brake"), None);
    }

    #[test]
    fn fcu_knobs_click_per_detent_and_replace_the_one_point_rotation_trigger() {
        assert_eq!(fcu_event(FcuAction::Turn), "QNHknob");
        assert_eq!(fcu_event(FcuAction::PushPull), "pulloutknob");
        assert!(is_fcu_rotation("fbw/cockpit/KNOB_FCU_ALT"));
        assert!(is_fcu_rotation("fbw/cockpit/KNOB_FCU_SPEED"));
        assert!(!is_fcu_rotation("fbw/cockpit/KNOB_EFIS_CS_RANGE"), "the ND knobs already click per detent");
    }
}

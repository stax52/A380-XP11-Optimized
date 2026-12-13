//! X-Plane 11 tuning, read live from `Output/preferences/fbw_a380x_xp11_tuning.ini`
//! while the sim runs (checked every two seconds), so a test flight can try a
//! value, feel it, and change it without restarting X-Plane.
//!
//! `elevator_scale` multiplies the *aerodynamic* elevator deflection handed to
//! X-Plane 11 (the drawn surfaces are left alone). It exists for the X-Plane 11
//! pitch oscillation: on the 5 December 2026 test flight the autopilot porpoised
//! in every vertical mode, and hand flying felt over-sensitive, with the pitch
//! rate overshooting past zero by about half on releasing the stick. FlyByWire's
//! laws and elevator actuators are the same as in MSFS and X-Plane 12, so the
//! part that differs is how strongly X-Plane 11's flight model answers the
//! elevator; this scales that answer back for the laws. 1.0 is the unchanged
//! behaviour and the default; the value is clamped to 0.4..1.2. X-Plane 12 ignores
//! the file.
//!
//! `autopilot_elevator_scale` is the elevator strength while an autopilot is
//! engaged (default 0.45; never above `elevator_scale`), eased in and out over
//! about two seconds by [`ElevatorBlend`]. FlyByWire's autopilot turns a pitch
//! attitude error into a load factor demand with a gain that reaches 0.5 g per
//! degree at 300 kt true airspeed (A380PitchNormalLaw's ScheduledGain), which
//! leaves its loop little phase margin against the lag the elevator path has in
//! X-Plane 11 (FlyByWire's actuators, then X-Plane's next flight-model step).
//! The closed-loop lab (`prim::tests::xp11_autopilot_pitch_closed_loop_cases`,
//! on the airframe identified from the 5 December flights) needs about half of
//! X-Plane 11's elevator for the autopilot to stay well damped from 25 to 60 fps;
//! 0.45 keeps it damped with half as much lag again as the lab's reproduction of
//! the flight (0.5 only just), and hand flying keeps the full elevator.
//!
//! That was not enough at the higher dynamic pressures of the 6 December climb
//! and FL230 cruise (280-325 kt): v1.3 kept a 2.5-2.9 s, 0.2-0.4 g peak-to-peak
//! oscillation going. `autopilot_pitch_gain_max` (default 0.2 g per degree) holds
//! FlyByWire's autopilot gain to what it is at 200 kt true airspeed, so it
//! changes nothing slower than that (approach, flare). In the lab, carried to
//! those flights' conditions, this damps the loop at FL230 and FL350 with up to
//! twice the elevator lag fitted to the flight.
//!
//! `pitch_stick_curve` (default 0.5) softens the sidestick's pitch axis around
//! the centre for hand flying: FlyByWire's normal law asks a load factor in
//! proportion to the stick (about 0.1 g for a tenth of travel), and on the
//! 6 December flight a tenth of a desktop joystick's travel -- the size of
//! nearly every correction flown -- pitched the aircraft at 0.4-1 deg/s. The
//! curve is [`stick_curve`]: small inputs get half the effect, full deflection
//! is unchanged (rotation, flare, protections).
//!
//! `elevator_follow_band_deg` (default 0.5) is for the small, steady up and
//! down motion left on the autopilot (6 December v1.5 flight: about 0.1 g
//! peak to peak, every 3.3-3.6 s, in the climb and the whole cruise). The
//! elevator orders were swinging only +/-0.13 deg, and the elevators followed
//! at half that and a third of a second late: FlyByWire's hydraulic actuator
//! moves at a rate that grows with the *square* of its position error
//! (`LinearActuator::open_loop_flow`; the flight fits 20 deg/s per deg^2), so
//! a 0.05 deg correction takes about a second where a 1 deg one takes a
//! twentieth. That amplitude-dependent lag is what keeps a small oscillation
//! going at constant size whatever the gain. [`ElevatorFollower`] hands
//! X-Plane the order through a 0.06 s lag instead, held within this many
//! degrees of the actuator's own position, so small corrections reach the
//! flight model at once while large movements, rate limits and failures stay
//! FlyByWire's. 0 hands X-Plane the actuator's position as before.
//!
//! `fcu_knob_lower_half_pulls` (default 1) turns the FCU and EFIS baro knobs'
//! clicks the right way round. In FlyByWire's MSFS cockpit (legacy mouse
//! mode) and in the ToLiss Airbuses, the upper half of a knob pushes
//! (managed) and the lower half pulls (selected). The converted cockpit has it
//! the other way: its click zone sends PULL for the upper half and PUSH for
//! the lower. On the 6 December flight that turned every pilot action round:
//! the lower half (meant as pull, selected speed or V/S) pushed, and the upper
//! half of the ALT knob (meant as push, managed descent) pulled into OP DES.
//! The cockpit's script is in the aircraft package, so the plugin swaps the
//! `fbw/event/..._PUSH`/`_PULL` commands of those knobs instead. A hardware
//! button bound to one of those commands is swapped too; 0 restores the
//! commands' plain meaning.
//!
//! `stabilizer_offset_deg` (default 1.3) sets X-Plane 11's stabiliser this
//! many degrees nose down of FlyByWire's THS. FlyByWire sets the take-off
//! trim from the CG with a schedule made for its MSFS flight model (2.83 deg
//! nose up at 36.5 % MAC). In all six recorded take-offs (4-11 December, 368 t,
//! CG 36.2-36.6 %, CONF 1+F) X-Plane 11's aircraft rotated at 2-3 deg/s on a
//! tenth of the stick, and after the stick was let go at 5-6 deg the nose
//! kept rising to 10-13.7 deg on its own: FlyByWire keeps the ground law for
//! 5 s after lift-off (A380PitchNormalLaw: in_flight waits 5 s), so stick
//! centred is elevator centred and only the trim acts. Flight mode then put
//! 1.3-4.4 deg of nose-down elevator on and trimmed the THS from about 3.0 to
//! about 1.35 (elevator-corrected, 20 s after lift-off, 175-187 kt): the trim
//! X-Plane 11's model needs there is about 1.5 deg less nose up than the
//! take-off setting, less a little for the lower speed and ground effect at
//! lift-off. The offset is constant, so in flight the autotrim simply settles
//! that much higher on FlyByWire's scale and the stabiliser X-Plane flies is
//! the same as before; landing is the same (the THS resets only at taxi speed,
//! 27 kt on 11 December). FlyByWire's own THS, its take-off setting and the
//! ECAM indication are untouched, so no PITCH TRIM/CG DISAGREE check moves.
//! 0 hands X-Plane FlyByWire's THS as before.
//!
//! `native_slow_screen_fps` (default 15) and `native_nd_full_rate` (default 0)
//! set how often the C++ screens redraw. On 13 December, with the NDs added
//! to the C++ screens on a six-core, six-thread CPU, X-Plane used 2.4-2.9
//! cores and XPHFBW 2.2-2.4; the C++ screens' render threads (inside
//! X-Plane) took 5-15 ms per ND frame, 3-12 ms per EWD frame and 9-20 ms per
//! PFD frame at 17-24 frames a second, and the frame rate fell from v1.9's
//! 25-26 to 20-21 (17-18 in the descent). The PFDs keep drawing every frame,
//! paced to X-Plane's; the NDs, EWD, SD, standby instruments and FCU draw at
//! most `native_slow_screen_fps` times a second (X-Plane 12 keeps 30 and
//! full-rate NDs). `native_nd_full_rate=1` puts the NDs back on every frame.

use std::sync::Mutex;
use std::time::{Duration, Instant};

pub const FILE: &str = "Output/preferences/fbw_a380x_xp11_tuning.ini";
const RELOAD: Duration = Duration::from_secs(2);
const TEMPLATE: &str = "; A380 X-Plane 11 tuning, read every 2 seconds while X-Plane runs.\n\
; elevator_scale: strength of the elevator in X-Plane 11's flight model.\n\
; 1.0 = unchanged (recommended).\n\
elevator_scale=1.0\n\
; autopilot_elevator_scale: the elevator strength while the autopilot flies (0.45 = a little under half).\n\
autopilot_elevator_scale=0.45\n\
; autopilot_pitch_gain_max: the most load factor (g) the autopilot asks per degree of pitch error.\n\
autopilot_pitch_gain_max=0.2\n\
; pitch_stick_curve: 0 = linear stick; 0.5 = small pitch inputs half as strong, full deflection unchanged.\n\
pitch_stick_curve=0.5\n\
; elevator_follow_band_deg: small elevator corrections reach X-Plane without the hydraulic lag (0 = off).\n\
elevator_follow_band_deg=0.5\n\
; fcu_knob_lower_half_pulls: 1 = lower half of an FCU knob pulls (selected), upper half pushes (managed), as ToLiss; 0 = reversed.\n\
fcu_knob_lower_half_pulls=1\n\
; stabilizer_offset_deg: X-Plane's stabiliser this many degrees nose down of FlyByWire's trim, so the take-off trim fits X-Plane 11 (0 = off).\n\
stabilizer_offset_deg=1.3\n\
; native_slow_screen_fps: how often the C++ NDs, EWD, SD, standby and FCU screens redraw (5-60); the PFDs always follow X-Plane's frames.\n\
native_slow_screen_fps=15\n\
; native_nd_full_rate: 1 = the C++ NDs redraw every frame like the PFDs (costs frame rate on a 6-core CPU); 0 = at native_slow_screen_fps.\n\
native_nd_full_rate=0\n";

/// `pitch_stick_curve` when the file does not set it.
pub const PITCH_STICK_CURVE: f64 = 0.5;

/// `autopilot_pitch_gain_max` when the file does not set it: FlyByWire's
/// autopilot asks 0.5 g per degree of pitch error from 300 kt true airspeed
/// (0.3 at 250 kt, 0.2 at 200 kt; A380PitchNormalLaw's ScheduledGain).
pub const AUTOPILOT_PITCH_GAIN_MAX: f64 = 0.2;

/// `autopilot_elevator_scale` when the file does not set it.
pub const AUTOPILOT_ELEVATOR_SCALE: f64 = 0.45;
/// `elevator_follow_band_deg` when the file does not set it.
pub const ELEVATOR_FOLLOW_BAND_DEG: f64 = 0.5;
/// `fcu_knob_lower_half_pulls` when the file does not set it.
pub const FCU_KNOB_LOWER_HALF_PULLS: bool = true;
/// `stabilizer_offset_deg` when the file does not set it (see the module's
/// documentation).
pub const STABILIZER_OFFSET_DEG: f64 = 1.3;
/// `native_slow_screen_fps` when the file does not set it.
pub const NATIVE_SLOW_SCREEN_FPS: f64 = 15.;
/// `native_nd_full_rate` when the file does not set it.
pub const NATIVE_ND_FULL_RATE: bool = false;

/// The C++ screens' settings, read by their render threads without a lock.
/// 66 666 us: [`NATIVE_SLOW_SCREEN_FPS`]'s interval.
static NATIVE_SLOW_PERIOD_US: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(66_666);
static NATIVE_ND_FULL: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(NATIVE_ND_FULL_RATE);

fn period_us(fps: f64) -> u64 {
    (1_000_000. / fps) as u64
}

/// The `native_slow_screen_fps` in `text`, clamped to 5..60, or the default.
pub fn parse_native_slow_screen_fps(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("native_slow_screen_fps")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(NATIVE_SLOW_SCREEN_FPS, |v| v.clamp(5., 60.))
}

/// The `native_nd_full_rate` in `text` (1/0), or the default.
pub fn parse_native_nd_full_rate(text: &str) -> bool {
    match crate::efb::parse_ini(text).get("native_nd_full_rate").map(|v| v.trim()) {
        Some("1") => true,
        Some("0") => false,
        _ => NATIVE_ND_FULL_RATE,
    }
}

/// How long a C++ screen that is not full-rate waits between redraws:
/// 33 ms on X-Plane 12, else from `native_slow_screen_fps`. Lock-free.
pub fn native_slow_period() -> std::time::Duration {
    if !crate::xp11_shim::is_xp11() {
        return std::time::Duration::from_millis(33);
    }
    std::time::Duration::from_micros(NATIVE_SLOW_PERIOD_US.load(std::sync::atomic::Ordering::Relaxed))
}

/// Whether the C++ NDs redraw every frame: always on X-Plane 12, else
/// `native_nd_full_rate`. Lock-free.
pub fn native_nd_full_rate() -> bool {
    !crate::xp11_shim::is_xp11() || NATIVE_ND_FULL.load(std::sync::atomic::Ordering::Relaxed)
}
/// [`ElevatorFollower`]'s lag behind the order, s: a well-damped elevator
/// servo's small-signal response.
pub const ELEVATOR_FOLLOW_TAU_S: f64 = 0.06;
/// How fast [`ElevatorBlend`] moves the elevator strength, per second.
const BLEND_PER_S: f64 = 0.25;

struct State {
    checked_at: Option<Instant>,
    elevator_scale: f64,
    autopilot_elevator_scale: f64,
    autopilot_pitch_gain_max: f64,
    pitch_stick_curve: f64,
    elevator_follow_band_deg: f64,
    fcu_knob_lower_half_pulls: bool,
    stabilizer_offset_deg: f64,
    template_written: bool,
}

static STATE: Mutex<State> = Mutex::new(State {
    checked_at: None,
    elevator_scale: 1.0,
    autopilot_elevator_scale: AUTOPILOT_ELEVATOR_SCALE,
    autopilot_pitch_gain_max: AUTOPILOT_PITCH_GAIN_MAX,
    pitch_stick_curve: PITCH_STICK_CURVE,
    elevator_follow_band_deg: ELEVATOR_FOLLOW_BAND_DEG,
    fcu_knob_lower_half_pulls: FCU_KNOB_LOWER_HALF_PULLS,
    stabilizer_offset_deg: STABILIZER_OFFSET_DEG,
    template_written: false,
});

/// The `elevator_scale` in `text`, clamped, or 1.0 when absent or unreadable.
pub fn parse_elevator_scale(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("elevator_scale")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(1.0, |v| v.clamp(0.4, 1.2))
}

/// The `autopilot_elevator_scale` in `text`, clamped to 0.3..1.2, or
/// [`AUTOPILOT_ELEVATOR_SCALE`] when absent or unreadable.
pub fn parse_autopilot_elevator_scale(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("autopilot_elevator_scale")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(AUTOPILOT_ELEVATOR_SCALE, |v| v.clamp(0.3, 1.2))
}

/// The `autopilot_pitch_gain_max` in `text` (g per degree), clamped to
/// 0.1..0.5, or [`AUTOPILOT_PITCH_GAIN_MAX`] when absent or unreadable.
pub fn parse_autopilot_pitch_gain_max(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("autopilot_pitch_gain_max")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(AUTOPILOT_PITCH_GAIN_MAX, |v| v.clamp(0.1, 0.5))
}

/// The `pitch_stick_curve` in `text`, clamped to 0..0.9, or
/// [`PITCH_STICK_CURVE`] when absent or unreadable.
pub fn parse_pitch_stick_curve(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("pitch_stick_curve")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(PITCH_STICK_CURVE, |v| v.clamp(0., 0.9))
}

/// The `elevator_follow_band_deg` in `text`, clamped to 0..2, or
/// [`ELEVATOR_FOLLOW_BAND_DEG`] when absent or unreadable.
pub fn parse_elevator_follow_band_deg(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("elevator_follow_band_deg")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(ELEVATOR_FOLLOW_BAND_DEG, |v| v.clamp(0., 2.))
}

/// The `fcu_knob_lower_half_pulls` in `text` (0 or 1), or
/// [`FCU_KNOB_LOWER_HALF_PULLS`] when absent or unreadable.
pub fn parse_fcu_knob_lower_half_pulls(text: &str) -> bool {
    match crate::efb::parse_ini(text).get("fcu_knob_lower_half_pulls").map(|v| v.trim().to_ascii_lowercase()) {
        Some(v) if ["0", "false", "no", "off"].contains(&v.as_str()) => false,
        Some(v) if ["1", "true", "yes", "on"].contains(&v.as_str()) => true,
        _ => FCU_KNOB_LOWER_HALF_PULLS,
    }
}

/// The `stabilizer_offset_deg` in `text`, clamped to 0..3, or
/// [`STABILIZER_OFFSET_DEG`] when absent or unreadable.
pub fn parse_stabilizer_offset_deg(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("stabilizer_offset_deg")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(STABILIZER_OFFSET_DEG, |v| v.clamp(0., 3.))
}

/// How far X-Plane's stabiliser sits nose down of FlyByWire's THS, degrees:
/// 0 on X-Plane 12, else the file's value or [`STABILIZER_OFFSET_DEG`].
pub fn stabilizer_offset_deg() -> f64 {
    if !crate::xp11_shim::is_xp11() {
        return 0.;
    }
    let _ = scales();
    STATE.lock().map_or(STABILIZER_OFFSET_DEG, |s| s.stabilizer_offset_deg)
}

/// Whether the FCU and EFIS baro knobs' PUSH and PULL commands are swapped
/// (see the module's documentation): the file's value on X-Plane 11, the
/// default on X-Plane 12 (whose cockpit is converted the same way).
pub fn fcu_knob_lower_half_pulls() -> bool {
    if !crate::xp11_shim::is_xp11() {
        return FCU_KNOB_LOWER_HALF_PULLS;
    }
    let _ = scales();
    STATE.lock().map_or(FCU_KNOB_LOWER_HALF_PULLS, |s| s.fcu_knob_lower_half_pulls)
}

/// A stick axis (-1..1, after the dead band) through a curve of strength
/// `k`: `x * ((1 - k) + k * x^2)`. Odd, rising, -1/0/1 kept; around the
/// centre it has `1 - k` of the linear stick's effect, at half travel
/// `1 - 0.75 k`.
pub fn stick_curve(x: f64, k: f64) -> f64 {
    if !x.is_finite() {
        return 0.;
    }
    let x = x.clamp(-1., 1.);
    let k = if k.is_finite() { k.clamp(0., 0.9) } else { 0. };
    x * ((1. - k) + k * x * x)
}

/// The pitch stick curve: none on X-Plane 12, else the file's value or
/// [`PITCH_STICK_CURVE`].
pub fn pitch_stick_curve() -> f64 {
    scales().3
}

/// The elevator scale for this frame: 1.0 on X-Plane 12, else the file's value.
pub fn elevator_scale() -> f64 {
    scales().0
}

/// [`ElevatorFollower`]'s band: 0 (off) on X-Plane 12, else the file's
/// value or [`ELEVATOR_FOLLOW_BAND_DEG`].
pub fn elevator_follow_band_deg() -> f64 {
    scales().4
}

/// The ceiling on FlyByWire's autopilot pitch gain, g per degree:
/// unlimited on X-Plane 12, else the file's value or
/// [`AUTOPILOT_PITCH_GAIN_MAX`].
pub fn autopilot_pitch_gain_max() -> f64 {
    scales().2
}

/// The elevator scale while an autopilot is engaged: 1.0 on X-Plane 12, else
/// the file's value or [`AUTOPILOT_ELEVATOR_SCALE`].
pub fn autopilot_elevator_scale() -> f64 {
    scales().1
}

fn scales() -> (f64, f64, f64, f64, f64) {
    if !crate::xp11_shim::is_xp11() {
        return (1.0, 1.0, f64::INFINITY, 0., 0.);
    }
    let Ok(mut s) = STATE.lock() else { return (1.0, 1.0, f64::INFINITY, 0., 0.) };
    if s.checked_at.is_none_or(|t| t.elapsed() >= RELOAD) {
        s.checked_at = Some(Instant::now());
        let text = match std::fs::read_to_string(FILE) {
            Ok(t) => t,
            Err(_) => {
                if !s.template_written {
                    s.template_written = true;
                    let _ = std::fs::write(FILE, TEMPLATE);
                }
                String::new()
            }
        };
        let v = parse_elevator_scale(&text);
        if (v - s.elevator_scale).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: elevator_scale {:.2} (was {:.2})", v, s.elevator_scale));
            s.elevator_scale = v;
        }
        let v = parse_autopilot_elevator_scale(&text);
        if (v - s.autopilot_elevator_scale).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: autopilot_elevator_scale {:.2} (was {:.2})", v, s.autopilot_elevator_scale));
            s.autopilot_elevator_scale = v;
        }
        let v = parse_autopilot_pitch_gain_max(&text);
        if (v - s.autopilot_pitch_gain_max).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: autopilot_pitch_gain_max {:.2} (was {:.2})", v, s.autopilot_pitch_gain_max));
            s.autopilot_pitch_gain_max = v;
        }
        let v = parse_pitch_stick_curve(&text);
        if (v - s.pitch_stick_curve).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: pitch_stick_curve {:.2} (was {:.2})", v, s.pitch_stick_curve));
            s.pitch_stick_curve = v;
        }
        let v = parse_elevator_follow_band_deg(&text);
        if (v - s.elevator_follow_band_deg).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: elevator_follow_band_deg {:.2} (was {:.2})", v, s.elevator_follow_band_deg));
            s.elevator_follow_band_deg = v;
        }
        let v = parse_fcu_knob_lower_half_pulls(&text);
        if v != s.fcu_knob_lower_half_pulls {
            crate::log(&format!("xp11 tuning: fcu_knob_lower_half_pulls {} (was {})", v as u8, s.fcu_knob_lower_half_pulls as u8));
            s.fcu_knob_lower_half_pulls = v;
        }
        let v = parse_stabilizer_offset_deg(&text);
        if (v - s.stabilizer_offset_deg).abs() > 1e-9 {
            crate::log(&format!("xp11 tuning: stabilizer_offset_deg {:.2} (was {:.2})", v, s.stabilizer_offset_deg));
            s.stabilizer_offset_deg = v;
        }
        let fps = parse_native_slow_screen_fps(&text);
        let us = period_us(fps);
        if NATIVE_SLOW_PERIOD_US.swap(us, std::sync::atomic::Ordering::Relaxed) != us {
            crate::log(&format!("xp11 tuning: native_slow_screen_fps {fps:.0}"));
        }
        let full = parse_native_nd_full_rate(&text);
        if NATIVE_ND_FULL.swap(full, std::sync::atomic::Ordering::Relaxed) != full {
            crate::log(&format!("xp11 tuning: native_nd_full_rate {}", full as u8));
        }
    }
    (s.elevator_scale, s.autopilot_elevator_scale, s.autopilot_pitch_gain_max, s.pitch_stick_curve, s.elevator_follow_band_deg)
}

/// Hands [`autopilot_pitch_gain_max`] to the PRIMs when it changes (and once
/// at the start); FlyByWire's own gain otherwise.
#[derive(Debug, Default)]
pub struct ApPitchGain {
    applied: Option<f64>,
}

impl ApPitchGain {
    pub fn update(&mut self) {
        let max = autopilot_pitch_gain_max();
        if self.applied != Some(max) {
            crate::fbw_computers::set_ap_pitch_gain(1.0, max);
            self.applied = Some(max);
        }
    }
}

/// The elevator strength handed to X-Plane, moved at [`BLEND_PER_S`] towards
/// `elevator_scale`, or towards `autopilot_elevator_scale` (if lower) while an
/// autopilot is engaged, so engaging or disconnecting never steps it.
#[derive(Clone, Copy, Debug, Default)]
pub struct ElevatorBlend {
    scale: Option<f64>,
}

impl ElevatorBlend {
    pub fn update(&mut self, dt: f64, elevator_scale: f64, ap_engaged: bool, autopilot_elevator_scale: f64) -> f64 {
        let goal = if ap_engaged { autopilot_elevator_scale.min(elevator_scale) } else { elevator_scale };
        let step = BLEND_PER_S * if dt.is_finite() { dt.clamp(0., 0.25) } else { 0. };
        let scale = match self.scale {
            Some(s) => s + (goal - s).clamp(-step, step),
            None => goal,
        };
        self.scale = Some(scale);
        scale
    }
}

/// One elevator as X-Plane gets it, degrees (FlyByWire's sign): the order
/// through a [`ELEVATOR_FOLLOW_TAU_S`] lag, held within `band_deg` of where
/// FlyByWire's actuator is. Small corrections then reach the flight model
/// without the actuator's square-law lag (see the module's documentation);
/// anything the actuator cannot or does not follow -- its rate limit, a
/// hydraulic failure, damping mode -- still drags the result along with it.
/// A band of 0, or an order or position that is not a number, hands back the
/// actuator's position and starts again from it.
#[derive(Clone, Copy, Debug, Default)]
pub struct ElevatorFollower {
    pos: Option<f64>,
}

impl ElevatorFollower {
    pub fn update(&mut self, dt: f64, order_deg: f64, actuator_deg: f64, band_deg: f64) -> f64 {
        if !(band_deg > 0.) || !order_deg.is_finite() || !actuator_deg.is_finite() {
            self.pos = None;
            return actuator_deg;
        }
        let dt = if dt.is_finite() { dt.clamp(0., 0.25) } else { 0. };
        let k = dt / (dt + ELEVATOR_FOLLOW_TAU_S);
        let p = self.pos.unwrap_or(actuator_deg);
        let p = (p + (order_deg - p) * k).clamp(actuator_deg - band_deg, actuator_deg + band_deg);
        self.pos = Some(p);
        p
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_elevator_scale_is_read_clamped_and_defaults_to_one() {
        assert_eq!(parse_elevator_scale(""), 1.0);
        assert_eq!(parse_elevator_scale(TEMPLATE), 1.0);
        assert_eq!(parse_elevator_scale("elevator_scale=0.7\n"), 0.7);
        assert_eq!(parse_elevator_scale("elevator_scale = 0,7"), 0.7, "a decimal comma, as typed in Europe");
        assert_eq!(parse_elevator_scale("elevator_scale=0.1"), 0.4);
        assert_eq!(parse_elevator_scale("elevator_scale=5"), 1.2);
        assert_eq!(parse_elevator_scale("elevator_scale=abc"), 1.0);
        assert_eq!(parse_elevator_scale("; elevator_scale=0.5"), 1.0, "commented out");
        assert_eq!(parse_elevator_scale("autopilot_elevator_scale=0.6"), 1.0, "not the autopilot's key");
    }

    #[test]
    fn the_autopilot_elevator_scale_is_read_clamped_and_defaults_to_0_45() {
        assert_eq!(parse_autopilot_elevator_scale(""), AUTOPILOT_ELEVATOR_SCALE);
        assert_eq!(parse_autopilot_elevator_scale(TEMPLATE), AUTOPILOT_ELEVATOR_SCALE);
        assert_eq!(parse_autopilot_elevator_scale("elevator_scale=0.7"), AUTOPILOT_ELEVATOR_SCALE);
        assert_eq!(parse_autopilot_elevator_scale("autopilot_elevator_scale = 0,6"), 0.6);
        assert_eq!(parse_autopilot_elevator_scale("autopilot_elevator_scale=0.1"), 0.3);
        assert_eq!(parse_autopilot_elevator_scale("autopilot_elevator_scale=9"), 1.2);
    }

    #[test]
    fn the_autopilot_pitch_gain_ceiling_is_read_clamped_and_defaults_to_0_2() {
        assert_eq!(parse_autopilot_pitch_gain_max(""), AUTOPILOT_PITCH_GAIN_MAX);
        assert_eq!(parse_autopilot_pitch_gain_max(TEMPLATE), AUTOPILOT_PITCH_GAIN_MAX);
        assert_eq!(parse_autopilot_pitch_gain_max("autopilot_pitch_gain_max = 0,25"), 0.25);
        assert_eq!(parse_autopilot_pitch_gain_max("autopilot_pitch_gain_max=0.01"), 0.1);
        assert_eq!(parse_autopilot_pitch_gain_max("autopilot_pitch_gain_max=2"), 0.5);
        assert_eq!(parse_autopilot_elevator_scale("autopilot_pitch_gain_max=0.2"), AUTOPILOT_ELEVATOR_SCALE);
    }

    #[test]
    fn the_pitch_stick_curve_is_read_clamped_and_defaults_to_one_half() {
        assert_eq!(parse_pitch_stick_curve(""), PITCH_STICK_CURVE);
        assert_eq!(parse_pitch_stick_curve(TEMPLATE), PITCH_STICK_CURVE);
        assert_eq!(parse_pitch_stick_curve("pitch_stick_curve = 0,3"), 0.3);
        assert_eq!(parse_pitch_stick_curve("pitch_stick_curve=0"), 0.);
        assert_eq!(parse_pitch_stick_curve("pitch_stick_curve=-1"), 0.);
        assert_eq!(parse_pitch_stick_curve("pitch_stick_curve=5"), 0.9);
    }

    #[test]
    fn the_elevator_follow_band_is_read_clamped_and_defaults_to_one_half() {
        assert_eq!(parse_elevator_follow_band_deg(""), ELEVATOR_FOLLOW_BAND_DEG);
        assert_eq!(parse_elevator_follow_band_deg(TEMPLATE), ELEVATOR_FOLLOW_BAND_DEG);
        assert_eq!(parse_elevator_follow_band_deg("elevator_follow_band_deg = 0,3"), 0.3);
        assert_eq!(parse_elevator_follow_band_deg("elevator_follow_band_deg=0"), 0.);
        assert_eq!(parse_elevator_follow_band_deg("elevator_follow_band_deg=-1"), 0.);
        assert_eq!(parse_elevator_follow_band_deg("elevator_follow_band_deg=9"), 2.);
    }

    #[test]
    fn the_fcu_knob_swap_is_read_and_defaults_on() {
        assert!(parse_fcu_knob_lower_half_pulls(""));
        assert!(parse_fcu_knob_lower_half_pulls(TEMPLATE));
        assert!(!parse_fcu_knob_lower_half_pulls("fcu_knob_lower_half_pulls = 0"));
        assert!(!parse_fcu_knob_lower_half_pulls("fcu_knob_lower_half_pulls=off"));
        assert!(parse_fcu_knob_lower_half_pulls("fcu_knob_lower_half_pulls=1"));
        assert!(parse_fcu_knob_lower_half_pulls("fcu_knob_lower_half_pulls=maybe"));
        assert!(parse_fcu_knob_lower_half_pulls("; fcu_knob_lower_half_pulls=0"), "commented out");
    }

    #[test]
    fn the_stabilizer_offset_is_read_clamped_and_defaults_to_1_3() {
        assert_eq!(parse_stabilizer_offset_deg(""), STABILIZER_OFFSET_DEG);
        assert_eq!(parse_stabilizer_offset_deg(TEMPLATE), STABILIZER_OFFSET_DEG);
        assert_eq!(parse_stabilizer_offset_deg("stabilizer_offset_deg = 0"), 0.);
        assert_eq!(parse_stabilizer_offset_deg("stabilizer_offset_deg=0,8"), 0.8);
        assert_eq!(parse_stabilizer_offset_deg("stabilizer_offset_deg=9"), 3.);
        assert_eq!(parse_stabilizer_offset_deg("stabilizer_offset_deg=-1"), 0.);
        assert_eq!(parse_stabilizer_offset_deg("stabilizer_offset_deg=lots"), STABILIZER_OFFSET_DEG);
        assert_eq!(parse_stabilizer_offset_deg("; stabilizer_offset_deg=0"), STABILIZER_OFFSET_DEG, "commented out");
    }

    #[test]
    fn the_native_screen_rates_are_read_clamped_and_default_to_15_and_paced_pfds_only() {
        assert_eq!(parse_native_slow_screen_fps(""), 15.);
        assert_eq!(parse_native_slow_screen_fps(TEMPLATE), 15.);
        assert_eq!(parse_native_slow_screen_fps("native_slow_screen_fps=20"), 20.);
        assert_eq!(parse_native_slow_screen_fps("native_slow_screen_fps=1"), 5.);
        assert_eq!(parse_native_slow_screen_fps("native_slow_screen_fps=200"), 60.);
        assert_eq!(parse_native_slow_screen_fps("native_slow_screen_fps=fast"), 15.);
        assert!(!parse_native_nd_full_rate(""));
        assert!(!parse_native_nd_full_rate(TEMPLATE));
        assert!(parse_native_nd_full_rate("native_nd_full_rate=1"));
        assert_eq!(period_us(15.), 66_666);
    }

    #[test]
    fn the_follower_passes_small_corrections_and_stays_with_the_actuator() {
        let dt = 1. / 30.;
        // Off: the actuator's position, whatever the order.
        let mut f = ElevatorFollower::default();
        assert_eq!(f.update(dt, 1.0, 0.2, 0.), 0.2);
        // Starts at the actuator, then closes on a small order within a few
        // tenths of a second although the actuator has not moved.
        let mut f = ElevatorFollower::default();
        let first = f.update(dt, 0.1, 0.0, 0.5);
        assert!((first - 0.1 * (dt / (dt + ELEVATOR_FOLLOW_TAU_S))).abs() < 1e-12, "{first}");
        let mut p = 0.;
        for _ in 0..9 {
            p = f.update(dt, 0.1, 0.0, 0.5);
        }
        assert!((p - 0.1).abs() < 0.002, "{p}");
        // A large order: no further than the band ahead of the actuator.
        for _ in 0..30 {
            p = f.update(dt, 5.0, 1.0, 0.5);
        }
        assert!((p - 1.5).abs() < 1e-12, "{p}");
        // The actuator goes elsewhere (failure, damping): dragged along.
        p = f.update(dt, 5.0, -3.0, 0.5);
        assert!((p + 2.5).abs() < 1e-12, "{p}");
        // Not a number: the actuator, and a fresh start.
        assert_eq!(f.update(dt, f64::NAN, -3.0, 0.5), -3.0);
        assert_eq!(f.update(dt, -3.0, -3.0, 0.5), -3.0);
        let mut f = ElevatorFollower::default();
        assert!(f.update(f64::NAN, 1.0, 0.0, 0.5).abs() < 1e-12, "no time, no move");
    }

    #[test]
    fn the_stick_curve_softens_the_centre_and_keeps_full_deflection() {
        for k in [0., 0.3, 0.5, 0.9] {
            assert_eq!(stick_curve(0., k), 0.);
            assert!((stick_curve(1., k) - 1.).abs() < 1e-12);
            assert!((stick_curve(-1., k) + 1.).abs() < 1e-12);
            let mut last = -1.0;
            for i in -100..=100 {
                let x = i as f64 / 100.;
                let y = stick_curve(x, k);
                assert!((y + stick_curve(-x, k)).abs() < 1e-12, "odd");
                assert!(y >= last - 1e-12, "rising");
                assert!(y.abs() <= x.abs() + 1e-12, "never stronger than linear");
                last = y;
            }
        }
        // A tenth of travel: half the effect at 0.5; half travel: 0.625 of it.
        assert!((stick_curve(0.1, 0.5) / 0.1 - 0.505).abs() < 1e-9);
        assert!((stick_curve(0.5, 0.5) / 0.5 - 0.625).abs() < 1e-9);
        assert_eq!(stick_curve(0.3, 0.), 0.3);
        assert_eq!(stick_curve(2., 0.5), 1.);
        assert_eq!(stick_curve(f64::NAN, 0.5), 0.);
    }

    #[test]
    fn the_blend_eases_the_elevator_in_and_out_with_the_autopilot() {
        let mut b = ElevatorBlend::default();
        assert_eq!(b.update(0.033, 1.0, false, 0.5), 1.0, "starts where it should be");
        let mut s = 1.0;
        for _ in 0..30 {
            s = b.update(0.033, 1.0, true, 0.5);
        }
        assert!((s - (1.0 - 30. * 0.033 * BLEND_PER_S)).abs() < 1e-9, "no step on engaging: {s}");
        for _ in 0..200 {
            s = b.update(0.033, 1.0, true, 0.5);
        }
        assert_eq!(s, 0.5);
        s = b.update(0.033, 1.0, false, 0.5);
        assert!(s > 0.5 && s < 0.51, "no step on disconnecting: {s}");
        assert_eq!(ElevatorBlend::default().update(0.033, 0.4, true, 0.5), 0.4, "never above elevator_scale");
        assert_eq!(ElevatorBlend::default().update(f64::NAN, 1.0, false, 0.5), 1.0);
    }
}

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

use std::sync::Mutex;
use std::time::{Duration, Instant};

pub const FILE: &str = "Output/preferences/fbw_a380x_xp11_tuning.ini";
const RELOAD: Duration = Duration::from_secs(2);
const TEMPLATE: &str = "; A380 X-Plane 11 tuning, read every 2 seconds while X-Plane runs.\n\
; elevator_scale: strength of the elevator in X-Plane 11's flight model.\n\
; 1.0 = unchanged. Try 0.8, 0.7 or 0.6 if the autopilot porpoises or pitch feels too sensitive.\n\
elevator_scale=1.0\n";

struct State {
    checked_at: Option<Instant>,
    elevator_scale: f64,
    template_written: bool,
}

static STATE: Mutex<State> = Mutex::new(State { checked_at: None, elevator_scale: 1.0, template_written: false });

/// The `elevator_scale` in `text`, clamped, or 1.0 when absent or unreadable.
pub fn parse_elevator_scale(text: &str) -> f64 {
    crate::efb::parse_ini(text)
        .get("elevator_scale")
        .and_then(|v| v.trim().replace(',', ".").parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .map_or(1.0, |v| v.clamp(0.4, 1.2))
}

/// The elevator scale for this frame: 1.0 on X-Plane 12, else the file's value.
pub fn elevator_scale() -> f64 {
    if !crate::xp11_shim::is_xp11() {
        return 1.0;
    }
    let Ok(mut s) = STATE.lock() else { return 1.0 };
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
    }
    s.elevator_scale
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
    }
}

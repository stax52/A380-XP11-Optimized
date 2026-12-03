//! Physical axis assignments and calibration, independent of transient
//! joy_mapped_axis_avail. Used for XP11 quadrant controls only.
use crate::xp::Xplm;
const N: usize = 500;

fn calibrated(raw: f32, lo: f32, hi: f32, reverse: i32) -> Option<f64> {
    // XP11 11.55 log: stale assigned slots read -0.01, outside the raw
    // joystick ratio domain. Never turn that into a valid idle input.
    if !raw.is_finite() || raw < 0. || !lo.is_finite() || !hi.is_finite() || hi - lo < 1e-5 {
        return None;
    }
    let ratio = ((raw - lo) / (hi - lo)).clamp(0., 1.) as f64;
    Some(if reverse != 0 { 1. - ratio } else { ratio })
}

/// Discard unavailable/unusable physical readings BEFORE considering ambiguity.
/// Two genuinely usable axes remain ambiguous; do not pick one arbitrarily.
fn active_axis(assignments: &[i32], raw: &[f32], min: &[f32], max: &[f32], reversed: &[i32], function: usize) -> Option<f64> {
    let mut matches = assignments.iter().enumerate()
        .filter(|(_, a)| **a == function as i32)
        .filter_map(|(i, _)| calibrated(raw[i], min[i], max[i], reversed[i]));
    let value = matches.next()?;
    matches.next().is_none().then_some(value)
}

pub(crate) fn read<const M: usize>(xplm: &Xplm, functions: [usize; M]) -> [Option<f64>; M] {
    let mut out = [None; M];
    if !crate::xp11_shim::is_xp11() { return out; }
    let Some(a) = xplm.find("sim/joystick/joystick_axis_assignments") else { return out };
    let mut assignments = [0i32; N];
    let count = xplm.get_vi(a, &mut assignments).min(N);
    let Some(v) = xplm.find("sim/joystick/joystick_axis_values") else { return out };
    let Some(lo) = xplm.find("sim/joystick/joystick_axis_minimum") else { return out };
    let Some(hi) = xplm.find("sim/joystick/joystick_axis_maximum") else { return out };
    let Some(rev) = xplm.find("sim/joystick/joystick_axis_reverse") else { return out };
    let (mut raw, mut min, mut max) = ([0f32; N], [0f32; N], [0f32; N]);
    let mut reversed = [0i32; N];
    let n = count.min(xplm.get_vf(v, &mut raw)).min(xplm.get_vf(lo, &mut min))
        .min(xplm.get_vf(hi, &mut max)).min(xplm.get_vi(rev, &mut reversed));
    if functions.as_slice() == [4, 20, 21, 22, 23] { trace(&assignments[..n], &raw[..n]); }
    for (i, function) in functions.into_iter().enumerate() {
        out[i] = active_axis(&assignments[..n], &raw[..n], &min[..n], &max[..n], &reversed[..n], function);
    }
    out
}

static TRACE: std::sync::Mutex<Option<(std::time::Instant, Vec<f32>)>> = std::sync::Mutex::new(None);
fn trace(assignments: &[i32], raw: &[f32]) {
    let Ok(mut state) = TRACE.lock() else { return };
    let now = std::time::Instant::now();
    if let Some((last, _)) = &*state {
        if now.duration_since(*last).as_secs_f32() < 1.0 { return; }
    }
    let assigned: Vec<_> = assignments.iter().enumerate().filter(|(_, f)| **f != 0)
        .map(|(i, f)| (i, *f, raw[i])).collect();
    let moving: Vec<_> = state.as_ref().map(|(_, old)| raw.iter().zip(old).enumerate()
        .filter(|(_, (v, last))| v.is_finite() && (**v - **last).abs() > 0.02)
        .map(|(i, (v, _))| (i, assignments[i], *v)).collect()).unwrap_or_default();
    crate::log(&format!("XP11 quadrant slots (slot, assignment, raw): assigned={assigned:?}; moving={moving:?}"));
    *state = Some((now, raw.to_vec()));
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn calibrated_raw_axis_respects_range_reverse_and_invalid_samples() {
        assert_eq!(calibrated(0.5, 0., 1., 0), Some(0.5));
        assert_eq!(calibrated(0.25, 0., 1., 1), Some(0.75));
        assert_eq!(calibrated(2., 0., 1., 0), Some(1.));
        assert_eq!(calibrated(0., 0., 0., 0), None);
        assert_eq!(calibrated(f32::NAN, 0., 1., 0), None);
    }
    #[test]
    fn rejects_log_recorded_unavailable_slots_instead_of_clamping_to_idle() {
        let a = [4, 11, 14, 4];
        let raw = [-0.01; 4];
        for f in [4, 11, 14] {
            assert_eq!(active_axis(&a, &raw, &[0.;4], &[1.;4], &[0;4], f), None);
        }
    }

    #[test]
    fn stale_duplicate_does_not_mask_a_live_throttle() {
        let a = [3, 4, 11, 14, 4, 20, 20];
        let raw = [0.5, -0.01, 0.25, 0.75, 0.5, 0.3, 0.4];
        let read = |function| active_axis(&a, &raw, &[0.;7], &[1.;7], &[0;7], function);
        assert_eq!(read(4), Some(0.5));
        assert_eq!(read(11), Some(0.25));
        assert_eq!(read(14), Some(0.75));
        assert_eq!(read(20), None);
        assert_eq!(read(21), None);
    }
}

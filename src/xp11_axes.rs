//! Physical axis assignments and calibration, independent of transient
//! joy_mapped_axis_avail. Used for XP11 quadrant controls only.
use crate::xp::Xplm;
const N: usize = 500;

fn calibrated(raw: f32, lo: f32, hi: f32, reverse: i32) -> Option<f64> {
    if !raw.is_finite() || !lo.is_finite() || !hi.is_finite() || hi - lo < 1e-5 {
        return None;
    }
    let ratio = ((raw - lo) / (hi - lo)).clamp(0., 1.) as f64;
    Some(if reverse != 0 { 1. - ratio } else { ratio })
}

/// A unique assignment identifies the actual calibrated USB axis. Duplicate
/// assignments are ambiguous: leave them to X-Plane's processed mapping.
/// Do not infer an assignment from the value of an unassigned slot.
fn unique_slot(assignments: &[i32], function: usize) -> Option<usize> {
    let mut matches = assignments.iter().enumerate().filter(|(_, a)| **a == function as i32);
    let (i, _) = matches.next()?;
    matches.next().is_none().then_some(i)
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
        if let Some(j) = unique_slot(&assignments[..n], function) {
            out[i] = calibrated(raw[j], min[j], max[j], reversed[j]);
        }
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
    fn resolves_actual_physical_slots_not_function_indices() {
        let a = [3, 0, 4, 11, 14, 2, 20, 20];
        assert_eq!(unique_slot(&a, 4), Some(2));
        assert_eq!(unique_slot(&a, 11), Some(3));
        assert_eq!(unique_slot(&a, 14), Some(4));
        assert_eq!(unique_slot(&a, 20), None);
        assert_eq!(unique_slot(&a, 21), None);
    }
}

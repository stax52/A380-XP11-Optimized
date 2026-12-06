//! Autopilot pitch recorder: every autopilot engagement writes one CSV of the
//! two seconds before it and up to ninety seconds after, frame by frame, to
//! `autopilot_response/` in the diagnostics session folder.
//!
//! Written for the X-Plane 11 pitch oscillation (test flight of 5 December
//! 2026): with the autopilot engaged in any vertical mode the nose bobbed on a
//! ~3 s cycle that grew to -0.8/+2.7 g with the sidestick untouched, and died
//! out within a cycle of disconnecting. The diagnostics' one-second state
//! samples showed the elevator well behind its order (20 degrees ordered, 3 to
//! 6 reached), but not whether that lag, the aircraft's own response or the
//! autopilot's inputs close the loop. This records the whole loop at frame
//! rate: the autopilot's mode, the PRIM's elevator order, the surface actually
//! reached and handed to X-Plane, the stabiliser, and the aircraft's pitch
//! rate, attitude, load factor, angle of attack, speed and both vertical
//! speeds (X-Plane's indicated one lags the real one by about a second).
//!
//! Only while diagnostics are on (`diag::active`), at most `MAX_FILES` a run.

use std::collections::VecDeque;
use std::io::Write;
use std::path::PathBuf;

use crate::xp::{DataRef, Xplm};

const BEFORE_S: f64 = 2.0;
const AFTER_S: f64 = 90.0;
/// Keep recording this long after a disconnect, to see the recovery.
const AFTER_DISCONNECT_S: f64 = 5.0;
const MAX_FILES: usize = 8;

/// What the flight controls module knows this frame that X-Plane does not.
#[derive(Clone, Copy, Debug, Default)]
pub struct ApFrame {
    pub engaged: bool,
    pub vertical_mode: f64,
    /// The PRIM's elevator position orders, left and right inboard, degrees
    /// (FlyByWire's sign).
    pub elevator_order_deg: [f64; 2],
    /// The elevators as handed to X-Plane, degrees, trailing edge down
    /// positive.
    pub elevator_deg: [f64; 2],
    /// Where FlyByWire's actuators have the elevators (the same unless
    /// `xp11_tuning::ElevatorFollower` is on).
    pub actuator_elevator_deg: [f64; 2],
    pub ths_deg: f64,
    pub stick_pitch: f64,
    /// `xp11_tuning::elevator_scale` this frame (1.0 on X-Plane 12).
    pub elevator_scale: f64,
}

#[derive(Clone, Copy)]
struct Row {
    time: f64,
    delta: f64,
    ap: ApFrame,
    x: [f32; 8],
}

#[derive(Default)]
pub struct AutopilotResponse {
    refs: Option<[Option<DataRef>; 8]>,
    history: VecDeque<Row>,
    /// Start time, disconnect time if any, rows.
    recording: Option<(f64, Option<f64>, Vec<Row>)>,
    was_engaged: bool,
    written: usize,
    dir: Option<PathBuf>,
}

const DATAREFS: [&str; 8] = [
    "sim/flightmodel/position/Q",
    "sim/flightmodel/position/theta",
    "sim/flightmodel/forces/g_nrml",
    "sim/flightmodel/position/alpha",
    "sim/flightmodel/position/indicated_airspeed",
    "sim/flightmodel/position/local_vy",
    "sim/flightmodel/position/vh_ind_fpm",
    "sim/flightmodel/position/elevation",
];

/// What to do with this frame, given whether a recording runs.
#[derive(Debug, PartialEq)]
enum Step {
    Idle,
    Start,
    Continue,
    Finish,
}

fn step(recording: Option<(f64, Option<f64>)>, was_engaged: bool, engaged: bool, time: f64) -> Step {
    match recording {
        None if engaged && !was_engaged => Step::Start,
        None => Step::Idle,
        Some((start, disconnected)) => {
            let done = time - start >= AFTER_S || disconnected.is_some_and(|d| time - d >= AFTER_DISCONNECT_S);
            if done {
                Step::Finish
            } else {
                Step::Continue
            }
        }
    }
}

impl AutopilotResponse {
    pub fn update(&mut self, xplm: &Xplm, time: f64, delta: f64, ap: ApFrame) {
        if self.written >= MAX_FILES || !crate::diag::active() {
            return;
        }
        let refs = *self.refs.get_or_insert_with(|| DATAREFS.map(|n| xplm.find(n)));
        let x = refs.map(|d| d.map_or(f32::NAN, |d| xplm.get_f(d)));
        let row = Row { time, delta, ap, x };
        let state = self.recording.as_ref().map(|(s, d, _)| (*s, *d));
        match step(state, self.was_engaged, ap.engaged, time) {
            Step::Idle => {}
            Step::Start => {
                let mut rows: Vec<Row> = self.history.iter().copied().collect();
                rows.push(row);
                self.recording = Some((time, None, rows));
            }
            Step::Continue => {
                if let Some((_, disconnected, rows)) = self.recording.as_mut() {
                    if !ap.engaged && disconnected.is_none() {
                        *disconnected = Some(time);
                    }
                    rows.push(row);
                }
            }
            Step::Finish => {
                if let Some((start, _, rows)) = self.recording.take() {
                    self.write(start, &rows);
                }
            }
        }
        self.was_engaged = ap.engaged;
        self.history.push_back(row);
        while self.history.front().is_some_and(|r| time - r.time > BEFORE_S) {
            self.history.pop_front();
        }
    }

    fn write(&mut self, start: f64, rows: &[Row]) {
        let dir = self
            .dir
            .get_or_insert_with(|| match crate::diag::dir() {
                // Inside the diagnostics session folder, so zipping that folder takes these along.
                Some(d) => d.join("autopilot_response"),
                None => crate::xp::system_path().unwrap_or_default().join("Output").join("fbw-a380x").join("autopilot_response"),
            })
            .clone();
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join(format!("ap_{:03}_{:.0}s.csv", self.written + 1, start));
        let Ok(mut f) = std::fs::File::create(&path) else { return };
        let _ = writeln!(
            f,
            "t_rel_s,frame_s,ap,vertical_mode,elevator_scale,stick_pitch,elev_order_l_deg,elev_order_r_deg,elev_l_deg,elev_r_deg,ths_deg,q_deg_s,theta_deg,nz_g,alpha_deg,ias_kt,vs_true_fpm,vs_xp_ind_fpm,alt_ft,act_l_deg,act_r_deg"
        );
        for r in rows {
            let a = &r.ap;
            let _ = writeln!(
                f,
                "{:.4},{:.4},{},{:.0},{:.2},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.4},{:.3},{:.2},{:.1},{:.1},{:.1},{:.3},{:.3}",
                r.time - start,
                r.delta,
                a.engaged as u8,
                a.vertical_mode,
                a.elevator_scale,
                a.stick_pitch,
                a.elevator_order_deg[0],
                a.elevator_order_deg[1],
                a.elevator_deg[0],
                a.elevator_deg[1],
                a.ths_deg,
                r.x[0],
                r.x[1],
                r.x[2],
                r.x[3],
                r.x[4],
                r.x[5] as f64 * 196.850_4,
                r.x[6],
                r.x[7] as f64 * 3.280_84,
                a.actuator_elevator_deg[0],
                a.actuator_elevator_deg[1],
            );
        }
        self.written += 1;
        crate::log(&format!("autopilot response: {} rows -> {}", rows.len(), path.display()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_recording_starts_on_engagement_and_ends_after_its_window_or_a_disconnect() {
        assert_eq!(step(None, false, false, 0.0), Step::Idle);
        assert_eq!(step(None, true, true, 0.0), Step::Idle, "already engaged: no new recording");
        assert_eq!(step(None, false, true, 10.0), Step::Start);
        assert_eq!(step(Some((10.0, None)), true, true, 50.0), Step::Continue);
        assert_eq!(step(Some((10.0, None)), true, true, 100.0), Step::Finish, "ninety seconds");
        assert_eq!(step(Some((10.0, Some(30.0))), false, false, 33.0), Step::Continue, "recovery after a disconnect");
        assert_eq!(step(Some((10.0, Some(30.0))), false, false, 35.5), Step::Finish);
    }
}

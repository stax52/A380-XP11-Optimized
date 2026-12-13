# Replay data

`flight-2026-12-13.zip` holds the plugin's state dumps from a 66-minute X-Plane 11 flight
(engine start to landing, 13 December 2026): 24 snapshots, one every 3600 frames, of the 1,180
variables the PFDs, NDs, EWD, SD, FCU, ISIS and standby screens read (`src/native_displays/read_sets.txt`).

`tools/replay.cpp` (`a380disp_replay`) plays it into the library on the plugin's four render
threads; `.github/workflows/xp11-displays-windows.yml` runs it after every library build.

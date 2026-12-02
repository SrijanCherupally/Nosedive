# Nosedive

A rocket whose nose cone is a drone. An AeroTech F52C model rocket flies to ~900 ft. On the way down, the nose cone releases itself at ~375 ft, falls tip-down like a shuttlecock, wakes up as an ArduPilot quadcopter and maps the field by photogrammetry. The research compares the 3D map against the 2021 USGS King County lidar to study *doming* error in small-drone terrain models.

## Files
| File | What it does |
|---|---|
| `rocket_sim.py`, `mission_calc.py` | Flight sim (F52C/F67C/F67W); descent, drone fall, mapping and endurance math |
| `keystone_logic.py` | KEYSTONE PCB release/arm state machine, with simulated-flight tests (the firmware spec) |
| `keystone_interlock.lua` | ArduPilot Lua interlock: holds Motor E-stop until KEYSTONE's ARM_OK |
| `sitl_drop_test.py`, `sitl_interlock_test.py` | ArduPilot SITL drop-mode and interlock tests |
| `SITL_RESULTS.md` | Results; includes the finding that a delayed drop detection crashes |
| `capture.py` | Pi Zero 2 W + Camera Module 3 capture on flight-controller trigger |
| `doming_fit.py` | Least-squares dome fit of drone DSM vs lidar |

## Run
```
python3 rocket_sim.py
python3 mission_calc.py
python3 keystone_logic.py
python3 doming_fit.py            # synthetic self-test
```
SITL tests need an ArduPilot `build/sitl/bin/arducopter` build and `pymavlink`.

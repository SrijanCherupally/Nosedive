# SITL drop-mode results (ArduPilot master, built 2026-12-01, `+` quad model)

Method: `sitl_drop_test.py`. The vehicle is armed in THROW mode (`THROW_TYPE=1` drop, `THROW_MOT_START=0`), lifted with `SIM_SHOVE_Z=-10.4` for 22 s (peak ~55 m), then left to fall.

| THROW_ALT_MAX | Detected at | Falling speed at detection | Lowest point | Altitude lost |
|---|---|---|---|---|
| 0 (off) | 55 m | 3.0 m/s | 52 m | 3 m |
| 105 m (above peak, so effectively off) | 55 m | 2.7 m/s | 52 m | 3 m |
| 42 m (13 m free fall first) | never | — | ground | crash |

**Why the last case fails:** `ModeThrow::throw_detected()` (ArduCopter/mode_throw.cpp) confirms a drop only if downward speed grows by 2.5 m/s within 0.5 s. A vehicle already falling near its drag-limited speed when it enters the window never satisfies this. So a design that free-falls first and is "allowed" to fly lower down is unsafe.

**Design change:** KEYSTONE releases at ~115 m (377 ft) and raises ARM_OK as soon as the pull-pin opens (50 ms debounce). The Lua E-stop releases 150 ms later. ArduPilot sees a fresh, accelerating fall and catches it within a few meters. Set `THROW_ALT_MAX = 120` as an independent cap only (it doesn't delay detection, since release happens below it).

**Still to verify:**
- Drops from a tumbling start (SITL starts level).
- ~~Throw detection while the Lua E-stop is still active~~: verified below.
- Real props windmilling, and BLHeli_S arming mid-air.

## Full interlock sequence (`sitl_interlock_test.py` + `keystone_interlock.lua` in SIM mode)
Sequence: armed on the "pad" in THROW, then the Lua script engages Motor E-stop. Lift, fall, ARM_OK (param SCR_USER1) raised a set delay after the fall starts, Lua releases the E-stop 150 ms later.

| ARM_OK delay after fall starts | Drop detected (E-stop still on) | Lowest point | Height lost from fall start |
|---|---|---|---|
| 0.2 s (design value) | yes, at 55.1 m | 49.6 m | ~6 m |
| 0.6 s | yes, at 55.1 m | 45.7 m | ~10 m |
| 1.2 s | yes, at 55.1 m | 37.8 m | ~18 m |

Findings:
- Drop detection works while the E-stop is held, and the catch proceeds as soon as it's released. So layers 2 and 3 cooperate.
- Arming is refused while E-stop is active, so the Lua script engages it only after arming.
- THROW mode is exempt from auto-disarm (ArduCopter/motors.cpp), so the drone can wait armed on the pad.
- Every 0.1 s of extra interlock delay costs ~1.5 m. Keep the KEYSTONE debounce and the Lua delay short.

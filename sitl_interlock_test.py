"""SITL test of the full interlock sequence: arm on pad in THROW (drop) -> Lua holds E-stop ->
lift (stands in for riding the rocket) -> fall starts -> ARM_OK raised after DELAY s -> catch.
Needs /tmp/scripts/keystone_interlock.lua with USE_SIM_PARAM = true (ARM_OK = param SCR_USER1)."""
import sys, time, subprocess, os
from pymavlink import mavutil
BIN, ROOT = sys.argv[1], sys.argv[2]
DELAYS = [float(a) for a in sys.argv[3:]] or [0.3]

def case(delay, inst):
    p = subprocess.Popen([BIN, "--model", "+", "--speedup", "5", "-I", str(inst),
        "--defaults", os.path.join(ROOT, "Tools/autotest/default_params/copter.parm"), "--home", "47.6841,-122.1427,12,0"],
        cwd="/tmp", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(3); m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760+10*inst}", retries=50); m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        def setp(n, v): m.mav.param_set_send(m.target_system, m.target_component, n.encode(), float(v), mavutil.mavlink.MAV_PARAM_TYPE_REAL32); time.sleep(0.3)
        setp("SCR_ENABLE", 1); setp("SCR_USER1", 0)
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(6); m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{5760+10*inst}", retries=50); m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        for n, v in (("THROW_TYPE",1),("THROW_MOT_START",0),("THROW_NEXTMODE",5),("THROW_ALT_MAX",120),("SIM_SHOVE_Z",-10.4),("SCR_USER1",0)): setp(n, v)
        m.set_mode(m.mode_mapping()["THROW"]); t0 = time.time(); armed = False; texts = []
        while time.time()-t0 < 180 and not armed:
            m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1,0,0,0,0,0,0)
            hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
            armed = bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not armed: time.sleep(2)
        if not armed: return dict(delay=delay, error="could not arm")
        time.sleep(2); setp("SIM_SHOVE_TIME", 22000)
        fall_t = None; okset = None; det = None; lowest = 1e9; achieved = None; maxalt = 0; t1 = time.time(); falling_alt = None
        while time.time()-t1 < 150:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT","STATUSTEXT"], blocking=True, timeout=5)
            if msg is None: continue
            if msg.get_type() == "STATUSTEXT":
                texts.append(msg.text)
                if "throw detected" in msg.text.lower() and det is None: det = last
                if "height achieved" in msg.text.lower(): achieved = last; break
                continue
            alt, vz = msg.relative_alt/1000, msg.vz/100; last = (round(alt,1), round(vz,1)); maxalt = max(maxalt, alt)
            if fall_t is None and maxalt > 20 and vz > 1.0: fall_t = time.time(); falling_alt = alt
            if fall_t and okset is None and time.time()-fall_t >= delay/5.0:   # speedup 5
                setp("SCR_USER1", 1); okset = last
            if fall_t: lowest = min(lowest, alt)
            if alt < 1 and fall_t: break
        return dict(delay=delay, peak=round(maxalt,1), fall_start=falling_alt and round(falling_alt,1), arm_ok_at=okset, detected=det,
                    lowest=round(lowest,1), achieved=achieved, lua=[t for t in texts if "NOSEDIVE" in t])
    finally:
        p.terminate(); time.sleep(1)

for i, d in enumerate(DELAYS): print(case(d, i))

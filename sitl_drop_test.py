"""ArduPilot SITL drop test for NOSEDIVE.
Lifts an ARMED copter in THROW (drop) mode with SITL's 'shove' (stands in for riding the rocket),
lets it go above THROW_ALT_MAX, and measures: speed when the throw is detected, altitude at detection,
lowest altitude, altitude lost, and time to 'height achieved'.
Usage: python3 sitl_drop_test.py <path-to-arducopter-binary> <ardupilot-root> [THROW_ALT_MAX_m ...]
"""
import sys, time, subprocess, math, os
from pymavlink import mavutil

BIN, ROOT = sys.argv[1], sys.argv[2]
ALTMAXES = [float(a) for a in sys.argv[3:]] or [105.0]

def run_case(altmax, instance=0):
    port = 5760 + 10*instance
    p = subprocess.Popen([BIN, "--model", "+", "--speedup", "5", "-I", str(instance),
                          "--defaults", os.path.join(ROOT, "Tools/autotest/default_params/copter.parm"),
                          "--home", "47.6841,-122.1427,12,0"], cwd="/tmp",
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(3)
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", retries=50)
        m.wait_heartbeat(timeout=60)
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 20, 1)
        def setp(n, v):
            m.mav.param_set_send(m.target_system, m.target_component, n.encode(), float(v), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            time.sleep(0.2)
        for n, v in (("THROW_TYPE", 1), ("THROW_MOT_START", 0), ("THROW_NEXTMODE", 5),
                     ("THROW_ALT_MAX", altmax), ("THROW_ALT_MIN", 0), ("SIM_SHOVE_Z", -10.4)):
            setp(n, v)
        # wait until ready to arm (EKF + GPS)
        t0 = time.time(); armed = False
        m.set_mode(m.mode_mapping()["THROW"])
        while time.time() - t0 < 180 and not armed:
            m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            ack = m.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
            hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
            armed = bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if not armed: time.sleep(2)
        if not armed: return dict(altmax=altmax, error="could not arm")
        setp("SIM_SHOVE_TIME", 22000)   # lift ~22 s (shove resets itself to 0 afterwards)
        maxalt, detect, minalt_after, achieved = 0, None, 1e9, None
        t_start = time.time(); last = {}
        while time.time() - t_start < 200:
            msg = m.recv_match(type=["GLOBAL_POSITION_INT", "STATUSTEXT"], blocking=True, timeout=5)
            if msg is None: continue
            if msg.get_type() == "GLOBAL_POSITION_INT":
                alt = msg.relative_alt / 1000; vz = msg.vz / 100
                last = dict(alt=alt, vz=vz); maxalt = max(maxalt, alt)
                if detect: minalt_after = min(minalt_after, alt)
            else:
                txt = msg.text.lower()
                if "throw detected" in txt and not detect: detect = dict(last)
                if "height achieved" in txt and achieved is None:
                    achieved = dict(last); break
        if detect and achieved is None and minalt_after < 1e9:
            pass
        return dict(altmax=altmax, max_alt=maxalt, detect=detect, min_alt=minalt_after if detect else None, achieved=achieved)
    finally:
        p.terminate(); time.sleep(1)

if __name__ == "__main__":
    for i, a in enumerate(ALTMAXES):
        r = run_case(a, instance=i)
        print(r)
        if r.get("detect") and r.get("min_alt") is not None:
            d = r["detect"]
            print(f"THROW_ALT_MAX={a:.0f} m: peak {r['max_alt']:.0f} m, detected at {d['alt']:.0f} m falling {d['vz']:.1f} m/s, "
                  f"lowest {r['min_alt']:.0f} m -> lost {d['alt']-r['min_alt']:.0f} m after detection")

#!/usr/bin/env python3
"""NOSEDIVE mapping capture for Pi Zero 2 W + Camera Module 3 (standard lens).
Saves a full-res JPEG on every camera-trigger pulse from the flight controller (via KEYSTONE -> GPIO17),
and logs PPS edges (GPIO27) so photo times can be aligned to GNSS time / the ArduPilot log afterwards.
Geotagging is done after landing from the ArduPilot log's CAM messages (Mission Planner > Geo ref images).

Run at boot (systemd). KEYSTONE powers the Pi at launch detect, so this must be ready ~30 s later.
Test on the bench by shorting GPIO17 to GND.
"""
import os, time, csv, threading
from datetime import datetime, timezone
from picamera2 import Picamera2
from libcamera import controls
from gpiozero import Button

TRIG_PIN, PPS_PIN = 17, 27
SHUTTER_US = 500          # 1/2000 s -> ~0.14 px blur at 5 m/s, 60 m
OUT = f"/home/pi/flights/{datetime.now(timezone.utc):%Y%m%d_%H%M%S}"
os.makedirs(OUT, exist_ok=True)

cam = Picamera2()
cfg = cam.create_still_configuration(main={"size": (4608, 2592)}, buffer_count=2)
cam.configure(cfg)
cam.set_controls({
    "AfMode": controls.AfModeEnum.Manual, "LensPosition": 0.0,   # focus locked at infinity
    "ExposureTime": SHUTTER_US,                                  # fixed fast shutter
    "AeEnable": False, "AnalogueGain": 2.0,                      # set per light level on the day
    "AwbEnable": False, "ColourGains": (1.8, 1.6),               # lock white balance per flight
})
cam.options["quality"] = 95
cam.start(); time.sleep(1.0)

log = open(os.path.join(OUT, "triggers.csv"), "w", newline="")
w = csv.writer(log); w.writerow(["event", "n", "mono_ns", "file"]); lock = threading.Lock()
n = 0

def on_trigger():
    global n
    t = time.monotonic_ns(); n += 1
    fn = f"IMG_{n:04d}.jpg"
    cam.capture_file(os.path.join(OUT, fn))
    with lock: w.writerow(["trig", n, t, fn]); log.flush()

def on_pps():
    with lock: w.writerow(["pps", "", time.monotonic_ns(), ""])

Button(TRIG_PIN, pull_up=True, bounce_time=0.05).when_pressed = on_trigger   # active-low pulse
Button(PPS_PIN, pull_up=False).when_pressed = on_pps
print("NOSEDIVE capture ready ->", OUT)
while True: time.sleep(1)

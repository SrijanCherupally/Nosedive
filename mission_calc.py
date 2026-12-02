import numpy as np
from rocket_sim import fly, v_at, rho
G=9.81
print("== Drag sensitivity, F52C 600 g ==")
for d in (0.066,0.076):
    for cd in (0.62,0.75,0.9):
        r=fly("F52C",0.60,d=d,cd=cd); print(f"{d*1000:.0f}mm Cd{cd}: apogee {r['apogee_ft']:.0f} ft, coast {r['coast']:.1f}s")
print("\n== Descent under Fruity Chutes 24in compact elliptical (rated 2.1 lb @ 20 fps) ==")
CdA=2*0.953*G/(1.225*6.096**2)
for m,lab in ((0.519,"rocket+drone (burnt-out, 600 g liftoff)"),(0.519-0.180,"rocket after drone leaves")):
    v=np.sqrt(2*m*G/(1.2*CdA)); print(f"{lab}: {v:.1f} m/s = {v/0.3048:.0f} ft/s")
# timeline apogee 900 ft -> release 500 ft
v=np.sqrt(2*0.519*G/(1.2*CdA)); t=(900-500)*0.3048/v
print(f"time from ~900 ft apogee to 500 ft release: {t:.0f} s (plus ~2 s chute inflation)")
print("\n== Drone free fall after release (shuttlecock, tip-down) ==")
m=0.180
for CdA_d,lab in ((0.8*0.0060,"arms out, no streamer"),(0.8*0.0060+1.0*0.03,"arms out + 1.2 m x 2.5 cm-ish drogue ribbon (CdA~0.03)")):
    h=152.4; v=0; t=0; dt=0.01
    while h>110:
        a=G-0.5*1.2*v*v*CdA_d/m; v+=a*dt; h-=v*dt; t+=dt
    vt=np.sqrt(2*m*G/(1.2*CdA_d))
    # recovery: 0.4 s detect+spinup at v, then decel at (T/W-1)g, T/W=4 effective while levelling
    loss=v*0.6+v*v/(2*3*G)
    print(f"{lab}: terminal {vt:.0f} m/s; reaches 110 m (360 ft) after {t:.1f}s at {v:.0f} m/s; est. recovery altitude loss {loss:.0f} m -> stable at ~{110-loss:.0f} m ({(110-loss)/0.3048:.0f} ft)")
print("\n== Photogrammetry: Pi Camera Module 3 (IMX708, 4608x2592, 1.4 um, f=4.74 mm) ==")
px=1.4e-6; f=4.74e-3; W,H=4608,2592
for alt in (40,50,60,80):
    gsd=px*alt/f; fw=W*gsd; fh=H*gsd
    for fo,so in ((0.75,0.65),):
        spacing=fh*(1-fo); line=fw*(1-so)
        for v in (4,5):
            print(f"AGL {alt} m: GSD {gsd*100:.2f} cm/px, footprint {fw:.0f}x{fh:.0f} m, photo every {spacing:.1f} m = {spacing/v:.2f} s @ {v} m/s, line spacing {line:.0f} m, "
                  f"blur@1/2000s {v/2000/gsd:.2f} px, rolling-shutter skew (~30 ms readout) {v*0.03/gsd:.0f} px")
print("\nSurvey of 150 m x 120 m block (fits a 60 Acres Park field):")
for alt in (50,60):
    gsd=px*alt/f; fw=W*gsd; fh=H*gsd; line=fw*(1-0.65); n=int(np.ceil(150/line))+1
    dist=n*120+(n-1)*line; tt=dist/5
    print(f"  {alt} m AGL: {n} lines, {dist:.0f} m path, {tt/60:.1f} min at 5 m/s, ~{int(dist/(fh*0.25))} photos")
print("\n== Drone hover power / endurance (3 in props, 180 g AUW) ==")
for eff,lab in ((4.5,"pessimistic"),(5.5,"typical"),(6.5,"optimistic")):
    P=180/eff + 3.5  # + Pi Zero 2W & camera & FC & GPS ~3.5 W
    for bat,Wh in (("3S 450 mAh",11.1*0.45),("3S 550 mAh",11.1*0.55),("2S 650 mAh",7.4*0.65)):
        print(f"  {lab:12s} {bat}: {P:.0f} W -> {Wh*0.8/P*60:.1f} min to 20% reserve")

"""NOSEDIVE rocket flight sim (point mass, 1-D vertical, ISA density, rail-constrained).
Thrust curves are shape approximations scaled to the certified total impulse / burn time.
Good to ~10-15%; confirm in OpenRocket with the real build."""
import numpy as np
G=9.81
def rho(h): T=288.15-0.0065*h; return 1.225*(T/288.15)**4.256
def curve(name):
    # (time, thrust) shape points, then scaled so integral = total impulse
    if name=="F52C":  # AeroTech F52C: 66.2 Ns, 1.3 s, peak ~64-75 N, 81 g, 30 g prop
        pts=[(0,0),(0.04,62),(0.15,60),(0.5,56),(0.9,52),(1.15,45),(1.25,20),(1.3,0)]; I=66.2; m0=0.081; mp=0.030
    elif name=="F67C": # 77.5 Ns, 1.41 s, 85.7 g, 36.8 g prop
        pts=[(0,0),(0.04,70),(0.2,62),(0.7,57),(1.1,52),(1.3,35),(1.41,0)]; I=77.5; m0=0.0857; mp=0.0368
    elif name=="F67W": # 61.1 Ns, 0.9 s, 81 g, 30 g prop
        pts=[(0,0),(0.03,86),(0.3,78),(0.6,68),(0.8,50),(0.9,0)]; I=61.1; m0=0.081; mp=0.030
    t,f=np.array(pts).T; s=I/np.trapezoid(f,t); return t,f*s,m0,mp,I
def fly(motor,m_liftoff,d=0.066,cd=0.62,rail=2.44,dt=0.002):
    t_,f_,m0,mp,I=curve(motor); tb=t_[-1]
    A=np.pi*d*d/4; h=v=0; t=0; vr=None; amax=0; burned=0
    while True:
        F=np.interp(t,t_,f_) if t<=tb else 0
        if t<=tb: burned=mp*np.trapezoid(np.interp(np.linspace(0,t,50),t_,f_),np.linspace(0,t,50))/I
        m=m_liftoff-burned
        D=0.5*rho(h)*v*abs(v)*cd*A
        a=(F-D)/m-G
        if h<=0 and a<0 and t<0.05: a=0
        v+=a*dt; h+=v*dt; t+=dt; amax=max(amax,a)
        if vr is None and h>=rail: vr=v
        if t>tb and v<=0: return dict(apogee_ft=h/0.3048,t_apogee=t,rail_fps=vr/0.3048,coast=t-tb,amax_g=amax/G,tw=max(f_)/(m_liftoff*G),avg_tw=I/tb/(m_liftoff*G))
def v_at(motor,m,delay,d=0.066,cd=0.62,dt=0.002):
    t_,f_,m0,mp,I=curve(motor); tb=t_[-1]; A=np.pi*d*d/4; h=v=t=0
    while t<tb+delay:
        F=np.interp(t,t_,f_) if t<=tb else 0
        m_=m-(mp*min(t,tb)/tb); a=(F-0.5*rho(h)*v*abs(v)*cd*A)/m_-G
        v+=a*dt; h+=v*dt; t+=dt
    return v,h
if __name__=="__main__":
    print("motor  dia   liftoff  apogee   rail(8ft)  coast  peakT/W  avgT/W  max-g")
    for motor in ("F52C","F67C","F67W"):
        for d in (0.066,0.076):
            for m in (0.55,0.58,0.60,0.62):
                r=fly(motor,m,d=d)
                print(f"{motor} {d*1000:.0f}mm {m*1000:4.0f} g  {r['apogee_ft']:5.0f} ft  {r['rail_fps']:4.0f} ft/s  {r['coast']:.1f}s   {r['tw']:4.1f}    {r['avg_tw']:4.1f}   {r['amax_g']:4.1f}")
    print("\nF52C ejection velocity vs delay (66 mm, 600 g):")
    for dly in (5,6,8):
        v,h=v_at("F52C",0.60,dly); print(f"  delay {dly}s: v={v:+.1f} m/s at {h/0.3048:.0f} ft")
    for d in (0.066,0.076):
        print(f"\nF52C ejection velocity vs delay ({d*1000:.0f} mm, 600 g):")
        for dly in (5,6,8):
            v,h=v_at("F52C",0.60,dly,d=d); print(f"  delay {dly}s: v={v:+.1f} m/s at {h/0.3048:.0f} ft")

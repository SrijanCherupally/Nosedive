"""KEYSTONE release / arm logic — reference model.
Port this state machine to the RP2040 firmware; keep this file as the spec and its tests.
Inputs each tick (25 Hz): t [s], accel_g (magnitude), alt_agl [m, baro, zeroed on pad], pin_out [bool]."""
from dataclasses import dataclass, field

RELEASE_ALT = 115.0      # ~377 ft: release AND allowed to fly immediately (ArduPilot drop detect needs a fresh, accelerating fall)
ARM_ALT     = 120.0      # 394 ft: ARM_OK as soon as separated below this
LAUNCH_G, LAUNCH_T = 4.0, 0.2
MIN_FLIGHT_T = 10.0
APOGEE_DROP = 10.0
DESC_MIN, DESC_MAX = 3.0, 8.0   # m/s, chute-like descent only
BURN_T, PIN_WAIT = 2.0, 1.0

@dataclass
class Keystone:
    state: str = "PAD"
    t_launch: float = None
    hi_g_since: float = None
    max_alt: float = 0.0
    hist: list = field(default_factory=list)   # (t, alt) for descent-rate estimate
    burn: str = None
    burn_t0: float = None
    events: list = field(default_factory=list)
    arm_ok: bool = False
    pi_power: bool = False
    arm_since: float = None

    def rate(self):
        if len(self.hist) < 2: return 0.0
        (t0, a0), (t1, a1) = self.hist[0], self.hist[-1]
        return (a0 - a1) / (t1 - t0) if t1 > t0 else 0.0   # positive = descending

    def step(self, t, g, alt, pin_out):
        self.hist.append((t, alt)); self.hist = [h for h in self.hist if t - h[0] <= 1.0]
        self.max_alt = max(self.max_alt, alt)
        s = self.state
        if s == "PAD":
            if g > LAUNCH_G:
                self.hi_g_since = self.hi_g_since if self.hi_g_since is not None else t
                if t - self.hi_g_since >= LAUNCH_T:
                    self.state, self.t_launch, self.pi_power = "BOOST", t, True
                    self.events.append((t, "launch: Pi powered"))
            else:
                self.hi_g_since = None
        elif s == "BOOST":
            if self.max_alt - alt >= APOGEE_DROP and t - self.t_launch > 2:
                self.state = "DESCENT"; self.events.append((t, f"apogee {self.max_alt:.0f} m"))
        elif s == "DESCENT":
            r = self.rate()
            if (t - self.t_launch >= MIN_FLIGHT_T and alt <= RELEASE_ALT and DESC_MIN <= r <= DESC_MAX):
                self.state, self.burn, self.burn_t0 = "RELEASING", "A", t
                self.events.append((t, f"release: burn A at {alt:.0f} m, {r:.1f} m/s"))
        elif s == "RELEASING":
            if pin_out:
                self.state = "FREE"; self.events.append((t, "pin out: separated"))
            elif self.burn == "A" and t - self.burn_t0 >= PIN_WAIT:
                self.burn, self.burn_t0 = "B", t; self.events.append((t, "no separation: burn B"))
            elif self.burn == "B" and t - self.burn_t0 >= BURN_T + PIN_WAIT:
                self.state = "STUCK"; self.burn = None; self.events.append((t, "still attached: ride down"))
            if self.burn and t - self.burn_t0 >= BURN_T: pass  # burn duration handled in firmware timer
        # ARM_OK: only when physically separated and below ARM_ALT (hardware ANDs with pin as well)
        # Debounced and LATCHED: once separated below ARM_ALT for 50 ms (pin-switch debounce), stay armed
        # (baro noise near the threshold must never toggle the motors off mid-recovery).
        below = (self.state == "FREE" and pin_out and alt <= ARM_ALT)
        if below and self.arm_since is None: self.arm_since = t
        if not below and not self.arm_ok: self.arm_since = None
        new_ok = self.arm_ok or (below and t - self.arm_since >= 0.05)
        if not pin_out: new_ok = False          # pin back in (only possible on the ground) = disarm
        if new_ok != self.arm_ok:
            self.events.append((t, f"ARM_OK {'HIGH' if new_ok else 'LOW'} at {alt:.0f} m"))
        self.arm_ok = new_ok
        return self.arm_ok

# ---------------- tests on synthetic flights ----------------
def flight(chute=4.5, chute_fails=False, cd=0.75, dt=0.04, noise=0.4, seed=1):
    """Physics profile from rocket_sim (F52C, 600 g, 66 mm), baro noise added, then chute (or ballistic) descent."""
    import random, numpy as np
    from rocket_sim import curve, rho
    random.seed(seed); t_, f_, m0, mp, I = curve("F52C"); tb = t_[-1]; A = np.pi*0.066**2/4
    t = h = v = 0.0; out = []; m = 0.60; deployed = False
    while True:
        F = float(np.interp(t, t_, f_)) if t <= tb else 0.0
        mm = m - mp*min(t, tb)/tb
        if not deployed and t > tb and v <= 0: deployed = not chute_fails
        if deployed: v = -chute
        else:
            a = (F - 0.5*rho(h)*v*abs(v)*cd*A)/mm - 9.81
            if h <= 0 and a < 0 and t < 0.1: a = 0
            v += a*dt
        h += v*dt
        g = abs((F/mm) / 9.81) + (0 if t > tb else 0) if t <= tb else (6.0 if (deployed and len(out) and out[-1][2] - h < 0) else 0.2)
        out.append((t, g, h + random.gauss(0, noise))); t += dt
        if h <= 0 and t > 2: break
    return out

def run(profile, sep_works=True):
    k = Keystone(); pin = False; t_burn = None
    for t, g, alt in profile:
        if k.state == "RELEASING" and sep_works and t_burn is None: t_burn = t
        if t_burn is not None and t - t_burn > 0.6: pin = True          # wire cuts in 0.6 s
        k.step(t, g, alt, pin)
        if k.state == "FREE" and alt < 30: break
    return k

if __name__ == "__main__":
    for name, prof, sep in (("nominal", flight(), True), ("burn-wires fail", flight(), False),
                            ("chute fails (ballistic)", flight(chute_fails=True), True), ("high drag Cd 0.9, noisy baro", flight(cd=0.9, noise=1.0, seed=7), True)):
        k = run(prof, sep)
        print(f"\n== {name}: final state {k.state}")
        for t, e in k.events: print(f"  t={t:6.2f}s  {e}")
    # pad safety: shaking on the pad must never launch-detect or arm
    k = Keystone()
    for i in range(500): k.step(i * 0.04, 3.5 if i % 7 == 0 else 1.0, 0.0, False)
    assert k.state == "PAD" and not k.arm_ok; print("\npad bump test: OK (no launch detect, ARM_OK low)")

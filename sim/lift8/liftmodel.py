"""TR8x2 / TR8x8 lead-screw lift model for the AutoCart power-cut study (sim/lift8, 2026-11-23).

Thread: trapezoidal 30 deg (flank half-angle 15 deg), pitch diameter d2 = 7.0 mm for both screws.
  lead angle lam = atan(L / (pi d2)); effective friction mu' = mu / cos 15; rho = atan(mu').
  back-drive (the load lowers the nut, the nut spins the screw): thread axial force F_a = T_screw / (p eta_b),
      p = L / 2pi, eta_b = tan(lam - rho) / tan(lam)   (eta_b <= 0: self-locking).
  raise (motor lifts the load): T = F p / eta_r, eta_r = tan(lam) / tan(lam + rho).
Back-driven 1-DOF dynamics of the carriage (z up, rotor angle th = (z0 - z) / p):
      (m + J / (p^2 eta_b)) a = -(W - drag) + T_res / (p eta_b)
  The thread friction scales with the thread load, which is the rotor inertial + resisting torque: with J = T_res = 0
  the nut would free-fall. So the friction shows up as a larger reflected inertia, not as a constant force.
Motor MT-1704HS168A (estimates, no datasheet): Kt = Ke = 0.168 N m/A peak (0.40 N m holding at 1.68 A, two phases
  on), R 1.65 ohm, L 3.0 mH per phase, 50 pole pairs, rotor 57 g cm^2; detent T_d sin(200 th).
Coil-short brake: per phase L di/dt + R_tot i = e, e_a = -Ke w sin(50 th), e_b = Ke w cos(50 th);
  resisting torque T_b = Ke (-sin i_a + cos i_b). Steady mean T_b = Ke^2 w R / (R^2 + (50 w L)^2).
"""
import math

D2 = 0.007
FLANK = math.radians(15.0)
NP = 50
KE = 0.168
R_COIL = 1.65
R_LOOP = 0.10                # relay contact + 2x ~0.6 m 22 AWG + crimps, per phase loop
L_COIL = 3.0e-3
J_ROTOR = 57e-7
J_COUPLER = 6.8e-7           # 19 mm Al flexible coupler, ~15 g
RHO_STEEL = 7850.0
G = 9.81


def j_screw(length=0.780, d=0.007):
    m = RHO_STEEL * math.pi * (d / 2) ** 2 * length
    return 0.5 * m * (d / 2) ** 2


J_TOTAL = J_ROTOR + J_COUPLER + j_screw()


class Screw:
    def __init__(self, lead_mm=8.0, mu=0.15):
        self.lead_mm = lead_mm
        self.L = lead_mm / 1000.0
        self.p = self.L / (2 * math.pi)
        self.lam = math.atan(self.L / (math.pi * D2))
        self.mu = mu
        self.rho = math.atan(mu / math.cos(FLANK))
        self.eta_b = math.tan(self.lam - self.rho) / math.tan(self.lam)
        self.eta_r = math.tan(self.lam) / math.tan(self.lam + self.rho)
        self.k_lock = (mu / math.cos(FLANK)) / math.tan(self.lam)   # project convention (> 1 self-locks)

    @property
    def backdrives(self):
        return self.eta_b > 0

    def reflected_mass(self, J=J_TOTAL):
        return J / (self.p ** 2 * max(self.eta_b, 1e-6))

    def raise_torque(self, F):
        return F * self.p / self.eta_r

    def lower_torque(self, F):
        """motor torque to lower a load F at constant speed (+ = motor drives, - = motor brakes)."""
        return F * self.p * math.tan(self.rho - self.lam) / math.tan(self.lam)

    def hold_torque(self, F):
        """rotor torque that keeps a load F from back-driving (0 if self-locking)."""
        return max(0.0, F * self.p * self.eta_b)


def brake_torque_mean(w, R=R_COIL + R_LOOP, L=L_COIL, ke=KE):
    xe = NP * abs(w) * L
    return ke * ke * w * R / (R * R + xe * xe)


class CoilShort:
    """Two shorted phases; exponential sub-stepping with the back-EMF at the sub-step midpoint."""

    def __init__(self, R=R_COIL + R_LOOP, L=L_COIL, ke=KE, shorted=True):
        self.R, self.L, self.ke, self.shorted = R, L, ke, shorted
        self.ia = self.ib = 0.0
        self.i_pk = 0.0

    def step(self, th0, w, dt):
        """advance dt at constant rotor speed w from angle th0 -> mean resisting torque (+ opposes +w)."""
        if not self.shorted:
            return 0.0
        n = max(1, int(math.ceil(NP * abs(w) * dt / 0.15)), int(math.ceil(dt / 5e-5)))
        h = dt / n
        a = math.exp(-self.R * h / self.L)
        tsum = 0.0
        for k in range(n):
            th = th0 + w * h * (k + 0.5)
            s, c = math.sin(NP * th), math.cos(NP * th)
            ea, eb = -self.ke * w * s, self.ke * w * c
            self.ia = self.ia * a + ea / self.R * (1 - a)
            self.ib = self.ib * a + eb / self.R * (1 - a)
            tsum += self.ke * (-s * self.ia + c * self.ib)
        self.i_pk = max(self.i_pk, abs(self.ia), abs(self.ib))
        return tsum / n


class DriverRectifier:
    """No brake, coils still on the unpowered TMC2209: its H-bridge body diodes rectify each phase into BUS_SW
    (C = 1130 uF bulk after rev C2, bleed R_load; BUS_SW is cut from the pack by the e-stop relay)."""

    def __init__(self, R=R_COIL + 0.05, L=L_COIL, ke=KE, C=1130e-6, v0=12.0, r_load=2000.0, vd=1.4):
        self.R, self.L, self.ke, self.C, self.vc, self.rl, self.vd = R, L, ke, C, v0, r_load, vd
        self.ia = self.ib = 0.0
        self.i_pk = 0.0
        self.vc_pk = v0
        self.shorted = True

    def _phase(self, i, e, h):
        if i == 0.0 and abs(e) <= self.vc + self.vd:
            return 0.0
        sgn = (1.0 if i > 0 else -1.0) if i != 0.0 else (1.0 if e > 0 else -1.0)
        i2 = i + (e - self.R * i - sgn * (self.vc + self.vd)) / self.L * h
        if i2 * sgn < 0:
            i2 = 0.0
        return i2

    def step(self, th0, w, dt):
        n = max(1, int(math.ceil(NP * abs(w) * dt / 0.05)), int(math.ceil(dt / 1e-5)))
        h = dt / n
        tsum = 0.0
        for k in range(n):
            th = th0 + w * h * (k + 0.5)
            s, c = math.sin(NP * th), math.cos(NP * th)
            self.ia = self._phase(self.ia, -self.ke * w * s, h)
            self.ib = self._phase(self.ib, self.ke * w * c, h)
            self.vc += ((abs(self.ia) + abs(self.ib)) - self.vc / self.rl) * h / self.C
            tsum += self.ke * (-s * self.ia + c * self.ib)
        self.i_pk = max(self.i_pk, abs(self.ia), abs(self.ib))
        self.vc_pk = max(self.vc_pk, self.vc)
        return tsum / n


def detent_mean(td, th0, th1):
    """mean of td sin(4 NP th) over [th0, th1] (exact; + resists + rotation)."""
    k = 4 * NP
    if abs(th1 - th0) < 1e-9:
        return td * math.sin(k * th0)
    return td * (math.cos(k * th0) - math.cos(k * th1)) / (k * (th1 - th0))


# ------------------------------------------------------------------ powered performance (plan/actuators.md method)
def pullout(w, i_rms, v_bus=12.0, v_drop=0.6, R=R_COIL, L=L_COIL, ke=KE, practical=0.8):
    """Pull-out torque at rotor speed w (rad/s): q-axis current limited by the set current (peak = sqrt2 I_rms) and by
    the bus: (R I + Ke w)^2 + (NP w L I)^2 <= V^2. 'practical' = the actuators.md derate (0.114 / 0.143 at 360 rpm)."""
    V = v_bus - v_drop
    ip = math.sqrt(2) * i_rms
    a = R * R + (NP * w * L) ** 2
    b = 2 * R * ke * w
    c = (ke * w) ** 2 - V * V
    disc = b * b - 4 * a * c
    i_v = 0.0 if disc < 0 else max(0.0, (-b + math.sqrt(disc)) / (2 * a))
    i = min(ip, i_v)
    return practical * ke * i, i, i_v

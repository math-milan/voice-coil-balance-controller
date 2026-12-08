"""Auslegung Beobachter + Zustandsregler Position -> Strom (Motion-Takt frei waehlbar, Standard 1 kHz).

Arbeitspaket docs/arbeitspaket-bandbreite-5x.md (Aufgabe 4) und
docs/arbeitspaket-bandbreite-5x-code.md (C5, C10).

Struktur (Firmware: motion_controller.c, MOTION_OBS_* in controller_gains_config.h):

    Strecke (SYSID):  theta' = omega
                      omega' = b * (u(t - T) - i_halte(theta) + d) - a1 * omega  [ * Resonanzen ]
    Beobachter:       x = [theta, omega, d], Messung y = Rohwinkel (Blockmittel 1 ms),
                      Eingang u[k - 1 - D] (D = MOTION_OBS_DELAY_SAMPLES),
                      Stromschaetzer-Form  x^ = x^- + L (y - theta^-)
    Praediktion:      x^ wird mit den schon ausgegebenen, noch nicht wirksamen
                      Stroemen um P Takte vorausgerechnet (Smith-Praediktor)
    Regelgesetz:      u = i_halte(theta^) - d^ + Kp_i * (r - theta_p) - Kd * (omega_p - v_ff) + Kff * v_ff
                      Kp_i [mA/mdeg], Kd [mA/mdps]  (zweistufig, kein Drehzahlregler)

Auslegung von Kp_i/Kd per Polvorgabe auf [theta, omega]:
    s^2 + (a1 + b Kd) s + b Kp_i = s^2 + 2 zeta wn s + wn^2
    -> Kp_i = wn^2 / b,  Kd = (2 zeta wn - a1) / b
Gesucht wird im Raster ueber wn, zeta und die Beobachterpole (--grid: zusaetzlich
direkt ueber Kp_i/Kd, wie die alte Auslegung). Ziel: kleinste Auslenkung bei einem
Laststrom-Sprung unter den Nebenbedingungen.

Bewertet wird
  - echte Stabilitaet (Polbetraege des diskreten geschlossenen Kreises mit exakt
    diskretisierter Strecke inkl. Resonanzen und gebrochener Totzeit),
  - Robustheit: b +-30 %, Totzeit +-30 %, Resonanzfrequenz +-10 %, 0..600 g,
  - Ms, Phasenreserve, Stromrauschen aus dem 1-ms-Winkelrauschen,
  - Sprungueberschwingen, Lastfaelle 100/300/600 g,
  - Festkomma: Quantisierungsfehler der Beobachterpole im Q-Format (Q24, Q30-Vorschlag).

Modell aus einer SYSID-Datei (sysid_fit.py, Resonanzen mit --resonances) oder direkt:

    python observer_design.py sysid_sp46000_a40_20261207-195201.csv --t-ms 2.7
    python observer_design.py --sysid-json sysid_fit.json     (sysid_fit.py --json, ggf. --sysid-index N)
    python observer_design.py --b 12275 --a1 19.7 --a0 -7.1 --t-ms 2.7
    python observer_design.py --b 12275 --a1 19.7 --a0 -7.1 --t-ms 2.7 --res 9.5 0.05 8.5 0.05
    python observer_design.py ... --fs 2000 --vector ../software/tests/observer_vector.h
"""

import argparse
import json
import math
import sys

import numpy as np
from scipy.linalg import expm
from scipy.signal import tf2ss

from cascade_design import margins

FS = 1000.0
TS = 1.0 / FS

Q16 = float(1 << 16)

# Geometrie und Kraftkonstante (docs/05_Versuch_Tauchspule_.pdf, AVM-60-25)
KT_N_PER_A = 15.7     # Kraftkonstante in Hubmitte
L1_M = 0.18           # Hebelarm Auflage der Gewichte
L2_M = 0.09           # Hebelarm Tauchspule
G = 9.81


def set_rate(fs):
    global FS, TS
    FS = float(fs)
    TS = 1.0 / FS


def qround(x, q):
    s = float(1 << q)
    return round(x * s) / s


# --------------------------------------------------------------------------
# Strecke (kontinuierlich, mit optionalen Resonanzen)
# --------------------------------------------------------------------------

class Plant:
    """b/(s^2 + a1 s + a0) * prod R_i(s) * exp(-s T).

    Resonanz i: R(s) = (s^2/wz^2 + 2 zz s/wz + 1) / (s^2/wp^2 + 2 zp s/wp + 1),
    Parameter (fp, zp, fz, zz) in Hz. fz = 0: nur Polpaar (nicht kollokiert)."""

    def __init__(self, b, a1, a0, t, res=()):
        self.b, self.a1, self.a0, self.t = b, a1, a0, t
        self.res = tuple(tuple(r) for r in res)

    def scaled(self, fb=1.0, ft=1.0, fres=1.0, b=None, a1=None):
        res = tuple((fp * fres, zp, fz * fres, zz) for fp, zp, fz, zz in self.res)
        return Plant(self.b * fb if b is None else b, self.a1 if a1 is None else a1, self.a0,
                     self.t * ft, res)

    def tf(self):
        num = np.array([self.b])
        den = np.array([1.0, self.a1, self.a0])
        for fp, zp, fz, zz in self.res:
            wp = 2 * math.pi * fp
            den = np.polymul(den, [1.0 / wp ** 2, 2 * zp / wp, 1.0])
            if fz > 0:
                wz = 2 * math.pi * fz
                num = np.polymul(num, [1.0 / wz ** 2, 2 * zz / wz, 1.0])
        return num, den

    def freq(self, w):
        s = 1j * w
        num, den = self.tf()
        return np.polyval(num, s) / np.polyval(den, s) * np.exp(-s * self.t)

    def ss(self):
        num, den = self.tf()
        a, b, c, _ = tf2ss(num, den)
        return a, b[:, 0], c[0]

    def label(self):
        r = "".join(f" R({fp:.1f} Hz)" for fp, *_ in self.res)
        return f"b={self.b:6.0f} a1={self.a1:5.2f} T={self.t * 1000:4.2f} ms{r}"


# --------------------------------------------------------------------------
# Modell und Beobachter
# --------------------------------------------------------------------------

def discretize(b, a1):
    """ZOH-Diskretisierung von x = [theta, omega, d], Eingang u (mA).
    a0 und Resonanzen werden im Beobachter nicht modelliert: die winkelabhaengige
    Kraft deckt die Haltestrom-Kennlinie ab, der Rest landet in d^."""
    ac = np.array([[0.0, 1.0, 0.0], [0.0, -a1, b], [0.0, 0.0, 0.0]])
    bc = np.array([0.0, b, 0.0])
    m = np.zeros((4, 4))
    m[:3, :3] = ac * TS
    m[:3, 3] = bc * TS
    e = expm(m)
    return e[:3, :3], e[:3, 3]


def observer_gain(ad, poles_z):
    """Stromschaetzer x^ = x^- + L (y - C x^-), Fehler e[k] = (A - L C A) e[k-1].
    Polvorgabe nach Ackermann fuer das Paar (A, C A)."""
    c = np.array([[1.0, 0.0, 0.0]])
    o = np.vstack([c @ ad, c @ ad @ ad, c @ ad @ ad @ ad])
    coeffs = np.real(np.poly(poles_z))
    phi = sum(coeffs[i] * np.linalg.matrix_power(ad, 3 - i) for i in range(4))
    return np.real(phi @ np.linalg.solve(o, np.array([0.0, 0.0, 1.0])))


def observer_poles(f_fast, f_dist, zeta=0.7):
    """Winkel/Geschwindigkeit als Polpaar (f_fast, zeta), Laststrom reell (f_dist)."""
    wf, wd = 2 * math.pi * f_fast, 2 * math.pi * f_dist
    s = [wf * (-zeta + 1j * math.sqrt(1 - zeta ** 2)), wf * (-zeta - 1j * math.sqrt(1 - zeta ** 2)), -wd]
    return np.exp(np.array(s) * TS)


def error_poles(ad, l_gain):
    c = np.array([[1.0, 0.0, 0.0]])
    return np.linalg.eigvals(ad - np.outer(l_gain, c @ ad))


def pole_freq_hz(z):
    return np.abs(np.log(z.astype(complex))) / (2 * math.pi * TS)


class Design:
    """Reglerparameter, auf das Firmware-Q-Format gerundet."""

    def __init__(self, b, a1, l_gain, kp_i, kd, delay, pred, q=24, f_fast=0.0, f_dist=0.0, wn=0.0, zeta=0.0):
        ad, bd = discretize(b, a1)
        rq = np.vectorize(lambda x: qround(x, q))
        self.q = q
        self.ad_exact, self.l_exact = ad, l_gain
        self.ad, self.bd, self.l = rq(ad), rq(bd), rq(l_gain)
        self.kp_i, self.kd = qround(kp_i, 16), qround(kd, 16)
        self.delay, self.pred = delay, pred
        self.f_fast, self.f_dist, self.wn, self.zeta = f_fast, f_dist, wn, zeta
        self._ss = None

    def n_states(self):
        return 3 + self.delay + 1          # x^ (3) und u[k-1] .. u[k-1-D]

    def step(self, s, y, r=0.0, v_ff=0.0):
        """Ein Takt wie MOTION_CONTROLLER_UPDATE (ohne Haltestrom); liefert (u, s_neu, x^)."""
        d = self.delay
        xh_prev = s[:3]
        ubuf = s[3:]                         # ubuf[j] = u[k-1-j]
        xm = self.ad @ xh_prev + self.bd * ubuf[d]
        xh = xm + self.l * (y - xm[0])
        xp = xh.copy()
        for j in range(self.pred):
            xp = self.ad @ xp + self.bd * ubuf[d - 1 - j]
        u = -xh[2] + self.kp_i * (r - xp[0]) - self.kd * (xp[1] - v_ff)
        return u, np.concatenate([xh, [u], ubuf[:-1]]), xh

    def controller_ss(self):
        """(y, r) -> u:  s' = Ac s + By y + Br r,  u = Cc s + Dy y + Dr r."""
        if self._ss is None:
            n = self.n_states()
            ac = np.zeros((n, n))
            cc = np.zeros(n)
            for i in range(n):
                e = np.zeros(n)
                e[i] = 1.0
                cc[i], ac[:, i], _ = self.step(e, 0.0)
            dy, by, _ = self.step(np.zeros(n), 1.0)
            dr, br, _ = self.step(np.zeros(n), 0.0, r=1.0)
            self._ss = (ac, by, br, cc, dy, dr)
        return self._ss

    def c_of_w(self, w, ref=False):
        """Frequenzgang u/y (L = -C P) oder u/r (ref=True)."""
        ac, by, br, cc, dy, dr = self.controller_ss()
        bc, dc = (br, dr) if ref else (by, dy)
        n = len(bc)
        z = np.exp(1j * w * TS)
        mats = z[:, None, None] * np.eye(n)[None] - ac[None]
        x = np.linalg.solve(mats, np.broadcast_to(bc, (len(w), n))[..., None])[..., 0]
        return x @ cc + dc

    def pole_quantization(self):
        """Relative Abweichung der Beobachter-Fehlerpole (Frequenz) durch die Q-Rundung."""
        exact = np.sort_complex(error_poles(self.ad_exact, self.l_exact))
        quant = np.sort_complex(error_poles(self.ad, self.l))
        fe, fq = pole_freq_hz(exact), pole_freq_hz(quant)
        return float(np.max(np.abs(fq - fe) / np.maximum(fe, 1e-9))), fe, fq


# --------------------------------------------------------------------------
# Kreis, Bewertung
# --------------------------------------------------------------------------

def loop(dsg, w, p, c=None):
    return -(dsg.c_of_w(w) if c is None else c) * p.freq(w)


def closed_loop_bw(dsg, w, p):
    """-3-dB-Bandbreite theta/r, T = Cr P / (1 + L)."""
    tr = dsg.c_of_w(w, ref=True) * p.freq(w) / (1.0 + loop(dsg, w, p))
    below = np.nonzero(np.abs(tr) < 1.0 / math.sqrt(2.0))[0]
    return w[below[0]] / (2 * math.pi) if len(below) else w[-1] / (2 * math.pi)


def plant_discrete(p):
    """Strecke im Zustandsraum, Totzeit t = (N + f) Ts exakt (modifizierte z-Transformation):
    x[k+1] = Ad x[k] + G0 u[k-N] + G1 u[k-N-1],  y = C x."""
    ac, bc, cy = p.ss()
    n = len(bc)
    n_del = int(math.floor(p.t / TS + 1e-9))
    f = p.t / TS - n_del

    def zoh(tau):
        m = np.zeros((n + 1, n + 1))
        m[:n, :n] = ac * tau
        m[:n, n] = bc * tau
        e = expm(m)
        return e[:n, :n], e[:n, n]

    ad, _ = zoh(TS)
    phi_a, g0 = zoh((1.0 - f) * TS)
    _, gf = zoh(f * TS)
    return ad, g0, phi_a @ gf, cy, n_del


def spectral_radius(dsg, p):
    """Groesster Polbetrag des geschlossenen Kreises (< 1: stabil)."""
    ad, g0, g1, cy, n_del = plant_discrete(p)
    np_ = len(g0)
    ac, by, _, cc, dy, _ = dsg.controller_ss()
    nb = n_del + 1                          # u[k-1] .. u[k-1-N]
    n = np_ + nb + len(cc)
    urow = np.zeros(n)                      # u[k] = Cc s + Dy C x
    urow[:np_] = dy * cy
    urow[np_ + nb:] = cc

    def u_past(j):
        if j == 0:
            return urow
        r = np.zeros(n)
        r[np_ + j - 1] = 1.0
        return r

    m = np.zeros((n, n))
    m[:np_, :np_] = ad
    m[:np_] += np.outer(g0, u_past(n_del)) + np.outer(g1, u_past(n_del + 1))
    m[np_] = urow
    for j in range(1, nb):
        m[np_ + j, np_ + j - 1] = 1.0
    m[np_ + nb:, np_ + nb:] = ac
    m[np_ + nb:, :np_] = np.outer(by, cy)
    return float(np.max(np.abs(np.linalg.eigvals(m))))


def noise_rms(dsg, p, noise_mdeg):
    """Stromrauschen aus weissem Winkelrauschen (mA rms) im geschlossenen Kreis:
    u = C / (1 + L) * n, Mittel ueber 0..Nyquist (diskretes weisses Rauschen)."""
    w = np.linspace(0.5 * math.pi / TS / 2000, math.pi / TS, 2000)
    c = dsg.c_of_w(w)
    return float(np.sqrt(np.mean(np.abs(c / (1.0 + loop(dsg, w, p, c))) ** 2))) * noise_mdeg


def load_case(p, mass_kg):
    """Gewicht auf L1: stationaerer Strom und Strecke mit erhoehter Traegheit."""
    j = KT_N_PER_A * L2_M / math.radians(p.b)          # b in deg/s^2/A
    j_load = mass_kg * L1_M ** 2
    k = j / (j + j_load)
    return {"J": j, "J_load": j_load, "plant": p.scaled(b=p.b * k, a1=p.a1 * k),
            "i_static_mA": mass_kg * G * L1_M / (KT_N_PER_A * L2_M) * 1000.0}


def drop_velocity_dps(lc, mass_kg, drop_cm):
    """Inelastischer Stoss: Drehimpuls m v L1 verteilt auf Wippe + Gewicht."""
    v = math.sqrt(2.0 * G * drop_cm / 100.0)
    return math.degrees(mass_kg * v * L1_M / (lc["J"] + lc["J_load"]))


def simulate(dsg, p, duration=3.0, load_mA=0.0, t_load=0.5, v0_dps=0.0, p_after=None,
             i_min=-900.0, i_max=900.0, noise_mdeg=0.0, r_step=0.0, seed=1):
    """Kontinuierliche Strecke (exakt diskretisiert mit 0.1 ms) mit Totzeit, Regler im
    Motion-Takt, Strombegrenzung wie Firmware (der Beobachter bekommt den begrenzten Strom).
    Ab t_load: Laststrom, Strecke p_after (Traegheit) und Stossgeschwindigkeit v0 nach unten."""
    rng = np.random.default_rng(seed)
    dt = 1e-4
    sub = max(1, int(round(TS / dt)))

    def disc(pp):
        ac, bc, cy = pp.ss()
        n = len(bc)
        m = np.zeros((n + 1, n + 1))
        m[:n, :n] = ac * dt
        m[:n, n] = bc * dt
        e = expm(m)
        return e[:n, :n], e[:n, n], cy

    ad0, bd0, cy0 = disc(p)
    ad1, bd1, cy1 = disc(p_after) if p_after is not None else (ad0, bd0, cy0)
    x = np.zeros(len(bd0))
    buf = [0.0] * max(1, int(round(p.t / dt)))
    s = np.zeros(dsg.n_states())
    res = {"t": [], "th": [], "u": [], "d": []}
    loaded = False
    th = 0.0
    for n in range(int(duration * FS)):
        tk = n * TS
        y = th + (rng.normal(0.0, noise_mdeg) if noise_mdeg else 0.0)
        u, s, xh = dsg.step(s, y, r=r_step if tk >= 0.1 else 0.0)
        u = max(i_min, min(i_max, u))
        s[3] = u
        for k in range(sub):
            if not loaded and (tk + k * dt) >= t_load and (load_mA or v0_dps or p_after is not None):
                loaded = True
                if v0_dps:
                    # Geschwindigkeit = Ableitung der Ausgabe; im Steuerungsnormalform-
                    # Zustand Anteil ueber Pseudoinverse von [C; C A] aufpraegen.
                    ac, _, cy = (p_after or p).ss()
                    obs = np.vstack([cy, cy @ ac])
                    x = x + np.linalg.pinv(obs) @ np.array([0.0, -v0_dps * 1000.0])
            ad, bd, cy = (ad1, bd1, cy1) if loaded else (ad0, bd0, cy0)
            buf.append(u)
            i = buf.pop(0)
            x = ad @ x + bd * (i - (load_mA if loaded else 0.0))
            th = float(cy @ x)
        res["t"].append(tk)
        res["th"].append(th)
        res["u"].append(u)
        res["d"].append(xh[2])
        if abs(th) > 1e7:
            break
    return {k: np.array(v) for k, v in res.items()}


def robust_set(p, t_rel=0.3, b_rel=0.3, res_rel=0.1):
    lc = load_case(p, 0.6)
    out = [p.scaled(fb=fb, ft=ft) for fb in (1.0 - b_rel, 1.0, 1.0 + b_rel)
           for ft in (1.0 - t_rel, 1.0, 1.0 + t_rel)]
    if p.res:
        out += [p.scaled(fres=fr) for fr in (1.0 - res_rel, 1.0 + res_rel)]
    out += [lc["plant"], lc["plant"].scaled(ft=1.0 + t_rel)]
    return out


def rho_limit():
    """Polbetrag-Grenze: langsamster zulaessiger Modus mit 2 s Zeitkonstante."""
    return math.exp(-TS / 2.0)


def evaluate(dsg, p, noise_mdeg, rob):
    if spectral_radius(dsg, p) >= rho_limit():
        return None
    rho_rob = max(spectral_radius(dsg, q) for q in rob)
    if rho_rob >= rho_limit():
        return None
    w = 2 * math.pi * np.geomspace(0.05, 0.98 * FS / 2, 600)
    c = dsg.c_of_w(w)
    return {"m": margins(w, loop(dsg, w, p, c)),
            "ms_rob": max(margins(w, loop(dsg, w, q, c=c))["ms"] for q in rob),
            "rho_rob": rho_rob, "noise": noise_rms(dsg, p, noise_mdeg),
            "bw": closed_loop_bw(dsg, w, p)}


def candidates(p, args):
    """(kp_i, kd, wn, zeta): Polvorgabe, optional zusaetzlich Raster ueber Kp_i/Kd."""
    out = []
    for f_n in args.wn_hz:
        wn = 2 * math.pi * f_n
        for zeta in args.zeta:
            kd = (2 * zeta * wn - p.a1) / p.b
            if kd > 0:
                out.append((wn * wn / p.b, kd, f_n, zeta))
    if args.grid:
        for kd in np.geomspace(5e-3, 0.3, args.grid):
            for kp in np.geomspace(0.05, 5.0, args.grid):
                out.append((kp, kd, 0.0, 0.0))
    return out


def search(p, args):
    """Kleinste Auslenkung bei 100 mA Laststrom-Sprung unter den Nebenbedingungen."""
    delay = args.delay if args.delay is not None else int(round(p.t / TS))
    ad = discretize(p.b, p.a1)[0]
    rob = robust_set(p)
    best = None
    tried = 0
    for f_fast in args.obs_fast:
        for f_dist in args.obs_dist:
            l_gain = observer_gain(ad, observer_poles(f_fast, f_dist))
            for pred in [x for x in args.pred if x <= delay]:
                for kp_i, kd, f_n, zeta in candidates(p, args):
                    tried += 1
                    dsg = Design(p.b, p.a1, l_gain, kp_i, kd, delay, pred, args.q, f_fast, f_dist, f_n, zeta)
                    ev = evaluate(dsg, p, args.noise_mdeg, rob)
                    if (ev is None or ev["m"]["ms"] > args.ms or ev["ms_rob"] > args.ms_robust or
                            (ev["m"]["phase_margin_deg"] or 0.0) < args.pm or
                            ev["noise"] > args.noise_ma or
                            (args.f_trust and (ev["m"]["fc_max_hz"] or 0.0) > args.f_trust)):
                        continue
                    st = simulate(dsg, p, duration=1.0, r_step=100.0, i_min=-1e9, i_max=1e9)
                    if np.max(st["th"]) > 100.0 * (1.0 + args.overshoot / 100.0):
                        continue
                    ld = simulate(dsg, p, duration=1.0, load_mA=100.0, i_min=-1e9, i_max=1e9)
                    peak = float(-np.min(ld["th"]))
                    if best is None or peak < best[0]:
                        best = (peak, dsg, ev)
    return best, tried


def settle_time(r, t_from, band_mdeg=100.0):
    after = r["t"] >= t_from
    outside = np.nonzero(np.abs(r["th"][after]) > band_mdeg)[0]
    return (outside[-1] + 1) * TS if len(outside) else 0.0


# --------------------------------------------------------------------------
# Ausgabe
# --------------------------------------------------------------------------

def header_block(dsg, p, args):
    q = dsg.q
    sc = float(1 << q)
    ad, bd, lq = dsg.ad, dsg.bd, dsg.l
    err, fe, fq = dsg.pole_quantization()
    lines = []
    lines.append(f"/* tools/observer_design.py --fs {FS:g}: {p.label()}, Beobachter {dsg.f_fast:g} Hz / "
                 f"Laststrom {dsg.f_dist:g} Hz,")
    lines.append(f" * Pole quantisiert: {', '.join(f'{f:.2f}' for f in fq)} Hz "
                 f"(exakt {', '.join(f'{f:.2f}' for f in fe)} Hz, Fehler {err * 100:.3f} %). */")
    lines.append(f"#define MOTION_OBS_FS_HZ            {int(FS)}U")
    lines.append(f"#define MOTION_OBS_Q                {q}")
    lines.append(f"#define MOTION_OBS_DELAY_SAMPLES    {dsg.delay}")
    lines.append(f"#define MOTION_OBS_PREDICT_SAMPLES  {dsg.pred}")
    for name, val, unit in (("A12", ad[0, 1], "s"), ("A13", ad[0, 2], "mdeg/mA"), ("A22", ad[1, 1], "-"),
                            ("A23", ad[1, 2], "mdps/mA"), ("B1", bd[0], "mdeg/mA"), ("B2", bd[1], "mdps/mA"),
                            ("L1", lq[0], "-"), ("L2", lq[1], "1/s"), ("L3", lq[2], "mA/mdeg")):
        lines.append(f"#define MOTION_OBS_{name:<16s} {round(val * sc):14d}LL   /* {val:.6g} {unit} */")
    lines.append(f"#define MOTION_SPEED_FF_Q            {round(p.a1 / p.b * sc):11d}LL   /* d/Kt = a1/b mA/mdps */")
    lines.append(f"#define MOTION_KP_I_Q16              {round(dsg.kp_i * Q16):11d}   /* Kp_i = {dsg.kp_i:.4f} mA/mdeg */")
    lines.append(f"#define MOTION_KD_Q16                {round(dsg.kd * Q16):11d}   /* Kd = {dsg.kd:.5f} mA/mdps */")
    return lines, err


def bit_budget(dsg):
    """Groesstes Produkt Zustand (Q16) x Koeffizient (Q) in Bit; Firmware-Grenzen wie motion_controller.c."""
    sc = float(1 << dsg.q)
    lim = {"angle": 400000.0, "vel": 1.0e6, "load": 4000.0, "u": 4000.0, "innov": 30000.0}
    pairs = [("A12", dsg.ad[0, 1], "vel"), ("A13", dsg.ad[0, 2], "load"), ("A22", dsg.ad[1, 1], "vel"),
             ("A23", dsg.ad[1, 2], "load"), ("B1", dsg.bd[0], "u"), ("B2", dsg.bd[1], "u"),
             ("L1", dsg.l[0], "innov"), ("L2", dsg.l[1], "innov"), ("L3", dsg.l[2], "innov")]
    return max(math.log2(abs(c) * sc * lim[x] * Q16 + 1.0) for _, c, x in pairs)


def write_vector(path, dsg, p, n=400, seed=3):
    """Testvektor fuer den Host-Test (software/tests): Messfolge y und erwarteter Regler-
    ausgang u (ohne Haltestrom, ohne Begrenzung), Fliesskomma mit Q-gerundeten Koeffizienten."""
    rng = np.random.default_rng(seed)
    s = np.zeros(dsg.n_states())
    ys, us = [], []
    for k in range(n):
        y = (200.0 if k >= 50 else 0.0) + rng.normal(0.0, 5.0)
        y = round(y)
        u, s, _ = dsg.step(s, y, r=0.0)
        ys.append(int(y))
        us.append(u)
    with open(path, "w", encoding="utf-8") as out:
        out.write("/* Automatisch erzeugt von tools/observer_design.py --vector - nicht von Hand aendern.\n")
        out.write(f" * Regler wie controller_gains_config.h ({p.label()}). Sollwert 0, Beobachter in Ruhe,\n")
        out.write(" * Eingang: Rohwinkel [mdeg]; erwartet: Stromsollwert ohne Haltestrom [mA x 16]. */\n")
        out.write("#ifndef OBSERVER_VECTOR_H_\n#define OBSERVER_VECTOR_H_\n\n#include <stdint.h>\n\n")
        out.write(f"#define OBSERVER_VECTOR_FS_HZ {int(FS)}U\n#define OBSERVER_VECTOR_N {n}U\n\n")
        out.write("static const int32_t observer_vector_y_mdeg[OBSERVER_VECTOR_N] = {\n")
        for i in range(0, n, 12):
            out.write("    " + ", ".join(f"{v:5d}" for v in ys[i:i + 12]) + ",\n")
        out.write("};\n\nstatic const int32_t observer_vector_u_x16[OBSERVER_VECTOR_N] = {\n")
        for i in range(0, n, 10):
            out.write("    " + ", ".join(f"{round(v * 16):7d}" for v in us[i:i + 10]) + ",\n")
        out.write("};\n\n#endif /* OBSERVER_VECTOR_H_ */\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="?", help="SYSID-Datei (sysid_fit.py); sonst --b/--a1/--a0/--t-ms")
    ap.add_argument("--fs", type=float, default=1000.0, help="Motion-Takt in Hz (MOTION_FS_HZ)")
    ap.add_argument("--q", type=int, default=24, choices=(24, 30), help="Q-Format der Beobachterkoeffizienten")
    ap.add_argument("--f-max", type=float, default=100.0, help="obere Fit-Frequenz bei CSV (1-kHz-SYSID)")
    ap.add_argument("--resonances", type=int, default=0, help="Resonanzen im SYSID-Fit (0..2)")
    ap.add_argument("--sysid-json", help="Modell aus sysid_fit.py --json (Strecke, Totzeit, Resonanzen)")
    ap.add_argument("--sysid-index", type=int, default=0, help="Eintrag in der JSON-Liste (Arbeitspunkt)")
    ap.add_argument("--b", type=float)
    ap.add_argument("--a1", type=float)
    ap.add_argument("--a0", type=float, default=0.0)
    ap.add_argument("--t-ms", type=float, help="Totzeit im Kreis bei --fs (ersetzt die SYSID-Totzeit; "
                    "Aufgabe 1: ~2.7 ms bei 1 kHz)")
    ap.add_argument("--res", type=float, nargs=4, action="append", default=[],
                    metavar=("FP", "ZP", "FZ", "ZZ"), help="Resonanz (Hz, Daempfung; FZ=0: ohne Nullstellen)")
    ap.add_argument("--delay", type=int, help="MOTION_OBS_DELAY_SAMPLES (Standard round(T*fs))")
    ap.add_argument("--obs-fast", type=float, nargs="+", default=[20.0, 30.0, 45.0],
                    help="Beobachterpole Winkel/Geschwindigkeit in Hz (Raster)")
    ap.add_argument("--obs-dist", type=float, nargs="+", default=[2.0, 4.0, 8.0],
                    help="Beobachterpol Laststrom in Hz (Raster)")
    ap.add_argument("--pred", type=int, nargs="+", default=[0, 1, 2, 3], help="Praediktionstakte (Raster)")
    ap.add_argument("--wn-hz", type=float, nargs="+", default=[6.0, 8.0, 10.0, 12.0, 14.0, 17.0, 20.0],
                    help="Eigenfrequenz [theta, omega] fuer die Polvorgabe (Raster)")
    ap.add_argument("--zeta", type=float, nargs="+", default=[0.7, 0.9, 1.1])
    ap.add_argument("--grid", type=int, default=0, help="zusaetzlich Raster Kp_i/Kd (Punkte je Achse)")
    ap.add_argument("--ms", type=float, default=1.6)
    ap.add_argument("--pm", type=float, default=45.0, help="min. Phasenreserve in deg")
    ap.add_argument("--ms-robust", type=float, default=2.2, help="max. Ms der Streckenvarianten")
    ap.add_argument("--f-trust", type=float, default=0.0,
                    help="|L| < 1 oberhalb (nur ohne Resonanzmodell; 0 = aus)")
    ap.add_argument("--noise-mdeg", type=float, default=7.0, help="Winkelrauschen als 1-ms-Mittel")
    ap.add_argument("--noise-ma", type=float, default=10.0)
    ap.add_argument("--overshoot", type=float, default=15.0, help="max. Ueberschwingen Sollwertsprung in %%")
    ap.add_argument("--i-min", type=float, default=-900.0, help="MOTION_CURRENT_MIN_MA")
    ap.add_argument("--i-max", type=float, default=900.0, help="MOTION_CURRENT_MAX_MA")
    ap.add_argument("--drop-cm", type=float, default=1.0, help="Fallhoehe des Gewichts")
    ap.add_argument("--vector", help="Testvektor (C-Header) fuer software/tests schreiben")
    ap.add_argument("--show", action="store_true", help="Lastfall 600 g plotten")
    args = ap.parse_args()

    set_rate(args.fs)
    if args.csv:
        import sysid_fit
        _, _, fit, _ = sysid_fit.analyze(args.csv, args.f_max, args.resonances)
        p = Plant(fit["b"], fit["a1"], fit["a0"], fit["T"], fit.get("res", ()))
    elif args.sysid_json:
        with open(args.sysid_json, encoding="utf-8") as src:
            data = json.load(src)
        entry = data[args.sysid_index] if isinstance(data, list) else data
        m = entry["model"]
        p = Plant(m["b"], m["a1"], m["a0"], m["T_s"], [tuple(r) for r in m["res"]])
    elif args.b and args.a1:
        p = Plant(args.b, args.a1, args.a0, 0.0027)
    else:
        ap.error("CSV oder --b/--a1 angeben")
    if args.t_ms is not None:
        p.t = args.t_ms / 1000.0
    if args.res:
        p.res = tuple(tuple(r) for r in args.res)
    print(f"Modell bei {FS:g} Hz: {p.label()} (a0={p.a0:.2f})")

    best, tried = search(p, args)
    if best is None:
        print(f"keine Loesung mit den Nebenbedingungen ({tried} Kandidaten)")
        return 1
    peak, dsg, ev = best
    m = ev["m"]
    print(f"\n{tried} Kandidaten. Beobachter {dsg.f_fast:g} Hz / Laststrom {dsg.f_dist:g} Hz, "
          f"Praediktion {dsg.pred} Takte, Totzeit im Modell {dsg.delay} Takte")
    if dsg.wn:
        print(f"  Polvorgabe [theta, omega]: {dsg.wn:g} Hz, zeta {dsg.zeta:g}")
    print(f"  Ms={m['ms']:.2f} (Varianten max. {ev['ms_rob']:.2f}, max. Polbetrag {ev['rho_rob']:.4f}), "
          f"PM={m['phase_margin_deg']:.0f} deg bei {m['fc_hz']:.2f} Hz, |L|>=1 bis {m['fc_max_hz']:.2f} Hz")
    print(f"  Bandbreite {ev['bw']:.2f} Hz, Stromrauschen {ev['noise']:.1f} mA rms, "
          f"100 mA Laststrom-Sprung: max. {peak:.0f} mdeg")
    print(f"  Kp_i={dsg.kp_i:.4f} mA/mdeg  Kd={dsg.kd:.5f} mA/mdps")
    st = simulate(dsg, p, duration=1.0, r_step=200.0, i_min=args.i_min, i_max=args.i_max)
    t90 = st["t"][np.argmax(st["th"] >= 180.0)] - 0.1
    print(f"  Sprung 0.2 deg: Ueberschwingen {max(0.0, np.max(st['th']) - 200.0) / 2:.0f} %, "
          f"t90 {t90 * 1000:.0f} ms, Stromspitze {np.max(np.abs(st['u'])):.0f} mA")

    err, fe, fq = dsg.pole_quantization()
    print(f"\nFestkomma Q{dsg.q}: Beobachterpole {', '.join(f'{f:.3f}' for f in fq)} Hz "
          f"(exakt {', '.join(f'{f:.3f}' for f in fe)}), max. Fehler {err * 100:.3f} %")
    if err > 0.01 and dsg.q == 24:
        print("  -> Fehler > 1 %: --q 30 verwenden (Firmware: MOTION_OBS_Q 30)")
    bits = bit_budget(dsg)
    print(f"  groesstes Produkt Zustand x Koeffizient: {bits:.1f} Bit "
          f"({'ok' if bits < 63 else 'UEBERLAUF: Firmware-Grenzen pruefen'})")

    print("\nRobustheit:")
    w = 2 * math.pi * np.geomspace(0.05, 0.98 * FS / 2, 600)
    c = dsg.c_of_w(w)
    for q in robust_set(p):
        print(f"  {q.label()}: Polbetrag {spectral_radius(dsg, q):.4f}  "
              f"Ms {margins(w, loop(dsg, w, q, c=c))['ms']:.2f}")

    print(f"\nLastfaelle (Gewicht auf L1 = {L1_M} m, Strom {args.i_min:.0f}..{args.i_max:.0f} mA, "
          f"Fall aus {args.drop_cm:g} cm; Kennwerte: tiefster Winkel, Stromspitze, zurueck in +-0.1 deg nach):")
    for grams in (100, 300, 600):
        lc = load_case(p, grams / 1000.0)
        om0 = drop_velocity_dps(lc, grams / 1000.0, args.drop_cm)
        for label, v0 in (("aufgelegt", 0.0), ("fallen   ", om0)):
            r = simulate(dsg, p, duration=2.0, load_mA=lc["i_static_mA"], v0_dps=v0, p_after=lc["plant"],
                         i_min=args.i_min, i_max=args.i_max, noise_mdeg=args.noise_mdeg)
            print(f"  {grams:3d} g {label}: I_stat {lc['i_static_mA']:4.0f} mA, Stoss {v0:5.1f} deg/s -> "
                  f"{np.min(r['th'])/1000:+.2f} deg, {np.max(r['u']):4.0f} mA, "
                  f"{settle_time(r, 0.5)*1000:4.0f} ms")

    if args.show:
        import matplotlib.pyplot as plt
        lc = load_case(p, 0.6)
        r = simulate(dsg, p, load_mA=lc["i_static_mA"], v0_dps=drop_velocity_dps(lc, 0.6, args.drop_cm),
                     p_after=lc["plant"], i_min=args.i_min, i_max=args.i_max, noise_mdeg=args.noise_mdeg)
        fig, ax = plt.subplots(2, 1, sharex=True)
        ax[0].plot(r["t"], r["th"] / 1000.0)
        ax[0].set_ylabel("Auslenkung [deg]")
        ax[1].plot(r["t"], r["u"], label="i_cmd")
        ax[1].plot(r["t"], -r["d"], label="-d^")
        ax[1].set_ylabel("mA")
        ax[1].legend()
        plt.show()

    lines, _ = header_block(dsg, p, args)
    print("\nFirmware (controller_gains_config.h):")
    print("\n".join(lines))
    if args.vector:
        write_vector(args.vector, dsg, p)
        print(f"\nTestvektor: {args.vector}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

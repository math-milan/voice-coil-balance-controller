"""Auslegung Beobachter + Zustandsregler mit Stoergroessenaufschaltung (Motion-Takt 100 Hz).

Arbeitspaket docs/arbeitspaket-regler-dynamik-lastsprung.md, Aufgaben 2 bis 6.

Struktur (Firmware: motion_controller.c, MOTION_OBS_* in controller_gains_config.h):

    Strecke (SYSID):  theta' = omega
                      omega' = b * (u(t - T) - i_halte(theta) + d) - a1 * omega
    Beobachter:       x = [theta, omega, d], Messung y = Rohwinkel (Blockmittel),
                      Eingang u[k - 1 - D] (D = MOTION_OBS_DELAY_SAMPLES),
                      Stromschaetzer-Form  x^ = x^- + L (y - theta^-)
    Praediktion:      x^ wird mit den schon ausgegebenen, noch nicht wirksamen
                      Stroemen um P Takte vorausgerechnet (Smith-Praediktor)
    Regelgesetz:      u = i_halte(theta) - d^ + Kv * (Kp * (r - theta_p) + v_ff - omega_p) + Kff * v_ff

Die Geschwindigkeit kommt ohne Differenzier- und Filterverzug aus dem Modell.
Der Laststrom d^ wird direkt aufgeschaltet (Gewicht faellt auf die Wippe) und
ersetzt den Haltestrom-Integrator: stationaer ist omega^ = 0, also u = i_halte - d^
und damit r = theta_p = theta (I-Verhalten, unabhaengig von Fehlern in b).

Bewertet wird
  - echte Stabilitaet (Polbetraege des diskreten geschlossenen Kreises mit exakt
    diskretisierter Strecke und gebrochener Totzeit). Ms allein reicht nicht:
    ein Regler mit hoher Rueckfuehrung der Modellgeschwindigkeit ist selbst
    instabil, das sieht nur die Nyquist-Umschlingung,
  - Robustheit gegen b (x0.7 / x1.4), Totzeit (-5 / +8 ms) und die Wippe mit 600 g
    (Traegheit ~x4, b und a1 ~/4),
  - Ms, Stromrauschen aus dem Winkelrauschen, Sprungueberschwingen,
  - Auslenkung bei einem Laststrom-Sprung (Ziel der Suche) und die Lastfaelle
    100/300/600 g aufgelegt bzw. aus der Fallhoehe fallen gelassen.

    python observer_design.py sysid_sp46000_a40_20261207-195201.csv
    python observer_design.py messung.csv --i-lim 900 --drop-cm 0.5 --show
"""

import argparse
import math
import sys

import numpy as np
from scipy.linalg import expm

import sysid_fit
from cascade_design import FS, TS, margins

Q24 = float(1 << 24)

# Geometrie und Kraftkonstante (docs/05_Versuch_Tauchspule_.pdf, AVM-60-25)
KT_N_PER_A = 15.7     # Kraftkonstante in Hubmitte
L1_M = 0.18           # Hebelarm Auflage der Gewichte
L2_M = 0.09           # Hebelarm Tauchspule
G = 9.81


def q24(x):
    return round(x * Q24) / Q24


# --------------------------------------------------------------------------
# Modell und Beobachter
# --------------------------------------------------------------------------

def discretize(b, a1):
    """ZOH-Diskretisierung von x = [theta, omega, d], Eingang u (mA).
    a0 wird im Beobachter nicht modelliert: die winkelabhaengige Kraft deckt die
    Haltestrom-Kennlinie ab, der Rest landet in d^."""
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
    """Winkel/Geschwindigkeit als Polpaar (f_fast, zeta), Laststrom reell (f_dist).
    Der Laststrompol wirkt wie ein Integrator mit Ti ~ 1 / (2 pi f_dist)."""
    wf, wd = 2 * math.pi * f_fast, 2 * math.pi * f_dist
    s = [wf * (-zeta + 1j * math.sqrt(1 - zeta ** 2)), wf * (-zeta - 1j * math.sqrt(1 - zeta ** 2)), -wd]
    return np.exp(np.array(s) * TS)


class Design:
    """Reglerparameter, auf Q24 gerundet wie in der Firmware."""

    def __init__(self, b, a1, l_gain, kp, kv, delay, pred, f_fast=0.0, f_dist=0.0, v_lim=None):
        ad, bd = discretize(b, a1)
        self.ad = np.vectorize(q24)(ad)
        self.bd = np.vectorize(q24)(bd)
        self.l = np.vectorize(q24)(l_gain)
        self.kp, self.kv = q24(kp), q24(kv)
        self.delay, self.pred = delay, pred
        self.f_fast, self.f_dist = f_fast, f_dist
        self.v_lim = v_lim                  # Grenze Geschwindigkeitssollwert (nur Zeitsimulation)
        self._ss = None

    def n_states(self):
        return 3 + self.delay + 1          # x^ (3) und u[k-1] .. u[k-1-D]

    def step(self, s, y, r=0.0, limit=False):
        """Ein Takt wie MOTION_CONTROLLER_UPDATE; liefert (u, s_neu, x^).
        limit: Geschwindigkeitssollwert begrenzen (nichtlinear, nur Zeitsimulation)."""
        d = self.delay
        xh_prev = s[:3]
        ubuf = s[3:]                         # ubuf[j] = u[k-1-j]
        xm = self.ad @ xh_prev + self.bd * ubuf[d]
        xh = xm + self.l * (y - xm[0])
        xp = xh.copy()
        for j in range(self.pred):
            xp = self.ad @ xp + self.bd * ubuf[d - 1 - j]
        v_sp = self.kp * (r - xp[0])
        if limit and self.v_lim:
            v_sp = max(-self.v_lim, min(self.v_lim, v_sp))
        u = -xh[2] + self.kv * (v_sp - xp[1])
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


# --------------------------------------------------------------------------
# Strecke, Kreis, Bewertung
# --------------------------------------------------------------------------

def plant(w, b, a1, a0, t):
    s = 1j * w
    return b / (s * s + a1 * s + a0) * np.exp(-s * t)


def loop(dsg, w, b, a1, a0, t, c=None):
    return -(dsg.c_of_w(w) if c is None else c) * plant(w, b, a1, a0, t)


def closed_loop_bw(dsg, w, b, a1, a0, t):
    """-3-dB-Bandbreite theta/r, T = Cr P / (1 + L)."""
    p = plant(w, b, a1, a0, t)
    tr = dsg.c_of_w(w, ref=True) * p / (1.0 + loop(dsg, w, b, a1, a0, t))
    below = np.nonzero(np.abs(tr) < 1.0 / math.sqrt(2.0))[0]
    return w[below[0]] / (2 * math.pi) if len(below) else w[-1] / (2 * math.pi)


def plant_discrete(b, a1, a0, t):
    """Strecke [theta, omega], Totzeit t = (N + f) Ts exakt (modifizierte z-Transformation):
    x[k+1] = Ad x[k] + G0 u[k-N] + G1 u[k-N-1]."""
    ac = np.array([[0.0, 1.0], [-a0, -a1]])
    bc = np.array([0.0, b])
    n_del = int(math.floor(t / TS + 1e-9))
    f = t / TS - n_del

    def zoh(tau):
        m = np.zeros((3, 3))
        m[:2, :2] = ac * tau
        m[:2, 2] = bc * tau
        e = expm(m)
        return e[:2, :2], e[:2, 2]

    ad, _ = zoh(TS)
    phi_a, g0 = zoh((1.0 - f) * TS)
    _, gf = zoh(f * TS)
    return ad, g0, phi_a @ gf, n_del


def spectral_radius(dsg, b, a1, a0, t):
    """Groesster Polbetrag des geschlossenen Kreises (< 1: stabil)."""
    ad, g0, g1, n_del = plant_discrete(b, a1, a0, t)
    ac, by, _, cc, dy, _ = dsg.controller_ss()
    nb = n_del + 1                          # u[k-1] .. u[k-1-N]
    n = 2 + nb + len(cc)
    urow = np.zeros(n)                      # u[k] = Cc s + Dy theta
    urow[0] = dy
    urow[2 + nb:] = cc

    def u_past(j):
        if j == 0:
            return urow
        r = np.zeros(n)
        r[2 + j - 1] = 1.0
        return r

    m = np.zeros((n, n))
    m[0:2, 0:2] = ad
    m[0:2] += np.outer(g0, u_past(n_del)) + np.outer(g1, u_past(n_del + 1))
    m[2] = urow
    for j in range(1, nb):
        m[2 + j, 2 + j - 1] = 1.0
    m[2 + nb:, 2 + nb:] = ac
    m[2 + nb:, 0] = by
    return float(np.max(np.abs(np.linalg.eigvals(m))))


def noise_rms(dsg, w, noise_mdeg):
    """Stromrauschen aus weissem Winkelrauschen (mA rms)."""
    return float(np.sqrt(np.mean(np.abs(dsg.c_of_w(w)) ** 2))) * noise_mdeg


def load_case(fit, mass_kg):
    """Gewicht auf L1: stationaerer Strom und Strecke mit erhoehter Traegheit."""
    b, a1 = fit["b"], fit["a1"]
    j = KT_N_PER_A * L2_M / math.radians(b)          # b in deg/s^2/A
    j_load = mass_kg * L1_M ** 2
    k = j / (j + j_load)
    return {"J": j, "J_load": j_load, "b": b * k, "a1": a1 * k,
            "i_static_mA": mass_kg * G * L1_M / (KT_N_PER_A * L2_M) * 1000.0}


def drop_velocity_dps(lc, mass_kg, drop_cm):
    """Inelastischer Stoss: Drehimpuls m v L1 verteilt auf Wippe + Gewicht."""
    v = math.sqrt(2.0 * G * drop_cm / 100.0)
    return math.degrees(mass_kg * v * L1_M / (lc["J"] + lc["J_load"]))


def simulate(dsg, b, a1, a0, t_delay, duration=3.0, load_mA=0.0, t_load=0.5, v0_dps=0.0,
             b_after=None, a1_after=None, i_lim=900.0, noise_mdeg=0.0, r_step=0.0, seed=1):
    """Kontinuierliche Strecke mit Totzeit, Regler bei 100 Hz, Strombegrenzung wie Firmware
    (der Beobachter bekommt den begrenzten Strom). Ab t_load: Laststrom, hoehere Traegheit
    (b_after, a1_after) und Stossgeschwindigkeit v0 nach unten."""
    rng = np.random.default_rng(seed)
    dt = 1e-4
    sub = int(round(TS / dt))
    buf = [0.0] * int(round(t_delay / dt))
    th = om = 0.0
    s = np.zeros(dsg.n_states())
    res = {"t": [], "th": [], "u": [], "d": []}
    loaded = False
    for n in range(int(duration * FS)):
        tk = n * TS
        y = th + (rng.normal(0.0, noise_mdeg) if noise_mdeg else 0.0)
        u, s, xh = dsg.step(s, y, r=r_step if tk >= 0.1 else 0.0, limit=True)
        u = max(-i_lim, min(i_lim, u))
        s[3] = u
        for k in range(sub):
            if not loaded and (tk + k * dt) >= t_load and (load_mA or v0_dps):
                loaded = True
                om -= v0_dps * 1000.0
            bb = b_after if (loaded and b_after) else b
            aa = a1_after if (loaded and a1_after) else a1
            buf.append(u)
            i = buf.pop(0)
            om += (bb * (i - (load_mA if loaded else 0.0)) - aa * om - a0 * th) * dt
            th += om * dt
        res["t"].append(tk)
        res["th"].append(th)
        res["u"].append(u)
        res["d"].append(xh[2])
        if abs(th) > 1e7:
            break
    return {k: np.array(v) for k, v in res.items()}


def robust_set(fit):
    b, a1, a0, t = fit["b"], fit["a1"], fit["a0"], fit["T"]
    lc = load_case(fit, 0.6)
    out = [(b * fb, a1, a0, t + dt_) for fb in (0.7, 1.0, 1.4) for dt_ in (-0.005, 0.0, 0.008)]
    out += [(lc["b"], lc["a1"], a0, t), (lc["b"], lc["a1"], a0, t + 0.008)]
    return out


def evaluate(dsg, fit, w, noise_mdeg, rob):
    b, a1, a0, t = fit["b"], fit["a1"], fit["a0"], fit["T"]
    if spectral_radius(dsg, b, a1, a0, t) >= 0.995:
        return None
    rho_rob = max(spectral_radius(dsg, *p) for p in rob)
    if rho_rob >= 0.995:
        return None
    c = dsg.c_of_w(w)
    return {"m": margins(w, loop(dsg, w, b, a1, a0, t, c)),
            "ms_rob": max(margins(w, loop(dsg, w, *p, c=c))["ms"] for p in rob),
            "rho_rob": rho_rob, "noise": noise_rms(dsg, w, noise_mdeg),
            "bw": closed_loop_bw(dsg, w, b, a1, a0, t)}


def search(fit, w, args):
    """Kleinste Auslenkung bei 100 mA Laststrom-Sprung (linear) unter den Nebenbedingungen."""
    b, a1, a0, t = fit["b"], fit["a1"], fit["a0"], fit["T"]
    delay = int(round(t / TS))
    ad = discretize(b, a1)[0]
    rob = robust_set(fit)
    best = None
    for f_fast in args.obs_fast:
        for f_dist in args.obs_dist:
            l_gain = observer_gain(ad, observer_poles(f_fast, f_dist))
            for pred in args.pred:
                for kv in np.geomspace(3e-4, 2e-2, args.grid):
                    for kp in np.geomspace(3.0, 60.0, args.grid):
                        dsg = Design(b, a1, l_gain, kp, kv, delay, pred, f_fast, f_dist)
                        ev = evaluate(dsg, fit, w, args.noise_mdeg, rob)
                        if (ev is None or ev["m"]["ms"] > args.ms or ev["ms_rob"] > args.ms_robust or
                                ev["noise"] > args.noise_ma or (ev["m"]["fc_max_hz"] or 0.0) > args.f_trust):
                            continue
                        st = simulate(dsg, b, a1, a0, t, duration=2.0, r_step=100.0, i_lim=1e9)
                        if np.max(st["th"]) > 100.0 * (1.0 + args.overshoot / 100.0):
                            continue
                        ld = simulate(dsg, b, a1, a0, t, duration=2.0, load_mA=100.0, i_lim=1e9)
                        peak = float(-np.min(ld["th"]))
                        if best is None or peak < best[0]:
                            best = (peak, dsg, ev)
    return best


def settle_time(r, t_from, band_mdeg=100.0):
    after = r["t"] >= t_from
    outside = np.nonzero(np.abs(r["th"][after]) > band_mdeg)[0]
    return (outside[-1] + 1) * TS if len(outside) else 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--f-max", type=float, default=7.0)
    ap.add_argument("--obs-fast", type=float, nargs="+", default=[4.0, 6.0, 8.0, 12.0],
                    help="Beobachterpole Winkel/Geschwindigkeit in Hz (Raster)")
    ap.add_argument("--obs-dist", type=float, nargs="+", default=[0.5, 1.0, 2.0, 3.0],
                    help="Beobachterpol Laststrom in Hz (Raster)")
    ap.add_argument("--pred", type=int, nargs="+", default=[0, 1, 2], help="Praediktionstakte (Raster)")
    ap.add_argument("--grid", type=int, default=20, help="Rasterpunkte fuer Kp und Kv")
    ap.add_argument("--ms", type=float, default=1.6)
    ap.add_argument("--ms-robust", type=float, default=2.2, help="max. Ms der Streckenvarianten")
    ap.add_argument("--f-trust", type=float, default=6.0, help="|L| < 1 oberhalb (Resonanzen ab 8.5 Hz)")
    ap.add_argument("--noise-mdeg", type=float, default=15.0)
    ap.add_argument("--noise-ma", type=float, default=5.0)
    ap.add_argument("--overshoot", type=float, default=20.0, help="max. Ueberschwingen Sollwertsprung in %%")
    ap.add_argument("--i-lim", type=float, default=900.0, help="Strombegrenzung im Motion-Regler")
    ap.add_argument("--drop-cm", type=float, default=1.0, help="Fallhoehe des Gewichts")
    ap.add_argument("--v-lim", type=float, default=60000.0,
                    help="Begrenzung Geschwindigkeitssollwert in mdps (MOTION_SPEED_SETPOINT_LIMIT_MDPS)")
    ap.add_argument("--show", action="store_true", help="Lastfall 600 g plotten")
    args = ap.parse_args()

    _, _, fit, _ = sysid_fit.analyze(args.csv, args.f_max)
    b, a1, a0, t = fit["b"], fit["a1"], fit["a0"], fit["T"]
    print(f"Modell: b={b:.0f} a1={a1:.2f} a0={a0:.2f} T={t*1000:.1f} ms")
    w = 2 * math.pi * np.geomspace(0.05, 49.0, 400)

    best = search(fit, w, args)
    if best is None:
        print("keine Loesung mit den Nebenbedingungen")
        return 1
    peak, dsg, ev = best
    dsg.v_lim = args.v_lim
    m = ev["m"]
    print(f"\nBeobachter {dsg.f_fast:g} Hz / Laststrom {dsg.f_dist:g} Hz, Praediktion {dsg.pred} Takte, "
          f"Totzeit im Modell {dsg.delay} Takte")
    print(f"  Ms={m['ms']:.2f} (Varianten max. {ev['ms_rob']:.2f}, max. Polbetrag {ev['rho_rob']:.3f}), "
          f"PM={m['phase_margin_deg']:.0f} deg bei {m['fc_hz']:.2f} Hz, |L|>=1 bis {m['fc_max_hz']:.2f} Hz")
    print(f"  Bandbreite {ev['bw']:.2f} Hz, Stromrauschen {ev['noise']:.1f} mA rms, "
          f"100 mA Laststrom-Sprung: max. {peak:.0f} mdeg")
    print(f"  Kp={dsg.kp:.3f} 1/s  Kv={dsg.kv:.5f} mA/mdps  (Steifigkeit Kp*Kv = {dsg.kp*dsg.kv*1000:.0f} mA/deg)")
    st = simulate(dsg, b, a1, a0, t, duration=3.0, r_step=200.0)
    t90 = st["t"][np.argmax(st["th"] >= 180.0)] - 0.1
    print(f"  Sprung 0.2 deg: Ueberschwingen {max(0.0, np.max(st['th']) - 200.0) / 2:.0f} %, "
          f"t90 {t90 * 1000:.0f} ms, Stromspitze {np.max(np.abs(st['u'])):.0f} mA")

    print("\nRobustheit:")
    c = dsg.c_of_w(w)
    for p in robust_set(fit):
        print(f"  b={p[0]:6.0f} a1={p[1]:5.2f} T={p[3]*1000:4.1f} ms: Polbetrag {spectral_radius(dsg, *p):.3f}  "
              f"Ms {margins(w, loop(dsg, w, *p, c=c))['ms']:.2f}")

    print(f"\nLastfaelle (Gewicht auf L1 = {L1_M} m, Strombegrenzung {args.i_lim:.0f} mA, "
          f"Fall aus {args.drop_cm:g} cm; Kennwerte: tiefster Winkel, Stromspitze, zurueck in +-0.1 deg nach):")
    for grams in (100, 300, 600):
        lc = load_case(fit, grams / 1000.0)
        om0 = drop_velocity_dps(lc, grams / 1000.0, args.drop_cm)
        for label, v0 in (("aufgelegt", 0.0), ("fallen   ", om0)):
            r = simulate(dsg, b, a1, a0, t, duration=3.0, load_mA=lc["i_static_mA"], v0_dps=v0,
                         b_after=lc["b"], a1_after=lc["a1"], i_lim=args.i_lim, noise_mdeg=args.noise_mdeg)
            print(f"  {grams:3d} g {label}: I_stat {lc['i_static_mA']:4.0f} mA, Stoss {v0:5.1f} deg/s -> "
                  f"{np.min(r['th'])/1000:+.2f} deg, {np.max(r['u']):4.0f} mA, "
                  f"{settle_time(r, 0.5)*1000:4.0f} ms")

    if args.show:
        import matplotlib.pyplot as plt
        lc = load_case(fit, 0.6)
        r = simulate(dsg, b, a1, a0, t, load_mA=lc["i_static_mA"], v0_dps=drop_velocity_dps(lc, 0.6, args.drop_cm),
                     b_after=lc["b"], a1_after=lc["a1"], i_lim=args.i_lim, noise_mdeg=args.noise_mdeg)
        fig, ax = plt.subplots(2, 1, sharex=True)
        ax[0].plot(r["t"], r["th"] / 1000.0)
        ax[0].set_ylabel("Auslenkung [deg]")
        ax[1].plot(r["t"], r["u"], label="i_cmd")
        ax[1].plot(r["t"], -r["d"], label="-d^")
        ax[1].set_ylabel("mA")
        ax[1].legend()
        plt.show()

    ad, bd, lq = dsg.ad, dsg.bd, dsg.l
    print("\nFirmware (controller_gains_config.h):")
    print(f"#define MOTION_OBS_DELAY_SAMPLES    {dsg.delay}")
    print(f"#define MOTION_OBS_PREDICT_SAMPLES  {dsg.pred}")
    for name, val, unit in (("A12", ad[0, 1], "s"), ("A13", ad[0, 2], "mdeg/mA"), ("A22", ad[1, 1], "-"),
                            ("A23", ad[1, 2], "mdps/mA"), ("B1", bd[0], "mdeg/mA"), ("B2", bd[1], "mdps/mA"),
                            ("L1", lq[0], "-"), ("L2", lq[1], "1/s"), ("L3", lq[2], "mA/mdeg")):
        print(f"#define MOTION_OBS_{name + '_Q24':<12s} {round(val * Q24):11d}   /* {val:.6g} {unit} */")
    print(f"#define MOTION_KP_Q24           {round(dsg.kp * Q24):11d}   /* {dsg.kp:.4f} 1/s */")
    print(f"#define MOTION_KV_Q24           {round(dsg.kv * Q24):11d}   /* {dsg.kv:.6f} mA/mdps */")
    print(f"#define MOTION_SPEED_FF_Q24     {round(a1 / b * Q24):11d}   /* d/Kt = a1/b mA/mdps */")
    return 0


if __name__ == "__main__":
    sys.exit(main())

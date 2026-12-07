"""Reglerauslegung aus den Sprungantwort-Messungen (Strom-, Drehzahl-, Lageregler).

Eingaben (CSV von step_response.py):
    VOLT   Spannungssprung   -> R, L der Spule
    CUR    Stromsprung       -> Pruefung des Streckenmodells am echten Stromregler
                                (Totzeit in Abtasttakten, Vergleich mit Firmware-PI)
    MECH   Stromspruenge     -> Kt/J, Lastmoment/J, Daempfung D/J und Ke (mehrere Dateien)

Ausgabe: Verstaerkungen fuer die drei PI-Regler der Kaskade

    Lageregler      mdeg  -> mdps   (motion_controller.c, POSITION_PI_*)   10 ms
    Drehzahlregler  mdps  -> mA     (motion_controller.c, SPEED_PI_*)      10 ms
    Stromregler     mA    -> duty   (current_controller.c, PI_KP / PI_KI)  0,1 ms

als Q16-Werte in der Form, wie sie die Firmware erwartet (kp = Kp, ki = Ki*Ts), dazu
Phasenreserve und eine Simulation der Kaskade mit Begrenzungen.

Auslegung (von innen nach aussen):
    Strom   Pol-Nullstellen-Kuerzung: Ki/Kp = R/L, Kp = 2*pi*fc*L / (Vbus/ARR)
    Drehzahl  Strecke I -> omega ~ K/s (K = Kt/J): Kp = 2*pi*fc_w / K, Ki = Kp * 2*pi*fc_w/ratio
    Lage    Strecke omega -> theta ~ 1/s: P-Regler, Kp = 2*pi*fc_p
Die Bandbreiten werden aus Totzeit und Abtastzeit der jeweiligen Schleife so
begrenzt, dass die gewuenschte Phasenreserve erreicht wird (--pm).

Beispiele:
    python controller_design.py
    python controller_design.py --fc-current 300 --fc-speed 8 --fc-pos 1.5 --no-plot
"""

import argparse
import glob
import math
import os
import sys

import numpy as np

from step_response import load

HERE = os.path.dirname(os.path.abspath(__file__))
DEG = math.pi / 180.0
Q16 = 65536.0

TS_I = 1e-4          # Stromregler 10 kHz
TS_O = 1e-2          # Drehzahl-/Lageregler 100 Hz (motion_controller.c)
DUTY_LIMIT = 2000.0
SPEED_LIMIT_MDPS = 15000.0
CURRENT_LIMIT_MA = 150.0


# --------------------------------------------------------------------------- Daten

def read(path):
    meta, header, rows = load(path)
    col = {name: i for i, name in enumerate(header)}
    d = np.array(rows, dtype=float)
    out = {
        "meta": meta,
        "t": d[:, col["t_us"]] * 1e-6,
        "cmd": d[:, col["command"]],
        "i": d[:, col["current_mA"]] / 1000.0,       # A
        "duty": d[:, col["duty"]],
        "angle": d[:, col["angle_mdeg"]] / 1000.0,   # deg
    }
    out["arr"] = float(meta.get("pwm_arr", 3600))
    out["vbus"] = float(meta.get("vbus_start_mV", 0)) / 1000.0
    return out


def newest(pattern):
    files = sorted(glob.glob(pattern))
    return files[-1] if files else None


# --------------------------------------------------------------------------- R, L

def fit_rl(volt):
    """i(t) = V/R * (1 - exp(-(t - td)/tau)) mit V = duty/ARR * Vbus."""
    from scipy.optimize import curve_fit
    t, i, duty = volt["t"], volt["i"], volt["duty"]
    step = float(np.median(duty[t > 0.001]))
    v = step / volt["arr"] * volt["vbus"]
    sel = (t >= 0) & (t < 0.05)

    def model(tt, r, tau, td):
        x = np.clip(tt - td, 0.0, None)
        return v / r * (1.0 - np.exp(-x / tau))

    p, _ = curve_fit(model, t[sel], i[sel], p0=[5.0, 2e-3, 0.0])
    r, tau, td = p
    resid = i[sel] - model(t[sel], *p)
    return {"R": r, "tau": tau, "L": r * tau, "td": td, "V": v,
            "rms_mA": float(np.sqrt(np.mean(resid ** 2)) * 1000)}


# --------------------------------------------------------------------------- Stromregler

def plant_zoh(R, L, vgain, Ts):
    """Diskrete R-L-Strecke i[n+1] = a*i[n] + b*duty[n], i in A, duty in Zaehlern."""
    a = math.exp(-R / L * Ts)
    b = vgain / R * (1.0 - a)
    return a, b


def sim_current_loop(R, L, vbus, arr, kp, ki_ts, setpoint_A, n, delay, n_filter=2, ke_w=None):
    """Stromregler wie in der Firmware (pi.h: integ += ki*e, u = kp*e + integ).
    kp in duty/A, ki_ts in duty/A pro Takt. delay: zusaetzliche Takte zwischen
    Stellgroesse und Wirkung (PWM-Uebernahme, Rechenzeit)."""
    vgain = vbus / arr
    a, b = plant_zoh(R, L, vgain, TS_I)
    i = 0.0
    raw_hist = [0.0] * n_filter
    queue = [0.0] * (delay + 1)
    integ = 0.0
    out_i, out_u = np.zeros(n), np.zeros(n)
    for k in range(n):
        raw_hist = [i] + raw_hist[:-1]
        meas = sum(raw_hist) / n_filter
        e = setpoint_A - meas
        integ += ki_ts * e
        u = kp * e + integ
        if u > DUTY_LIMIT:
            u = DUTY_LIMIT
            if e <= 0:
                pass
            else:
                integ -= ki_ts * e
        elif u < -DUTY_LIMIT:
            u = -DUTY_LIMIT
            if e >= 0:
                pass
            else:
                integ -= ki_ts * e
        queue.append(u)
        u_eff = queue.pop(0)
        i = a * i + b * u_eff
        out_i[k], out_u[k] = meas, u
    return out_i, out_u


def validate_current(cur, rl):
    """Simuliert den Firmware-PI am Modell und vergleicht mit der CUR-Messung."""
    meta = cur["meta"]
    kp = float(meta["current_kp_q16"]) / Q16 * 1000.0       # duty/A
    ki_ts = float(meta["current_ki_ts_q16"]) / Q16 * 1000.0
    t = cur["t"]
    sel = t >= 0
    n = int(np.count_nonzero(sel))
    target = float(np.median(cur["cmd"][sel])) / 1000.0
    base = 0.0
    best = None
    rows = []
    for delay in range(0, 4):
        sim_i, _ = sim_current_loop(rl["R"], rl["L"], cur["vbus"], cur["arr"], kp, ki_ts,
                                    target - base, n, delay)
        meas = cur["i"][sel]
        # Messwert ist quantisiert (16 mA) -> RMS-Abweichung der ersten 20 ms
        m = t[sel] < 0.02
        rms = float(np.sqrt(np.mean((sim_i[m] - meas[m]) ** 2)) * 1000)
        rows.append((delay, rms))
        if best is None or rms < best[1]:
            best = (delay, rms)
    return best[0], rows


def design_current(rl, vbus, arr, fc, pm_target, delay_samples):
    """PI mit Pol-Nullstellen-Kuerzung; fc wird bei zu geringer Phasenreserve gesenkt."""
    vgain = vbus / arr                              # V pro Duty-Zaehler
    R, L = rl["R"], rl["L"]
    # Gesamtverzoegerung: ZOH 0.5 Ts + Rechentakt (1 Ts) + Mittelwertfilter 0.5 Ts + Totzeit
    td = (0.5 + 1.0 + 0.5 + delay_samples) * TS_I

    def pm_at(f):
        w = 2 * math.pi * f
        kp = w * L / vgain
        wi = R / L
        lj = (kp * vgain) * (1 + wi / (1j * w)) / (R + 1j * w * L) * np.exp(-1j * w * td)
        # Betrag bei w ist durch Auslegung 1 (ohne Verzoegerung); PM aus der Phase
        return 180.0 + math.degrees(np.angle(lj)), abs(lj)

    f = fc
    pm, _ = pm_at(f)
    while pm < pm_target and f > 10:
        f *= 0.95
        pm, _ = pm_at(f)
    w = 2 * math.pi * f
    kp = w * L / vgain                              # duty pro A
    ki = kp * R / L                                 # duty/(A s)
    return {"fc": f, "kp_duty_per_A": kp, "ki_duty_per_As": ki,
            "kp_q16": round(kp / 1000.0 * Q16),
            "ki_q16": round(ki * TS_I / 1000.0 * Q16),
            "pm": pm, "td": td}


# --------------------------------------------------------------------------- Mechanik

def fit_mech(files, rl, vbus_default, t_start, max_angle):
    """Globaler Fit ueber alle Stromspruenge: theta'' = K*i - c0 - D*theta'.
    Zusaetzlich Ke aus u - R*i = Ke*omega."""
    from scipy.optimize import least_squares

    series = []
    for path in files:
        m = read(path)
        t, ang = m["t"], m["angle"]
        sel = (t >= 0) & (ang <= max_angle)
        # Stuetzstelle fuer die Simulation: Start der Bewegung
        series.append({"path": path, "t": t[sel], "ang": ang[sel] * DEG, "i": m["i"][sel],
                       "duty": m["duty"][sel], "vbus": m["vbus"], "arr": m["arr"],
                       "ts": float(m["meta"].get("ts_us", 200)) * 1e-6,
                       "step": float(m["meta"].get("step", 0)),
                       "meta": m["meta"]})

    def simulate(p, s):
        k, c0, d = p
        ts = s["ts"]
        th = s["ang"][0]
        w = 0.0
        out = np.zeros(len(s["t"]))
        for n in range(len(s["t"])):
            out[n] = th
            a = k * s["i"][n] - c0 - d * w
            if th <= s["ang"][0] and a < 0 and w <= 0:
                a, w = 0.0, 0.0       # Ruhelage: Wippe liegt auf, bewegt sich nicht nach unten
            w += a * ts
            th += w * ts
        return out

    def resid(p):
        return np.concatenate([(simulate(p, s) - s["ang"]) / DEG for s in series])

    # Startwert aus der Parabelnaeherung mech_fit.py
    sol = least_squares(resid, x0=[140.0, 9.0, 0.5], bounds=([1, -1e3, 0], [1e5, 1e3, 1e3]))
    k, c0, d = sol.x
    r = resid(sol.x)
    rms = float(np.sqrt(np.mean(r ** 2)))

    # Gegen-EMK: u - R*i = Ke*omega + u0, omega aus geglaettetem Winkel
    ke_rows = []
    for s in series:
        sel = s["t"] >= t_start
        if np.count_nonzero(sel) < 10:
            continue
        coeff = np.polyfit(s["t"][sel], s["ang"][sel], 2)
        omega = np.polyval(np.polyder(coeff), s["t"][sel])
        if omega.max() - omega.min() < 0.05:
            continue
        u = s["duty"][sel] / s["arr"] * s["vbus"] - rl["R"] * s["i"][sel]
        ke, u0 = np.polyfit(omega, u, 1)
        ke_rows.append((s["step"], ke, u0))
    ke_pool = float(np.median([r[1] for r in ke_rows])) if ke_rows else float("nan")

    per_file = []
    for s in series:
        sel = (s["t"] >= t_start)
        if np.count_nonzero(sel) < 10:
            per_file.append((s["step"], float("nan"), float("nan"), float("nan")))
            continue
        coeff = np.polyfit(s["t"][sel], s["ang"][sel], 2)
        per_file.append((s["step"], float(np.mean(s["i"][sel])), 2 * coeff[0],
                         float(np.ptp(s["ang"][sel]) / DEG)))
    return {"K": k, "c0": c0, "D": d, "rms_deg": rms, "ke": ke_pool, "ke_rows": ke_rows,
            "per_file": per_file, "n": len(series), "series": series, "simulate": simulate,
            "p": sol.x}


# --------------------------------------------------------------------------- Drehzahl / Lage

def loop_pm(plant_gain, kp, ki_ts, ts, td, plant="int", w_grid=None):
    """Phasenreserve der aufgeschnittenen Schleife (diskret, Vorwaerts-Euler-PI).
    plant 'int': L = C(z) * Gp * Ts * z^-d / (z-1)  (Integrator ueber ZOH).
    Rueckgabe: (Durchtrittsfrequenz rad/s, PM deg)."""
    if w_grid is None:
        w_grid = np.logspace(-1, math.log10(math.pi / ts * 0.999), 4000)
    z = np.exp(1j * w_grid * ts)
    c = kp + ki_ts * z / (z - 1.0) if ki_ts else kp * np.ones_like(z)
    delay = np.exp(-1j * w_grid * td)
    lz = c * plant_gain * ts / (z - 1.0) * delay
    mag = np.abs(lz)
    idx = np.where(mag < 1.0)[0]
    if len(idx) == 0:
        return float("nan"), float("nan")
    k = idx[0]
    phase = np.degrees(np.unwrap(np.angle(lz)))
    return float(w_grid[k]), 180.0 + float(phase[k])


def design_speed(K, fc, ratio, pm_target, fc_current, d_over_j=0.0):
    """Drehzahlregler (PI, mdps -> mA). Strecke: I[A] -> omega[rad/s] = K/s.
    Stromschleife als Totzeit ~ 1/(2*pi*fc_current) beruecksichtigt, Drehzahlfilter ca. 1 Takt."""
    td = TS_O * (0.5 + 1.0) + 1.0 / (2 * math.pi * fc_current)
    f = fc
    while True:
        w = 2 * math.pi * f
        kp_a = w / K                                  # A pro rad/s
        ki_a = kp_a * w / ratio                       # A/(rad/s*s)
        wc, pm = loop_pm(K, kp_a, ki_a * TS_O, TS_O, td)
        if pm >= pm_target or f < 0.05:
            break
        f *= 0.95
    kp_mA_mdps = kp_a * 1000.0 * DEG / 1000.0        # mA pro mdps
    ki_mA_mdps = ki_a * 1000.0 * DEG / 1000.0
    return {"fc": f, "kp_A_per_rad_s": kp_a, "ki_A_per_rad": ki_a,
            "kp_mA_per_mdps": kp_mA_mdps, "ki_mA_per_mdps_s": ki_mA_mdps,
            "kp_q16": round(kp_mA_mdps * Q16),
            "ki_q16": round(ki_mA_mdps * TS_O * Q16),
            "pm": pm, "wc": wc, "td": td, "ratio": ratio}


def design_position(fc, pm_target, speed_bw_hz):
    """Lageregler (P, mdeg -> mdps) = 1/s-Strecke hinter dem geschlossenen Drehzahlkreis."""
    td = TS_O * (0.5 + 1.0) + 1.0 / (2 * math.pi * speed_bw_hz)
    f = fc
    while True:
        w = 2 * math.pi * f
        wc, pm = loop_pm(1.0, w, 0.0, TS_O, td)
        if pm >= pm_target or f < 0.01:
            break
        f *= 0.95
    kp = 2 * math.pi * f
    return {"fc": f, "kp_1_per_s": kp, "kp_q16": round(kp * Q16), "pm": pm, "td": td}


# --------------------------------------------------------------------------- Kaskade

def sim_cascade(rl, mech, ke, vbus, arr, cur, spd, pos, t_end, step_deg, theta0_deg,
                deadband_mdeg=1000.0, delay=1):
    """Gesamtsimulation (Takt 10 kHz) mit Begrenzungen, Lastmoment und Gegen-EMK."""
    vgain = vbus / arr
    a, b = plant_zoh(rl["R"], rl["L"], vgain, TS_I)
    K, c0, D = mech["K"], mech["c0"], mech["D"]
    n = int(t_end / TS_I)
    ratio = int(round(TS_O / TS_I))

    theta = theta0_deg * DEG
    w = 0.0
    i = 0.0
    hist = [0.0, 0.0]
    queue = [0.0] * (delay + 1)
    sp = (theta0_deg + step_deg) * DEG
    integ_i = 0.0
    integ_w = 0.0
    w_set = 0.0
    i_set = 0.0
    t = np.arange(n) * TS_I
    out = {k: np.zeros(n) for k in ("theta", "w", "i", "i_set", "w_set", "duty")}
    theta_min = theta0_deg * DEG
    for k in range(n):
        if k % ratio == 0:
            e_p = sp - theta
            w_set = pos["kp_1_per_s"] * e_p if abs(e_p) > deadband_mdeg * 1e-3 * DEG else 0.0
            w_set = max(-SPEED_LIMIT_MDPS * 1e-3 * DEG, min(SPEED_LIMIT_MDPS * 1e-3 * DEG, w_set))
            e_w = w_set - w
            integ_w += spd["ki_A_per_rad"] * TS_O * e_w
            i_set = spd["kp_A_per_rad_s"] * e_w + integ_w
            lim = CURRENT_LIMIT_MA / 1000.0
            if i_set > lim:
                i_set = lim
                if e_w > 0:
                    integ_w -= spd["ki_A_per_rad"] * TS_O * e_w
            elif i_set < -lim:
                i_set = -lim
                if e_w < 0:
                    integ_w -= spd["ki_A_per_rad"] * TS_O * e_w
        hist = [i, hist[0]]
        meas = 0.5 * (hist[0] + hist[1])
        e = i_set - meas
        integ_i += cur["ki_duty_per_As"] * TS_I * e
        u = cur["kp_duty_per_A"] * e + integ_i
        if u > DUTY_LIMIT:
            u = DUTY_LIMIT
            if e > 0:
                integ_i -= cur["ki_duty_per_As"] * TS_I * e
        elif u < -DUTY_LIMIT:
            u = -DUTY_LIMIT
            if e < 0:
                integ_i -= cur["ki_duty_per_As"] * TS_I * e
        queue.append(u)
        u_eff = queue.pop(0)
        # Strom: Spannung minus Gegen-EMK (hier als Stoerung auf die Spannung)
        v_eff = u_eff * vgain - ke * w
        i = a * i + (1.0 - a) / rl["R"] * v_eff
        acc = K * i - c0 - D * w
        if theta <= theta_min and acc < 0 and w <= 0:
            acc, w = 0.0, 0.0
        w += acc * TS_I
        theta += w * TS_I
        out["theta"][k], out["w"][k], out["i"][k] = theta / DEG, w / DEG, i * 1000
        out["i_set"][k], out["w_set"][k], out["duty"][k] = i_set * 1000, w_set / DEG, u
    out["t"] = t
    return out


def step_metrics(t, y, y0, y1, band):
    """Ueberschwingen [%], Zeit bis 10 -> 90 % [s], Zeit bis dauerhaft im Band +-band [s],
    Endfehler."""
    span = y1 - y0
    over = max(((np.max(y) - y1) if span > 0 else (y1 - np.min(y))) / abs(span) * 100, 0.0)
    frac = (y - y0) / span
    t10 = t[np.argmax(frac >= 0.1)] if np.any(frac >= 0.1) else float("nan")
    t90 = t[np.argmax(frac >= 0.9)] if np.any(frac >= 0.9) else float("nan")
    outside = np.where(np.abs(y - y1) > band)[0]
    ts = t[outside[-1] + 1] if len(outside) and outside[-1] + 1 < len(t) else (
        float("nan") if len(outside) else 0.0)
    return over, t90 - t10, ts, float(y[-1] - y1)


# --------------------------------------------------------------------------- Ausgabe

def print_header(text):
    print()
    print(text)
    print("-" * len(text))


def main():
    ap = argparse.ArgumentParser(description="Reglerauslegung aus VOLT-, CUR- und MECH-Messungen")
    ap.add_argument("--volt", default=os.path.join(HERE, "step_VOLT.csv"))
    ap.add_argument("--cur", default=newest(os.path.join(HERE, "step_CUR_*.csv")))
    ap.add_argument("--mech", nargs="+", default=sorted(glob.glob(os.path.join(HERE, "mech_series", "step_MECH_*.csv"))))
    ap.add_argument("--fc-current", type=float, default=300.0, help="Wunschbandbreite Stromregler in Hz")
    ap.add_argument("--fc-speed", type=float, default=2.0, help="Wunschbandbreite Drehzahlregler in Hz")
    ap.add_argument("--fc-pos", type=float, default=0.5, help="Wunschbandbreite Lageregler in Hz")
    ap.add_argument("--ratio", type=float, default=4.0, help="Drehzahl-PI: Nachstellfrequenz = fc/ratio")
    ap.add_argument("--pm", type=float, default=60.0, help="Ziel-Phasenreserve in Grad")
    ap.add_argument("--t-start", type=float, default=0.01, help="Auswertefenster MECH ab Sprung in s (Ke)")
    ap.add_argument("--max-angle", type=float, default=59.0)
    ap.add_argument("--step-deg", type=float, default=5.0, help="Lagesprung der Simulation in Grad")
    ap.add_argument("--sim-time", type=float, default=2.0)
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    # ---- Strecke elektrisch
    volt = read(args.volt)
    rl = fit_rl(volt)
    print_header(f"Elektrik aus VOLT ({os.path.basename(args.volt)})")
    print(f"  Sprung      = {rl['V']:.3f} V  (Vbus {volt['vbus']:.2f} V)")
    print(f"  R           = {rl['R']:.3f} Ohm")
    print(f"  L           = {rl['L'] * 1000:.2f} mH   (tau = {rl['tau'] * 1000:.2f} ms)")
    print(f"  Fit-RMS     = {rl['rms_mA']:.1f} mA")

    # ---- Totzeit und Pruefung am CUR-Datensatz
    delay = 1
    if args.cur:
        cur = read(args.cur)
        delay, rows = validate_current(cur, rl)
        kp0 = float(cur["meta"]["current_kp_q16"])
        ki0 = float(cur["meta"]["current_ki_ts_q16"])
        print_header(f"Stromregler-Pruefung ({os.path.basename(args.cur)})")
        print(f"  Gemessen mit Firmware-PI: kp_q16={kp0:.0f}  ki_q16={ki0:.0f}")
        for d, rms in rows:
            print(f"  Totzeit {d} Takt(e):  RMS-Abweichung Modell/Messung {rms:6.1f} mA")
        print(f"  -> bestes Modell: {delay} zusaetzlicher Takt(e) Totzeit")
    else:
        print("\nHinweis: keine CUR-Datei gefunden, Totzeit = 1 Takt angenommen")

    # ---- Stromregler auslegen
    cur_d = design_current(rl, volt["vbus"], volt["arr"], args.fc_current, args.pm, delay)
    print_header("Stromregler (mA -> Duty, 10 kHz)")
    print(f"  Bandbreite        = {cur_d['fc']:.0f} Hz   (gewuenscht {args.fc_current:.0f} Hz)")
    print(f"  Kp                = {cur_d['kp_duty_per_A'] / 1000:.3f} Duty/mA   -> kp_q16 = {cur_d['kp_q16']}")
    print(f"  Ki                = {cur_d['ki_duty_per_As'] / 1000:.1f} Duty/(mA*s) -> ki_q16 = {cur_d['ki_q16']}  (Ki*Ts)")
    print(f"  Phasenreserve     = {cur_d['pm']:.0f} deg  (Gesamttotzeit {cur_d['td'] * 1e6:.0f} us)")
    if 2 ** 30 / cur_d["kp_q16"] < 1000:
        print("  Achtung: pi.h begrenzt den Fehler auf 2^30/kp (< 1000 mA), Kp reduzieren")
    print("  Vorher (Firmware): kp_q16=39322 (0,6), ki_q16=2048 -> Bandbreite ca. "
          f"{0.6 * 1000 * volt['vbus'] / volt['arr'] / rl['L'] / 2 / math.pi:.0f} Hz")

    # ---- Mechanik
    if not args.mech:
        print("\nKeine MECH-Dateien, Drehzahl- und Lageregler werden nicht ausgelegt.")
        return 0
    mech = fit_mech(args.mech, rl, volt["vbus"], args.t_start, args.max_angle)
    print_header(f"Mechanik aus {mech['n']} MECH-Spruengen")
    print(f"  {'Sprung [mA]':>12s} {'I [mA]':>8s} {'a [deg/s2]':>11s} {'Weg [deg]':>10s}")
    for step, i_mean, acc, travel in mech["per_file"]:
        print(f"  {step:12.0f} {i_mean * 1000:8.1f} {acc / DEG:11.1f} {travel:10.2f}")
    K = mech["K"]
    print(f"  Kt/J            = {K:8.1f} rad/s^2 pro A  (globaler Fit, RMS {mech['rms_deg']:.2f} deg)")
    print(f"  Lastmoment/J    = {mech['c0']:8.2f} rad/s^2  -> Haltestrom {mech['c0'] / K * 1000:.0f} mA")
    print(f"  Daempfung D/J   = {mech['D']:8.3f} 1/s")
    if not math.isnan(mech["ke"]):
        ke = mech["ke"]
        print(f"  Ke (Median)     = {ke:8.3f} V*s/rad  (aus {len(mech['ke_rows'])} Dateien: "
              + ", ".join(f"{r[1]:.2f}" for r in mech["ke_rows"]) + ")")
        print(f"  Mit Kt = Ke:  J = {ke / K:.3e} kg*m^2,  Kt = {ke:.3f} N*m/A")
    else:
        ke = 0.0
        print("  Ke nicht bestimmbar (zu wenig Bewegung), Gegen-EMK in der Simulation = 0")
    if mech["rms_deg"] > 0.3:
        print("  Achtung: Modell passt schlecht (Haftreibung / Federkraft?). "
              "Kt/J ist nur ein Richtwert, Verstaerkungen vorsichtig erhoehen.")

    # ---- Drehzahl / Lage
    spd = design_speed(K, args.fc_speed, args.ratio, args.pm, cur_d["fc"])
    print_header("Drehzahlregler (mdps -> mA, 100 Hz)")
    print(f"  Bandbreite        = {spd['fc']:.2f} Hz   (gewuenscht {args.fc_speed:.1f} Hz, "
          f"Nachstellfrequenz fc/{spd['ratio']:.0f})")
    print(f"  Kp                = {spd['kp_mA_per_mdps']:.5f} mA/mdps  = {spd['kp_A_per_rad_s']:.4f} A/(rad/s)"
          f"  -> kp_q16 = {spd['kp_q16']}")
    print(f"  Ki*Ts             = {spd['ki_mA_per_mdps_s'] * TS_O:.6f} mA/mdps -> ki_q16 = {spd['ki_q16']}")
    print(f"  Phasenreserve     = {spd['pm']:.0f} deg  (Totzeit {spd['td'] * 1000:.1f} ms)")
    print("  Vorher (Firmware): kp_q16=1147, ki_q16=600")
    if spd["ki_q16"] < 20 or spd["kp_q16"] < 100:
        print("  Achtung: Q16-Aufloesung grob (Rundung der Q16-Werte aendert Kp/Ki merklich). "
              "Besser PI_GAIN_FRAC fuer diesen Regler erhoehen oder Drehzahl in groeberer Einheit regeln.")

    pos = design_position(args.fc_pos, args.pm, spd["fc"])
    # Lageregler darf nicht schneller sein als Drehzahlkreis/4
    print_header("Lageregler (mdeg -> mdps, 100 Hz)")
    print(f"  Bandbreite        = {pos['fc']:.2f} Hz   (gewuenscht {args.fc_pos:.1f} Hz)")
    print(f"  Kp                = {pos['kp_1_per_s']:.3f} 1/s  -> kp_q16 = {pos['kp_q16']}")
    print(f"  Phasenreserve     = {pos['pm']:.0f} deg")
    print("  Vorher (Firmware): kp_q16=4192 (0,064), ki_q16=0")
    if pos["fc"] > spd["fc"] / 3:
        print("  Achtung: Lage-Bandbreite > Drehzahl-Bandbreite/3, Kaskade nicht mehr entkoppelt.")

    # ---- Firmware-Werte
    print_header("Firmware-Werte")
    print("current_controller.c:")
    print(f"    #define PI_KP {cur_d['kp_q16']}   /* Kp = {cur_d['kp_duty_per_A'] / 1000:.3f} Duty/mA */")
    print(f"    #define PI_KI {cur_d['ki_q16']}   /* Ki*Ts */")
    print("motion_controller.c:")
    print(f"    #define POSITION_PI_KP_Q16  {pos['kp_q16']}")
    print("    #define POSITION_PI_KI_Q16  0")
    print(f"    #define SPEED_PI_KP_Q16     {spd['kp_q16']}")
    print(f"    #define SPEED_PI_KI_Q16     {spd['ki_q16']}")
    print("Erst mit kleinen Werten/Sprunghoehen testen, Sicherheitsgrenzen der Firmware bleiben aktiv.")

    # ---- Simulation
    theta0 = float(np.median([s["ang"][0] / DEG for s in mech["series"]]))
    sim = sim_cascade(rl, mech, ke, volt["vbus"], volt["arr"], cur_d, spd, pos,
                      args.sim_time, args.step_deg, theta0, delay=delay)
    over, rise, settle, final = step_metrics(sim["t"], sim["theta"], theta0, theta0 + args.step_deg, 1.0)
    print_header(f"Simulation Lagesprung {theta0:.1f} -> {theta0 + args.step_deg:.1f} deg")
    print(f"  Ueberschwingen = {over:.1f} %   Anstiegszeit 10-90 % = {rise * 1000:.0f} ms   "
          f"im +-1-deg-Band (Totzone) nach {settle * 1000:.0f} ms   Endfehler {final:+.2f} deg")
    print(f"  max |I_soll| = {np.max(np.abs(sim['i_set'])):.0f} mA  (Grenze {CURRENT_LIMIT_MA:.0f} mA), "
          f"max Duty = {np.max(np.abs(sim['duty'])):.0f}")

    if not args.no_plot:
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            print("matplotlib nicht installiert, Plot uebersprungen")
            return 0
        fig, ax = plt.subplots(2, 3, figsize=(14, 7))

        t, i = volt["t"], volt["i"]
        sel = (t >= 0) & (t < 0.03)
        tt = t[sel]
        ax[0, 0].plot(tt * 1000, i[sel] * 1000, ".", markersize=3, label="Messung")
        x = np.clip(tt - rl["td"], 0, None)
        ax[0, 0].plot(tt * 1000, rl["V"] / rl["R"] * (1 - np.exp(-x / rl["tau"])) * 1000,
                      label=f"R={rl['R']:.2f} Ohm, L={rl['L'] * 1000:.1f} mH")
        ax[0, 0].set_title("VOLT: Strom")
        ax[0, 0].set_xlabel("t [ms]")
        ax[0, 0].set_ylabel("I [mA]")
        ax[0, 0].legend()

        if args.cur:
            sel = (cur["t"] >= 0) & (cur["t"] < 0.03)
            ax[0, 1].plot(cur["t"][sel] * 1000, cur["i"][sel] * 1000, ".", markersize=3, label="Messung")
            kp = float(cur["meta"]["current_kp_q16"]) / Q16 * 1000
            kis = float(cur["meta"]["current_ki_ts_q16"]) / Q16 * 1000
            nn = int(np.count_nonzero(cur["t"] >= 0))
            si, _ = sim_current_loop(rl["R"], rl["L"], cur["vbus"], cur["arr"], kp, kis,
                                     float(np.median(cur["cmd"][cur["t"] >= 0])) / 1000, nn, delay)
            ax[0, 1].plot(cur["t"][cur["t"] >= 0][:300] * 1000, si[:300] * 1000, label="Modell, Firmware-PI")
            sd, _ = sim_current_loop(rl["R"], rl["L"], cur["vbus"], cur["arr"],
                                     cur_d["kp_duty_per_A"], cur_d["ki_duty_per_As"] * TS_I,
                                     float(np.median(cur["cmd"][cur["t"] >= 0])) / 1000, nn, delay)
            ax[0, 1].plot(cur["t"][cur["t"] >= 0][:300] * 1000, sd[:300] * 1000, label="Modell, neuer PI")
            ax[0, 1].legend()
        ax[0, 1].set_title("CUR: Stromsprung")
        ax[0, 1].set_xlabel("t [ms]")
        ax[0, 1].set_ylabel("I [mA]")

        for s in mech["series"]:
            line, = ax[0, 2].plot(s["t"] * 1000, s["ang"] / DEG, ".", markersize=2)
            ax[0, 2].plot(s["t"] * 1000, mech["simulate"](mech["p"], s) / DEG, "-", color=line.get_color(),
                          label=f"{s['step']:.0f} mA")
        ax[0, 2].set_title("MECH: Winkel, Modell-Fit")
        ax[0, 2].set_xlabel("t [ms]")
        ax[0, 2].set_ylabel("Winkel [deg]")
        ax[0, 2].legend()

        ax[1, 0].plot(sim["t"], sim["theta"], label="Winkel")
        ax[1, 0].axhline(theta0 + args.step_deg, color="grey", linewidth=0.8)
        ax[1, 0].set_title("Simulation: Lage")
        ax[1, 0].set_xlabel("t [s]")
        ax[1, 0].set_ylabel("Winkel [deg]")
        ax[1, 1].plot(sim["t"], sim["w"], label="omega")
        ax[1, 1].plot(sim["t"], sim["w_set"], "--", label="omega_soll")
        ax[1, 1].set_title("Simulation: Drehzahl")
        ax[1, 1].set_xlabel("t [s]")
        ax[1, 1].set_ylabel("[deg/s]")
        ax[1, 1].legend()
        ax[1, 2].plot(sim["t"], sim["i"], label="I")
        ax[1, 2].plot(sim["t"], sim["i_set"], "--", label="I_soll")
        ax[1, 2].set_title("Simulation: Strom")
        ax[1, 2].set_xlabel("t [s]")
        ax[1, 2].set_ylabel("[mA]")
        ax[1, 2].legend()
        for a_ in ax.flat:
            a_.grid(True)
        fig.tight_layout()
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())

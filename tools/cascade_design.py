"""Auslegung von Positions- und Drehzahlregler aus einer SYSID-Messung.

Grundlage ist das mit sysid_fit.py bestimmte Streckenmodell (Strom -> Rohwinkel)
und die exakt nachgebildete Sensor- und Reglerkette der Firmware bei 100 Hz:

    Rohwinkel --[Winkel-IIR]--> theta_f --> Positions-P (Kp_pos)  -> v_soll
    Rohwinkel --[LS-Steigung SPAN+1, PT1]--> v                    -> Speed-PI -> i_cmd

Offener Kreis an der Stromsollwert-Stelle (wie in sysid_fit.py gemessen):

    L(z) = C_v(z) * (Kp_pos * H_theta(z) + H_v(z)) * P

Zuerst wird das Modell mit den Gains der Messung gegen das gemessene L
geprueft, dann werden fuer ein neues Winkelfilter Gains gesucht, die die
geforderte Phasen- und Amplitudenreserve einhalten.

    python cascade_design.py sysid_sp46000_a40_*.csv
    python cascade_design.py messung.csv --angle-fc 12 --pm 50 --gm 8
"""

import argparse
import math
import sys

import numpy as np

import sysid_fit
from step_response import load

FS = 100.0
TS = 1.0 / FS
Q14 = 16384.0
Q16 = 65536.0

# aktuelle Firmware (sensor_filter_config.h)
IIR_OLD_B = np.array([90, 183, 90]) / Q14
IIR_OLD_A = np.array([Q14, -29141, 13120]) / Q14
VEL_SPAN = 4
VEL_PT1_ALPHA = 7643 / Q14


def q16(x):
    return round(x * Q16) / Q16


def butter2_lowpass(fc, fs):
    """Butterworth 2. Ordnung, bilinear mit Vorverzerrung (wie scipy.signal.butter)."""
    k = math.tan(math.pi * fc / fs)
    q = math.sqrt(2.0)
    norm = 1.0 / (1.0 + q * k + k * k)
    b0 = k * k * norm
    b = [b0, 2 * b0, b0]
    a = [1.0, 2.0 * (k * k - 1.0) * norm, (1.0 - q * k + k * k) * norm]
    return b, a


def zinv(w):
    return np.exp(-1j * w * TS)


def h_iir(w, b, a):
    z1 = zinv(w)
    return (b[0] + b[1] * z1 + b[2] * z1 ** 2) / (a[0] + a[1] * z1 + a[2] * z1 ** 2)


def h_velocity(w, span=VEL_SPAN, alpha=VEL_PT1_ALPHA):
    """Rohwinkel [mdeg] -> Geschwindigkeit [mdps]: LS-Steigung + PT1."""
    t = -np.arange(span + 1) * TS            # t_k des Samples z^-k
    c = (t - t.mean()) / np.sum((t - t.mean()) ** 2)
    z1 = zinv(w)
    fir = sum(ck * z1 ** k for k, ck in enumerate(c))
    pt1 = alpha / (1.0 - (1.0 - alpha) * z1)
    return fir * pt1


def h_speed_pi(w, kp, ki):
    """u = kp*e + integ, integ += ki*e (Q16 bereits /65536)."""
    return kp + ki / (1.0 - zinv(w))


def loop_gain(w, plant, kp_pos, kv, kiv, iir_b, iir_a, kip=0.0):
    """Offener Kreis; Positionsregler PI (kip = Ki*Ts), Speed-Regler PI."""
    c_pos = h_speed_pi(w, kp_pos, kip)
    return h_speed_pi(w, kv, kiv) * (c_pos * h_iir(w, iir_b, iir_a) + h_velocity(w)) * plant


def margins(w, loop):
    """Robuste Reserven: alle Durchtritte/Phasenschnitte, jeweils das Minimum."""
    f = w / (2 * math.pi)
    mag = np.abs(loop)
    ang = np.degrees(np.angle(loop))           # (-180, 180]
    pm = None
    fc = None
    gm = None
    f180 = None
    for i in range(len(w) - 1):
        if (mag[i] - 1.0) * (mag[i + 1] - 1.0) <= 0:
            p = 180.0 - abs(ang[i])
            if pm is None or p < pm:
                pm, fc = p, f[i]
        # Phasenschnitt bei -180/+180: Vorzeichenwechsel von Im(L) bei Re(L) < 0
        if loop[i].imag * loop[i + 1].imag <= 0 and loop[i].real < 0:
            g = -20.0 * math.log10(max(mag[i], 1e-12))
            if gm is None or abs(g) < abs(gm):
                gm, f180 = g, f[i]
    ms = float(np.max(1.0 / np.abs(1.0 + loop)))
    return {"fc_hz": fc, "phase_margin_deg": pm, "gain_margin_db": gm, "f180_hz": f180, "ms": ms,
            "fc_max_hz": float(f[mag >= 1.0].max()) if np.any(mag >= 1.0) else None}


def simulate(fit, kp_pos, kv, kiv, iir_b, iir_a, step_mdeg=1000.0, duration=4.0, noise_mdeg=0.0, seed=0,
             kip=0.0, load_mA=0.0, ramp_mdps=None, kff=None):
    """Zeitsimulation: Firmware-Kette bei 100 Hz, Strecke kontinuierlich mit Totzeit."""
    rng = np.random.default_rng(seed)
    dt = 1e-4
    sub = int(round(TS / dt))
    delay = [0.0] * int(round(fit["T"] / dt))
    b, a1, a0 = fit["b"], fit["a1"], fit["a0"]
    th = v = 0.0
    xf = [0.0, 0.0]
    yf = [0.0, 0.0]
    hist = [0.0] * (VEL_SPAN + 1)
    t_k = -np.arange(VEL_SPAN + 1) * TS
    c = (t_k - t_k.mean()) / np.sum((t_k - t_k.mean()) ** 2)
    vel = 0.0
    integ = 0.0
    integ_p = 0.0
    if kff is None:
        kff = q16(fit["a1"] / fit["b"])          # Strom je Rampengeschwindigkeit, mA/mdps
    out_th, out_i = [], []
    i_cmd = 0.0
    for n in range(int(duration * FS)):
        raw = th + (rng.normal(0.0, noise_mdeg) if noise_mdeg else 0.0)
        thf = iir_b[0] * raw + iir_b[1] * xf[0] + iir_b[2] * xf[1] - iir_a[1] * yf[0] - iir_a[2] * yf[1]
        xf = [raw, xf[0]]
        yf = [thf, yf[0]]
        hist = [raw] + hist[:-1]
        v_raw = float(np.dot(c, hist))
        vel += VEL_PT1_ALPHA * (v_raw - vel)
        ref = step_mdeg if ramp_mdps is None else min(step_mdeg, ramp_mdps * n * TS)
        # Geschwindigkeitsvorsteuerung der Sollwertrampe (motion_controller.c)
        v_ff = ramp_mdps if (ramp_mdps is not None and ref < step_mdeg) else 0.0
        integ_p += kip * (ref - thf)
        v_sp = kp_pos * (ref - thf) + integ_p + v_ff
        e = v_sp - vel
        integ += kiv * e
        i_cmd = max(-500.0, min(500.0, kv * e + integ + kff * v_ff))
        for _ in range(sub):
            delay.append(i_cmd)
            i = delay.pop(0)
            acc = b * (i - load_mA) - a1 * v - a0 * th
            v += acc * dt
            th += v * dt
        out_th.append(th)
        out_i.append(i_cmd)
        if abs(th) > 1e6:
            break
    return np.array(out_th), np.array(out_i)


def step_metrics(th, step):
    t = np.arange(len(th)) * TS
    if len(th) < 10 or not np.all(np.isfinite(th)) or np.max(np.abs(th)) > 20 * step:
        return None
    tail = th[int(0.75 * len(th)):]
    if np.max(np.abs(tail - step)) > 0.05 * step:
        return None
    over = max(0.0, (np.max(th) - step) / step * 100.0)
    rise = t[np.argmax(th >= 0.9 * step)] if np.any(th >= 0.9 * step) else float("nan")
    outside = np.nonzero(np.abs(th - step) > 0.05 * step)[0]
    settle = t[outside[-1]] + TS if len(outside) else 0.0
    return {"overshoot_pct": over, "rise_s": rise, "settle_s": settle}


def quantize_iir(b, a):
    bq = np.round(np.asarray(b) * Q14).astype(int)
    aq = np.round(np.asarray(a) * Q14).astype(int)
    # DC-Verstaerkung exakt 1: Rundungsfehler auf b1 schieben
    bq[1] += int(aq.sum() - bq.sum())
    return bq, aq


def noise_gain(kp_pos, kv, iir_b, iir_a, w):
    """RMS-Verstaerkung weisses Winkelrauschen -> Stromsollwert (mA/mdeg)."""
    h = h_speed_pi(w, kv, 0.0) * (kp_pos * h_iir(w, iir_b, iir_a) + h_velocity(w))
    return float(np.sqrt(np.mean(np.abs(h) ** 2)))


def closed_loop_bandwidth(w, plant, kp_pos, kv, kiv, iir_b, iir_a, kip=0.0):
    """-3-dB-Bandbreite theta/theta_soll."""
    lo = loop_gain(w, plant, kp_pos, kv, kiv, iir_b, iir_a, kip)
    t = plant * h_speed_pi(w, kv, kiv) * h_speed_pi(w, kp_pos, kip) / (1.0 + lo)
    below = np.nonzero(np.abs(t) < 1.0 / math.sqrt(2.0))[0]
    return w[below[0]] / (2 * math.pi) if len(below) else w[-1] / (2 * math.pi)


def design(fit, iir_b, iir_a, w_grid, ms_max, f_trust, noise_mdeg, noise_ma_max, overshoot_max):
    """Rastersuche nach der hoechsten Positionsbandbreite unter den Nebenbedingungen:
       Ms <= ms_max, |L| < 1 oberhalb f_trust (Modell dort unsicher),
       Stromrauschen <= noise_ma_max, Sprungantwort stabil mit Ueberschwingen <= overshoot_max
       und Ausregeln einer Laststoerung (Integrator im Positionsregler).
    Alle Gains werden vor der Bewertung auf Q16 gerundet."""
    plant = sysid_fit.plant_model(fit, w_grid)
    cands = []
    for kv_raw in np.geomspace(3e-4, 2e-2, 40):            # mA/mdps, Speed nur P
        kv = q16(kv_raw)
        for kp_raw in np.geomspace(1.0, 60.0, 50):         # 1/s
            kp_pos = q16(kp_raw)
            for ti in (0.5, 1.0, 2.0):                      # Nachstellzeit Positions-PI in s
                kip = q16(kp_pos * TS / ti)
                lo = loop_gain(w_grid, plant, kp_pos, kv, 0.0, iir_b, iir_a, kip)
                m = margins(w_grid, lo)
                if m["ms"] > ms_max or m["fc_max_hz"] is None or m["fc_max_hz"] > f_trust:
                    continue
                noise = noise_gain(kp_pos, kv, iir_b, iir_a, w_grid) * noise_mdeg
                if noise > noise_ma_max:
                    continue
                bw = closed_loop_bandwidth(w_grid, plant, kp_pos, kv, 0.0, iir_b, iir_a, kip)
                cands.append((bw, kv, kp_pos, kip, m, noise))
    cands.sort(key=lambda c: -c[0])
    for bw, kv, kp_pos, kip, m, noise in cands[:60]:
        th, cur = simulate(fit, kp_pos, kv, 0.0, iir_b, iir_a, kip=kip, duration=6.0)
        sm = step_metrics(th, 1000.0)
        if sm is None or sm["overshoot_pct"] > 20.0:     # harter Sprung (ohne Rampe)
            continue
        # Sollwertrampe wie in der Firmware (MOTION_POSITION_RAMP_RATE_MDPS = 2000):
        # 5 deg Fahrt, Ueberschwingen am Rampenende begrenzen
        thr, _ = simulate(fit, kp_pos, kv, 0.0, iir_b, iir_a, kip=kip, step_mdeg=5000.0,
                          duration=8.0, ramp_mdps=2000.0)
        ramp_over = float(np.max(thr) - 5000.0)
        ramp_lag = float(np.max(2000.0 * np.arange(250) * TS - thr[:250]))
        if not np.all(np.isfinite(thr)) or ramp_over > overshoot_max / 100.0 * 5000.0:
            continue
        sm["ramp_overshoot_mdeg"] = ramp_over
        sm["ramp_lag_mdeg"] = ramp_lag
        # Laststoerung 20 mA (falsche Vorsteuerung) muss ausgeregelt werden
        thl, _ = simulate(fit, kp_pos, kv, 0.0, iir_b, iir_a, kip=kip, step_mdeg=0.0,
                          duration=8.0, load_mA=20.0)
        if not np.all(np.isfinite(thl)) or abs(thl[-1]) > 50.0:
            continue
        return {"bw": bw, "kv": kv, "kp_pos": kp_pos, "kip": kip, "m": m, "noise_mA": noise,
                "step": sm, "i_peak": float(np.max(np.abs(cur))),
                "load_peak_mdeg": float(np.max(np.abs(thl))), "load_end_mdeg": float(thl[-1])}
    return None


def estimate_angle_noise(csv):
    """RMS-Rauschen des Rohwinkels aus den nicht angeregten FFT-Bins."""
    meta, header, rows = load(csv)
    sig, n, p = sysid_fit.periods_matrix(meta, header, rows)
    raw = sig["angle_raw_mdeg"]
    spec = np.fft.rfft(raw - raw.mean(axis=1, keepdims=True), axis=1)
    r = np.abs(np.fft.rfft(sig["r_mA"], axis=1)).mean(axis=0)
    free = np.nonzero(r < 0.01 * r.max())[0]
    free = free[free > 5]
    # Abweichung jeder Periode vom Periodenmittel = nicht reproduzierbarer Anteil
    resid = spec[:, free] - spec[:, free].mean(axis=0)
    power = np.mean(np.abs(resid) ** 2) * p / max(p - 1, 1)
    return math.sqrt(power * 2.0 / n ** 2 * (n // 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--f-max", type=float, default=7.0, help="Fit-Bereich fuer das Streckenmodell")
    ap.add_argument("--angle-fc", type=float, default=12.0, help="neues Winkelfilter (Butterworth) in Hz")
    ap.add_argument("--ms", type=float, default=1.6,
                    help="max. Empfindlichkeitsspitze |1/(1+L)| (1.6 ~ PM >= 37 deg, GM >= 4 dB)")
    ap.add_argument("--f-trust", type=float, default=5.0,
                    help="|L| muss oberhalb dieser Frequenz < 1 sein (Modell nur bis ~7 Hz gemessen)")
    ap.add_argument("--noise-mdeg", type=float, help="Rohwinkel-Rauschen (Standard: aus der Messung)")
    ap.add_argument("--noise-ma", type=float, default=8.0, help="max. Stromrauschen in mA rms")
    ap.add_argument("--overshoot", type=float, default=5.0,
                    help="max. Ueberschwingen am Ende einer 5-deg-Rampe (2 deg/s) in %% der Fahrstrecke")
    args = ap.parse_args()

    res, fr, fit, _ = sysid_fit.analyze(args.csv, args.f_max)
    meta, _, _ = load(args.csv)
    kp_pos0 = int(meta["position_kp_q16"]) / Q16
    kv0 = int(meta["speed_kp_q16"]) / Q16
    kiv0 = int(meta["speed_ki_q16"]) / Q16

    print(f"Modell (bis {args.f_max} Hz): b={fit['b']:.0f} a1={fit['a1']:.2f} a0={fit['a0']:.2f} "
          f"T={fit['T']*1000:.1f} ms")

    # 1) Modellpruefung gegen das gemessene L
    w_m = fr["w"]
    sel = fr["f"] <= 8.0
    l_model = loop_gain(w_m, sysid_fit.plant_model(fit, w_m), kp_pos0, kv0, kiv0, IIR_OLD_B, IIR_OLD_A)
    m_meas = margins(w_m, fr["loop"])
    m_mod = margins(w_m, l_model)
    err = np.abs(np.log(l_model[sel] / fr["loop"][sel]))
    print("\nModellpruefung mit den Gains der Messung:")
    for label, m in (("gemessen", m_meas), ("Modell  ", m_mod)):
        print(f"  {label}: fc={m['fc_hz']:.2f} Hz PM={m['phase_margin_deg']:.0f} deg "
              f"GM={m['gain_margin_db']:.1f} dB Ms={m['ms']:.2f}")
    print(f"  rms log-Fehler L bis 8 Hz: {np.sqrt(np.mean(err**2)):.2f}")

    noise = args.noise_mdeg if args.noise_mdeg else estimate_angle_noise(args.csv)
    print(f"\nRohwinkel-Rauschen (geschaetzt): {noise:.1f} mdeg rms")

    # 2) Auslegung fuer altes und neues Winkelfilter
    b_new, a_new = butter2_lowpass(args.angle_fc, FS)
    bq, aq = quantize_iir(b_new, a_new)
    w_grid = 2 * math.pi * np.geomspace(0.05, 49.0, 500)
    filters = {"alt (MATLAB-IIR)": (IIR_OLD_B, IIR_OLD_A),
               f"neu (Butterworth {args.angle_fc:g} Hz)": (bq / Q14, aq / Q14)}

    plant = sysid_fit.plant_model(fit, w_grid)
    m0 = margins(w_grid, loop_gain(w_grid, plant, kp_pos0, kv0, kiv0, IIR_OLD_B, IIR_OLD_A))
    th0, _ = simulate(fit, kp_pos0, kv0, kiv0, IIR_OLD_B, IIR_OLD_A, duration=8.0)
    print(f"\nAktuelle Gains: Bandbreite {closed_loop_bandwidth(w_grid, plant, kp_pos0, kv0, kiv0, IIR_OLD_B, IIR_OLD_A):.2f} Hz, "
          f"Ms={m0['ms']:.2f}, Sprung 1 deg: {step_metrics(th0, 1000.0)}")

    for name, (b, a) in filters.items():
        print(f"\nWinkelfilter {name}: Phase bei 2 Hz "
              f"{math.degrees(np.angle(h_iir(np.array([4 * math.pi]), b, a))[0]):.1f} deg")
        r = design(fit, b, a, w_grid, args.ms, args.f_trust, noise, args.noise_ma, args.overshoot)
        if r is None:
            print("  keine Loesung mit den Nebenbedingungen")
            continue
        m = r["m"]
        print(f"  Positions-Bandbreite {r['bw']:.2f} Hz, Ms={m['ms']:.2f}, PM={m['phase_margin_deg']:.0f} deg "
              f"(bei {m['fc_hz']:.2f} Hz), GM={m['gain_margin_db']} dB, |L|>=1 bis {m['fc_max_hz']:.2f} Hz")
        print(f"  Sprung 1 deg: Ueberschwingen {r['step']['overshoot_pct']:.1f} %, "
              f"Anstieg {r['step']['rise_s']*1000:.0f} ms, Ausregeln (5 %) {r['step']['settle_s']*1000:.0f} ms, "
              f"Stromspitze {r['i_peak']:.0f} mA, Stromrauschen {r['noise_mA']:.1f} mA rms")
        print(f"  Rampe 2 deg/s: Schleppfehler {r['step']['ramp_lag_mdeg']:.0f} mdeg, "
              f"Ueberschwingen am Ende {r['step']['ramp_overshoot_mdeg']:.0f} mdeg")
        print(f"  Laststoerung 20 mA: max. Abweichung {r['load_peak_mdeg']:.0f} mdeg, nach 8 s {r['load_end_mdeg']:.1f} mdeg")
        print(f"  POSITION_PI_KP_Q16 {round(r['kp_pos'] * Q16):8d}   (Kp = {r['kp_pos']:.3f} 1/s)")
        print(f"  POSITION_PI_KI_Q16 {round(r['kip'] * Q16):8d}   (Ki*Ts = {r['kip']:.5f})")
        print(f"  SPEED_PI_KP_Q16    {round(r['kv'] * Q16):8d}   (Kp = {r['kv']:.5f} mA/mdps)")
        print(f"  SPEED_PI_KI_Q16    {0:8d}   (Integrator sitzt im Positionsregler)")
        print(f"  SPEED_FF_Q16       {round(fit['a1'] / fit['b'] * Q16):8d}   (Strom je Rampengeschwindigkeit = d/Kt, mA/mdps)")
        if "neu" in name:
            print(f"  IIR Q14: B0={bq[0]} B1={bq[1]} B2={bq[2]} A1={aq[1]} A2={aq[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

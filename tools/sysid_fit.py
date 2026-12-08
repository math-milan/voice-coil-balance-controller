"""SYSID-Messung (Multisinus im geschlossenen Kreis) mitschneiden und auswerten.

Firmware: step_response_application mit STEP_AUTO_SYSID = 1 oder Kommando
"SYSID <setpoint_mdeg> <amp_mA>" (siehe sysid.h). Der Block steht zwischen
"#SYSID_BEGIN" und "#SYSID_END".

Auswertung je Datei (alle Groessen relativ zur bekannten Anregung r, damit
die Rueckfuehrung das Ergebnis nicht verfaelscht):

    Strecke     P(jw) = Theta_roh / I_cmd     [mdeg/mA]
    Regelkreis  L(jw) = -U / I_cmd            (U = i_cmd - r = Reglerausgang)
                -> gemessene Durchtrittsfrequenz, Phasen- und Amplitudenreserve
    Sensorik    Winkelfilter  Theta_filt / Theta_roh       (nur aeltere Dateien, 100 Hz)
                Geschw.-Kette V / (jw * Theta_roh)
    Stromkreis  I_meas / I_cmd

Ab der 1-kHz-Firmware (docs/arbeitspaket-bandbreite-5x-code.md C7) enthaelt
die Datei nur noch r_mA, i_cmd_mA, i_meas_mA und angle_raw_mdeg; die
Sensorik-Auswertung entfaellt dann.

Modell (kontinuierlich, mit Totzeit) fuer den Motion-Controller:

    P(s) = b / (s^2 + a1*s + a0) * R_1(s) * ... * R_n(s) * exp(-s*T)

    R_i(s) = (s^2/wz^2 + 2 zz s/wz + 1) / (s^2/wp^2 + 2 zp s/wp + 1)
             Resonanz (Polpaar fp, zp) mit Antiresonanz (Nullstellenpaar fz, zz),
             --resonances 0..2. Kollokiert: Antiresonanz unter der Resonanz
             (fz < fp, Phase steigt erst und faellt dann zurueck); nicht
             kollokiert: fz > fp oder keine Nullstellen (Phase faellt um 180 deg).

    b  = Kt/J           (Winkelbeschleunigung je Strom)
    a1 = d/J            (Daempfung)
    a0 = k/J            (Steifigkeit am Arbeitspunkt; < 0: instabile Strecke,
                         typisch fuer eine Wippe oberhalb des Kipppunkts)
    T  = Totzeit        (Blockmittel, Abtastung, Stromregler)

Beispiele:
    python sysid_fit.py --port COM9 --count 3
    python sysid_fit.py sysid_*.csv
    python sysid_fit.py sysid_*.csv --f-max 25 --no-plot
    python sysid_fit.py sysid_*.csv --resonances 2
"""

import argparse
import glob
import json
import math
import sys
import time

import numpy as np

from step_response import StepBlockParser, capture, load, save, BAUD_RATE, DEFAULT_TIMEOUT_S

COLUMNS = ("r_mA", "i_cmd_mA", "i_meas_mA", "angle_raw_mdeg")
OPTIONAL_COLUMNS = ("angle_mdeg", "velocity_mdps")      # nur Firmware vor 1 kHz


# ---------------------------------------------------------------------------
# Frequenzgaenge
# ---------------------------------------------------------------------------

def periods_matrix(meta, header, rows):
    """Liefert dict Signal -> Array (Perioden x N)."""
    n = int(meta["period"])
    col = {name: i for i, name in enumerate(header)}
    data = np.array(rows, dtype=float)
    p = len(data) // n
    if p < 1:
        raise ValueError("weniger als eine volle Periode aufgezeichnet")
    data = data[:p * n]
    missing = [name for name in COLUMNS if name not in col]
    if missing:
        raise ValueError(f"Spalten fehlen: {', '.join(missing)}")
    names = COLUMNS + tuple(name for name in OPTIONAL_COLUMNS if name in col)
    return {name: data[:, col[name]].reshape(p, n) for name in names}, n, p


def frequency_responses(meta, header, rows):
    sig, n, p = periods_matrix(meta, header, rows)
    fs = float(meta["fs_hz"])
    warnings = []
    raw = sig["angle_raw_mdeg"]
    has_filt = "angle_mdeg" in sig
    has_vel = "velocity_mdps" in sig
    raw_ok = np.std(raw) > 0 and not np.any(np.abs(raw) >= 32767)
    if not raw_ok:
        if not has_filt:
            raise ValueError("angle_raw_mdeg uebersteuert oder konstant")
        # Aeltere Firmware: Rohwinkel ohne Uebersetzung Geber -> Wippe (uebersteuert).
        warnings.append("angle_raw_mdeg unbrauchbar (uebersteuert/konstant): Strecke aus dem "
                        "gefilterten Winkel, Totzeit enthaelt dann den Winkelfilter")
        sig["angle_raw_mdeg"] = sig["angle_mdeg"]
    for name in ("angle_raw_mdeg", "i_cmd_mA", "r_mA"):
        if np.any(np.abs(sig[name]) >= 32767):
            warnings.append(f"{name} erreicht die int16-Grenze")
    spec = {k: np.fft.rfft(v - v.mean(axis=1, keepdims=True), axis=1) for k, v in sig.items()}
    r_mean = np.abs(spec["r_mA"]).mean(axis=0)
    bins = np.nonzero(r_mean > 0.1 * r_mean.max())[0]
    bins = bins[bins > 0]
    f = bins * fs / n
    w = 2.0 * math.pi * f

    def ratio(num, den):
        # Mittelwert der Spektren ueber die Perioden (koharente Mittelung),
        # Streuung aus den Einzelperioden.
        a = spec[num][:, bins]
        b = spec[den][:, bins]
        mean = a.mean(axis=0) / b.mean(axis=0)
        if p > 1:
            single = a / b
            spread = np.std(np.abs(single), axis=0) / np.sqrt(p) / np.abs(mean)
        else:
            spread = np.full(len(bins), np.nan)
        return mean, spread

    u = {"u": spec["i_cmd_mA"] - spec["r_mA"]}
    spec.update(u)

    plant, plant_spread = ratio("angle_raw_mdeg", "i_cmd_mA")
    plant_filt = ratio("angle_mdeg", "i_cmd_mA")[0] if has_filt else None
    loop, _ = ratio("u", "i_cmd_mA")
    loop = -loop
    angle_filter = ratio("angle_mdeg", "angle_raw_mdeg")[0] if has_filt else None
    vel_chain = (ratio("velocity_mdps", "angle_raw_mdeg")[0] / (1j * w)) if has_vel else None
    current_loop, _ = ratio("i_meas_mA", "i_cmd_mA")

    return {
        "f": f, "w": w, "fs": fs, "n": n, "periods": p,
        "plant": plant, "plant_spread": plant_spread, "plant_filt": plant_filt,
        "loop": loop, "angle_filter": angle_filter, "vel_chain": vel_chain,
        "current_loop": current_loop, "warnings": warnings, "raw_ok": raw_ok,
    }


# ---------------------------------------------------------------------------
# Modellanpassung
# ---------------------------------------------------------------------------

def fit_plant(w, g, weight=None, t_max=0.06):
    """P(s) = b/(s^2 + a1 s + a0) e^(-sT); Gitter ueber T, darin linear (Levy).

    Fuer festes T:  (s^2 + a1 s + a0) * Pc = b  mit Pc = g * e^(sT)
    -> a1*s*Pc + a0*Pc - b = -s^2*Pc, linear in (a1, a0, b). Gewichtet mit
    1/|s^2 Pc|, damit der relative Fehler zaehlt.
    """
    s = 1j * w
    if weight is None:
        weight = np.ones_like(w)
    best = None
    for t in np.arange(0.0, t_max + 1e-9, 0.0005):
        pc = g * np.exp(s * t)
        scale = weight / np.abs(s * s * pc)
        a = np.column_stack([s * pc, pc, -np.ones_like(pc)]) * scale[:, None]
        y = -s * s * pc * scale
        a_ri = np.vstack([a.real, a.imag])
        y_ri = np.concatenate([y.real, y.imag])
        x, *_ = np.linalg.lstsq(a_ri, y_ri, rcond=None)
        a1, a0, b = x
        model = b / (s * s + a1 * s + a0) * np.exp(-s * t)
        err = np.sum(weight * np.abs(np.log(model / g)) ** 2)
        if best is None or err < best[0]:
            best = (err, a1, a0, b, t)
    err, a1, a0, b, t = best
    return {"b": b, "a1": a1, "a0": a0, "T": t, "rms_log_err": math.sqrt(err / np.sum(weight))}


def resonance(w, fp, zp, fz, zz):
    """R(s) = (s^2/wz^2 + 2 zz s/wz + 1) / (s^2/wp^2 + 2 zp s/wp + 1); fz = 0: ohne Nullstellen."""
    s = 1j * w
    wp = 2.0 * math.pi * fp
    r = 1.0 / (s * s / wp ** 2 + 2.0 * zp * s / wp + 1.0)
    if fz > 0:
        wz = 2.0 * math.pi * fz
        r = r * (s * s / wz ** 2 + 2.0 * zz * s / wz + 1.0)
    return r


def plant_model(fit, w):
    s = 1j * w
    g = fit["b"] / (s * s + fit["a1"] * s + fit["a0"]) * np.exp(-s * fit["T"])
    for fp, zp, fz, zz in fit.get("res", ()):
        g = g * resonance(w, fp, zp, fz, zz)
    return g


def _resonance_guess(w, ratio_resid, taken):
    """Start fuer eine Resonanz aus dem Restfehler |g / Modell|: Spitze = Polpaar,
    tiefste Stelle daneben = Nullstellenpaar (Antiresonanz)."""
    f = w / (2.0 * math.pi)
    mag = np.log(np.abs(ratio_resid))
    order = np.argsort(-mag)
    for i in order:
        if all(abs(f[i] - t) > 0.15 * t for t in taken):
            fp = f[i]
            break
    else:
        fp = f[order[0]]
    near = np.abs(np.log(f / fp)) < math.log(1.6)
    near &= np.abs(f - fp) > 1e-9
    fz = f[near][np.argmin(mag[near])] if np.any(near) else fp * 0.9
    return [fp, 0.05, fz, 0.05]


def fit_resonances(w, g, weight, base, count):
    """Nichtlineare Anpassung von b, a1, a0, T und count Resonanzen (scipy).

    Start: Grundmodell (fit_plant), Resonanzen aus dem Restfehler. Fehlermass
    wie fit_plant: log(Modell/g) (Betrag und Phase), gewichtet."""
    from scipy.optimize import least_squares

    res0 = []
    taken = []
    model = plant_model(base, w)
    for _ in range(count):
        guess = _resonance_guess(w, g / model, taken)
        taken.append(guess[0])
        res0.append(guess)
        model = model * resonance(w, *guess)

    sw = np.sqrt(weight)
    f_lo = float(w[0] / (2.0 * math.pi))
    f_hi = float(w[-1] / (2.0 * math.pi))

    def unpack(x):
        res = [tuple(x[4 + 4 * k:8 + 4 * k]) for k in range(count)]
        return {"b": x[0], "a1": x[1], "a0": x[2], "T": x[3], "res": res}

    def resid(x):
        e = np.log(plant_model(unpack(x), w) / g)
        return np.concatenate([e.real * sw, np.angle(np.exp(1j * e.imag)) * sw])

    x0 = [base["b"], base["a1"], base["a0"], base["T"]] + [v for r in res0 for v in r]
    lo = [0.0, -np.inf, -np.inf, 0.0] + [f_lo, 0.005, 0.0, 0.0] * count
    hi = [np.inf, np.inf, np.inf, 0.06] + [f_hi, 0.7, f_hi * 1.5, 0.7] * count
    x0 = np.clip(x0, np.array(lo) + 1e-9, np.array(hi) - 1e-9)
    sol = least_squares(resid, x0, bounds=(lo, hi), x_scale="jac")
    fit = unpack(sol.x)
    e = np.log(plant_model(fit, w) / g)
    fit["rms_log_err"] = math.sqrt(float(np.sum(weight * np.abs(e) ** 2) / np.sum(weight)))
    fit["res"] = sorted(fit["res"], key=lambda r: r[0])
    return fit


def margins(f, loop):
    """Durchtritt, Phasenreserve, Amplitudenreserve aus dem gemessenen L."""
    mag = np.abs(loop)
    phase = np.unwrap(np.angle(loop))
    result = {"fc_hz": None, "phase_margin_deg": None, "f180_hz": None, "gain_margin_db": None}
    for i in range(len(f) - 1):
        if (mag[i] - 1.0) * (mag[i + 1] - 1.0) <= 0 and result["fc_hz"] is None:
            x = (math.log(mag[i])) / (math.log(mag[i]) - math.log(mag[i + 1]))
            fc = f[i] * (f[i + 1] / f[i]) ** x
            ph = phase[i] + x * (phase[i + 1] - phase[i])
            result["fc_hz"] = fc
            result["phase_margin_deg"] = math.degrees(ph) + 180.0
        ph_i = math.degrees(phase[i]) + 180.0
        ph_j = math.degrees(phase[i + 1]) + 180.0
        if ph_i * ph_j <= 0 and result["f180_hz"] is None and i > 0:
            x = ph_i / (ph_i - ph_j)
            m = mag[i] * (mag[i + 1] / mag[i]) ** x
            result["f180_hz"] = f[i] * (f[i + 1] / f[i]) ** x
            result["gain_margin_db"] = -20.0 * math.log10(m)
    # Phase ist nur bis auf 360 deg bestimmt: Reserve auf (-180, 180] legen
    if result["phase_margin_deg"] is not None:
        result["phase_margin_deg"] = (result["phase_margin_deg"] + 180.0) % 360.0 - 180.0
    return result


def equivalent_delay_ms(w, h):
    """Mittlere Gruppenlaufzeit -angle(h)/w im unteren Frequenzband (Filterverzug)."""
    phase = np.unwrap(np.angle(h))
    sel = w <= w[0] * 20
    return float(np.mean(-phase[sel] / w[sel]) * 1000.0)


# ---------------------------------------------------------------------------
# Auswertung / Ausgabe
# ---------------------------------------------------------------------------

def analyze(path, f_max, resonances=0):
    """Liefert (Ergebnis, Frequenzgaenge, Fit, Fit mit Winkelfilter oder None).
    fit["res"]: Liste (fp, zp, fz, zz) in Hz (tools/observer_design.py)."""
    meta, header, rows = load(path)
    fr = frequency_responses(meta, header, rows)
    sel = fr["f"] <= f_max
    w = fr["w"][sel]
    g = fr["plant"][sel]
    spread = fr["plant_spread"][sel]
    weight = 1.0 / np.maximum(np.nan_to_num(spread, nan=0.05), 0.02) ** 2
    fit = fit_plant(w, g, weight)
    fit["res"] = []
    if resonances > 0:
        fit = fit_resonances(w, g, weight, fit, resonances)
    fit_filt = fit_plant(w, fr["plant_filt"][sel], weight) if fr["plant_filt"] is not None else None

    # Einheiten: P in mdeg/mA = deg/A
    b, a1, a0 = fit["b"], fit["a1"], fit["a0"]
    res = {
        "file": path,
        "status": meta.get("status"),
        "warnings": fr["warnings"],
        "setpoint_deg": int(meta.get("setpoint_mdeg", 0)) / 1000.0,
        "amplitude_mA": int(meta.get("amplitude_mA", 0)),
        "periods": fr["periods"],
        "Kt_over_J_deg_s2_per_A": b,
        "Kt_over_J_rad_s2_per_A": b * math.pi / 180.0,
        "d_over_J_1_s": a1,
        "k_over_J_1_s2": a0,
        "stable_plant": a0 > 0,
        "natural_freq_hz": math.sqrt(abs(a0)) / (2 * math.pi),
        "dead_time_ms": fit["T"] * 1000.0,
        "fit_rms_log_err": fit["rms_log_err"],
        "fs_hz": fr["fs"],
        "resonances": [{"fp_hz": fp, "zeta_p": zp, "fz_hz": fz, "zeta_z": zz,
                        "collocated": bool(fz > 0 and fz < fp)}
                       for fp, zp, fz, zz in fit["res"]],
        "dead_time_with_filter_ms": fit_filt["T"] * 1000.0 if fit_filt else None,
        "angle_filter_delay_ms": (equivalent_delay_ms(fr["w"], fr["angle_filter"])
                                  if fr["angle_filter"] is not None else None),
        "velocity_chain_delay_ms": (equivalent_delay_ms(fr["w"], fr["vel_chain"])
                                    if fr["vel_chain"] is not None else None),
        "current_loop_gain_at_fmax": float(np.abs(fr["current_loop"][sel][-1])),
        "loop": margins(fr["f"], fr["loop"]),
        # ab 1 kHz: kp_i_q16/kd_q16 (Kp_i, Kd); aeltere Dateien: Kaskade Kp/Kv
        "gains": {k: meta.get(k) for k in ("kp_i_q16", "kd_q16", "obs_fs_hz", "position_kp_q16",
                                           "speed_kp_q16", "feedforward_mA") if k in meta},
    }
    return res, fr, fit, fit_filt


def report(res):
    print(f"\n=== {res['file']} ({res['status']}) ===")
    for text in res["warnings"]:
        print(f"WARNUNG: {text}")
    print(f"Arbeitspunkt {res['setpoint_deg']:.2f} deg, Anregung {res['amplitude_mA']} mA, "
          f"{res['periods']} Perioden")
    print("Strecke P(s) = b/(s^2 + a1 s + a0) e^(-sT), Strom -> Winkel (roh):")
    print(f"  b  = Kt/J = {res['Kt_over_J_deg_s2_per_A']:.1f} deg/s^2/A "
          f"({res['Kt_over_J_rad_s2_per_A']:.2f} rad/s^2/A)")
    print(f"  a1 = d/J  = {res['d_over_J_1_s']:.2f} 1/s")
    kind = "stabil (Rueckstellmoment)" if res["stable_plant"] else "INSTABIL (Kippmoment)"
    print(f"  a0 = k/J  = {res['k_over_J_1_s2']:.1f} 1/s^2 -> {kind}, "
          f"|w0| = {res['natural_freq_hz']:.2f} Hz")
    if res["dead_time_with_filter_ms"] is not None:
        print(f"  T         = {res['dead_time_ms']:.1f} ms  (mit Winkelfilter: "
              f"{res['dead_time_with_filter_ms']:.1f} ms)")
    else:
        print(f"  T         = {res['dead_time_ms']:.2f} ms  (fs {res['fs_hz']:.0f} Hz)")
    for i, r in enumerate(res["resonances"], start=1):
        kind = "kollokiert (Antiresonanz darunter)" if r["collocated"] else "NICHT kollokiert"
        zeros = (f"Nullstellen {r['fz_hz']:.2f} Hz, zeta {r['zeta_z']:.3f}"
                 if r["fz_hz"] > 0 else "ohne Nullstellen")
        print(f"  R{i}: Pole {r['fp_hz']:.2f} Hz, zeta {r['zeta_p']:.3f}; {zeros} -> {kind}")
    print(f"  Fit-Fehler (rms log) = {res['fit_rms_log_err']:.3f}")
    if res["angle_filter_delay_ms"] is not None:
        print(f"Sensorik: Winkelfilter ~{res['angle_filter_delay_ms']:.1f} ms, "
              f"Geschwindigkeitskette ~{res['velocity_chain_delay_ms']:.1f} ms Verzug")
    res_args = " ".join(f"--res {r['fp_hz']:.2f} {r['zeta_p']:.3f} {r['fz_hz']:.2f} {r['zeta_z']:.3f}"
                        for r in res["resonances"])
    print(f"observer_design.py: --b {res['Kt_over_J_deg_s2_per_A']:.0f} --a1 {res['d_over_J_1_s']:.2f} "
          f"--a0 {res['k_over_J_1_s2']:.2f} {res_args}".rstrip())
    print(f"Stromkreis |I/I_cmd| bei f_max: {res['current_loop_gain_at_fmax']:.2f}")
    lp = res["loop"]
    if lp["fc_hz"] is not None:
        print(f"Gemessener Regelkreis: fc = {lp['fc_hz']:.2f} Hz, "
              f"Phasenreserve = {lp['phase_margin_deg']:.0f} deg", end="")
        if lp["gain_margin_db"] is not None:
            print(f", Amplitudenreserve = {lp['gain_margin_db']:.1f} dB bei {lp['f180_hz']:.1f} Hz")
        else:
            print()
    else:
        print("Gemessener Regelkreis: kein Durchtritt im angeregten Band")


def plot(results):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 3, figsize=(15, 8), sharex="col")
    for res, fr, fit, _ in results:
        label = f"{res['setpoint_deg']:.1f} deg"
        f = fr["f"]
        wf = np.geomspace(f[0], f[-1], 300) * 2 * math.pi
        line = axes[0, 0].loglog(f, np.abs(fr["plant"]), "o", ms=4, label=f"{label} gemessen")[0]
        axes[0, 0].loglog(wf / (2 * math.pi), np.abs(plant_model(fit, wf)), "-",
                          color=line.get_color(), label=f"{label} Modell")
        axes[1, 0].semilogx(f, np.degrees(np.unwrap(np.angle(fr["plant"]))), "o", ms=4,
                            color=line.get_color())
        axes[1, 0].semilogx(wf / (2 * math.pi), np.degrees(np.unwrap(np.angle(plant_model(fit, wf)))),
                            "-", color=line.get_color())

        axes[0, 1].loglog(f, np.abs(fr["loop"]), "o-", ms=4, color=line.get_color(), label=label)
        axes[1, 1].semilogx(f, np.degrees(np.unwrap(np.angle(fr["loop"]))), "o-", ms=4,
                            color=line.get_color())

        if fr["angle_filter"] is not None:
            axes[0, 2].semilogx(f, np.abs(fr["angle_filter"]), "o-", ms=3, color=line.get_color(),
                                label=f"{label} Winkelfilter")
            axes[1, 2].semilogx(f, np.degrees(np.unwrap(np.angle(fr["angle_filter"]))), "o-", ms=3,
                                color=line.get_color())
        if fr["vel_chain"] is not None:
            axes[0, 2].semilogx(f, np.abs(fr["vel_chain"]), "s--", ms=3, color=line.get_color(),
                                label=f"{label} Geschw.-Kette")
            axes[1, 2].semilogx(f, np.degrees(np.unwrap(np.angle(fr["vel_chain"]))), "s--", ms=3,
                                color=line.get_color())
        axes[0, 2].semilogx(f, np.abs(fr["current_loop"]), "^:", ms=3, color=line.get_color(),
                            label=f"{label} Strom I/I_cmd")

    axes[0, 0].set_title("Strecke Strom -> Winkel")
    axes[0, 0].set_ylabel("|P| [deg/A]")
    axes[0, 1].set_title("Regelkreis L = -U/I_cmd")
    axes[0, 1].axhline(1.0, color="k", lw=0.8)
    axes[1, 1].axhline(-180.0, color="k", lw=0.8)
    axes[0, 2].set_title("Sensorkette / Stromkreis")
    axes[1, 0].set_ylabel("Phase [deg]")
    for ax in axes[1]:
        ax.set_xlabel("f [Hz]")
    for ax in axes.flat:
        ax.grid(True, which="both", alpha=0.3)
    axes[0, 0].legend(fontsize=7)
    axes[0, 2].legend(fontsize=7)
    fig.tight_layout()
    plt.show()


def capture_files(port, count, timeout_s):
    import serial

    from transport_frames import LineReader

    files = []
    with serial.Serial(port, BAUD_RATE, timeout=0.05) as connection:
        reader = LineReader(connection)
        connection.reset_input_buffer()
        print(f"Warte auf SYSID-Block auf {port} (Strg+C zum Abbrechen) ...")
        for _ in range(count):
            parser = StepBlockParser("#SYSID_BEGIN", "#SYSID_END")
            meta, header, rows = capture(connection, reader, timeout_s, parser)
            output = time.strftime(f"sysid_sp{meta.get('setpoint_mdeg', '')}"
                                   f"_a{meta.get('amplitude_mA', '')}_%Y%m%d-%H%M%S.csv")
            save(output, meta, header, rows)
            print(f"\nGespeichert: {output} ({len(rows)} Samples, Status {meta.get('status')})")
            files.append(output)
    return files


def main():
    parser = argparse.ArgumentParser(description="SYSID-Messung mitschneiden und auswerten")
    parser.add_argument("files", nargs="*", help="CSV-Dateien (Glob erlaubt)")
    parser.add_argument("--port", help="Serieller Port: erst Messbloecke mitschneiden")
    parser.add_argument("--count", type=int, default=1, help="Anzahl Bloecke beim Mitschneiden")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    parser.add_argument("--f-max", type=float, default=100.0,
                        help="Obere Frequenz fuer den Modell-Fit in Hz (Standard 100, 1-kHz-SYSID)")
    parser.add_argument("--resonances", type=int, default=0, choices=(0, 1, 2),
                        help="Resonanzen im Modell (Pol-/Nullstellenpaar, braucht scipy)")
    parser.add_argument("--json", help="Ergebnisse zusaetzlich als JSON speichern")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()

    files = []
    if args.port:
        files += capture_files(args.port, args.count, args.timeout)
    for pattern in args.files:
        files += sorted(glob.glob(pattern)) or [pattern]
    if not files:
        parser.error("keine Dateien und kein --port angegeben")

    results = []
    for path in files:
        try:
            item = analyze(path, args.f_max, args.resonances)
        except (ValueError, KeyError) as exc:
            print(f"{path}: uebersprungen ({exc})")
            continue
        report(item[0])
        results.append(item)

    if len(results) > 1:
        print("\nUebersicht ueber die Arbeitspunkte:")
        print(f"{'Winkel':>8} {'Kt/J':>10} {'d/J':>8} {'k/J':>10} {'T ms':>6}")
        for res, *_ in results:
            print(f"{res['setpoint_deg']:8.2f} {res['Kt_over_J_deg_s2_per_A']:10.1f} "
                  f"{res['d_over_J_1_s']:8.2f} {res['k_over_J_1_s2']:10.1f} {res['dead_time_ms']:6.1f}")

    if args.json:
        with open(args.json, "w", encoding="utf-8") as out:
            json.dump([r for r, *_ in results], out, indent=2, default=float)
        print(f"JSON: {args.json}")

    if results and not args.no_plot:
        try:
            plot(results)
        except ImportError:
            print("matplotlib nicht installiert, Plot uebersprungen")
    return 0


if __name__ == "__main__":
    sys.exit(main())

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

Gewichtung: Rauschen je Linie aus den nicht angeregten Bins in der Naehe
(Winkel und Stromsollwert), daraus SNR je Linie. Linien mit SNR < --min-snr
(Standard 1,5) gehen nicht in den Fit ein; das Modell wird mit 1/SNR^2 gewichtet.
Mehrere Laeufe am selben Arbeitspunkt lassen sich mit --combine koharent
mitteln (SNR waechst mit der Wurzel der Periodenzahl).

Resonanzen (--resonances 1|2): Je Resonanz wird gierig die beste Variante
gesucht, kollokiert (Nullstellenpaar unter dem Polpaar) oder nicht kollokiert
(nur Polpaar), mit mehreren Startfrequenzen aus dem Restfehler. Die Ausgabe
nennt Frequenz, Daempfung und Lage im Kreis und den Fit-Fehler mit 0, 1, 2
Resonanzen; --json schreibt das Modell fuer tools/observer_design.py
(--sysid-json). Kreis: Durchtritt, Phasen-/Amplitudenreserve und Ms = max|S|
(S = I_cmd / R, auf den gemessenen Linien).

Beispiele:
    python sysid_fit.py --port COM9 --count 3
    python sysid_fit.py sysid_*.csv
    python sysid_fit.py sysid_*.csv --f-max 25 --no-plot
    python sysid_fit.py sysid_*.csv --combine --resonances 2 --json sysid_fit.json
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

    # SNR je Linie: Leistung des periodengemittelten Spektrums an den nicht
    # angeregten Bins in der Naehe (Sensorrauschen, Reglerrauschen, Verzerrung)
    # gegen das Nutzsignal. snr = |X| / sigma_Quadratur; Phasenfehler ~ 1/snr rad.
    n_bins = spec["r_mA"].shape[1]
    free = np.ones(n_bins, dtype=bool)
    free[0] = False
    free[bins] = False

    def noise_power(name):
        pw = np.mean(np.abs(spec[name]) ** 2, axis=0) / p
        out = np.empty(len(bins))
        for j, k in enumerate(bins):
            half = 8
            near = free & (np.abs(np.arange(n_bins) - k) <= half)
            while near.sum() < 6 and half < n_bins:
                half *= 2
                near = free & (np.abs(np.arange(n_bins) - k) <= half)
            out[j] = np.mean(pw[near]) if near.any() else np.nan
        return out

    def line_snr(name):
        noise = np.maximum(noise_power(name), 1e-12)
        sig_pw = np.abs(spec[name][:, bins].mean(axis=0)) ** 2
        # Rauschanteil abziehen (sonst Boden bei sqrt(2)): reines Rauschen -> SNR ~ 0
        return 2.0 * np.maximum(sig_pw - noise, 0.0) / noise

    # Selbstschwingung (Grenzzyklus, z. B. Lose in der Uebersetzung): staerkste
    # Linie des Winkels an nicht angeregten Bins gegen den Median dort. Weisses
    # Rauschen liefert Verhaeltnis ~3; ein Grenzzyklus ragt deutlich heraus.
    amp = np.abs(spec["angle_raw_mdeg"]) * 2.0 / n
    free_idx = np.nonzero(free)[0]
    mean_amp = amp[:, free_idx].mean(axis=0)
    jmax = int(np.argmax(mean_amp))
    kmax = int(free_idx[jmax])
    median_amp = float(np.median(mean_amp))
    osc = {"f_hz": float(kmax * fs / n), "amp_mdeg": float(mean_amp[jmax]),
           "median_mdeg": median_amp, "ratio": float(mean_amp[jmax] / max(median_amp, 1e-9)),
           "per_period_mdeg": [float(v) for v in amp[:, kmax]],
           "residual_rms_mdeg": float(np.sqrt(np.mean(
               (raw - raw.mean(axis=0, keepdims=True)) ** 2))) if p > 1 else None}

    noise_theta = np.maximum(noise_power("angle_raw_mdeg"), 1e-12)
    noise_cmd = np.maximum(noise_power("i_cmd_mA"), 1e-12)
    i_pow = np.abs(spec["i_cmd_mA"][:, bins].mean(axis=0)) ** 2
    snr_theta = line_snr("angle_raw_mdeg")
    snr_cmd = line_snr("i_cmd_mA")
    snr_pow = 1.0 / (1.0 / np.maximum(snr_theta, 1e-12) + 1.0 / np.maximum(snr_cmd, 1e-12))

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
        "osc": osc, "snr": np.sqrt(snr_pow),
        "noise_theta": noise_theta, "noise_cmd": noise_cmd, "i_pow": i_pow, "snr_theta": np.sqrt(snr_theta), "snr_cmd": np.sqrt(snr_cmd),
        "i_cmd": sig["i_cmd_mA"], "i_meas": sig["i_meas_mA"],
        "loop": loop, "angle_filter": angle_filter, "vel_chain": vel_chain,
        "current_loop": current_loop, "warnings": warnings, "raw_ok": raw_ok,
    }


# ---------------------------------------------------------------------------
# Modellanpassung
# ---------------------------------------------------------------------------

def fit_plant(w, g, weight=None, t_max=0.06, fixed_a0=None):
    """P(s) = b/(s^2 + a1 s + a0) e^(-sT). Start: Gitter ueber T, darin linear
    (Levy); danach nichtlineare Verfeinerung (log-Fehler, b > 0, a1 >= 0) aus
    mehreren Starts. fixed_a0: a0 vorgeben (z. B. -7.1 aus frueherer SYSID, wenn
    das Fit-Band erst oberhalb von sqrt(|a0|)/2pi beginnt).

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
        scale = np.sqrt(weight) / np.abs(s * s * pc)
        a = np.column_stack([s * pc, pc, -np.ones_like(pc)]) * scale[:, None]
        y = -s * s * pc * scale
        a_ri = np.vstack([a.real, a.imag])
        y_ri = np.concatenate([y.real, y.imag])
        x, *_ = np.linalg.lstsq(a_ri, y_ri, rcond=None)
        a1, a0, b = x
        if b <= 0.0 or a1 < 0.0:
            continue
        model = b / (s * s + a1 * s + a0) * np.exp(-s * t)
        err = np.sum(weight * np.abs(np.log(model / g)) ** 2)
        if best is None or err < best[0]:
            best = (err, a1, a0, b, t)
    if best is None:
        best = (np.inf, 20.0, 0.0, float(np.median(np.abs(g) * w ** 2)), 0.003)
    err, a1, a0, b, t = best
    wsum = float(np.sum(weight))
    # Nichtlineare Verfeinerung; Starts: Levy-Ergebnis und grobe Totzeit-Raster
    b_mid = float(np.median(np.abs(g) * w ** 2))
    starts = [[max(b, 1.0), max(a1, 0.0), a0, t]]
    starts += [[b_mid, 20.0, 0.0, t0] for t0 in (0.001, 0.003, 0.006, 0.012)]
    best_nl = None
    for x0 in starts:
        if fixed_a0 is not None:
            x0 = [x0[0], x0[1], fixed_a0, x0[3]]
        try:
            x, cost = _lsq(w, g, weight, x0, [], float(w[0] / (2 * math.pi)), float(w[-1] / (2 * math.pi)),
                           fixed_a0=fixed_a0)
        except (ValueError, np.linalg.LinAlgError):
            continue
        if best_nl is None or cost < best_nl[0]:
            best_nl = (cost, x)
    if best_nl is not None and best_nl[0] <= err:
        err = best_nl[0]
        b, a1, a0, t = best_nl[1][:4]
    return {"b": float(b), "a1": float(a1), "a0": float(a0), "T": float(t),
            "rms_log_err": math.sqrt(err / wsum)}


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


def _features(w, g, weight, top=4):
    """Kandidaten fuer Resonanzen aus dem Betrag |g| w^2 (beim Doppelintegrator
    flach): Spitzen = Polpaar, Taeler darunter = Nullstellenpaar (kollokiert).
    Liefert [(fp, fz oder 0, Auffaelligkeit)] nach Auffaelligkeit sortiert."""
    f = w / (2.0 * math.pi)
    m = np.log(np.abs(g) * w ** 2)
    out = []
    for i in range(1, len(f) - 1):
        around = max(m[i - 1], m[i + 1])
        if m[i] > m[i - 1] and m[i] > m[i + 1] and m[i] - around > 0.08:
            fz = 0.0
            lower = [j for j in range(i) if f[j] >= 0.6 * f[i] and m[j] < m[i] - 0.2]
            if lower:
                fz = float(f[min(lower, key=lambda j: m[j])])
            out.append((float(f[i]), fz, float(m[i] - around)))
    # Endlinie: steigender Verlauf bis zur letzten Linie kann eine Spitze oberhalb des Bandes sein
    out.sort(key=lambda t: -t[2])
    return out[:top]


def _unpack(x, types):
    fit = {"b": x[0], "a1": x[1], "a0": x[2], "T": x[3], "res": []}
    i = 4
    for kind in types:
        if kind == "c":                      # kollokiert: fz = rho * fp, rho < 1
            fp, zp, rho, zz = x[i:i + 4]
            fit["res"].append((fp, zp, rho * fp, zz))
            i += 4
        else:                                # nicht kollokiert: nur Polpaar
            fp, zp = x[i:i + 2]
            fit["res"].append((fp, zp, 0.0, 0.0))
            i += 2
    return fit


def _lsq(w, g, weight, x0, types, f_lo, f_hi, fixed_a0=None):
    """Gemeinsame Anpassung von b, a1, a0, T und aller Resonanzen (scipy)."""
    from scipy.optimize import least_squares

    sw = np.sqrt(weight)
    lo = [1.0, 0.0, -5000.0, 0.0]
    hi = [1e7, 500.0, 5000.0, 0.06]
    if fixed_a0 is not None:
        lo[2], hi[2] = fixed_a0 - 1e-6, fixed_a0 + 1e-6
    for kind in types:
        if kind == "c":
            lo += [f_lo, 0.01, 0.4, 0.01]
            hi += [f_hi, 0.5, 0.995, 0.7]
        else:
            lo += [f_lo, 0.01]
            hi += [f_hi, 0.5]
    x0 = np.clip(x0, np.array(lo) + 1e-9, np.array(hi) - 1e-9)

    def resid(x):
        e = np.log(plant_model(_unpack(x, types), w) / g)
        return np.concatenate([e.real * sw, np.angle(np.exp(1j * e.imag)) * sw])

    sol = least_squares(resid, x0, bounds=(lo, hi), x_scale="jac", max_nfev=200)
    return sol.x, float(2.0 * sol.cost)


def fit_resonances(w, g, weight, base, count, fixed_a0=None):
    """P(s) mit 1..count Resonanzen. Kandidaten aus den Spitzen/Taelern von
    |g| w^2 (_features); je Kombination (Frequenzen, kollokiert/nicht kollokiert,
    Totzeit-Start) eine gemeinsame nichtlineare Anpassung aller Parameter (scipy),
    die beste gewinnt. Kollokiert hat 2 Parameter mehr und wird nur bei > 10 %
    kleinerem Fehlerquadrat gewaehlt. Fehlermass log(Modell/g) (Betrag und Phase),
    gewichtet. fit["rms_by_count"]: Fit-Fehler mit 0..count Resonanzen."""
    import itertools

    f_lo = float(w[0] / (2.0 * math.pi))
    f_hi = float(w[-1] / (2.0 * math.pi))
    wsum = float(np.sum(weight))
    feats = _features(w, g, weight)
    rms_by_count = [base["rms_log_err"]]
    best_fit = dict(base)
    prev_cost = base["rms_log_err"] ** 2 * wsum
    chi2_by_count = [prev_cost]
    prev_types = []
    for n_res in range(1, count + 1):
        best = None
        for combo in itertools.combinations(feats, n_res):
            kinds = [("n", "c") if True else ("n",) for _ in combo]
            for types in itertools.product(*kinds):
                extra = []
                for (fp, fz, _), kind in zip(combo, types):
                    extra += [fp, 0.05] if kind == "n" else                              [fp, 0.05, (fz / fp) if fz > 0 else 0.9, 0.05]
                for t0 in (0.003, 0.008):
                    x0 = [max(base["b"], 1.0), max(base["a1"], 1.0), base["a0"], t0] + extra
                    if fixed_a0 is not None:
                        x0[2] = fixed_a0
                    try:
                        x, cost = _lsq(w, g, weight, x0, list(types), f_lo, f_hi, fixed_a0)
                    except (ValueError, np.linalg.LinAlgError):
                        continue
                    rank = cost * 1.1 ** sum(1 for k in types if k == "c")
                    if best is None or rank < best[3]:
                        best = (cost, x, list(types), rank)
        # chi^2 = Summe w |log(Modell/g)|^2 mit w = 1/Varianz je Quadratur; eine weitere Resonanz
        # (2 bzw. 4 Parameter mehr) muss chi^2 um mehr als 2 dk + 6 senken, sonst Rauschen
        if best is None:
            break
        d_k = 2 + 2 * sum(1 for k in best[2] if k == "c") - 2 * sum(1 for k in prev_types if k == "c")
        # Schwelle skaliert mit dem erreichten chi^2 je Wert (< 1: Rauschen ueberschaetzt, z. B. nicht weiss)
        scale = min(1.0, max(best[0] / (2.0 * len(w)), 0.25))
        if prev_cost - best[0] < (2.0 * d_k + 6.0) * scale:
            break
        prev_cost = best[0]
        prev_types = best[2]
        chi2_by_count.append(prev_cost)
        rms_by_count.append(math.sqrt(best[0] / wsum))
        best_fit = _unpack(list(best[1]), best[2])
    fit = best_fit
    fit["res"] = sorted(fit.get("res", []), key=lambda r: r[0])
    e = np.log(plant_model(fit, w) / g)
    fit["rms_log_err"] = math.sqrt(float(np.sum(weight * np.abs(e) ** 2) / wsum))
    fit["rms_by_count"] = rms_by_count
    fit["chi2_by_count"] = chi2_by_count
    fit["chi2_per_value"] = [c / (2 * len(w)) for c in chi2_by_count]
    return fit


def margins(f, loop):
    """Durchtritt, Phasenreserve, Amplitudenreserve aus dem gemessenen L."""
    mag = np.abs(loop)
    phase = np.unwrap(np.angle(loop))
    result = {"fc_hz": None, "phase_margin_deg": None, "f180_hz": None, "gain_margin_db": None,
              "ms": None, "f_ms_hz": None}
    sens = 1.0 / np.abs(1.0 + loop)             # |S| = |I_cmd / R| auf den gemessenen Linien
    j = int(np.argmax(sens))
    result["ms"], result["f_ms_hz"] = float(sens[j]), float(f[j])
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

SNR_CAP = 20.0        # Gewicht je Linie hoechstens 1/(1/SNR_CAP)^2: ~5 % relativer Fehler


def excitation_check(fr, meta):
    """Geht der Stromsollwert durch 0 mA? (Aufgabe 1b: Lose/Totzone am Nulldurchgang.)
    Haltestrom = Mittelwert von i_cmd."""
    cmd = fr["i_cmd"].ravel()
    meas = fr["i_meas"].ravel()
    result = {
        "i_cmd_mean_mA": float(np.mean(cmd)),
        "i_cmd_min_mA": float(np.min(cmd)),
        "i_cmd_max_mA": float(np.max(cmd)),
        "i_meas_min_mA": float(np.min(meas)),
        "fraction_nonpositive": float(np.mean(cmd <= 0)),
        "zero_crossing": bool(np.any(cmd <= 0)),
    }
    if "command_clamped" in meta:               # Firmware hebt den Sollwert auf min_command_mA an
        result["min_command_mA"] = int(meta.get("min_command_mA", 0))
        result["clamped_fraction"] = int(meta["command_clamped"]) / max(len(cmd), 1)
    if "zero_crossing" in meta:                 # Firmware meldet es ebenfalls
        result["firmware_zero_crossing"] = meta["zero_crossing"] == "1"
        result["zero_crossing"] = result["zero_crossing"] or meta["zero_crossing"] == "1"
    return result


def analyze_data(label, meta, header, rows, f_max, resonances=0, min_snr=1.5, fixed_a0=None):
    """Liefert (Ergebnis, Frequenzgaenge, Fit, Fit mit Winkelfilter oder None).
    fit["res"]: Liste (fp, zp, fz, zz) in Hz (tools/observer_design.py)."""
    fr = frequency_responses(meta, header, rows)
    snr = fr["snr"]
    in_band = fr["f"] <= f_max
    good = in_band & (snr >= min_snr)
    warnings = list(fr["warnings"])
    if np.count_nonzero(good) < 8:
        warnings.append(f"nur {np.count_nonzero(good)} Linien mit SNR >= {min_snr:g}: alle Linien bis "
                        f"{f_max:g} Hz werden verwendet (Ergebnis unsicher, mehr Perioden/Laeufe mitteln)")
        good = in_band

    def run_fit(sel, snr_line):
        s2 = snr_line[sel] ** 2
        weight = s2 / (1.0 + s2 / SNR_CAP ** 2)     # 1/Var(log P), nach oben begrenzt
        w, g = fr["w"][sel], fr["plant"][sel]
        fit = fit_plant(w, g, weight, fixed_a0=fixed_a0)
        fit["res"] = []
        fit["rms_by_count"] = [fit["rms_log_err"]]
        if resonances > 0:
            fit = fit_resonances(w, g, weight, fit, resonances, fixed_a0)
        return fit, weight

    # Durchgang 1: Linien nach gemessenem SNR. Durchgang 2: SNR aus dem Modell
    # vorhergesagt (|P_Modell I|^2 gegen das Rauschen): der Betrag der verrauschten
    # Linie selbst verzerrt sonst Auswahl und Gewicht (Linien mit zufaellig hohem Rauschen).
    fit, _ = run_fit(good, snr)
    for _ in range(2):
        pm = plant_model(fit, fr["w"])
        s_th = 2.0 * np.abs(pm) ** 2 * fr["i_pow"] / fr["noise_theta"]
        s_i = 2.0 * np.maximum(fr["i_pow"] - fr["noise_cmd"], 0.0) / fr["noise_cmd"]
        snr_pred = np.sqrt(1.0 / (1.0 / np.maximum(s_th, 1e-12) + 1.0 / np.maximum(s_i, 1e-12)))
        sel2 = in_band & (snr_pred >= min_snr)
        if np.count_nonzero(sel2) < 8:
            break
        good = sel2
        fit, _ = run_fit(good, snr_pred)
        snr = snr_pred
    sel = good
    w = fr["w"][sel]
    g = fr["plant"][sel]
    s2 = snr[sel] ** 2
    weight = s2 / (1.0 + s2 / SNR_CAP ** 2)
    fit_filt = (fit_plant(w, fr["plant_filt"][sel], weight, fixed_a0=fixed_a0)
                if fr["plant_filt"] is not None else None)

    osc = fr["osc"]
    if osc["ratio"] > 6.0 and osc["amp_mdeg"] > 20.0:
        pp = osc["per_period_mdeg"]
        trend = ("konstant (Grenzzyklus)" if min(pp) > 0.7 * max(pp) else "schwankt/klingt ab")
        warnings.append(
            f"Selbstschwingung bei {osc['f_hz']:.1f} Hz, {osc['amp_mdeg']:.0f} mdeg (Spitze), "
            f"{osc['ratio']:.0f}x ueber dem Rauschboden, Amplitude ueber die Perioden {trend}. "
            "Mit Lose/Grenzzyklus ist die Strecke nicht linear: Fit unsicher. Regelungstechnische "
            "Abhilfe: Kd senken, Stromuntergrenze (MOTION_CURRENT_MIN_MA) bzw. Vorspannung, "
            "Totzonenkompensation; Messung wiederholen.")
    exc = excitation_check(fr, meta)
    if exc.get("clamped_fraction", 0.0) > 0.02:
        warnings.append(
            f"Stromsollwert wurde in {100 * exc['clamped_fraction']:.1f} % der Samples auf "
            f"{exc['min_command_mA']} mA angehoben (SYSID_MIN_COMMAND_MA): Anregung nichtlinear "
            "abgeschnitten. SYSID_AUTO_AMPLITUDE_MA verkleinern oder Arbeitspunkt mit hoeherem Haltestrom.")
    if exc["zero_crossing"]:
        warnings.append(
            f"Stromsollwert geht durch 0 mA (min {exc['i_cmd_min_mA']:.0f}, Haltestrom "
            f"{exc['i_cmd_mean_mA']:.0f} mA, {100 * exc['fraction_nonpositive']:.1f} % der Samples <= 0): "
            "Lose/Totzone am Nulldurchgang (Aufgabe 1b) verfaelscht die Messung. "
            "SYSID_AUTO_AMPLITUDE_MA verkleinern oder Arbeitspunkt mit hoeherem Haltestrom.")

    f_lo_used = float(fr["f"][sel][0])
    if f_lo_used > 12.0:
        warnings.append(f"Fit-Band beginnt erst bei {f_lo_used:.0f} Hz (unter 12 Hz zu wenig SNR): "
                        "b, a1 und die Totzeit sind unsicher. Mehr Perioden/Laeufe mitteln (--combine).")
    if fit["a1"] > 495.0 or fit["b"] > 9.9e6 or fit["b"] < 1.1 or fit["T"] > 0.0595:
        warnings.append("Fit-Parameter am Rand des Suchbereichs: Ergebnis nicht verwendbar "
                        "(zu wenig SNR; mehr Perioden/Laeufe mitteln, Amplitude pruefen).")
    # a0 ist nur bestimmbar, wenn das Fit-Band bis zu sqrt(|a0|)/2pi herunterreicht
    w_lo = float(fr["w"][sel][0])
    if fixed_a0 is None and abs(fit["a0"]) < 0.1 * w_lo ** 2:
        warnings.append(f"a0 = {fit['a0']:.0f} 1/s^2 liegt unter der Aufloesung des Fit-Bandes "
                        f"(ab {w_lo / (2 * math.pi):.1f} Hz, w^2 = {w_lo ** 2:.0f}): nicht bestimmbar. "
                        "--a0 fest vorgeben (z. B. -7.1 aus der letzten SYSID) oder Wert nicht verwenden.")
    # Einheiten: P in mdeg/mA = deg/A
    b, a1, a0 = fit["b"], fit["a1"], fit["a0"]
    f_used = fr["f"][sel]
    res = {
        "file": label,
        "status": meta.get("status"),
        "warnings": warnings,
        "setpoint_deg": int(meta.get("setpoint_mdeg", 0)) / 1000.0,
        "amplitude_mA": int(meta.get("amplitude_mA", 0)),
        "periods": fr["periods"],
        "Kt_over_J_deg_s2_per_A": b,
        "Kt_over_J_rad_s2_per_A": b * math.pi / 180.0,
        "d_over_J_1_s": a1,
        "k_over_J_1_s2": a0,
        "stable_plant": bool(a0 > 0),
        "natural_freq_hz": math.sqrt(abs(a0)) / (2 * math.pi),
        "dead_time_ms": fit["T"] * 1000.0,
        "fit_rms_log_err": fit["rms_log_err"],
        "fit_rms_log_err_by_resonance_count": fit["rms_by_count"],
        "chi2_per_value": fit.get("chi2_per_value"),
        "requested_resonances": resonances,
        "fit_band_hz": [float(f_used[0]), float(f_used[-1])],
        "fit_lines": int(np.count_nonzero(sel)),
        "min_snr": min_snr,
        "fs_hz": fr["fs"],
        "resonances": [{"fp_hz": fp, "zeta_p": zp, "fz_hz": fz, "zeta_z": zz,
                        "collocated": bool(fz > 0 and fz < fp)}
                       for fp, zp, fz, zz in fit["res"]],
        # Modell fuer tools/observer_design.py (--sysid-json): res = [fp, zp, fz, zz] in Hz
        "model": {"b": b, "a1": a1, "a0": a0, "T_s": fit["T"],
                  "res": [[fp, zp, fz, zz] for fp, zp, fz, zz in fit["res"]]},
        "excitation": exc,
        "oscillation": fr["osc"],
        "lines": [{"f_hz": float(f), "snr": float(sn), "snr_measured": float(sm),
                   "abs_P_mdeg_per_mA": float(abs(pl)), "used": bool(u)}
                  for f, sn, sm, pl, u in zip(fr["f"], snr, fr["snr"], fr["plant"], sel)],
        "dead_time_with_filter_ms": fit_filt["T"] * 1000.0 if fit_filt else None,
        "angle_filter_delay_ms": (equivalent_delay_ms(fr["w"], fr["angle_filter"])
                                  if fr["angle_filter"] is not None else None),
        "velocity_chain_delay_ms": (equivalent_delay_ms(fr["w"], fr["vel_chain"])
                                    if fr["vel_chain"] is not None else None),
        "current_loop_gain_at_fmax": float(np.abs(fr["current_loop"][in_band][-1])),
        "loop": margins(fr["f"], fr["loop"]),
        # ab 1 kHz: kp_i_q16/kd_q16 (Kp_i, Kd); aeltere Dateien: Kaskade Kp/Kv
        "gains": {k: meta.get(k) for k in ("kp_i_q16", "kd_q16", "obs_fs_hz", "position_kp_q16",
                                           "speed_kp_q16", "feedforward_mA") if k in meta},
    }
    return res, fr, fit, fit_filt


def analyze(path, f_max, resonances=0, min_snr=1.5, fixed_a0=None):
    meta, header, rows = load(path)
    return analyze_data(path, meta, header, rows, f_max, resonances, min_snr, fixed_a0)


def combine_files(paths):
    """Mehrere Laeufe (gleicher Arbeitspunkt, gleiche Periode) zu einer Datei mit
    mehr Perioden zusammenfassen: koharente Mittelung ueber alle Perioden."""
    meta0, header0, rows0 = load(paths[0])
    rows = list(rows0)
    used = [paths[0]]
    for path in paths[1:]:
        meta, header, more = load(path)
        if header != header0 or meta.get("period") != meta0.get("period") or                 meta.get("fs_hz") != meta0.get("fs_hz") or                 meta.get("setpoint_mdeg") != meta0.get("setpoint_mdeg"):
            print(f"{path}: passt nicht zum ersten Lauf (Periode/Takt/Arbeitspunkt), nicht kombiniert")
            continue
        n = int(meta["period"])
        rows += more[:(len(more) // n) * n]
        used.append(path)
    n = int(meta0["period"])
    rows = rows[:(len(rows) // n) * n]
    meta = dict(meta0)
    meta["periods"] = str(len(rows) // n)
    return f"{len(used)} Dateien kombiniert ({used[0]} ...)", meta, header0, rows


def report(res):
    print(f"\n=== {res['file']} ({res['status']}) ===")
    for text in res["warnings"]:
        print(f"WARNUNG: {text}")
    print(f"Arbeitspunkt {res['setpoint_deg']:.2f} deg, Anregung {res['amplitude_mA']} mA, "
          f"{res['periods']} Perioden")
    ex = res["excitation"]
    print(f"Stromsollwert: Haltestrom (Mittel) {ex['i_cmd_mean_mA']:.0f} mA, "
          f"min {ex['i_cmd_min_mA']:.0f} / max {ex['i_cmd_max_mA']:.0f} mA, gemessener Strom min "
          f"{ex['i_meas_min_mA']:.0f} mA -> "
          f"{'GEHT DURCH 0 mA' if ex['zero_crossing'] else 'bleibt positiv (kein Nulldurchgang)'}"
          + (f", auf Untergrenze {ex['min_command_mA']} mA angehoben: {100 * ex['clamped_fraction']:.1f} % der Samples"
             if "clamped_fraction" in ex else ""))
    osc = res["oscillation"]
    print(f"Selbstschwingung: staerkste nicht angeregte Linie {osc['amp_mdeg']:.1f} mdeg bei "
          f"{osc['f_hz']:.1f} Hz ({osc['ratio']:.1f}x Median; weisses Rauschen ~3x"
          + (f"), Winkelrauschen zwischen den Perioden {osc['residual_rms_mdeg']:.1f} mdeg rms"
             if osc["residual_rms_mdeg"] is not None else ")"))
    lines = res["lines"]
    used = [l for l in lines if l["used"]]
    weak = [l for l in lines if not l["used"] and l["f_hz"] <= res["fit_band_hz"][1] * 1.0001
            or (not l["used"] and l["snr"] < res["min_snr"])]
    print(f"Fit: {res['fit_lines']} Linien {res['fit_band_hz'][0]:.1f}..{res['fit_band_hz'][1]:.1f} Hz "
          f"(SNR >= {res['min_snr']:g}); SNR bei {used[0]['f_hz']:.1f} Hz: {used[0]['snr']:.0f}, "
          f"bei {used[-1]['f_hz']:.1f} Hz: {used[-1]['snr']:.1f}")
    if weak:
        print("  Linien unter der SNR-Schwelle: " +
              ", ".join(f"{l['f_hz']:.0f} Hz ({l['snr']:.1f})" for l in weak[:12]) +
              (" ..." if len(weak) > 12 else ""))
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
        edge = (r["zeta_p"] < 0.0105 or r["zeta_p"] > 0.495 or (r["fz_hz"] > 0 and (r["zeta_z"] < 0.0105 or r["zeta_z"] > 0.695)))
        print(f"  R{i}: Pole {r['fp_hz']:.2f} Hz, zeta {r['zeta_p']:.3f}; {zeros} -> {kind}"
              + ("  [Daempfung am Rand des Suchbereichs: unsicher]" if edge else ""))
    by_count = res["fit_rms_log_err_by_resonance_count"]
    print(f"  Fit-Fehler (rms log, gewichtet) = {res['fit_rms_log_err']:.3f}"
          + (f"  (mit 0..{len(by_count) - 1} Resonanzen: " + " / ".join(f"{v:.3f}" for v in by_count) + ")"
             if len(by_count) > 1 else ""))
    chi = res.get("chi2_per_value")
    if chi:
        print("  chi^2 je Wert (~1 = Rest nur Rauschen): " + " / ".join(f"{v:.1f}" for v in chi) +
              ("  -> weitere Resonanzen nicht signifikant" if res["requested_resonances"] > len(res["resonances"])
               else ""))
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
        print(f"  Ms = max|S| = {lp['ms']:.2f} bei {lp['f_ms_hz']:.1f} Hz (S = I_cmd/R auf den Linien)")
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
        if fr["angle_filter"] is None:
            axes[1, 2].semilogx(f, 20.0 * np.log10(np.maximum(fr["snr"], 1e-3)), "o-", ms=3,
                                color=line.get_color())
            axes[1, 2].axhline(20.0 * math.log10(res["min_snr"]), color="k", lw=0.8)
            axes[1, 2].set_ylabel("SNR [dB]")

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
    parser.add_argument("--min-snr", type=float, default=1.5,
                        help="Linien mit kleinerem SNR (|X|/Rauschen je Quadratur, rauschkorrigiert) gehen nicht "
                             "in den Fit (Standard 1.5, Phasenfehler ~ 1/SNR rad; Gewicht je Linie 1/Varianz)")
    parser.add_argument("--a0", type=float, default=None,
                        help="a0 = k/J fest vorgeben (z. B. -7.1 aus frueherer SYSID): bei Fit-Band erst ab "
                             "mehreren Hz ist a0 nicht bestimmbar")
    parser.add_argument("--combine", action="store_true",
                        help="Dateien mit gleichem Arbeitspunkt zu einer Messung mit mehr Perioden "
                             "zusammenfassen (koharente Mittelung, hoeherer SNR)")
    parser.add_argument("--json", help="Ergebnisse (inkl. Modell fuer observer_design.py) als JSON speichern")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()

    files = []
    if args.port:
        files += capture_files(args.port, args.count, args.timeout)
    for pattern in args.files:
        files += sorted(glob.glob(pattern)) or [pattern]
    if not files:
        parser.error("keine Dateien und kein --port angegeben")

    jobs = []                       # (Bezeichnung, Funktion)
    if args.combine and len(files) > 1:
        groups = {}
        for path in files:
            try:
                meta = load(path)[0]
            except (OSError, ValueError, IndexError) as exc:
                print(f"{path}: uebersprungen ({exc})")
                continue
            groups.setdefault((meta.get("setpoint_mdeg"), meta.get("period"), meta.get("fs_hz")), []).append(path)
        for group in groups.values():
            jobs.append((group[0], lambda g=group: analyze_data(*combine_files(g), args.f_max,
                                                                args.resonances, args.min_snr, args.a0)))
    else:
        for path in files:
            jobs.append((path, lambda path=path: analyze(path, args.f_max, args.resonances, args.min_snr, args.a0)))

    results = []
    for label, job in jobs:
        try:
            item = job()
        except (ValueError, KeyError) as exc:
            print(f"{label}: uebersprungen ({exc})")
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

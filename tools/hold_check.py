"""Haltephase pruefen: schwingt die Wippe ohne Anregung? (vor jeder SYSID)

Wertet eine Telemetrie-CSV aus (sensor_viewer.py "Aufzeichnung starten" oder
controller_data_logger.py), 100 Hz. Betrachtet wird ein ruhiges Fenster, in dem
der Sollwert konstant ist (Standard: die letzten 20 s). Ausgabe:

  - Winkel: rms und Spitze-Spitze um den Mittelwert, staerkste Schwingfrequenz
    und Amplitude (FFT), ob die Amplitude konstant bleibt (Grenzzyklus, z. B.
    Lose in der Uebersetzung) oder abklingt,
  - Stromsollwert (Regler): Mittel = Haltestrom, min/max, Anteil <= 0 mA
    (Nulldurchgang der Spulenkraft, Aufgabe 1b),
  - Urteil: ruhig / maessige Schwingung / starke Schwingung.

Telemetrie ist bei 100 Hz abgetastet: Schwingungen oberhalb 50 Hz fehlen oder
erscheinen gespiegelt (Aliasing). Der Winkel ist der gefilterte Monitorwinkel.

    python hold_check.py telemetrie.csv
    python hold_check.py telemetrie.csv --window 30 --plot
"""

import argparse
import csv
import math
import sys

import numpy as np

# Richtwerte (Winkel ohne Anregung): oberhalb von WARN lohnt keine SYSID, ohne
# vorher Spiel nachzustellen oder die Gains zu senken.
RMS_QUIET_MDEG = 15.0
RMS_STRONG_MDEG = 50.0


def load_columns(path):
    with open(path, newline="", encoding="utf-8") as source:
        reader = csv.DictReader(source)
        need = ("time_ms", "angle_mdeg", "motion_current_setpoint_mA", "position_setpoint_mdeg")
        if reader.fieldnames is None or any(c not in reader.fieldnames for c in need):
            raise ValueError(f"Spalten fehlen (gebraucht: {', '.join(need)})")
        rows = [r for r in reader if r["time_ms"] not in ("", None)]
    return {c: np.array([float(r[c]) for r in rows]) for c in need}


def analyze(data, window_s):
    t = (data["time_ms"] - data["time_ms"][0]) / 1000.0
    angle = data["angle_mdeg"]
    cmd = data["motion_current_setpoint_mA"]
    sp = data["position_setpoint_mdeg"]
    # Fenster: letzte window_s Sekunden, in denen der Sollwert konstant ist
    last = np.nonzero(np.abs(sp - sp[-1]) > 1.0)[0]
    start = (last[-1] + 1) if len(last) else 0
    sel = np.nonzero((t >= t[-1] - window_s) & (np.arange(len(t)) >= start))[0]
    if len(sel) < 200:
        raise ValueError("weniger als 2 s mit konstantem Sollwert: laenger aufzeichnen")
    ts, a, c = t[sel], angle[sel], cmd[sel]
    fs = (len(ts) - 1) / (ts[-1] - ts[0])
    dev = a - np.polyval(np.polyfit(ts, a, 1), ts)       # Drift entfernen

    n = len(dev)
    spec = np.abs(np.fft.rfft(dev * np.hanning(n))) * 2.0 / np.sum(np.hanning(n))
    f = np.fft.rfftfreq(n, 1.0 / fs)
    ok = f >= 0.5
    k = np.argmax(np.where(ok, spec, 0.0))
    ratio = spec[k] / max(float(np.median(spec[ok])), 1e-9)

    # Amplitude ueber die Zeit: rms je Teilfenster (1/4 des Fensters)
    q = n // 4
    rms_q = [float(np.sqrt(np.mean(dev[i * q:(i + 1) * q] ** 2))) for i in range(4)]
    rms = float(np.sqrt(np.mean(dev ** 2)))
    if rms < RMS_QUIET_MDEG:
        trend = "-"
    elif min(rms_q) > 0.7 * max(rms_q):
        trend = "konstant (Grenzzyklus)"
    elif rms_q[-1] < 0.5 * rms_q[0]:
        trend = "klingt ab"
    else:
        trend = "schwankt (unregelmaessig)"

    result = {
        "window_s": float(ts[-1] - ts[0]), "fs_hz": float(fs),
        "setpoint_mdeg": float(sp[sel][-1]), "angle_mean_mdeg": float(np.mean(a)),
        "angle_rms_mdeg": rms, "angle_pp_mdeg": float(np.ptp(dev)),
        "peak_f_hz": float(f[k]), "peak_amp_mdeg": float(spec[k]), "peak_ratio": float(ratio),
        "rms_quarters": rms_q, "trend": trend,
        "cmd_mean_mA": float(np.mean(c)), "cmd_min_mA": float(np.min(c)),
        "cmd_max_mA": float(np.max(c)), "cmd_rms_mA": float(np.std(c)),
        "cmd_fraction_nonpositive": float(np.mean(c <= 0)),
    }
    if rms < RMS_QUIET_MDEG and ratio < 8.0:
        result["verdict"] = "RUHIG"
    elif rms < RMS_STRONG_MDEG:
        result["verdict"] = "MAESSIGE SCHWINGUNG"
    else:
        result["verdict"] = "STARKE SCHWINGUNG"
    return result, (ts, dev, f, spec)


def report(r):
    print(f"Fenster {r['window_s']:.1f} s bei {r['fs_hz']:.0f} Hz, Sollwert {r['setpoint_mdeg'] / 1000:.2f} deg, "
          f"Winkel-Mittel {r['angle_mean_mdeg'] / 1000:.3f} deg")
    print(f"Winkel um den Mittelwert: {r['angle_rms_mdeg']:.1f} mdeg rms, {r['angle_pp_mdeg']:.0f} mdeg Spitze-Spitze")
    print(f"  staerkste Linie: {r['peak_amp_mdeg']:.1f} mdeg bei {r['peak_f_hz']:.2f} Hz "
          f"({r['peak_ratio']:.0f}x Median); rms je Viertel: "
          + ", ".join(f"{v:.1f}" for v in r["rms_quarters"]) + f" -> {r['trend']}")
    print(f"Stromsollwert: Haltestrom {r['cmd_mean_mA']:.1f} mA, min {r['cmd_min_mA']:.0f} / max "
          f"{r['cmd_max_mA']:.0f} mA, rms {r['cmd_rms_mA']:.1f} mA, "
          f"{100 * r['cmd_fraction_nonpositive']:.1f} % der Samples <= 0 mA")
    print(f"=> {r['verdict']}")
    if r["verdict"] != "RUHIG":
        print("   SYSID noch NICHT starten: erst Kd senken (comm_config.py motion damping) bzw. Kp_i, "
              "ggf. Stromuntergrenze MOTION_CURRENT_MIN_MA (einseitiger Strom) einstellen, neu pruefen.")
    if r["cmd_fraction_nonpositive"] > 0:
        print("   Stromsollwert geht schon in der Haltephase durch 0 mA: die SYSID-Anregung liegt im Spiel-Bereich.")
    elif r["cmd_mean_mA"] - r["cmd_min_mA"] > 0 and r["cmd_min_mA"] < 5:
        print("   Stromsollwert faellt unter 5 mA: kaum Reserve fuer die Anregung (SYSID_AUTO_AMPLITUDE_MA klein halten).")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", help="Telemetrie-CSV (sensor_viewer.py / controller_data_logger.py)")
    ap.add_argument("--window", type=float, default=20.0, help="Auswertefenster in s (Ende der Aufzeichnung)")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()
    try:
        result, (ts, dev, f, spec) = analyze(load_columns(args.csv), args.window)
    except (OSError, ValueError) as exc:
        print(f"{args.csv}: {exc}")
        return 1
    report(result)
    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1)
        ax[0].plot(ts, dev)
        ax[0].set_ylabel("Winkel - Mittel [mdeg]")
        ax[1].semilogy(f, spec)
        ax[1].set_xlabel("f [Hz]")
        ax[1].set_ylabel("Amplitude [mdeg]")
        plt.show()
    return 0 if result["verdict"] == "RUHIG" else 2


if __name__ == "__main__":
    sys.exit(main())

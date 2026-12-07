"""Auswertung einer MECH-Messreihe (Stromsprung -> Winkel).

Jede Messung ist ein Stromsprung aus der Ruhelage (siehe
step_response_config.h, STEP_AUTO_STEP_LIST). Bei konstantem Strom
beschleunigt die Wippe naeherungsweise gleichmaessig:

    J * a = Kt * I - tau_last   ->   a = (Kt/J) * I - tau_last/J

Pro Datei wird theta(t) = theta0 + v0*t + a/2*t^2 im Fenster nach dem
Stromanstieg angepasst. Ueber alle Dateien liefert eine Gerade a(I):
    Steigung        -> Kt/J
    Nullstelle      -> rechnerischer Haltestrom I_halt = tau_last/Kt

Zusaetzlich wird aus Spulenspannung und Winkelgeschwindigkeit die
Gegen-EMK-Konstante Ke geschaetzt (u = R*I + Ke*omega, I konstant). Unter
der Annahme Kt = Ke (SI-Einheiten, bezogen auf den Wippenwinkel) folgen
daraus J und tau_last.

Beispiele:
    python mech_fit.py step_MECH_*.csv
    python mech_fit.py step_MECH_*.csv --t-start 0.015 --no-plot
"""

import argparse
import glob
import math
import sys

import numpy as np

from step_response import load

DEG = math.pi / 180.0
MIN_TRAVEL_DEG = 0.3        # weniger Bewegung im Fenster gilt als "nicht abgehoben"


def analyze(path, t_start, t_end, max_angle_deg):
    meta, header, rows = load(path)
    col = {name: i for i, name in enumerate(header)}
    data = np.array(rows, dtype=float)
    t = data[:, col["t_us"]] / 1e6
    angle_deg = data[:, col["angle_mdeg"]] / 1000.0
    current_a = data[:, col["current_mA"]] / 1000.0
    duty = data[:, col["duty"]]

    pwm_arr = float(meta.get("pwm_arr", 3600))
    vbus = float(meta.get("vbus_start_mV", 0)) / 1000.0
    voltage = duty / pwm_arr * vbus

    result = {
        "file": path,
        "type": meta.get("type"),
        "status": meta.get("status"),
        "step": meta.get("step"),
        "rest_deg": float(np.mean(angle_deg[t < 0])) if np.any(t < 0) else float("nan"),
    }

    window = (t >= t_start) & (angle_deg <= max_angle_deg)
    if t_end is not None:
        window &= t <= t_end
    if np.count_nonzero(window) < 10:
        result["error"] = "zu wenige Samples im Fenster"
        return result

    tw = t[window]
    aw = angle_deg[window]
    result["t_window"] = (float(tw[0]), float(tw[-1]))
    result["current_A"] = float(np.mean(current_a[window]))
    result["travel_deg"] = float(aw.max() - aw.min())

    coeff = np.polyfit(tw, aw, 2)
    fit = np.polyval(coeff, tw)
    result["accel_deg_s2"] = 2.0 * coeff[0]
    result["v0_deg_s"] = coeff[1]
    residual = aw - fit
    result["rms_deg"] = float(np.sqrt(np.mean(residual ** 2)))
    result["lifted"] = result["travel_deg"] >= MIN_TRAVEL_DEG
    result["fit"] = (tw, aw, fit)

    # Gegen-EMK: omega aus der angepassten Kurve, Spannung im selben Fenster.
    omega = (coeff[1] + 2.0 * coeff[0] * tw) * DEG
    if result["lifted"] and (omega.max() - omega.min()) > 0.05:
        ke, u0 = np.polyfit(omega, voltage[window], 1)
        result["ke_vs_rad"] = float(ke)
        result["u0_V"] = float(u0)
        if abs(result["current_A"]) > 1e-3:
            result["r_ohm"] = float(u0 / result["current_A"])
    return result


def print_table(results):
    print(f"{'Datei':42s} {'Status':10s} {'I [mA]':>7s} {'Weg [deg]':>9s} "
          f"{'a [deg/s2]':>10s} {'Ke [Vs/rad]':>11s} {'R [Ohm]':>7s}")
    for r in results:
        name = r["file"][-42:]
        if "error" in r:
            print(f"{name:42s} {r.get('status', ''):10s} {r['error']}")
            continue
        accel = f"{r['accel_deg_s2']:10.1f}" if r["lifted"] else f"{'---':>10s}"
        ke = f"{r['ke_vs_rad']:11.3f}" if "ke_vs_rad" in r else f"{'---':>11s}"
        res = f"{r['r_ohm']:7.2f}" if "r_ohm" in r else f"{'---':>7s}"
        print(f"{name:42s} {str(r['status']):10s} {r['current_A'] * 1000:7.1f} "
              f"{r['travel_deg']:9.2f} {accel} {ke} {res}")


def fit_series(results):
    lifted = [r for r in results if "error" not in r and r["lifted"]]
    not_lifted = [r for r in results if "error" not in r and not r["lifted"]]

    print()
    for r in not_lifted:
        print(f"Nicht abgehoben bei {r['current_A'] * 1000:.0f} mA: {r['file']}")
    if len(lifted) < 2:
        print("Fuer Kt/J und Haltestrom werden mindestens zwei Messungen mit "
              "Bewegung bei unterschiedlichem Strom gebraucht.")
        return None

    current = np.array([r["current_A"] for r in lifted])
    accel = np.array([r["accel_deg_s2"] for r in lifted]) * DEG
    slope, offset = np.polyfit(current, accel, 1)
    kt_over_j = slope                      # rad/s^2 pro A
    i_hold = -offset / slope               # A

    print(f"Gerade a(I) aus {len(lifted)} Messungen:")
    print(f"  Kt/J            = {kt_over_j:10.1f} rad/s^2 pro A  "
          f"({kt_over_j / DEG / 1000:.3f} deg/s^2 pro mA)")
    print(f"  tau_last/J      = {-offset:10.2f} rad/s^2")
    print(f"  Haltestrom      = {i_hold * 1000:10.1f} mA (rechnerisch, ohne Haftreibung)")
    if not_lifted:
        highest = max(r["current_A"] for r in not_lifted)
        print(f"  Hinweis: bei {highest * 1000:.0f} mA keine Bewegung "
              "(Haftreibung/Anschlag beachten)")

    kes = [r["ke_vs_rad"] for r in lifted if "ke_vs_rad" in r]
    if kes:
        ke = float(np.median(kes))
        j = ke / kt_over_j
        print(f"  Ke (Median)     = {ke:10.3f} V*s/rad")
        print("  Mit Kt = Ke (Annahme, SI):")
        print(f"    Kt            = {ke:10.3f} N*m/A")
        print(f"    J             = {j:10.3e} kg*m^2")
        print(f"    tau_last      = {-offset * j:10.4f} N*m")
    return current, accel, slope, offset


def plot(results, series):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    for r in results:
        if "fit" not in r:
            continue
        tw, aw, fit = r["fit"]
        label = f"{r['current_A'] * 1000:.0f} mA"
        axes[0].plot(tw * 1000, aw, ".", markersize=2)
        axes[0].plot(tw * 1000, fit, "-", label=label)
    axes[0].set_xlabel("t ab Sprung [ms]")
    axes[0].set_ylabel("Winkel [deg]")
    axes[0].set_title("Winkel und Parabel-Fit")
    axes[0].legend(loc="best")
    axes[0].grid(True)

    if series is not None:
        current, accel, slope, offset = series
        xs = np.linspace(min(0.0, current.min()), current.max() * 1.1, 50)
        axes[1].plot(current * 1000, accel / DEG, "o", label="Messung")
        axes[1].plot(xs * 1000, (slope * xs + offset) / DEG, "-", label="Gerade")
        axes[1].axhline(0.0, color="grey", linewidth=0.8)
        axes[1].legend(loc="best")
    axes[1].set_xlabel("Strom [mA]")
    axes[1].set_ylabel("Beschleunigung [deg/s^2]")
    axes[1].set_title("a(I): Steigung = Kt/J, Nullstelle = Haltestrom")
    axes[1].grid(True)
    fig.tight_layout()
    plt.show()


def main():
    parser = argparse.ArgumentParser(description="MECH-Messreihe auswerten (Kt/J, Haltestrom, Ke)")
    parser.add_argument("files", nargs="+", help="CSV-Dateien von step_response.py (Wildcards erlaubt)")
    parser.add_argument("--t-start", type=float, default=0.01,
                        help="Fensterbeginn nach dem Sprung in s (Stromanstieg ueberspringen, Standard 0.01)")
    parser.add_argument("--t-end", type=float, help="Fensterende in s (Standard: Messende)")
    parser.add_argument("--max-angle", type=float, default=59.0,
                        help="Samples oberhalb dieses Winkels in deg ignorieren (Standard 59)")
    parser.add_argument("--no-plot", action="store_true")
    args = parser.parse_args()

    paths = []
    for pattern in args.files:
        paths.extend(sorted(glob.glob(pattern)) or [pattern])

    results = []
    for path in paths:
        result = analyze(path, args.t_start, args.t_end, args.max_angle)
        if result.get("type") != "MECH":
            print(f"Hinweis: {path} ist Typ {result.get('type')}, nicht MECH")
        results.append(result)
    results.sort(key=lambda r: r.get("current_A", 0.0))

    print_table(results)
    series = fit_series(results)

    if not args.no_plot:
        try:
            plot(results, series)
        except ImportError:
            print("matplotlib nicht installiert, Plot uebersprungen")
    return 0


if __name__ == "__main__":
    sys.exit(main())

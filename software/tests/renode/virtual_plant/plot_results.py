"""Plottet die Ergebnisse der Renode-Szenarien als PNG (ein Bild je Szenario).

Aufruf: python plot_results.py [<outdir>] [<szenario> ...]
  outdir    Standard: software/build/renode-vp
  szenario  Standard: alle *.plant.csv im outdir
Ergebnis: <outdir>/<szenario>.png. Benoetigt matplotlib.
"""
import csv
import glob
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_OUT = os.path.normpath(os.path.join(HERE, "..", "..", "..", "build", "renode-vp"))


def read_plant(path):
    with open(path, encoding="utf-8") as f:
        f.readline()  # "# vcb-virtual-plant-log v1"
        rows = list(csv.DictReader(f))
    cols = {}
    for k in rows[0].keys() if rows else []:
        vals = []
        for r in rows:
            try:
                vals.append(float(r[k]))
            except (TypeError, ValueError):
                vals.append(float("nan"))
        cols[k] = vals
    cols["t"] = [v * 1e-9 for v in cols.get("t_ns", [])]
    return cols


def read_telemetry(path):
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        rows = [r for r in csv.DictReader(f) if r.get("time_ms", "").lstrip("-").isdigit()]
    cols = {}
    for k in rows[0].keys() if rows else []:
        try:
            cols[k] = [int(r[k]) for r in rows]
        except (TypeError, ValueError):
            pass
    if "time_ms" in cols:
        cols["t"] = [v * 1e-3 for v in cols["time_ms"]]
    return cols


def load_results(outdir):
    path = os.path.join(outdir, "results.json")
    if not os.path.exists(path):
        return {}
    with open(path, encoding="utf-8") as f:
        return {r["scenario"]: r for r in json.load(f)}


def trip_time(p):
    for t, v in zip(p["t"], p.get("supervisor_tripped", [])):
        if v == 1:
            return t
    return None


def plot(outdir, name, result):
    p = read_plant(os.path.join(outdir, name + ".plant.csv"))
    tel = read_telemetry(os.path.join(outdir, name + ".telemetry.csv"))
    if not p.get("t"):
        print("leer: %s" % name)
        return None

    fig, ax = plt.subplots(5, 1, figsize=(12, 13), sharex=True)
    t = p["t"]

    # 1 Winkel
    ax[0].plot(t, [v / 1000 for v in p["angle_mdeg"]], label="Strecke (real)")
    if tel.get("t"):
        ax[0].plot(tel["t"], [v / 1000 for v in tel["angle_mdeg"]], ".", ms=2, label="Firmware gemessen")
        if any(tel.get("position_setpoint_mdeg", [])):
            sp = [v / 1000 if v else float("nan") for v in tel["position_setpoint_mdeg"]]
            ax[0].step(tel["t"], sp, "--", where="post", label="Sollwinkel")
    ax[0].axhspan(42, 60, color="green", alpha=0.05, label="Supervisor-Fenster (42..60)")
    a = [v / 1000 for v in p["angle_mdeg"]]
    ax[0].set_ylim(min(a) - 1.0, max(a) + 1.0)
    ax[0].set_ylabel("Winkel [Grad]")

    # 2 Geschwindigkeit
    # Firmware-Winkel = 51000 - phi*180000/pi -> Vorzeichen der Geschwindigkeit umdrehen
    ax[1].plot(t, [-v * 180 / 3.141592653589793 for v in p["angle_velocity_rad_s"]], label="Strecke (real)")
    if tel.get("t"):
        ax[1].plot(tel["t"], [v / 1000 for v in tel["angle_velocity_mdps"]], ".", ms=2, label="Firmware gefiltert")
    ax[1].set_ylabel("Geschw. [Grad/s]")

    # 3 Strom (Log enthaelt den Strom bereits im Firmware-Vorzeichen)
    ax[2].plot(t, [v * 1000 for v in p["motor_current_A"]], label="Spulenstrom (real)")
    if "current_setpoint_mA" in p:
        ax[2].step(t, p["current_setpoint_mA"], "--", where="post", label="Stromsollwert")
    if tel.get("t"):
        ax[2].plot(tel["t"], tel["current_mA"], ".", ms=2, label="Firmware gemessen")
    ax[2].set_ylabel("Strom [mA]")

    # 4 Stellgroesse
    ax[3].plot(t, p["motor_voltage_V"], label="Spulenspannung")
    ax3b = ax[3].twinx()
    ax3b.plot(t, p["duty_hb1"], color="tab:gray", lw=0.4, alpha=0.5, label="CCR1")
    ax3b.plot(t, p["duty_hb2"], color="tab:brown", lw=0.4, alpha=0.5, label="CCR2")
    ax3b.set_ylabel("CCR [Ticks]")
    ax3b.legend(loc="upper right", fontsize=7)
    ax[3].set_ylabel("Spannung [V]")

    # 5 Zustand
    if "regulator_state" in p:
        ax[4].step(t, p["regulator_state"], where="post", label="regulator_state (3=RUN, 4=ERROR)")
    if "supervisor_tripped" in p:
        ax[4].step(t, p["supervisor_tripped"], where="post", label="supervisor_tripped")
    if "adc_samples_missed" in p:
        ax[4].step(t, p["adc_samples_missed"], where="post", label="adc_samples_missed")
    ax[4].set_ylabel("Zustand")
    ax[4].set_xlabel("Zeit [s]")

    tt = trip_time(p)
    for a in ax:
        a.grid(True, alpha=0.3)
        a.legend(loc="upper left", fontsize=7)
        if tt is not None:
            a.axvline(tt, color="red", lw=1, ls=":")

    status = result.get("status", "?").upper() if result else "?"
    title = "%s  [%s]" % (name, status)
    if result and result.get("description"):
        title += "\n" + result["description"]
    failed = [c for c in (result or {}).get("checks", []) if not c["ok"]]
    if failed:
        title += "\n" + "; ".join(c["name"] for c in failed)[:160]
    if tt is not None:
        events = (result or {}).get("supervisor_latched_events")
        title += "\nTrip bei %.3f s%s" % (tt, "" if events is None else ", Ereignisse 0x%x" % events)
    color = {"PASS": "green", "FAIL": "red", "XFAIL": "darkorange", "XPASS": "red"}.get(status, "black")
    fig.suptitle(title, fontsize=10, color=color)
    fig.tight_layout()
    png = os.path.join(outdir, name + ".png")
    fig.savefig(png, dpi=110)
    plt.close(fig)
    return png


def main():
    outdir = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_OUT
    names = sys.argv[2:] or sorted(os.path.basename(f)[:-len(".plant.csv")]
                                   for f in glob.glob(os.path.join(outdir, "*.plant.csv")))
    results = load_results(outdir)
    for name in names:
        png = plot(outdir, name, results.get(name))
        if png:
            print(png)


if __name__ == "__main__":
    main()

"""Totzeit-Zerlegung aus MECH_OP-Messungen (Stromsprung am Arbeitspunkt, 10 kHz).

Arbeitspaket docs/arbeitspaket-bandbreite-5x.md, Aufgabe 1 (Go/No-Go).

Messung: step_response-App mit STEP_AUTO_MECH_OP = 1 (step_response_config.h),
mitschneiden mit  python step_response.py --port COMx --count 4 --no-plot  -> step_MECH_OP_*.csv
Die Wippe wird am Arbeitspunkt gehalten, dann wird der Strom eingefroren und
springt um +-30/60 mA; Strom und Rohwinkel werden mit 10 kHz aufgezeichnet.

Auswertung je Datei:
  1. Stromregelkreis: Verzug Sollwertsprung -> gemessener Strom
     (t50, t90 und Totzeit eines angepassten PT1 mit Totzeit).
  2. Strom -> Winkel: theta = b * g * i(t - Td) mit g(s) = 1 / (s (s + a1)),
     i = GEMESSENER Strom. Angepasst werden Td, a1 (Raster) und b, Anfangs-
     geschwindigkeit, Offset (linear). Td ist die Laufzeit von Mechanik,
     Winkelsensor und Analogeingang, ohne Abtastung und ohne Stromregler.
  3. Gleiches Modell mit dem SOLLWERT als Eingang -> Td_gesamt (inkl. Stromregler).
  4. Rauschen des Rohwinkels im Vorlauf: 10 kHz, Mittel ueber 1 ms und 10 ms
     (fuer den 1-kHz-Motion-Takt, Aufgabe 5).

Am Ende die Zerlegung der SYSID-Totzeit (22.5 ms bei 100 Hz) und die Prognose
fuer 1 kHz. Kriterium: Td (ohne Abtastung) + Stromregler <= ~5 ms.

    python delay_fit.py step_MECH_OP_*.csv
    python delay_fit.py step_MECH_OP_*.csv --t-end 0.08 --plot
"""

import argparse
import glob
import math
import sys

import numpy as np

from step_response import load

SYSID_T_MS = 22.5          # Totzeit aus sysid_fit.py (07.12., 100 Hz)


def read(path):
    meta, header, rows = load(path)
    col = {name: i for i, name in enumerate(header)}
    d = np.array(rows, dtype=float)
    return meta, {
        "t": d[:, col["t_us"]] / 1e6,
        "cmd": d[:, col["command"]],
        "i": d[:, col["current_mA"]],
        "th": d[:, col["angle_mdeg"]],
    }


def current_loop(s, step):
    """Verzug des Stromreglers: t50/t90 und PT1 mit Totzeit (Raster)."""
    t, i = s["t"], s["i"]
    pre = t < 0
    i0 = float(np.mean(i[pre]))
    post = (t >= 0.02) & (t <= 0.05)
    i1 = float(np.mean(i[post])) if np.any(post) else i0 + step
    span = i1 - i0
    if abs(span) < 1e-6:
        return None
    y = (i - i0) / span

    def first(level):
        idx = np.nonzero((t >= 0) & (y >= level))[0]
        return float(t[idx[0]]) if len(idx) else float("nan")

    best = None
    sel = (t >= -0.002) & (t <= 0.02)
    for td in np.arange(0.0, 0.004, 0.0001):
        for tau in np.geomspace(5e-5, 5e-3, 40):
            m = np.where(t >= td, 1.0 - np.exp(-(t - td) / tau), 0.0)
            err = float(np.sum((y[sel] - m[sel]) ** 2))
            if best is None or err < best[0]:
                best = (err, td, tau)
    return {"i0": i0, "i1": i1, "t50": first(0.5), "t90": first(0.9), "td": best[1], "tau": best[2],
            "equiv_ms": (best[1] + best[2]) * 1000.0}


def fit_angle(s, u, t_end):
    """theta(t) = c0 + v0 * g(t) + b * (g * u)(t - Td), g = (1 - exp(-a1 t)) / a1.
    c0 und v0 kommen aus dem Vorlauf (freie Wippe, konstanter Strom) und sind
    fest: frei angepasst wuerde v0 einen Teil der Totzeit schlucken."""
    t, th = s["t"], s["th"]
    dt = float(np.median(np.diff(t)))
    pre = t < 0
    v0, c_at0 = np.polyfit(t[pre], th[pre], 1)          # mdeg/s, mdeg bei t = 0
    sel = t <= t_end
    tt = t[sel] - t[0]
    t_rel = t[sel]
    y = th[sel]
    uu = u[sel]
    best = None
    for a1 in np.geomspace(2.0, 80.0, 40):
        g = (1.0 - np.exp(-a1 * tt)) / a1
        resp = np.convolve(uu, g)[:len(uu)] * dt
        # freie Bewegung aus dem Vorlauf, ab t = 0 mit Daempfung a1
        free = np.where(t_rel < 0, c_at0 + v0 * t_rel,
                        c_at0 + v0 * (1.0 - np.exp(-a1 * np.maximum(t_rel, 0.0))) / a1)
        yr = y - free
        for td in np.arange(0.0, 0.03, 0.0001):
            shifted = np.interp(tt - td, tt, resp, left=0.0)
            den = float(shifted @ shifted)
            if den <= 0.0:
                continue
            b = float(shifted @ yr) / den
            r = yr - b * shifted
            err = float(r @ r)
            if best is None or err < best[0]:
                best = (err, a1, td, b, free + b * shifted)
    err, a1, td, b, model = best
    return {"a1": a1, "td": td, "b": b, "v0": v0, "rms": math.sqrt(err / len(y)),
            "t": t_rel, "model": model}


def angle_noise(s):
    """Rauschen im Vorlauf nach Abzug einer Geraden: 10 kHz, 1-ms- und 10-ms-Mittel."""
    t, th = s["t"], s["th"]
    pre = t < 0
    x, y = t[pre], th[pre]
    if len(y) < 20:
        return None
    r = y - np.polyval(np.polyfit(x, y, 1), x)
    out = {"10kHz": float(np.std(r))}
    for name, n in (("1ms", 10), ("10ms", 100)):
        m = len(r) // n
        # Mindestens 8 Bloecke: bei 20 ms Vorlauf gibt es nur 2 Bloecke zu
        # 10 ms, die nach Abzug der Geraden immer ~0 ergeben. Ersatzweise
        # aus dem 1-ms-Wert hochgerechnet (gilt nur fuer weisses Rauschen).
        out[name] = float(np.std(r[:m * n].reshape(m, n).mean(axis=1))) if m >= 8 else float("nan")
    if not math.isfinite(out["10ms"]) and math.isfinite(out["1ms"]):
        out["10ms_white"] = out["1ms"] / math.sqrt(10.0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--t-end", type=float, default=0.10, help="Ende des Fit-Fensters in s")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    paths = sorted({p for pattern in args.files for p in glob.glob(pattern)})
    if not paths:
        print("keine Dateien")
        return 1

    results = []
    for path in paths:
        try:
            meta, s = read(path)
        except KeyError as e:
            print(f"\n{path}: uebersprungen, Spalte {e} fehlt (keine Step-Response-Datei)")
            continue
        step = float(meta.get("step", 0))
        print(f"\n{path}: type={meta.get('type')} status={meta.get('status')} base={meta.get('base')} mA "
              f"step={step:+.0f} mA, Arbeitspunkt {meta.get('op_setpoint_mdeg', '?')} mdeg, "
              f"Kp_i={meta.get('current_kp_q16')}")
        if meta.get("type") != "MECH_OP":
            print("  Hinweis: kein MECH_OP (Sprung vom Anschlag mit Haftreibung) - Td ist dann zu gross")
        cl = current_loop(s, step)
        if cl:
            print(f"  Stromregler: t50 {cl['t50']*1000:.2f} ms, t90 {cl['t90']*1000:.2f} ms, "
                  f"PT1+Td: Td {cl['td']*1000:.2f} ms, tau {cl['tau']*1000:.2f} ms "
                  f"(Ersatztotzeit {cl['equiv_ms']:.2f} ms)")
        u_meas = s["i"] - float(np.mean(s["i"][s["t"] < 0]))
        u_cmd = s["cmd"] - float(np.mean(s["cmd"][s["t"] < 0]))
        fm = fit_angle(s, u_meas, args.t_end)
        fc = fit_angle(s, u_cmd, args.t_end)
        print(f"  Strom (gemessen) -> Winkel: Td {fm['td']*1000:.1f} ms, b {fm['b']:.0f} deg/s^2/A, "
              f"a1 {fm['a1']:.1f} 1/s, Restfehler {fm['rms']:.0f} mdeg rms")
        print(f"  Sollwert -> Winkel:          Td {fc['td']*1000:.1f} ms, b {fc['b']:.0f}, a1 {fc['a1']:.1f}")
        nz = angle_noise(s)
        if nz:
            ten = (f"{nz['10ms']:.1f} (10 ms)" if math.isfinite(nz["10ms"]) else
                   f"~{nz.get('10ms_white', float('nan')):.1f} (10 ms, aus 1 ms hochgerechnet, Vorlauf zu kurz)")
            print(f"  Winkelrauschen: {nz['10kHz']:.1f} mdeg rms (10 kHz), {nz['1ms']:.1f} (1 ms), {ten}")
        # Gueltigkeit: Td am Rasterrand (0 / 30 ms) heisst, der Fit hat kein
        # Minimum gefunden. Wechselt der Spulenstrom das Vorzeichen, kehrt
        # die Spulenkraft um (Spiel in der Ankopplung?) - das ist keine
        # Laufzeit, sondern eine Nichtlinearitaet und wird getrennt gezaehlt.
        i_pre = float(np.mean(s["i"][s["t"] < 0]))
        i_post = float(np.mean(s["i"][(s["t"] >= 0.005) & (s["t"] <= 0.05)]))
        crossing = i_pre * i_post < 0.0
        at_edge = fm["td"] >= 0.0295 or fc["td"] >= 0.0295
        ok = not crossing and not at_edge
        if crossing:
            print(f"  ACHTUNG: Strom wechselt das Vorzeichen ({i_pre:.0f} -> {i_post:.0f} mA) - "
                  "nicht in der Totzeit-Zusammenfassung")
        elif at_edge:
            print("  ACHTUNG: Td am Rand des Suchbereichs (30 ms) - Fit ungueltig, nicht in der Zusammenfassung")
        results.append((path, meta, s, cl, fm, fc, nz, ok))

    if not results:
        return 1
    valid = [r for r in results if r[7]]
    print(f"\nZusammenfassung (Mittel ueber {len(valid)} von {len(results)} Dateien, ohne Nulldurchgang):")
    if not valid:
        print("  keine gueltige Messung - Spruenge ohne Vorzeichenwechsel des Stroms messen")
        return 1
    td_m = np.array([r[4]["td"] for r in valid]) * 1000.0
    td_c = np.array([r[5]["td"] for r in valid]) * 1000.0
    cl_eq = np.array([r[3]["equiv_ms"] for r in results if r[3]])
    print(f"  Strom -> Winkel (Mechanik + Sensor):  {td_m.mean():5.1f} ms  (Streuung {td_m.std():.1f})")
    print(f"  Stromregler (Ersatztotzeit):          {cl_eq.mean() if len(cl_eq) else float('nan'):5.1f} ms")
    print(f"  Sollwert -> Winkel gesamt:            {td_c.mean():5.1f} ms")
    rest = SYSID_T_MS - 10.0 - td_c.mean()
    print(f"\n  SYSID (100 Hz): {SYSID_T_MS} ms = Blockmittel 5 + Halteglied/Takt 5 + Sollwert->Winkel "
          f"{td_c.mean():.1f} + Rest {rest:+.1f} ms")
    forecast = 1.0 + td_c.mean()
    print(f"  Prognose 1 kHz: Blockmittel 0.5 + Takt 0.5 + {td_c.mean():.1f} = {forecast:.1f} ms "
          f"-> {'GO (<= 5 ms)' if forecast <= 5.0 else ('GRENZWERTIG (5..7 ms)' if forecast <= 7.0 else 'NO-GO (> 7 ms)')}")
    if abs(rest) > 3.0:
        print("  Der Rest ist gross: die SYSID-Totzeit enthaelt nicht modellierte Dynamik (Resonanzen, "
              "Modell nur bis 7 Hz) - Aufgabe 2 (SYSID bis 100 Hz) klaert das.")

    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, sharex=True)
        for path, meta, s, cl, fm, fc, nz, ok in results:
            th0 = float(np.mean(s["th"][s["t"] < 0]))
            line, = ax[0].plot(s["t"] * 1000, s["th"] - th0, lw=0.6, label=f"{meta.get('step')} mA")
            ax[0].plot(fm["t"] * 1000, fm["model"] - th0, color=line.get_color(), lw=1.5)
            ax[1].plot(s["t"] * 1000, s["i"], lw=0.6, color=line.get_color())
            ax[1].plot(s["t"] * 1000, s["cmd"], lw=1.0, ls="--", color=line.get_color())
        ax[0].set_ylabel("Winkel - Vorlauf [mdeg]")
        ax[0].legend()
        ax[1].set_ylabel("Strom / Sollwert [mA]")
        ax[1].set_xlabel("t [ms]")
        plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())

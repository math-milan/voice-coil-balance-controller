"""Erzeugt die Multisinus-Tabelle fuer den SYSID-Versuch (Firmware).

Periodisches Anregungssignal mit N Samples je Periode bei fs = MOTION_FS_HZ
(Motion-Takt, Default 1 kHz). Angeregt werden logarithmisch verteilte FFT-Bins
zwischen fmin und fmax, alle mit gleicher Amplitude und Schroeder-Phasen
(niedriger Crestfaktor). Die Tabelle ist auf +-32767 normiert; die Firmware
skaliert sie mit der Amplitude in mA (= Spitzenwert).

    python gen_multisine.py -o ../software/Core/Includes/application/sysid_multisine_table.h
    python gen_multisine.py --fs 1000 --n 1000 --fmin 1 --fmax 30   (1-Hz-Raster, 1 Periode)

Default (docs/arbeitspaket-bandbreite-5x-code.md C7): fs 1000 Hz, N 500
(0.5 s, 2-Hz-Raster) bis 100 Hz; 12-KB-Puffer = 3 Perioden.

sysid_fit.py braucht die Tabelle nicht: es erkennt die angeregten Bins aus
der aufgezeichneten Anregung.
"""

import argparse
import math
import sys

import numpy as np

def excited_bins(fs, n, f_min, f_max, n_lines):
    df = fs / n
    k_min = max(1, int(round(f_min / df)))
    k_max = min(n // 2 - 1, int(round(f_max / df)))
    bins = sorted({int(round(k)) for k in np.geomspace(k_min, k_max, n_lines)})
    return bins


def multisine(bins, N):
    t = np.arange(N)
    x = np.zeros(N)
    count = len(bins)
    for i, k in enumerate(bins, start=1):
        phase = -math.pi * i * (i - 1) / count     # Schroeder
        x += np.cos(2.0 * math.pi * k * t / N + phase)

    # Crestfaktor senken: abwechselnd Spitzen kappen und das Spektrum
    # wieder auf die angeregten Linien mit gleicher Amplitude zurueckzwingen.
    mask = np.zeros(N // 2 + 1, dtype=bool)
    mask[bins] = True
    best = x.copy()
    for _ in range(300):
        limit = 0.8 * np.max(np.abs(x))
        spec = np.fft.rfft(np.clip(x, -limit, limit))
        spec[~mask] = 0.0
        spec[mask] = np.exp(1j * np.angle(spec[mask]))
        x = np.fft.irfft(spec, N)
        if crest(x) < crest(best):
            best = x.copy()
    return best / np.max(np.abs(best))


def crest(x):
    return np.max(np.abs(x)) / np.sqrt(np.mean(x ** 2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fs", type=float, default=1000.0, help="Abtastrate = MOTION_FS_HZ")
    ap.add_argument("--n", type=int, default=500, help="Samples je Periode")
    ap.add_argument("--fmin", type=float, default=2.0, help="tiefste Linie in Hz")
    ap.add_argument("--fmax", type=float, default=100.0, help="hoechste Linie in Hz")
    ap.add_argument("--lines", type=int, default=40, help="Anzahl Linien (log. verteilt, vor Duplikaten)")
    ap.add_argument("-o", "--output", help="Header-Datei (sonst stdout)")
    args = ap.parse_args()

    fs, N = args.fs, args.n
    bins = excited_bins(fs, N, args.fmin, args.fmax, args.lines)
    x = np.round(multisine(bins, N) * 32767.0).astype(int)
    crest = 1.0 / np.sqrt(np.mean((x / 32767.0) ** 2))
    out = open(args.output, "w", encoding="utf-8", newline="\n") if args.output else sys.stdout
    out.write("/* Automatisch erzeugt von tools/gen_multisine.py - nicht von Hand aendern.\n")
    out.write(f" * python gen_multisine.py --fs {fs:g} --n {N} --fmin {args.fmin:g} --fmax {args.fmax:g} --lines {args.lines} */\n")
    out.write("#ifndef SYSID_MULTISINE_TABLE_H_\n#define SYSID_MULTISINE_TABLE_H_\n\n")
    out.write("#include <stdint.h>\n\n")
    out.write(f"/* fs = {fs:g} Hz, N = {N}, {len(bins)} Linien {bins[0] * fs / N:g}..{bins[-1] * fs / N:g} Hz,\n")
    out.write(f" * Schroeder-Phasen + Clipping-Optimierung, Crestfaktor {crest:.2f}.\n")
    out.write(f" * Bins: {', '.join(str(b) for b in bins)} */\n")
    out.write(f"#define SYSID_MULTISINE_FS_HZ  {int(round(fs))}U\n")
    out.write(f"#define SYSID_MULTISINE_PERIOD {N}U\n\n")
    out.write("static const int16_t sysid_multisine_table[SYSID_MULTISINE_PERIOD] = {\n")
    for i in range(0, N, 10):
        out.write("    " + ", ".join(f"{v:6d}" for v in x[i:i + 10]) + ",\n")
    out.write("};\n\n#endif /* SYSID_MULTISINE_TABLE_H_ */\n")
    if out is not sys.stdout:
        out.close()


if __name__ == "__main__":
    main()

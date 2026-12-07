"""Erzeugt die Multisinus-Tabelle fuer den SYSID-Versuch (Firmware).

Periodisches Anregungssignal mit N Samples je Periode bei fs = 100 Hz
(Motion-Takt). Angeregt werden logarithmisch verteilte FFT-Bins zwischen
F_MIN und F_MAX, alle mit gleicher Amplitude und Schroeder-Phasen
(niedriger Crestfaktor). Die Tabelle ist auf +-32767 normiert; die Firmware
skaliert sie mit der Amplitude in mA (= Spitzenwert).

    python gen_multisine.py > ../software/Core/Includes/application/sysid_multisine_table.h

sysid_fit.py braucht die Tabelle nicht: es erkennt die angeregten Bins aus
der aufgezeichneten Anregung.
"""

import math
import sys

import numpy as np

FS_HZ = 100.0
N = 200           # 2 s je Periode -> Frequenzaufloesung 0.5 Hz
F_MIN = 0.5
F_MAX = 40.0
N_LINES = 32


def excited_bins():
    df = FS_HZ / N
    k_min = max(1, int(round(F_MIN / df)))
    k_max = int(round(F_MAX / df))
    bins = sorted({int(round(k)) for k in np.geomspace(k_min, k_max, N_LINES)})
    return bins


def multisine(bins):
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
    bins = excited_bins()
    x = np.round(multisine(bins) * 32767.0).astype(int)
    crest = 1.0 / np.sqrt(np.mean((x / 32767.0) ** 2))
    out = sys.stdout
    out.write("/* Automatisch erzeugt von tools/gen_multisine.py - nicht von Hand aendern. */\n")
    out.write("#ifndef SYSID_MULTISINE_TABLE_H_\n#define SYSID_MULTISINE_TABLE_H_\n\n")
    out.write("#include <stdint.h>\n\n")
    out.write(f"/* fs = {FS_HZ:g} Hz, N = {N}, {len(bins)} Linien {bins[0] * FS_HZ / N:g}..{bins[-1] * FS_HZ / N:g} Hz,\n")
    out.write(f" * Schroeder-Phasen + Clipping-Optimierung, Crestfaktor {crest:.2f}.\n")
    out.write(f" * Bins: {', '.join(str(b) for b in bins)} */\n")
    out.write(f"#define SYSID_MULTISINE_PERIOD {N}U\n\n")
    out.write("static const int16_t sysid_multisine_table[SYSID_MULTISINE_PERIOD] = {\n")
    for i in range(0, N, 10):
        out.write("    " + ", ".join(f"{v:6d}" for v in x[i:i + 10]) + ",\n")
    out.write("};\n\n#endif /* SYSID_MULTISINE_TABLE_H_ */\n")


if __name__ == "__main__":
    main()

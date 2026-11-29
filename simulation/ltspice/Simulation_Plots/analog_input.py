import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# Einstellungen
# ==========================================

filename = "sim//analog_input_stage.txt"

# Gemeinsame Eingangsspannungsachse
vin_grid = np.linspace(0, 5, 501)

# ==========================================
# LTspice-Daten einlesen
# ==========================================

runs = {}
current_run = 0

with open(filename, "r") as file:
    for line in file:

        line = line.strip()

        if not line:
            continue

        # Neuen Monte-Carlo-Step erkennen
        if line.startswith("Step Information"):
            current_run += 1
            runs[current_run] = []
            continue

        parts = line.split()

        # Nur numerische Datenzeilen übernehmen
        if len(parts) >= 4:
            try:
                values = [float(x) for x in parts[:4]]
                if current_run > 0:
                    runs[current_run].append(values)
            except ValueError:
                continue

# ==========================================
# Daten auf gemeinsame Vin-Achse interpolieren
# ==========================================

all_outputs = []

for run_id, values in runs.items():

    values = np.array(values)

    if len(values) < 2:
        continue

    vin = values[:, 2]
    vout = values[:, 1]

    # Nach Eingangsspannung sortieren
    sort_idx = np.argsort(vin)
    vin = vin[sort_idx]
    vout = vout[sort_idx]

    # Doppelte x-Werte entfernen
    vin_unique, unique_idx = np.unique(vin, return_index=True)
    vout_unique = vout[unique_idx]

    # Nur Runs verwenden, die den gesamten Bereich abdecken
    if vin_unique[0] > 0 or vin_unique[-1] < 5:
        continue

    vout_interp = np.interp(vin_grid, vin_unique, vout_unique)

    all_outputs.append(vout_interp)

all_outputs = np.array(all_outputs)

# ==========================================
# Statistische Auswertung
# ==========================================

vout_mean = np.mean(all_outputs, axis=0)
vout_min = np.min(all_outputs, axis=0)
vout_max = np.max(all_outputs, axis=0)

vout_5 = np.percentile(all_outputs, 5, axis=0)
vout_95 = np.percentile(all_outputs, 95, axis=0)

# Sollkennlinie
vout_ideal = 0.6 * vin_grid + 0.15

# Abweichung in mV
error = (all_outputs - vout_ideal) * 1000
error_mean = np.mean(error, axis=0)
error_5 = np.percentile(error, 5, axis=0)
error_95 = np.percentile(error, 95, axis=0)

# ==========================================
# Ergebnisse ausgeben
# ==========================================

print("--------------------------------------")
print("Monte-Carlo-Auswertung")
print("--------------------------------------")
print(f"Erkannte Runs: {len(all_outputs)}")

print(f"Mittlere Abweichung: {np.mean(error_mean):.3f} mV")
print(f"Max. positive Abweichung: {np.max(error):.3f} mV")
print(f"Max. negative Abweichung: {np.min(error):.3f} mV")

print("--------------------------------------")

# ==========================================
# Plot 1: Übertragungskennlinie
# ==========================================

fig, (ax1, ax2) = plt.subplots(
    2, 1,
    figsize=(11, 9),
    sharex=True,
    gridspec_kw={"height_ratios": [2, 1]}
)

# Alle Monte-Carlo-Runs
for output in all_outputs:
    ax1.plot(vin_grid, output,
             color="gray",
             alpha=0.15,
             linewidth=0.8)

# 5-95-%-Bereich
ax1.fill_between(
    vin_grid, vout_5, vout_95,
    alpha=0.2,
    label="5–95 % Streubereich"
)

# Mittelwert
ax1.plot(
    vin_grid, vout_mean,
    linewidth=2.5,
    label="Mittelwert"
)

# Ideale Sollkennlinie
ax1.plot(
    vin_grid, vout_ideal,
    linestyle="--",
    linewidth=2,
    label="Sollkennlinie"
)

ax1.set_ylabel("Ausgangsspannung [V]")
ax1.set_title("Monte-Carlo-Auswertung der 0–5-V-Eingangsstufe")
ax1.grid(True, linestyle="--", alpha=0.5)
ax1.legend()

# ==========================================
# Plot 2: Abweichung von der Sollkennlinie
# ==========================================

ax2.fill_between(
    vin_grid, error_5, error_95,
    alpha=0.2,
    label="5–95 % Streubereich"
)

ax2.plot(
    vin_grid, error_mean,
    linewidth=2,
    label="Mittlere Abweichung"
)

ax2.axhline(0, color="black", linestyle="--", linewidth=1)

ax2.set_xlabel("Eingangsspannung [V]")
ax2.set_ylabel("Abweichung [mV]")
ax2.grid(True, linestyle="--", alpha=0.5)
ax2.legend()

plt.tight_layout()
plt.savefig("Monte_Carlo_Analog_Input.png", dpi=300)
plt.show()
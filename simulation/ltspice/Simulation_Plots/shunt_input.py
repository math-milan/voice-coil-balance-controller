import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# Einstellungen
# ==========================================

filename = "sim//Shuntmessung.txt"

# ==========================================
# Daten einlesen und Runs erkennen
# ==========================================

runs = {}
current_run = 0

with open(filename, "r") as file:
    for line in file:

        line = line.strip()

        if not line:
            continue

        if line.startswith("Step Information"):
            current_run += 1
            runs[current_run] = []
            continue

        parts = line.split()

        if len(parts) >= 4:
            try:
                values = [float(x) for x in parts[:4]]

                if current_run > 0:
                    runs[current_run].append(values)

            except ValueError:
                continue

# ==========================================
# Runs aufbereiten
# ==========================================

all_runs = []

for run_id, values in runs.items():

    values = np.array(values)

    if len(values) < 2:
        continue

    time = values[:, 0]
    vout = values[:, 1]
    vout_ideal = values[:, 2]
    current = values[:, 3]

    # Daten bei t = 0 entfernen
    mask = time > 0

    time = time[mask]
    vout = vout[mask]
    vout_ideal = vout_ideal[mask]
    current = current[mask]

    if len(time) < 2:
        continue

    # Nach Shunt-Strom sortieren
    sort_idx = np.argsort(current)

    current = current[sort_idx]
    vout = vout[sort_idx]
    vout_ideal = vout_ideal[sort_idx]

    # Doppelte Stromwerte entfernen
    current_unique, unique_idx = np.unique(
        current,
        return_index=True
    )

    vout = vout[unique_idx]
    vout_ideal = vout_ideal[unique_idx]

    if len(current_unique) < 2:
        continue

    all_runs.append((
        current_unique,
        vout,
        vout_ideal
    ))

# ==========================================
# Gemeinsame Stromachse bestimmen
# ==========================================

if len(all_runs) == 0:
    raise ValueError("Keine gültigen Monte-Carlo-Runs gefunden!")

# Gemeinsamer Strombereich aller Runs
current_start = max(run[0][0] for run in all_runs)
current_end = min(run[0][-1] for run in all_runs)

current_grid = np.linspace(
    current_start,
    current_end,
    1000
)

all_outputs = []
all_ideal = []

for current, vout, vout_ideal in all_runs:

    output_interp = np.interp(
        current_grid,
        current,
        vout
    )

    ideal_interp = np.interp(
        current_grid,
        current,
        vout_ideal
    )

    all_outputs.append(output_interp)
    all_ideal.append(ideal_interp)

all_outputs = np.array(all_outputs)
all_ideal = np.array(all_ideal)

print(f"Verwendete Runs: {len(all_outputs)}")
print(f"Strombereich: {current_start:.3f} A bis {current_end:.3f} A")

# ==========================================
# Statistische Auswertung
# ==========================================

# Ausgangsspannung
vout_mean = np.mean(all_outputs, axis=0)

vout_min = np.min(all_outputs, axis=0)
vout_max = np.max(all_outputs, axis=0)

vout_5 = np.percentile(all_outputs, 5, axis=0)
vout_95 = np.percentile(all_outputs, 95, axis=0)

ideal_mean = np.mean(all_ideal, axis=0)

# Abweichung von der idealen Kennlinie in mV
error = (all_outputs - all_ideal) * 1000

error_mean = np.mean(error, axis=0)
error_min = np.min(error, axis=0)
error_max = np.max(error, axis=0)

error_5 = np.percentile(error, 5, axis=0)
error_95 = np.percentile(error, 95, axis=0)

# ==========================================
# Ergebnisse
# ==========================================

print("--------------------------------------")
print("Monte-Carlo-Auswertung")
print("--------------------------------------")

print(f"Erkannte Runs: {len(all_outputs)}")

print(f"Max. positive Abweichung: {np.max(error):.3f} mV")
print(f"Max. negative Abweichung: {np.min(error):.3f} mV")

print(f"Mittlere Abweichung: {np.mean(error_mean):.3f} mV")

print("--------------------------------------")

# ==========================================
# Plot 1: Übertragungskennlinie
# ==========================================

fig, (ax1, ax2) = plt.subplots(
    2, 1,
    figsize=(12, 9),
    sharex=True,
    gridspec_kw={"height_ratios": [2, 1]}
)

# Einzelne Monte-Carlo-Runs
for output in all_outputs:
    ax1.plot(
        current_grid,
        output,
        color="gray",
        alpha=0.15,
        linewidth=0.8
    )

# Streubereich 5-95 %
ax1.fill_between(
    current_grid,
    vout_5,
    vout_95,
    alpha=0.2,
    label="5–95 % Streubereich"
)

# Mittelwert
ax1.plot(
    current_grid,
    vout_mean,
    linewidth=2.5,
    label="Mittelwert"
)

# Sollkennlinie
ax1.plot(
    current_grid,
    ideal_mean,
    linestyle="--",
    linewidth=2,
    label="Sollkennlinie"
)

ax1.set_ylabel("Ausgangsspannung [V]")
ax1.set_title("Monte-Carlo-Auswertung – Shunt-Eingangsstufe")
ax1.grid(True, linestyle="--", alpha=0.5)
ax1.legend()

# ==========================================
# Plot 2: Abweichung über Shunt-Strom
# ==========================================

ax2.fill_between(
    current_grid,
    error_5,
    error_95,
    alpha=0.2,
    label="5–95 % Streubereich"
)

ax2.plot(
    current_grid,
    error_mean,
    linewidth=2,
    label="Mittlere Abweichung"
)

ax2.axhline(
    0,
    color="black",
    linestyle="--",
    linewidth=1
)

ax2.set_xlabel("Shunt-Strom [A]")
ax2.set_ylabel("Abweichung [mV]")
ax2.grid(True, linestyle="--", alpha=0.5)
ax2.legend()

plt.tight_layout()

plt.savefig(
    "Monte_Carlo_Input_Inverting.png",
    dpi=300
)

plt.show()
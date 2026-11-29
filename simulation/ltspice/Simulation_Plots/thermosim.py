
import numpy as np
import matplotlib.pyplot as plt

# =====================================================
# 1. EINSTELLUNGEN
# =====================================================

FILE_NAME = "sim//ThermoSim.txt"

DPI = 300

# Simulationsdauer
SIMULATION_END = 2000  # Sekunden

# =====================================================
# 2. DATEN EINLESEN
# =====================================================

data = np.loadtxt(FILE_NAME, skiprows=1)

time = data[:, 0]

T_ambient = data[:, 1]
T_case = data[:, 2]
T_heatsink = data[:, 3]
T_junction = data[:, 4]
T_interface = data[:, 5]

print("\n======================================")
print("THERMISCHE SIMULATION - AUSWERTUNG")
print("======================================")

print(f"Simulationsdauer: {time[-1]:.2f} s")
print(f"Anzahl Datenpunkte: {len(time)}")

# =====================================================
# 3. TEMPERATURVERLÄUFE
# =====================================================

fig, ax = plt.subplots(figsize=(12, 7))

ax.plot(time, T_ambient, label="Ambient", linewidth=2)
ax.plot(time, T_case, label="Case", linewidth=2)
ax.plot(time, T_heatsink, label="Heatsink", linewidth=2)
ax.plot(time, T_junction, label="Junction", linewidth=2)
ax.plot(time, T_interface, label="Thermal Interface", linewidth=2)

ax.set_xlabel("Time [s]", fontsize=13)
ax.set_ylabel("Temperature [°C]", fontsize=13)

ax.set_title("Thermal Simulation - Temperature vs. Time",
             fontsize=15)

ax.set_xlim(0, SIMULATION_END)
ax.set_ylim(15, 50)
ax.grid(True, linestyle="--", alpha=0.5)
ax.legend(fontsize=11)

plt.tight_layout()
plt.savefig("thermal_temperature_overview.png",
            dpi=DPI, bbox_inches="tight")
plt.show()

# =====================================================
# 4. TEMPERATURDIFFERENZEN ZUR UMGEBUNG
# =====================================================

delta_case = T_case - T_ambient
delta_heatsink = T_heatsink - T_ambient
delta_junction = T_junction - T_ambient
delta_interface = T_interface - T_ambient

fig, ax = plt.subplots(figsize=(12, 7))

ax.plot(time, delta_case, label="Case - Ambient")
ax.plot(time, delta_heatsink, label="Heatsink - Ambient")
ax.plot(time, delta_junction, label="Junction - Ambient")
ax.plot(time, delta_interface, label="Interface - Ambient")

ax.set_xlabel("Time [s]", fontsize=13)
ax.set_ylabel("Temperature Rise [K]", fontsize=13)

ax.set_title("Thermal Temperature Rise", fontsize=15)

ax.set_xlim(0, SIMULATION_END)

ax.grid(True, linestyle="--", alpha=0.5)
ax.legend()

plt.tight_layout()
plt.savefig("thermal_temperature_rise.png",
            dpi=DPI, bbox_inches="tight")
plt.show()

# =====================================================
# 5. DETAILPLOT DER JUNCTION-TEMPERATUR
# =====================================================

fig, ax = plt.subplots(figsize=(12, 6))

ax.plot(time, T_junction,
        color="red",
        linewidth=2,
        label="Junction Temperature")

ax.set_xlabel("Time [s]", fontsize=13)
ax.set_ylabel("Temperature [°C]", fontsize=13)

ax.set_title("MOSFET Junction Temperature", fontsize=15)

ax.set_xlim(0, SIMULATION_END)

ax.grid(True, linestyle="--", alpha=0.5)
ax.legend()

plt.tight_layout()
plt.savefig("junction_temperature.png",
            dpi=DPI, bbox_inches="tight")
plt.show()

# =====================================================
# 6. STATISTISCHE AUSWERTUNG
# =====================================================

signals = {
    "Ambient": T_ambient,
    "Case": T_case,
    "Heatsink": T_heatsink,
    "Junction": T_junction,
    "Thermal Interface": T_interface
}

print("\n======================================")
print("TEMPERATURAUSWERTUNG")
print("======================================")

for name, signal in signals.items():

    max_temp = np.max(signal)
    min_temp = np.min(signal)
    final_temp = signal[-1]

    max_index = np.argmax(signal)
    max_time = time[max_index]

    print(f"\n{name}:")
    print(f"  Minimum:       {min_temp:.3f} °C")
    print(f"  Maximum:       {max_temp:.3f} °C")
    print(f"  Endtemperatur: {final_temp:.3f} °C")
    print(f"  Maximum bei:   {max_time:.3f} s")

# =====================================================
# 7. ERREICHEN VON 90 % DER END-TEMPERATURERHÖHUNG
# =====================================================

print("\n======================================")
print("THERMISCHE ANTWORTZEIT")
print("======================================")

for name, signal in signals.items():

    # Temperaturerhöhung gegenüber Anfangstemperatur
    rise = signal - signal[0]

    target = 0.9 * rise[-1]

    indices = np.where(rise >= target)[0]

    if len(indices) > 0:
        t90 = time[indices[0]]
        print(f"{name}: t90 = {t90:.3f} s")
    else:
        print(f"{name}: 90 % nicht erreicht")

# =====================================================
# 8. FERTIG
# =====================================================

print("\n======================================")
print("AUSWERTUNG ABGESCHLOSSEN")
print("======================================")

print("Erstellte Grafiken:")
print("1: thermal_temperature_overview.png")
print("2: thermal_temperature_rise.png")
print("3: junction_temperature.png")

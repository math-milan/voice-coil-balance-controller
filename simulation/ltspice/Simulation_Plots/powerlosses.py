import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# Daten einlesen
# ==========================================

data = np.loadtxt("sim//powerlosses.txt", skiprows=1)

time = data[:, 0]
time_ms = time * 1e3

# Absolutwerte der fünf Verlustleistungen
P1 = np.abs(data[:, 1])
P2 = np.abs(data[:, 2])
P3 = np.abs(data[:, 3])
P4 = np.abs(data[:, 4])
P5 = np.abs(data[:, 5])

# ==========================================
# Durchschnittliche Verlustleistung berechnen
# ==========================================

T = time[-1] - time[0]

P1_avg = np.trapezoid(P1, time) / T
P2_avg = np.trapezoid(P2, time) / T
P3_avg = np.trapezoid(P3, time) / T
P4_avg = np.trapezoid(P4, time) / T
P5_avg = np.trapezoid(P5, time) / T

# ==========================================
# Ergebnisse ausgeben
# ==========================================

print("Durchschnittliche Verlustleistungen:")
print(f"P1: {P1_avg:.6f} W")
print(f"P2: {P2_avg:.6f} W")
print(f"P3: {P3_avg:.6f} W")
print(f"P4: {P4_avg:.6f} W")
print(f"P5: {P5_avg:.6f} W")

# ==========================================
# Plot
# ==========================================

plt.figure(figsize=(12, 7))

plt.plot(time_ms, P1, label=f"P1 | P_avg = {P1_avg:.4f} W")
plt.plot(time_ms, P2, label=f"P2 | P_avg = {P2_avg:.4f} W")
plt.plot(time_ms, P3, label=f"P3 | P_avg = {P3_avg:.4f} W")
plt.plot(time_ms, P4, label=f"P4 | P_avg = {P4_avg:.4f} W")
plt.plot(time_ms, P5, label=f"P5 | P_avg = {P5_avg:.4f} W")

plt.xlabel("Zeit [ms]", fontsize=13)
plt.ylabel("Verlustleistung [W]", fontsize=13)
plt.title("Verlustleistungen und durchschnittliche Verlustleistung",
          fontsize=15)

plt.xlim(0, 10)
plt.grid(True, linestyle="--", alpha=0.6)
plt.legend(fontsize=10)

plt.tight_layout()
plt.savefig("Durchschnittliche_Verlustleistung.png", dpi=300)
plt.show()
import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# Daten einlesen
# ==========================================

data = np.loadtxt("sim//capacitor.txt", skiprows=1)

time = data[:, 0]

V_C1 = data[:, 1]
I_C1 = data[:, 2]

time_us = time * 1e6

# ==========================================
# RMS-Strom über die gesamten 10 ms
# ==========================================

T = time[-1] - time[0]

I_rms = np.sqrt(
    np.trapezoid(I_C1**2, time) / T
)

print("----------------------------------")
print(f"RMS-Strom über 10 ms: {I_rms:.6f} A")
print("----------------------------------")

# ==========================================
# Daten auf erste 200 µs begrenzen
# ==========================================

mask = time_us <= 200

# ==========================================
# Plot 1: Spannung über 200 µs
# ==========================================

plt.figure(figsize=(12, 6))

plt.plot(time_us[mask], V_C1[mask],
         linewidth=1.2,
         label="Spannung V(C1)")

plt.xlabel("Zeit [µs]", fontsize=13)
plt.ylabel("Spannung [V]", fontsize=13)
plt.title("Kondensatorspannung", fontsize=15)

plt.xlim(0, 200)
plt.grid(True, linestyle="--", alpha=0.6)
plt.legend()

plt.tight_layout()
plt.savefig("Spannung_200us.png", dpi=300)
plt.show()

# ==========================================
# Plot 2: Strom über 200 µs
# ==========================================

plt.figure(figsize=(12, 6))

plt.plot(time_us[mask], I_C1[mask],
         linewidth=1.2,
         label="Strom I(C1)")

# RMS-Wert aus den gesamten 10 ms
plt.axhline(
    I_rms,
    color="red",
    linestyle="--",
    linewidth=1.5,
    label=f"RMS-Strom (10 ms) = {I_rms:.4f} A"
)

plt.xlabel("Zeit [µs]", fontsize=13)
plt.ylabel("Strom [A]", fontsize=13)
plt.title("Kondensatorstrom", fontsize=15)

plt.xlim(0, 200)
plt.grid(True, linestyle="--", alpha=0.6)
plt.legend()

plt.tight_layout()
plt.savefig("Strom_200us.png", dpi=300)
plt.show()

import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# Messwerte (Hardcoded)
# ==========================================

deadtime_ns = np.array([200, 300, 400, 500, 800, 1000])

loss_energy_J = np.array([
    0.048,
    0.049,
    0.050,
    0.052,
    0.0578,
    0.0599
])

# ==========================================
# Plot
# ==========================================

plt.figure(figsize=(9, 6))

plt.plot(
    deadtime_ns,
    loss_energy_J,
    marker='o',
    markersize=7,
    linewidth=2,
    color='blue',
    label='Loss energy'
)

# Achsenbeschriftung
plt.xlabel("Deadtime [ns]", fontsize=13)
plt.ylabel("Loss Energy [J]", fontsize=13)

plt.title("Loss Energy vs. Deadtime", fontsize=15)

# Gitter
plt.grid(True, linestyle='--', alpha=0.6)

# Messwerte beschriften
for x, y in zip(deadtime_ns, loss_energy_J):
    plt.annotate(
        f"{y:.4f} J",
        (x, y),
        textcoords="offset points",
        xytext=(0, 10),
        ha='center',
        fontsize=10
    )

plt.legend()
plt.tight_layout()

# Speichern
plt.savefig("Loss_Energy_vs_Deadtime.png", dpi=300)

plt.show()

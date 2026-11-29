import numpy as np
import matplotlib.pyplot as plt

# ==========================================
# 1. Einstellungen
# ==========================================

FILE_NAME = "sim//gate&deadtime.txt"

# Zeitbereiche der beiden Detailplots [µs]
PLOT1_START = 29.5
PLOT1_END   = 31.5

PLOT2_START = 99.5
PLOT2_END   = 101.5

# Cursorpositionen [µs]
CURSOR1_PLOT1 = [30.4, 30.6]
CURSOR1_PLOT2 = [100.4, 100.6]

# Bildauflösung
DPI = 300

# =====================================================
# 2. DATEN EINLESEN
# =====================================================

data = np.loadtxt(FILE_NAME, skiprows=1)

time = data[:, 0] * 1e6
V_motor = data[:, 1]
V_g2 = data[:, 2]

print("Daten erfolgreich eingelesen!")
print(f"Zeitbereich: {time.min():.2f} bis {time.max():.2f} µs")


# =====================================================
# 3. FUNKTION FÜR DETAILPLOTS
# =====================================================

def create_plot(start, end, cursors, title, filename):

    # Datenbereich auswählen
    mask = (time >= start) & (time <= end)

    t = time[mask]
    motor = V_motor[mask]
    g2 = V_g2[mask]

    # Figure
    fig, ax1 = plt.subplots(figsize=(12, 6))

    # G1 plotten
    line1 = ax1.plot(
        t,
        motor,
        color="blue",
        linewidth=1.8,
        label="V(G1,Motor+)"
    )

    # G2 auf derselben y-Achse plotten
    line2 = ax1.plot(
        t,
        g2,
        color="red",
        linewidth=1.8,
        label="V(g2)"
    )

    # Gemeinsame Achsenbeschriftung
    ax1.set_xlabel("Time [µs]", fontsize=13)
    ax1.set_ylabel("Voltage [V]", fontsize=13)

    ax1.tick_params(axis="y", labelcolor="black")
    ax1.grid(True, linestyle="--", alpha=0.5)

    # Cursor einzeichnen
    for i, cursor in enumerate(cursors):

        ax1.axvline(
            x=cursor,
            color="black",
            linestyle=":",
            linewidth=1.5,
            label=f"Cursor {i+1}: {cursor} µs"
        )

        print(f"{title} - Cursor {i+1}: {cursor:.3f} µs")

    # Gemeinsame Legende
    ax1.legend(
        loc="best",
        fontsize=10
    )

    # Titel und Achsengrenzen
    plt.title(title, fontsize=15)
    ax1.set_xlim(start, end)

    plt.tight_layout()

    # Speichern
    plt.savefig(
        filename,
        dpi=DPI,
        bbox_inches="tight"
    )

    plt.show()
    plt.close(fig)


# =====================================================
# 4. PLOT 1: 30 µs
# G1 fällt / G2 steigt
# =====================================================

create_plot(
    start=PLOT1_START,
    end=PLOT1_END,
    cursors=CURSOR1_PLOT1,
    title="Switching Event at 30 µs - G1 Falling / G2 Rising",
    filename="LTspice_Detail_30us.png"
)


# =====================================================
# 5. PLOT 2: 100 µs
# G2 fällt / G1 steigt
# =====================================================

create_plot(
    start=PLOT2_START,
    end=PLOT2_END,
    cursors=CURSOR1_PLOT2,
    title="Switching Event at 100 µs - G2 Falling / G1 Rising",
    filename="LTspice_Detail_100us.png"
)


# =====================================================
# 6. FERTIG
# =====================================================

print("\nBeide Plots wurden erfolgreich erstellt!")
print("1: LTspice_Detail_30us.png")
print("2: LTspice_Detail_100us.png")
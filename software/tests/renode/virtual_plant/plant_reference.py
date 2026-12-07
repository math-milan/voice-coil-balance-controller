"""Standalone-Referenz der virtuellen Strecke (ohne Renode, ohne Firmware).

Integriert dasselbe Modell wie VcbPlant.Step() in virtual_plant.cs mit den
Parametern aus plant_params.json und prueft es gegen analytische Werte:

  1. elektrische Sprungantwort bei festgehaltener Wippe: tau = L/R, I_end = U/R
  2. statisches Gleichgewicht: Haltestrom bei 46 Grad haelt die Wippe in Ruhe
  3. offene mechanische Sprungantwort aus der Ruhelage (deterministische
     Referenzkurve, CSV), Abheben erst oberhalb des Haltestroms am Anschlag

Aufruf: python plant_reference.py [<out.csv>]   Exitcode 1 bei Abweichung.
Nur Python-Standardbibliothek.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def load_params():
    with open(os.path.join(HERE, "plant_params.json"), encoding="utf-8") as f:
        return {k: v for k, v in json.load(f).items() if not k.startswith("_")}


class Plant:
    """Spiegel von VcbPlant.Step(); u = Klemmenspannung im Simulink-Vorzeichen."""

    def __init__(self, p):
        self.p = p
        self.angle = p["initial_angle_rad"]
        self.velocity = p["initial_velocity_rad_s"]
        self.current = 0.0
        self.held = False

    def inertia(self):
        p = self.p
        return (p["rocker_inertia_J0_kgm2"] + p["load_mass_kg"] * p["lever_load_L1_m"] ** 2
                + p["rocker_mass_kg"] * p["lever_coil_L2_m"] ** 2)

    def step(self, h, u):
        p = self.p
        L2, L1, g = p["lever_coil_L2_m"], p["lever_load_L1_m"], p["gravity_m_s2"]
        z_dot = self.velocity * L2
        z = self.angle * L2
        self.current += h * (u - p["coil_backemf_Vs_per_m"] * z_dot
                             - p["coil_resistance_ohm"] * self.current) / p["coil_inductance_H"]
        force = (p["coil_force_k0_N_per_A"] + p["coil_force_k1_N_per_A_m"] * z) * self.current
        torque = force * L2 + p["rocker_mass_kg"] * g * L2 - p["load_mass_kg"] * g * L1
        if self.held:
            self.velocity = 0.0
        else:
            self.velocity += h * torque / self.inertia()
            self.angle += h * self.velocity
        limit = p["angle_limit_rad"]
        if self.angle >= limit:
            self.angle = limit
            self.velocity = min(self.velocity, 0.0)
        elif self.angle <= -limit:
            self.angle = -limit
            self.velocity = max(self.velocity, 0.0)

    def run(self, seconds, u, record=None, every=10):
        h = self.p["integration_substep_s"]
        n = int(round(seconds / h))
        for i in range(n):
            self.step(h, u)
            if record is not None and i % every == 0:
                record.append((i * h, u, self.current, self.angle, self.velocity))


def holding_current(p, angle):
    """Strom (Simulink-Vorzeichen), bei dem das Moment am Winkel verschwindet."""
    L2, L1, g = p["lever_coil_L2_m"], p["lever_load_L1_m"], p["gravity_m_s2"]
    k = p["coil_force_k0_N_per_A"] + p["coil_force_k1_N_per_A_m"] * angle * L2
    return (p["load_mass_kg"] * g * L1 - p["rocker_mass_kg"] * g * L2) / (k * L2)


def mdeg_to_rad(p, mdeg):
    return (p["angle_center_mdeg"] - mdeg) * math.pi / 180000.0 * -p["angle_direction"]


def main():
    p = load_params()
    out = sys.argv[1] if len(sys.argv) > 1 else None
    failures = []

    def check(name, ok, detail):
        print("%-28s %s  %s" % (name, "OK  " if ok else "FAIL", detail))
        if not ok:
            failures.append(name)

    R, L = p["coil_resistance_ohm"], p["coil_inductance_H"]

    # 1. elektrische Sprungantwort (Wippe gehalten, keine Gegen-EMK)
    plant = Plant(p)
    plant.held = True
    u = 1.0
    tau = L / R
    plant.run(tau, u)
    check("electrical_tau", abs(plant.current / (u / R) - (1 - math.exp(-1))) < 0.01,
          "I(tau)/I_end = %.4f (Soll %.4f), tau = %.3f ms" % (plant.current / (u / R), 1 - math.exp(-1), tau * 1e3))
    plant.run(10 * tau, u)
    check("electrical_final", abs(plant.current - u / R) < 1e-3 * u / R,
          "I_end = %.2f mA (Soll %.2f mA)" % (plant.current * 1e3, u / R * 1e3))

    # 2. statisches Gleichgewicht bei 46 Grad
    phi = mdeg_to_rad(p, 46000.0)
    i_hold = holding_current(p, phi)
    plant = Plant(p)
    plant.angle = phi
    plant.current = i_hold
    plant.run(1.0, i_hold * R)
    drift = (plant.angle - phi) * 180000.0 / math.pi
    check("equilibrium_46deg", abs(drift) < 1.0,
          "Haltestrom %.1f mA (Firmwarevorzeichen %.1f mA), Drift nach 1 s %.3f mdeg"
          % (i_hold * 1e3, p["coil_polarity"] * i_hold * 1e3, drift))

    # 3. offene Sprungantwort aus der Ruhelage
    rest = p["initial_angle_rad"]
    i_stop = holding_current(p, rest)
    plant = Plant(p)
    plant.run(0.5, 0.9 * i_stop * R)
    check("below_holding_stays", plant.angle == rest,
          "0.9 x Haltestrom am Anschlag (%.1f mA): Wippe bleibt liegen" % (0.9 * i_stop * 1e3))

    plant = Plant(p)
    record = []
    u_step = 1.5 * i_stop * R
    plant.run(1.0, u_step, record)
    t_leave = next((t for t, _, _, a, _ in record if a < rest), None)
    check("above_holding_lifts", t_leave is not None and plant.angle < rest,
          "1.5 x Haltestrom (U = %.3f V): Abheben nach %s ms, Winkel nach 1 s %.0f mdeg"
          % (u_step, "%.1f" % (t_leave * 1e3) if t_leave is not None else "n/a",
             p["angle_center_mdeg"] + p["angle_direction"] * -plant.angle * 180000.0 / math.pi))

    if out:
        with open(out, "w", encoding="utf-8") as f:
            f.write("# vcb-plant-reference v1 (open-loop voltage step from rest)\n")
            f.write("t_s,voltage_V,current_A,angle_rad,velocity_rad_s\n")
            for row in record:
                f.write("%.6f,%.6f,%.9f,%.9f,%.9f\n" % row)
        print("Referenzkurve: %s" % out)

    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())

"""Erzeugt die Renode-Probe-Datei fuer das Plant-Log aus dem Firmware-ELF.

Die Applikationsstruktur liegt als lokale Variable in main() auf dem Stack.
Ihre Adresse wird zur Laufzeit per CPU-Hook am Einsprung der Init-Funktion
(r0 = inst) an die Plant uebergeben; die Feld-Offsets liefert gdb aus den
DWARF-Daten. So bleibt die Firmware unveraendert.

Aufruf: python make_probes.py <gdb> <elf> <motor|step> <out.resc>
"""
import re
import subprocess
import sys

APPS = {
    "motor": ("motor_controller_application_t", "MOTOR_CONTROLLER_APPLICATION_INIT"),
    "step": ("step_response_application_t", "STEP_RESPONSE_APPLICATION_INIT"),
}

# CSV-Spalte -> (Feldausdruck relativ zur Applikationsstruktur, signed)
FIELDS = {
    "current_setpoint_mA": ("current.current_setpoint", True),
    "motion_sample_sequence": ("sensor.data.motion_sample_sequence", False),
    "adc_samples_missed": ("sensor.data.adc_samples_missed", False),
    "motor_pwm_output": ("current.last_output", True),
    "regulator_state": ("state", False),
    "current_measurement_sequence": ("current.measurement_sequence", False),
    "current_missed_samples": ("current.missed_measurement_samples", False),
    "supervisor_tripped": ("supervisor.tripped", False),
}

# CSV-Spalte -> globale Variable
GLOBALS = {
    "adc_sample_sequence": ("adc_regular_sequence", False),
}

PLANT_ADDRESS = 0x50000000


def gdb_eval(gdb, elf, expressions):
    args = [gdb, "-batch", "-nx"]
    for expr in expressions:
        args += ["-ex", "print " + expr]
    out = subprocess.run(args + [elf], capture_output=True, text=True, check=True).stdout
    values = re.findall(r"^\$\d+ = (.*)$", out, re.MULTILINE)
    if len(values) != len(expressions):
        raise RuntimeError("gdb output unexpected:\n" + out)
    return [int(re.search(r"(0x[0-9a-fA-F]+|-?\d+)", v).group(1), 0) for v in values]


def main():
    gdb, elf, app, out = sys.argv[1:5]
    type_name, init_function = APPS[app]
    exprs = []
    for field, _ in FIELDS.values():
        exprs.append("(unsigned)&((%s*)0)->%s" % (type_name, field))
        exprs.append("sizeof(((%s*)0)->%s)" % (type_name, field))
    for symbol, _ in GLOBALS.values():
        exprs.append("(unsigned)&%s" % symbol)
        exprs.append("sizeof(%s)" % symbol)
    exprs.append("(unsigned)&%s" % init_function)
    values = gdb_eval(gdb, elf, exprs)

    lines = ["# erzeugt von make_probes.py aus %s (%s)" % (elf, type_name)]
    i = 0
    for column, (_, signed) in FIELDS.items():
        offset, size = values[i], values[i + 1]
        i += 2
        lines.append('plant AddProbe "%s" 0x%x %d %s true' % (column, offset, size, str(signed).lower()))
    for column, (_, signed) in GLOBALS.items():
        address, size = values[i], values[i + 1]
        i += 2
        lines.append('plant AddProbe "%s" 0x%x %d %s false' % (column, address, size, str(signed).lower()))
    init_address = values[i] & ~1
    lines.append(
        'cpu AddHook 0x%x "machine.SystemBus.WhatPeripheralIsAt(0x%x).ProbeBase = self.GetRegister(0).RawValue"'
        % (init_address, PLANT_ADDRESS))
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()

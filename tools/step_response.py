"""Sprungantwort-Messung am STM32 ausloesen, mitschneiden und speichern.

Die Firmware (Core/Sources/application/step_response.c) erzeugt den Sprung im
10-kHz-Takt des Stromreglers, puffert die Daten im RAM und gibt sie nach der
Messung als Block zwischen "#STEP_BEGIN" und "#STEP_END" ueber USART3 aus.

Beispiele:
    # Spannungssprung offen (Duty 0 -> 300 von 3600), 10 kHz, 150 ms
    python step_response.py --port COM5 VOLT 0 300

    # Stromregelkreis: Sollwertsprung 0 -> 200 mA
    python step_response.py --port COM5 CUR 0 200

    # Mechanik: 100 mA halten (1 s einschwingen), dann +80 mA, 500 Hz, 3 s
    python step_response.py --port COM5 MECH 100 80 --decim 20 --settle-ms 1000

    # Vorhandene Datei nur anzeigen
    python step_response.py --plot-only step_MECH_20261206-120000.csv
"""

import argparse
import csv
import sys
import time

BAUD_RATE = 115200
DEFAULT_TIMEOUT_S = 60.0


def build_command(args):
    parts = ["STEP", args.type, str(args.base), str(args.step)]
    optional = [args.decim, args.pre, args.samples, args.settle_ms]
    # Optionale Parameter sind positionsabhaengig: bis zum letzten gesetzten
    # Wert auffuellen, fehlende mit den Firmware-Standards.
    defaults = {
        "VOLT": [1, 100, 1500, 100],
        "CUR": [1, 100, 1500, 100],
        "MECH": [20, 100, 1500, 1000],
    }[args.type]
    last = max((i for i, v in enumerate(optional) if v is not None), default=-1)
    for i in range(last + 1):
        parts.append(str(optional[i] if optional[i] is not None else defaults[i]))
    return " ".join(parts)


class StepBlockParser:
    """Erkennt Messbloecke "#STEP_BEGIN" ... "#STEP_END" im UART-Datenstrom.

    feed(line) liefert:
      ("block", (meta, header, rows))  wenn ein Block vollstaendig ist,
      ("step", None)                   solange die Zeile zu einem Block gehoert,
      None                             fuer alle anderen Zeilen.
    """

    def __init__(self):
        self.inside = False
        self.meta = {}
        self.header = None
        self.rows = []

    def feed(self, line):
        if line == "#STEP_BEGIN":
            self.inside = True
            self.meta = {}
            self.header = None
            self.rows = []
            return ("step", None)
        if not self.inside:
            return None
        if line == "#STEP_END":
            self.inside = False
            return ("block", (self.meta, self.header, self.rows))
        if line.startswith("#"):
            key, _, value = line[1:].partition("=")
            self.meta[key] = value
        elif self.header is None:
            self.header = line.split(",")
        else:
            try:
                values = [int(v) for v in line.split(",")]
            except ValueError:
                values = None
            if values is not None and len(values) == len(self.header):
                self.rows.append(values)
            else:
                self.meta["corrupt_lines"] = str(int(self.meta.get("corrupt_lines", "0")) + 1)
        return ("step", None)


def capture(port_name, command, timeout_s):
    import serial

    from transport_frames import MSG_STEP_RESPONSE, LineReader

    parser = StepBlockParser()

    with serial.Serial(port_name, BAUD_RATE, timeout=0.05) as connection:
        reader = LineReader(connection)
        connection.reset_input_buffer()
        connection.write(b"\r\n")
        connection.write((command + "\r\n").encode("ascii"))
        print(f"> {command}")

        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for msg_type, line in reader.read_lines():
                # Zyklische Telemetrie (Typ 1) gehoert nicht zur Messung.
                if msg_type != MSG_STEP_RESPONSE:
                    continue
                line = line.strip()

                result = parser.feed(line)
                if result is None:
                    if line.startswith("#OK STEP") or line.startswith("#ERR"):
                        print(line)
                        if line.startswith("#ERR"):
                            raise RuntimeError(line)
                    continue
                if result[0] == "block":
                    return result[1]
                if len(parser.rows) and len(parser.rows) % 200 == 0:
                    print(f"{len(parser.rows)} Samples", end="\r")

    raise TimeoutError("Keine vollstaendige Antwort (#STEP_END) innerhalb des Timeouts")


def save(path, meta, header, rows):
    with open(path, "w", newline="", encoding="utf-8") as output:
        for key, value in meta.items():
            output.write(f"# {key}={value}\n")
        writer = csv.writer(output)
        writer.writerow(header)
        writer.writerows(rows)


def load(path):
    meta = {}
    with open(path, encoding="utf-8") as source:
        lines = source.read().splitlines()
    data_lines = []
    for line in lines:
        if line.startswith("#"):
            key, _, value = line[1:].strip().partition("=")
            meta[key] = value
        elif line:
            data_lines.append(line)
    header = data_lines[0].split(",")
    rows = [[int(v) for v in line.split(",")] for line in data_lines[1:]]
    return meta, header, rows


def summarize(meta, header, rows):
    if not header or not rows:
        print(f"Status: {meta.get('status')}, keine Samples")
        return
    col = {name: i for i, name in enumerate(header)}
    pre = int(meta.get("pretrigger", 0))
    before = rows[:pre]
    after = rows[pre:]
    if not before or not after:
        return

    def mean(values):
        return sum(values) / len(values)

    tail = after[-max(1, len(after) // 10):]
    i0 = mean([r[col["current_mA"]] for r in before])
    i1 = mean([r[col["current_mA"]] for r in tail])
    a0 = mean([r[col["angle_mdeg"]] for r in before])
    a1 = mean([r[col["angle_mdeg"]] for r in tail])
    d0 = mean([r[col["duty"]] for r in before])
    d1 = mean([r[col["duty"]] for r in tail])
    print(f"Status: {meta.get('status')}, Typ {meta.get('type')}, "
          f"Ts = {meta.get('ts_us')} us, {len(rows)} Samples")
    print(f"Strom  vor/nach: {i0:8.1f} / {i1:8.1f} mA")
    print(f"Duty   vor/nach: {d0:8.1f} / {d1:8.1f} (von {meta.get('pwm_arr')})")
    print(f"Winkel vor/nach: {a0 / 1000:8.3f} / {a1 / 1000:8.3f} deg")

    if meta.get("type") == "VOLT":
        vbus = float(meta.get("vbus_start_mV", 0)) / 1000.0
        arr = float(meta.get("pwm_arr", 3600))
        du = (d1 - d0) / arr * vbus
        di = (i1 - i0) / 1000.0
        if abs(di) > 1e-3:
            print(f"Grobe Schaetzung R = dU/dI = {du:.3f} V / {di:.3f} A = {du / di:.2f} Ohm "
                  "(Totzeiten der Bruecke nicht beruecksichtigt)")


def plot(meta, header, rows, title):
    import matplotlib.pyplot as plt

    col = {name: i for i, name in enumerate(header)}
    t_ms = [r[col["t_us"]] / 1000.0 for r in rows]
    unit = meta.get("command_unit", "")

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    axes[0].plot(t_ms, [r[col["current_mA"]] for r in rows], label="Strom ist")
    if unit == "mA":
        axes[0].plot(t_ms, [r[col["command"]] for r in rows], "--", label="Strom soll")
    axes[0].set_ylabel("Strom [mA]")
    axes[0].legend(loc="best")

    axes[1].plot(t_ms, [r[col["duty"]] for r in rows], label="Duty")
    if unit == "duty":
        axes[1].plot(t_ms, [r[col["command"]] for r in rows], "--", label="Duty soll")
    axes[1].set_ylabel(f"Duty [/{meta.get('pwm_arr', '')}]")
    axes[1].legend(loc="best")

    axes[2].plot(t_ms, [r[col["angle_mdeg"]] / 1000.0 for r in rows])
    axes[2].set_ylabel("Winkel [deg]")
    axes[2].set_xlabel("t ab Sprung [ms]")

    for ax in axes:
        ax.axvline(0.0, color="grey", linewidth=0.8)
        ax.grid(True)
    fig.suptitle(f"{title} ({meta.get('type')}, {meta.get('status')}, "
                 f"base={meta.get('base')} step={meta.get('step')} {unit})")
    fig.tight_layout()
    plt.show()


def main():
    parser = argparse.ArgumentParser(description="Sprungantwort-Messung am STM32")
    parser.add_argument("type", nargs="?", choices=["VOLT", "CUR", "MECH"],
                        help="VOLT: Duty-Sprung offen, CUR: Stromsollwert, MECH: Strom -> Winkel")
    parser.add_argument("base", nargs="?", type=int, help="Grundwert (Duty bzw. mA)")
    parser.add_argument("step", nargs="?", type=int, help="Sprunghoehe (Duty bzw. mA)")
    parser.add_argument("--port", help="Serieller Port, z. B. COM5")
    parser.add_argument("--decim", type=int, help="Regeltakte je Sample (1 = 10 kHz)")
    parser.add_argument("--pre", type=int, help="Samples vor dem Sprung")
    parser.add_argument("--samples", type=int, help="Samples insgesamt (max. 1500)")
    parser.add_argument("--settle-ms", type=int, help="Einschwingzeit auf base vor der Aufzeichnung")
    parser.add_argument("--output", help="CSV-Datei (Standard: step_<TYP>_<Zeit>.csv)")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    parser.add_argument("--no-plot", action="store_true", help="Kein Plot nach der Messung")
    parser.add_argument("--plot-only", metavar="CSV", help="Gespeicherte Messung anzeigen")
    args = parser.parse_args()

    if args.plot_only:
        meta, header, rows = load(args.plot_only)
        summarize(meta, header, rows)
        plot(meta, header, rows, args.plot_only)
        return 0

    if args.type is None or args.base is None or args.step is None or not args.port:
        parser.error("TYPE, BASE, STEP und --port sind fuer eine Messung erforderlich")

    command = build_command(args)
    meta, header, rows = capture(args.port, command, args.timeout)
    output = args.output or time.strftime(f"step_{args.type}_%Y%m%d-%H%M%S.csv")
    meta["command"] = command
    save(output, meta, header, rows)
    print(f"\nGespeichert: {output} ({len(rows)} Samples)")
    summarize(meta, header, rows)

    if not args.no_plot:
        try:
            plot(meta, header, rows, output)
        except ImportError:
            print("matplotlib nicht installiert, Plot uebersprungen")
    return 0


if __name__ == "__main__":
    sys.exit(main())

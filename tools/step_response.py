"""Sprungantwort-Messung vom STM32 mitschneiden, speichern und plotten.

Der Versuch (Typ, Grundwert, Sprung, Abtastung) wird zur Compile-Zeit in
software/Core/Includes/application/step_response_config.h festgelegt. Die
Firmware startet ihn nach dem Anlauf selbst (optional periodisch wiederholt)
und gibt die Daten als Block zwischen "#STEP_BEGIN" und "#STEP_END" aus.
Dieses Skript sendet nichts, es hoert nur zu und speichert jeden
vollstaendigen Block.

Beispiele:
    # Naechste Messung mitschneiden (ggf. STM32 resetten)
    python step_response.py --port COM9

    # Drei Messungen hintereinander, ohne Plot
    python step_response.py --port COM9 --count 3 --no-plot

    # Vorhandene Datei nur anzeigen
    python step_response.py --plot-only step_VOLT_20261206-120000.csv
"""

import argparse
import csv
import sys
import time

BAUD_RATE = 115200
DEFAULT_TIMEOUT_S = 120.0


class StepBlockParser:
    """Erkennt Messbloecke "#STEP_BEGIN" ... "#STEP_END" im UART-Datenstrom.

    feed(line) liefert:
      ("block", (meta, header, rows))  wenn ein Block vollstaendig ist,
      ("step", None)                   solange die Zeile zu einem Block gehoert,
      None                             fuer alle anderen Zeilen.
    """

    def __init__(self, begin="#STEP_BEGIN", end="#STEP_END"):
        self.begin_token = begin
        self.end_token = end
        self.inside = False
        self.meta = {}
        self.header = None
        self.rows = []

    def feed(self, line):
        if line == self.begin_token:
            self.inside = True
            self.meta = {}
            self.header = None
            self.rows = []
            return ("step", None)
        if not self.inside:
            return None
        if line == self.end_token:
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


def capture(connection, reader, timeout_s, parser=None):
    """Wartet auf den naechsten vollstaendigen Messblock."""
    from transport_frames import MSG_STEP_RESPONSE

    parser = parser if parser is not None else StepBlockParser()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        for msg_type, line in reader.read_lines():
            # Zyklische Telemetrie (Typ 1) gehoert nicht zur Messung.
            if msg_type != MSG_STEP_RESPONSE:
                continue
            line = line.strip()

            result = parser.feed(line)
            if result is None:
                # Statusmeldungen der Firmware (#OK READY, #AUTO, #OK STEP, #ERR ...)
                if line.startswith("#"):
                    print(line)
                continue
            if result[0] == "block":
                return result[1]
            if len(parser.rows) and len(parser.rows) % 200 == 0:
                print(f"{len(parser.rows)} Samples", end="\r")

    raise TimeoutError(f"Kein vollstaendiger Messblock ({parser.end_token}) innerhalb des Timeouts")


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
    parser = argparse.ArgumentParser(
        description="Sprungantwort vom STM32 mitschneiden (Versuch in step_response_config.h)")
    parser.add_argument("--port", help="Serieller Port, z. B. COM9")
    parser.add_argument("--count", type=int, default=1, help="Anzahl Messbloecke (Standard 1)")
    parser.add_argument("--output", help="CSV-Datei (Standard: step_<TYP>_b<base>_s<step>_<Zeit>.csv; "
                                         "bei --count > 1 wird _<n> angehaengt)")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S,
                        help="Wartezeit je Messblock in s")
    parser.add_argument("--no-plot", action="store_true", help="Kein Plot nach der Messung")
    parser.add_argument("--plot-only", metavar="CSV", help="Gespeicherte Messung anzeigen")
    args = parser.parse_args()

    if args.plot_only:
        meta, header, rows = load(args.plot_only)
        summarize(meta, header, rows)
        plot(meta, header, rows, args.plot_only)
        return 0

    if not args.port:
        parser.error("--port ist fuer eine Messung erforderlich")

    import serial

    from transport_frames import LineReader

    results = []
    with serial.Serial(args.port, BAUD_RATE, timeout=0.05) as connection:
        reader = LineReader(connection)
        connection.reset_input_buffer()
        print(f"Warte auf Messblock auf {args.port} (Strg+C zum Abbrechen) ...")
        for n in range(1, args.count + 1):
            meta, header, rows = capture(connection, reader, args.timeout)
            if args.output:
                output = args.output if args.count == 1 else \
                    args.output.replace(".csv", "") + f"_{n}.csv"
            else:
                output = time.strftime(
                    f"step_{meta.get('type', 'X')}_b{meta.get('base', '')}_s{meta.get('step', '')}"
                    "_%Y%m%d-%H%M%S.csv")
            save(output, meta, header, rows)
            print(f"\nGespeichert: {output} ({len(rows)} Samples)")
            summarize(meta, header, rows)
            results.append((output, meta, header, rows))

    if not args.no_plot:
        try:
            for output, meta, header, rows in results:
                plot(meta, header, rows, output)
        except ImportError:
            print("matplotlib nicht installiert, Plot uebersprungen")
    return 0


if __name__ == "__main__":
    sys.exit(main())

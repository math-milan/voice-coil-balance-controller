"""Sammelt STM32-Telemetrie als CSV und speichert Sprungantwort-Messungen.

Die zyklische Telemetrie landet in der Haupt-CSV. Messbloecke der
Sprungantwort-Applikation ("#STEP_BEGIN" ... "#STEP_END") werden erkannt und
jeweils als eigene CSV daneben gespeichert:
    <haupt-csv-name>_step01_MECH_OK.csv, <...>_step02_VOLT_OK.csv, ...

Kommandos an die Firmware (z. B. "STEP MECH 100 80", "STATUS", "HELP")
koennen per --command beim Start mitgegeben oder waehrend der Aufzeichnung im
Terminal eingetippt werden (Enter sendet die Zeile).

Beispiele:
    python controller_data_logger.py --port COM5
    python controller_data_logger.py --port COM5 --command "STEP MECH 100 80" --steps 1
"""

import argparse
import csv
import os
import signal
import sys
import threading
import time

import serial

from sensor_viewer import BAUD_RATE, CSV_COLUMNS, parse_frame
from step_response import StepBlockParser, save as save_step_block, summarize
from transport_frames import MSG_TELEMETRY, LineReader


HOST_COLUMNS = ("received_host_utc", "received_host_ms")


def utc_iso8601():
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime()) + (
        f".{time.time_ns() % 1_000_000_000:09d}Z"
    )


def send_command(connection, lock, command):
    with lock:
        connection.write((command.strip() + "\r\n").encode("ascii", errors="replace"))
    print(f"\n> {command.strip()}")


def forward_stdin(connection, lock, stop_event):
    """Leitet im Terminal eingegebene Zeilen als Kommandos an die Firmware."""
    while not stop_event.is_set():
        try:
            line = sys.stdin.readline()
        except (OSError, ValueError):
            return
        if not line:
            return
        if line.strip():
            try:
                send_command(connection, lock, line)
            except (serial.SerialException, OSError):
                return


def step_output_name(output_name, index, meta):
    stem, _ = os.path.splitext(output_name)
    kind = meta.get("type", "STEP")
    status = meta.get("status", "UNKNOWN")
    return f"{stem}_step{index:02d}_{kind}_{status}.csv"


def collect(port_name, output_name, duration_s, commands, max_steps, interactive):
    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    start_wall_s = time.monotonic()
    sample_count = 0
    step_count = 0
    step_parser = StepBlockParser()
    write_lock = threading.Lock()
    stdin_stop = threading.Event()

    with serial.Serial(port_name, BAUD_RATE, timeout=0.05) as connection:
        reader = LineReader(connection)
        with open(output_name, "w", newline="", encoding="utf-8") as output:
            writer = csv.writer(output)
            writer.writerow(HOST_COLUMNS + CSV_COLUMNS)

            print(f"Verbunden: {port_name} @ {BAUD_RATE} Baud")
            print(f"Speichern nach: {output_name}")

            for command in commands:
                send_command(connection, write_lock, command)

            if interactive:
                print("Kommandos eintippen und mit Enter senden (HELP fuer Liste).")
                threading.Thread(
                    target=forward_stdin,
                    args=(connection, write_lock, stdin_stop),
                    daemon=True,
                ).start()

            while not stop_requested:
                if duration_s is not None:
                    elapsed = time.monotonic() - start_wall_s
                    if elapsed >= duration_s:
                        break

                for msg_type, line in reader.read_lines():
                    line = line.strip()
                    if msg_type == MSG_TELEMETRY:
                        try:
                            frame = parse_frame(line)
                        except ValueError:
                            continue
                        if frame is None:
                            continue
                        writer.writerow(
                            (utc_iso8601(), time.time_ns() // 1_000_000)
                            + tuple(frame[column] for column in CSV_COLUMNS)
                        )
                        sample_count += 1
                        if sample_count % 100 == 0:
                            output.flush()
                            print(f"{sample_count} Datensaetze gespeichert", end="\r")
                        continue

                    # Sprungantwort-Block erkennen und separat speichern.
                    result = step_parser.feed(line)
                    if result is not None:
                        if result[0] == "step":
                            if line == "#STEP_BEGIN":
                                print("\nMessblock erkannt, empfange Daten ...")
                            continue
                        meta, header, rows = result[1]
                        step_count += 1
                        if header is None:
                            print(f"\nMessblock {step_count} ohne Daten verworfen")
                        else:
                            step_name = step_output_name(output_name, step_count, meta)
                            save_step_block(step_name, meta, header, rows)
                            print(f"Messblock {step_count} gespeichert: {step_name} ({len(rows)} Samples)")
                            summarize(meta, header, rows)
                        if max_steps is not None and step_count >= max_steps:
                            stop_requested = True
                            break
                        continue

                    # Antworten der Firmware (#OK, #ERR, #HELP) anzeigen.
                    if line.startswith("#"):
                        print(f"\n{line}")

    stdin_stop.set()
    print()
    print(f"Fertig: {sample_count} Datensaetze in {output_name}, {step_count} Messbloecke")


def main():
    parser = argparse.ArgumentParser(
        description="Sammelt STM32-Telemetrie als CSV-Datei und speichert Sprungantworten"
    )
    parser.add_argument("--port", required=True, help="Serieller Port, z. B. COM5")
    parser.add_argument(
        "--output",
        default=None,
        help="CSV-Datei (Standard: controller_telemetry_YYYYMMDD-HHMMSS.csv)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="Optionale Aufzeichnungsdauer in Sekunden",
    )
    parser.add_argument(
        "--command",
        action="append",
        default=[],
        help='Kommando nach dem Verbinden senden, z. B. "STEP MECH 100 80" (mehrfach moeglich)',
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=None,
        help="Nach dieser Anzahl gespeicherter Messbloecke beenden",
    )
    parser.add_argument(
        "--no-input",
        action="store_true",
        help="Keine Kommandos von der Tastatur weiterleiten",
    )
    args = parser.parse_args()

    output_name = args.output or time.strftime(
        "controller_telemetry_%Y%m%d-%H%M%S.csv"
    )
    interactive = (not args.no_input) and sys.stdin is not None and sys.stdin.isatty()

    try:
        collect(args.port, output_name, args.duration, args.command, args.steps, interactive)
    except (serial.SerialException, OSError) as error:
        print(f"Fehler: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

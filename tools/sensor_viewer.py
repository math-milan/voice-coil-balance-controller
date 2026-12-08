import argparse
import csv
import queue
import threading
from collections import deque
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports

from transport_frames import MSG_TELEMETRY, FrameDecoder, TextStream


BAUD_RATE = 115200
PLOT_WINDOW_SECONDS = 10.0
CSV_COLUMNS = (
    "time_ms",
    "angle_mdeg",
    "angle_velocity_mdps",
    "current_mA",
    "pt1000_temperature_cdeg",
    "mosfet_temperature_mC",
    "vbus_mV",
    "encoder1_position_mdeg",
    "encoder1_rpm",
    "menu_steps",
    "menu_direction",
    "menu_index_count",
    "overvoltage_irq",
    "angle_valid",
    "current_valid",
    "pt1000_valid",
    "mosfet_temperature_valid",
    "vbus_valid",
    "encoder1_valid",
    "menu_encoder_valid",
    "position_setpoint_mdeg",
    "velocity_ff_mdps",
    "motion_current_setpoint_mA",
    "current_setpoint_mA",
    "position_error_mdeg",
    "u_p_mA",
    "u_d_mA",
    "obs_load_mA",
    "obs_velocity_mdps",
    "hold_ff_mA",
    "motion_wcet_us",
    "current_error_mA",
    "current_output",
    "supervisor_tripped",
    "supervisor_latched_events",
    "weight_mg",
    "weight_valid",
)
PLOT_SIGNALS = (
    ("Winkel", "angle_mdeg", 0.001, "°", "angle_valid"),
    ("Winkelgeschwindigkeit", "angle_velocity_mdps", 0.001, "°/s", "angle_valid"),
    ("Motorstrom", "current_mA", 1.0, "mA", "current_valid"),
    ("PT1000-Temperatur", "pt1000_temperature_cdeg", 0.01, "°C", "pt1000_valid"),
    (
        "MOSFET-Temperatur",
        "mosfet_temperature_mC",
        0.001,
        "°C",
        "mosfet_temperature_valid",
    ),
    ("Zwischenkreisspannung", "vbus_mV", 0.001, "V", "vbus_valid"),
    ("Encoderposition", "encoder1_position_mdeg", 0.001, "°", "encoder1_valid"),
    ("Encoder-Drehzahl", "encoder1_rpm", 1.0, "rpm", "encoder1_valid"),
    ("Menü-Schritte", "menu_steps", 1.0, "Schritte", "menu_encoder_valid"),
    ("Menü-Richtung", "menu_direction", 1.0, "", "menu_encoder_valid"),
    ("Menü-Indeximpulse", "menu_index_count", 1.0, "", "menu_encoder_valid"),
    ("Overvoltage-IRQ", "overvoltage_irq", 1.0, "Status (0/1)", None),
    ("Positions-Sollwert", "position_setpoint_mdeg", 0.001, "°", None),
    ("Rampen-Vorsteuerung", "velocity_ff_mdps", 0.001, "°/s", None),
    ("Strom-Sollwert Motion", "motion_current_setpoint_mA", 1.0, "mA", None),
    ("Strom-Sollwert Regler", "current_setpoint_mA", 1.0, "mA", None),
    ("Positionsfehler", "position_error_mdeg", 0.001, "°", None),
    ("Steifigkeitsanteil Kp_i", "u_p_mA", 1.0, "mA", None),
    ("Daempfungsanteil Kd", "u_d_mA", 1.0, "mA", None),
    ("Laststrom d^", "obs_load_mA", 1.0, "mA", None),
    ("Beobachter-Geschwindigkeit", "obs_velocity_mdps", 0.001, "°/s", None),
    ("Haltestrom-Kennlinie", "hold_ff_mA", 1.0, "mA", None),
    ("Motion-WCET", "motion_wcet_us", 1.0, "us", None),
    ("Stromfehler", "current_error_mA", 1.0, "mA", None),
    ("Stromausgang", "current_output", 1.0, "PWM-Code", None),
    ("Gewicht", "weight_mg", 0.001, "g", "weight_valid"),
)


def parse_frame(line):
    if not line or line.startswith("time_ms,"):
        return None

    try:
        rows = list(csv.reader([line]))
        if not rows:
            return None
        values = rows[0]
        if len(values) != len(CSV_COLUMNS):
            raise ValueError("unexpected CSV column count")
        return {key: int(value) for key, value in zip(CSV_COLUMNS, values)}
    except (csv.Error, ValueError) as error:
        raise ValueError("invalid telemetry CSV row") from error


def read_serial(port_name, stop_event, events):
    decoder = FrameDecoder()
    telemetry_text = TextStream()
    try:
        with serial.Serial(port_name, BAUD_RATE, timeout=0.05) as connection:
            connection.reset_input_buffer()
            events.put(("connected", port_name))
            while not stop_event.is_set():
                data = connection.read(connection.in_waiting or 1)
                if not data:
                    continue
                for msg_type, _sequence, payload in decoder.feed(data):
                    if msg_type != MSG_TELEMETRY:
                        continue
                    for line in telemetry_text.feed(payload):
                        try:
                            frame = parse_frame(line)
                        except ValueError:
                            if events.qsize() < 100:
                                events.put(("warning", "Ungültige Telemetriezeile verworfen"))
                            continue
                        if frame is not None:
                            events.put(("data", frame))
    except (serial.SerialException, OSError) as error:
        if not stop_event.is_set():
            events.put(("error", str(error)))
    finally:
        events.put(("disconnected", None))


class SensorViewer:
    def __init__(self, root, initial_port=None):
        self.root = root
        self.events = queue.Queue()
        self.stop_event = None
        self.reader_thread = None
        self.last_error = None
        self.port_var = tk.StringVar(value=initial_port or "")
        self.status_var = tk.StringVar(value="Getrennt")
        self.sample_var = tk.StringVar(value="Noch keine Messdaten")
        self.plot_var = tk.StringVar(value=PLOT_SIGNALS[0][0])
        self.record_file = None
        self.record_csv = None
        self.plot_history = {
            label: deque(maxlen=1000) for label, *_ in PLOT_SIGNALS
        }

        root.title("STM32 Sensor Live-Viewer")
        root.geometry("900x760")
        root.minsize(720, 600)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)
        root.rowconfigure(2, weight=1)

        connection = ttk.Frame(root, padding=10)
        connection.grid(row=0, column=0, sticky="ew")
        connection.columnconfigure(1, weight=1)

        ttk.Label(connection, text="Serieller Port:").grid(row=0, column=0, padx=(0, 6))
        self.port_combo = ttk.Combobox(connection, textvariable=self.port_var)
        self.port_combo.grid(row=0, column=1, sticky="ew", padx=(0, 6))
        ttk.Button(connection, text="Aktualisieren", command=self.refresh_ports).grid(
            row=0, column=2, padx=(0, 6)
        )
        self.connection_button = ttk.Button(
            connection, text="Verbinden", command=self.toggle_connection
        )
        self.connection_button.grid(row=0, column=3)

        table_frame = ttk.Frame(root, padding=(10, 0, 10, 10))
        table_frame.grid(row=1, column=0, sticky="nsew")
        table_frame.columnconfigure(0, weight=1)
        table_frame.rowconfigure(0, weight=1)

        self.table = ttk.Treeview(
            table_frame,
            columns=("sensor", "value", "unit", "validity"),
            show="headings",
            height=12,
        )
        for column, heading, width in (
            ("sensor", "Messgröße", 250),
            ("value", "Wert", 180),
            ("unit", "Einheit", 100),
            ("validity", "Status", 150),
        ):
            self.table.heading(column, text=heading)
            self.table.column(column, width=width, anchor="w")
        self.table.grid(row=0, column=0, sticky="nsew")

        scrollbar = ttk.Scrollbar(table_frame, orient="vertical", command=self.table.yview)
        scrollbar.grid(row=0, column=1, sticky="ns")
        self.table.configure(yscrollcommand=scrollbar.set)

        plot_frame = ttk.LabelFrame(root, text="Live-Plot (letzte 10 Sekunden)", padding=8)
        plot_frame.grid(row=2, column=0, sticky="nsew", padx=10, pady=(0, 10))
        plot_frame.columnconfigure(1, weight=1)
        plot_frame.rowconfigure(1, weight=1)

        ttk.Label(plot_frame, text="Messgröße:").grid(row=0, column=0, padx=(0, 6), pady=(0, 6))
        self.plot_combo = ttk.Combobox(
            plot_frame,
            textvariable=self.plot_var,
            values=tuple(signal[0] for signal in PLOT_SIGNALS),
            state="readonly",
        )
        self.plot_combo.grid(row=0, column=1, sticky="w", pady=(0, 6))
        self.plot_combo.bind("<<ComboboxSelected>>", lambda _event: self.draw_plot())

        self.plot_canvas = tk.Canvas(
            plot_frame,
            background="white",
            highlightthickness=1,
            highlightbackground="#b8b8b8",
        )
        self.plot_canvas.grid(row=1, column=0, columnspan=2, sticky="nsew")
        self.plot_canvas.bind("<Configure>", lambda _event: self.draw_plot())

        footer = ttk.Frame(root, padding=(10, 0, 10, 10))
        footer.grid(row=3, column=0, sticky="ew")
        footer.columnconfigure(0, weight=1)
        ttk.Label(footer, textvariable=self.status_var).grid(row=0, column=0, sticky="w")
        ttk.Label(footer, textvariable=self.sample_var).grid(row=0, column=1, sticky="e")
        self.record_button = ttk.Button(
            footer, text="Aufzeichnung starten", command=self.toggle_recording
        )
        self.record_button.grid(row=0, column=2, padx=(10, 0), sticky="e")

        self.measurements = (
            ("Winkel", "angle_mdeg", lambda value: f"{value / 1000:.3f}", "°", "angle_valid"),
            (
                "Winkelgeschwindigkeit",
                "angle_velocity_mdps",
                lambda value: f"{value / 1000:.3f}",
                "°/s",
                "angle_valid",
            ),
            ("Motorstrom", "current_mA", str, "mA", "current_valid"),
            (
                "PT1000-Temperatur",
                "pt1000_temperature_cdeg",
                lambda value: f"{value / 100:.2f}",
                "°C",
                "pt1000_valid",
            ),
            (
                "MOSFET-Temperatur",
                "mosfet_temperature_mC",
                lambda value: f"{value / 1000:.3f}",
                "°C",
                "mosfet_temperature_valid",
            ),
            (
                "Zwischenkreisspannung",
                "vbus_mV",
                lambda value: f"{value / 1000:.3f}",
                "V",
                "vbus_valid",
            ),
            (
                "Encoderposition",
                "encoder1_position_mdeg",
                lambda value: f"{value / 1000:.3f}",
                "°",
                "encoder1_valid",
            ),
            ("Encoder-Drehzahl", "encoder1_rpm", str, "rpm", "encoder1_valid"),
            ("Menü-Schritte", "menu_steps", str, "Schritte", "menu_encoder_valid"),
            ("Menü-Richtung", "menu_direction", str, "", "menu_encoder_valid"),
            ("Menü-Indeximpulse", "menu_index_count", str, "", "menu_encoder_valid"),
            ("Overvoltage-IRQ", "overvoltage_irq", lambda value: "AKTIV" if value else "Aus", "", None),
            (
                "Positions-Sollwert",
                "position_setpoint_mdeg",
                lambda value: f"{value / 1000:.3f}",
                "°",
                None,
            ),
            (
                "Rampen-Vorsteuerung",
                "velocity_ff_mdps",
                lambda value: f"{value / 1000:.3f}",
                "°/s",
                None,
            ),
            ("Strom-Sollwert Motion", "motion_current_setpoint_mA", str, "mA", None),
            ("Strom-Sollwert Regler", "current_setpoint_mA", str, "mA", None),
            (
                "Positionsfehler",
                "position_error_mdeg",
                lambda value: f"{value / 1000:.3f}",
                "°",
                None,
            ),
            ("Steifigkeitsanteil Kp_i", "u_p_mA", str, "mA", None),
            ("Daempfungsanteil Kd", "u_d_mA", str, "mA", None),
            ("Laststrom d^", "obs_load_mA", str, "mA", None),
            (
                "Beobachter-Geschwindigkeit",
                "obs_velocity_mdps",
                lambda value: f"{value / 1000:.3f}",
                "°/s",
                None,
            ),
            ("Haltestrom-Kennlinie", "hold_ff_mA", str, "mA", None),
            ("Motion-WCET", "motion_wcet_us", str, "us", None),
            ("Stromfehler", "current_error_mA", str, "mA", None),
            ("Stromausgang", "current_output", str, "PWM-Code", None),
            (
                "Gewicht",
                "weight_mg",
                lambda value: f"{value / 1000:.3f}",
                "g",
                "weight_valid",
            ),
        )
        for label, *_ in self.measurements:
            self.table.insert("", "end", iid=label, values=(label, "—", "", "Warte auf Daten"))

        self.refresh_ports()
        self.root.after(50, self.process_events)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def refresh_ports(self):
        ports = sorted(port.device for port in list_ports.comports())
        self.port_combo.configure(values=ports)
        if not self.port_var.get() and ports:
            self.port_var.set(ports[0])

    def toggle_connection(self):
        if self.reader_thread is not None and self.reader_thread.is_alive():
            self.stop_event.set()
            self.connection_button.configure(text="Trenne...", state="disabled")
            self.status_var.set("Verbindung wird getrennt")
            return

        port_name = self.port_var.get().strip()
        if not port_name:
            messagebox.showwarning("Kein Port ausgewählt", "Bitte einen seriellen Port auswählen.")
            return

        self.last_error = None
        self.stop_event = threading.Event()
        self.reader_thread = threading.Thread(
            target=read_serial,
            args=(port_name, self.stop_event, self.events),
            daemon=True,
        )
        self.reader_thread.start()
        self.connection_button.configure(text="Trennen", state="normal")
        self.status_var.set(f"Verbinde mit {port_name}...")

    def process_events(self):
        latest_data = None
        while True:
            try:
                event, payload = self.events.get_nowait()
            except queue.Empty:
                break

            if event == "connected":
                self.status_var.set(f"Verbunden: {payload} @ {BAUD_RATE} Baud")
            elif event == "data":
                latest_data = payload
            elif event == "warning":
                self.status_var.set(payload)
            elif event == "error":
                self.last_error = payload
            elif event == "disconnected":
                self.connection_button.configure(text="Verbinden", state="normal")
                self.status_var.set(
                    f"Verbindungsfehler: {self.last_error}" if self.last_error else "Getrennt"
                )

        if latest_data is not None:
            self.update_values(latest_data)

        self.root.after(50, self.process_events)

    def update_values(self, frame):
        for label, field, formatter, unit, valid_field in self.measurements:
            value = formatter(frame[field])
            if valid_field is None:
                status = ""
            else:
                status = "Gültig" if frame[valid_field] else "Ungültig"
            self.table.item(label, values=(label, value, unit, status))
        if self.record_csv is not None:
            self.record_csv.writerow(frame[column] for column in CSV_COLUMNS)
            self.record_file.flush()
        self.sample_var.set(f"STM32-Zeit: {frame['time_ms']} ms")
        self.status_var.set("Live-Daten werden empfangen")
        now = time.monotonic()
        for label, field, scale, _unit, valid_field in PLOT_SIGNALS:
            value = frame[field] * scale
            valid = valid_field is None or frame[valid_field] != 0
            self.plot_history[label].append((now, value if valid else None))
        self.draw_plot()

    def draw_plot(self):
        canvas = self.plot_canvas
        canvas.delete("all")
        width = canvas.winfo_width()
        height = canvas.winfo_height()
        if width < 100 or height < 100:
            return

        label = self.plot_var.get()
        signal = next(item for item in PLOT_SIGNALS if item[0] == label)
        _, _field, _scale, unit, _valid_field = signal
        cutoff = time.monotonic() - PLOT_WINDOW_SECONDS
        samples = [
            (timestamp, value)
            for timestamp, value in self.plot_history[label]
            if timestamp >= cutoff
        ]
        values = [value for _timestamp, value in samples if value is not None]
        if not values:
            canvas.create_text(
                width / 2,
                height / 2,
                text="Warte auf gültige Messdaten...",
                fill="#555555",
            )
            return

        left, right, top, bottom = 72, width - 18, 30, height - 42
        plot_width = right - left
        plot_height = bottom - top
        minimum = min(values)
        maximum = max(values)
        padding = (
            (maximum - minimum) * 0.1
            if maximum != minimum
            else max(abs(maximum) * 0.05, 1.0)
        )
        minimum -= padding
        maximum += padding

        canvas.create_text(
            left,
            14,
            anchor="w",
            text=f"{label} ({unit})" if unit else label,
            fill="#222222",
        )

        for index in range(5):
            ratio = index / 4
            y = top + ratio * plot_height
            value = maximum - ratio * (maximum - minimum)
            canvas.create_line(left, y, right, y, fill="#e2e2e2")
            canvas.create_text(left - 8, y, anchor="e", text=f"{value:.4g}", fill="#555555")

        now = time.monotonic()
        for index in range(6):
            ratio = index / 5
            x = left + ratio * plot_width
            seconds_ago = PLOT_WINDOW_SECONDS * (1 - ratio)
            canvas.create_line(x, top, x, bottom, fill="#eeeeee")
            tick_label = "jetzt" if index == 5 else f"-{seconds_ago:.0f}s"
            canvas.create_text(x, bottom + 16, text=tick_label, fill="#555555")

        previous = None
        for timestamp, value in samples:
            if value is None:
                previous = None
                continue
            elapsed = max(0.0, timestamp - (now - PLOT_WINDOW_SECONDS))
            x = left + elapsed / PLOT_WINDOW_SECONDS * plot_width
            y = bottom - (value - minimum) / (maximum - minimum) * plot_height
            if previous is not None:
                canvas.create_line(*previous, x, y, fill="#1769aa", width=2)
            previous = (x, y)

        canvas.create_line(left, top, left, bottom, fill="#777777")
        canvas.create_line(left, bottom, right, bottom, fill="#777777")

    def toggle_recording(self):
        if self.record_csv is not None:
            self.record_file.close()
            self.record_file = None
            self.record_csv = None
            self.record_button.configure(text="Aufzeichnung starten")
            self.status_var.set("Aufzeichnung beendet")
            return

        timestamp = time.strftime("%Y%m%d-%H%M%S")
        output = filedialog.asksaveasfilename(
            title="Telemetrie-Aufzeichnung speichern",
            initialfile=f"controller_telemetry_{timestamp}.csv",
            defaultextension=".csv",
            filetypes=(("CSV-Dateien", "*.csv"), ("Alle Dateien", "*.*")),
        )
        if not output:
            return

        self.record_file = open(output, "w", newline="", encoding="utf-8")
        self.record_csv = csv.writer(self.record_file)
        self.record_csv.writerow(CSV_COLUMNS)
        self.record_file.flush()
        self.record_button.configure(text="Aufzeichnung stoppen")
        self.status_var.set(f"Aufzeichnung: {output}")

    def close(self):
        if self.record_file is not None:
            self.record_file.close()
        if self.stop_event is not None:
            self.stop_event.set()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="Live-Viewer für STM32-Sensordaten")
    parser.add_argument("--port", help="Serieller Port, z. B. COM5")
    args = parser.parse_args()

    root = tk.Tk()
    viewer = SensorViewer(root, args.port)
    if args.port:
        root.after(100, viewer.toggle_connection)
    root.mainloop()


if __name__ == "__main__":
    main()

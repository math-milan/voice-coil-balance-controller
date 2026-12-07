"""Auswertung der Renode-Szenarien der virtuellen Strecke.

Liest je Szenario <out>/<name>.plant.csv (Plant-Log), <name>.uart.bin
(USART3-Transportrahmen der Firmware) und <name>.summary.json und prueft die
Abnahmekriterien aus docs/arbeitspaket-virtual-plant-renode.md.

Aufruf: python analyze.py <outdir> <scenario> [<scenario> ...]
Ergebnis: <outdir>/results.json, <outdir>/junit.xml, Exitcode 1 bei Fehlern.
Nur Python-Standardbibliothek.
"""
import csv
import json
import math
import os
import statistics
import sys
import xml.etree.ElementTree as ET

TRANSPORT_MAGIC = (0xA5, 0x5A)
MSG_TELEMETRY = 0x01
MSG_STEP_RESPONSE = 0x04

TIM1_RATE_HZ = 10000.0
MOTION_RATE_HZ = 100.0

STATE_RUN = 3
STATE_ERROR = 4

EVENT_OVERCURRENT = 1 << 2
EVENT_VBUS_UNDERVOLTAGE = 1 << 4
EVENT_LIMIT_STALL = 1 << 14


# ----------------------------------------------------------------------
# Einlesen
# ----------------------------------------------------------------------
def crc16_modbus(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def decode_transport(raw):
    """Zerlegt den USART3-Bytestrom in Nachrichten -> {typ: text}, Fehlerzahl."""
    streams = {}
    crc_errors = 0
    i = 0
    while i + 9 <= len(raw):
        if raw[i] != TRANSPORT_MAGIC[0] or raw[i + 1] != TRANSPORT_MAGIC[1]:
            i += 1
            continue
        msg_type = raw[i + 3]
        length = raw[i + 6] | (raw[i + 7] << 8)
        end = i + 9 + length + 2
        if end > len(raw):
            break
        frame = raw[i:end]
        crc = frame[-2] | (frame[-1] << 8)
        if crc16_modbus(frame[:-2]) != crc:
            crc_errors += 1
            i += 1
            continue
        streams.setdefault(msg_type, bytearray()).extend(frame[9:-2])
        i = end
    return {k: v.decode("ascii", errors="replace") for k, v in streams.items()}, crc_errors


def parse_telemetry(text):
    rows = []
    reader = csv.reader(text.splitlines())
    header = None
    for row in reader:
        if not row:
            continue
        if row[0] == "time_ms":
            header = row
            continue
        if header is None or len(row) != len(header):
            continue
        try:
            rows.append({k: int(v) for k, v in zip(header, row)})
        except ValueError:
            continue
    return rows


def parse_plant(path):
    rows = []
    with open(path, encoding="utf-8") as f:
        version = f.readline().strip()
        reader = csv.DictReader(f)
        for row in reader:
            parsed = {}
            for k, v in row.items():
                if v is None or v == "":
                    parsed[k] = None
                else:
                    try:
                        parsed[k] = float(v)
                    except ValueError:
                        parsed[k] = v
            parsed["t"] = parsed["t_ns"] * 1e-9
            rows.append(parsed)
    return version, rows


def scenario_meta(path):
    meta = {"app": "motor", "expect": "pass", "description": ""}
    with open(path, encoding="utf-8") as f:
        for line in f:
            if not line.startswith(":"):
                continue
            body = line[1:].strip()
            for key in ("app", "expect", "description"):
                if body.startswith(key + ":"):
                    meta[key] = body.split(":", 1)[1].strip()
    return meta


# ----------------------------------------------------------------------
# Pruefungen
# ----------------------------------------------------------------------
class Checks:
    def __init__(self):
        self.items = []

    def check(self, name, ok, detail):
        self.items.append({"name": name, "ok": bool(ok), "detail": detail})

    def near(self, name, value, target, tol, unit=""):
        ok = value is not None and abs(value - target) <= tol
        self.check(name, ok, "%s = %s%s (Soll %s +- %s)" % (name, fmt(value), unit, fmt(target), fmt(tol)))

    @property
    def ok(self):
        return all(i["ok"] for i in self.items)


def fmt(v):
    if v is None:
        return "n/a"
    if isinstance(v, float):
        return "%.4g" % v
    return str(v)


def window(rows, t0, t1, key):
    return [r[key] for r in rows if t0 <= r["t"] < t1 and r.get(key) is not None]


def mean(values):
    return statistics.fmean(values) if values else None


def common_checks(c, s, plant, name):
    """Zeit-, Trigger-, DMA- und Sequenzpruefungen fuer alle Szenarien."""
    t = s["t_s"]
    periods = s["tim1_periods"]
    first = plant[0]["t"] if plant else 0.0
    c.near("tim1_rate_hz", periods / max(t - first, 1e-9), TIM1_RATE_HZ, TIM1_RATE_HZ * 0.002, " Hz")
    c.check("cc3_eq_cc4", abs(s["tim1_cc3_events"] - s["tim1_cc4_events"]) <= 1,
            "CC3 %d / CC4 %d Ereignisse" % (s["tim1_cc3_events"], s["tim1_cc4_events"]))
    expected_scans = s["tim1_cc3_events"] - s["plant_dropped_scans"] + s["plant_duplicated_scans"]
    c.check("regular_scan_per_cc3", s["adc_regular_scans"] == expected_scans,
            "ADC-Scans %d, erwartet %d (CC3 - verworfen + doppelt)" % (s["adc_regular_scans"], expected_scans))
    c.check("injected_per_cc4", s["adc_injected_conversions"] == s["tim1_cc4_events"],
            "Injected %d, CC4 %d" % (s["adc_injected_conversions"], s["tim1_cc4_events"]))
    c.check("dma_four_channels_per_scan", s["adc_dma_requests"] == 4 * s["adc_regular_scans"],
            "DMA-Requests %d = 4 x %d Scans" % (s["adc_dma_requests"], s["adc_regular_scans"]))
    c.check("no_ignored_adc_triggers", s["adc_ignored_triggers"] == 0,
            "ignorierte ADC-Trigger: %d" % s["adc_ignored_triggers"])
    if "fw_adc_sample_sequence" in s and name != "adc_drop":
        c.check("fw_adc_sequence_eq_scans", s["fw_adc_sample_sequence"] == s["adc_regular_scans"],
                "Firmware adc_regular_sequence %d, Scans %d" % (s["fw_adc_sample_sequence"], s["adc_regular_scans"]))
    if "fw_current_measurement_sequence" in s:
        c.check("current_sample_per_injected",
                s["fw_current_measurement_sequence"] == s["adc_injected_conversions"],
                "Strommessungen %d, injected %d" % (s["fw_current_measurement_sequence"], s["adc_injected_conversions"]))
        c.check("current_missed_zero", s["fw_current_missed_samples"] == 0,
                "Stromregler verpasste Messungen: %d" % s["fw_current_missed_samples"])
    if "fw_motion_sample_sequence" in s:
        expected = (t - first) * MOTION_RATE_HZ
        c.near("motion_samples", float(s["fw_motion_sample_sequence"]), expected, 3.0)
        seq = [r["motion_sample_sequence"] for r in plant if r.get("motion_sample_sequence") is not None]
        jumps = sum(1 for a, b in zip(seq, seq[1:]) if b - a not in (0, 1))
        c.check("motion_sequence_continuous", jumps == 0, "Spruenge in motion_sample_sequence: %d" % jumps)


def final_angle(plant, seconds=0.5):
    t_end = plant[-1]["t"]
    return mean(window(plant, t_end - seconds, t_end + 1, "angle_mdeg"))


def scenario_checks(name, c, s, plant, telem, streams):
    tripped = s.get("fw_supervisor_tripped")
    state = s.get("fw_regulator_state")
    events = telem[-1]["supervisor_latched_events"] if telem else None
    missed = s.get("fw_adc_samples_missed")

    if name in ("position_step", "zero_load", "adc_noise", "lift_off"):
        c.check("adc_samples_missed_zero", missed == 0, "adc_samples_missed = %s" % fmt(missed))
        c.check("no_trip", tripped == 0, "supervisor_tripped = %s, Ereignisse 0x%x" % (fmt(tripped), events or 0))
        c.check("state_run", state == STATE_RUN, "regulator_state = %s (RUN = 3)" % fmt(state))
        c.near("final_angle_mdeg", final_angle(plant), 46000.0, 1000.0 if name != "zero_load" else 500.0, " mdeg")

    if name == "position_step":
        t_reach = next((r["t"] for r in plant if r["t"] > 0.3 and r["angle_mdeg"] >= 45500.0), None)
        c.check("reaches_setpoint", t_reach is not None and t_reach < 3.0,
                "45.5 Grad erreicht bei t = %s s (Grenze 3.0 s)" % fmt(t_reach))
        peak = max(window(plant, 0.3, 10.0, "angle_mdeg") or [0.0])
        c.check("overshoot", peak <= 47500.0, "max. Winkel %s mdeg (<= 47500)" % fmt(peak))

    if name == "adc_noise":
        band = window(plant, 1.0, 1e9, "angle_mdeg")
        lo, hi = (min(band), max(band)) if band else (None, None)
        c.check("angle_band", band and lo >= 44000.0 and hi <= 48000.0,
                "Winkel ab 1 s in [%s, %s] mdeg (Band 44000..48000)" % (fmt(lo), fmt(hi)))
        vel = [abs(v) * 180000.0 / math.pi for v in window(plant, 1.0, 1e9, "angle_velocity_rad_s")]
        c.check("info_plant_velocity_peak", True,
                "Kennwert: max. reale Winkelgeschwindigkeit %s mdps (Rauschanregung)" % fmt(max(vel) if vel else None))

    if name == "zero_load":
        vel = [r["angle_velocity_mdps"] for r in telem if r["time_ms"] >= 1000]
        peak = max((abs(v) for v in vel), default=None)
        std = statistics.pstdev(vel) if len(vel) > 1 else None
        limit = 2000.0
        c.check("velocity_noise_peak", peak is not None and peak < limit,
                "max |angle_velocity_mdps| = %s (< %d) ab 1 s" % (fmt(peak), limit))
        c.check("velocity_noise_std", std is not None and std < limit / 2,
                "Std. angle_velocity_mdps = %s (< %d)" % (fmt(std), limit / 2))

    if name == "start_noise":
        c.check("state_run", state == STATE_RUN, "regulator_state = %s (RUN = 3)" % fmt(state))
        c.check("firmware_alive", s.get("fw_motion_sample_sequence", 0) >= 140,
                "motion_sample_sequence = %s (>= 140 bei 1.5 s)" % fmt(s.get("fw_motion_sample_sequence")))

    if name == "adc_drop":
        c.check("missed_detected", missed == 3, "adc_samples_missed = %s (3 verworfene Scans)" % fmt(missed))
        c.check("duplicates_injected", s["plant_duplicated_scans"] == 2,
                "doppelt gelieferte Scans: %d" % s["plant_duplicated_scans"])
        seq = s.get("fw_adc_sample_sequence")
        c.check("sequence_wrapped", seq is not None and seq < 0x10000000,
                "adc_regular_sequence nach Ueberlauf = %s" % fmt(seq))

    if name == "overcurrent":
        c.check("tripped", tripped == 1, "supervisor_tripped = %s" % fmt(tripped))
        c.check("overcurrent_event", events is not None and (events & EVENT_OVERCURRENT) != 0,
                "Telemetrie supervisor_latched_events = 0x%x" % (events or 0))
        off = next((r["t"] for r in plant if r["t"] >= 1.0 and r["duty_hb1"] == 0 and r["duty_hb2"] == 0), None)
        c.check("bridge_off_fast", off is not None and off - 1.0 <= 0.002,
                "Duty 0 nach %s ms (<= 2 ms)" % fmt(None if off is None else (off - 1.0) * 1000))
        after = [r for r in plant if off is not None and r["t"] >= off]
        c.check("bridge_stays_off", all(r["duty_hb1"] == 0 and r["duty_hb2"] == 0 for r in after),
                "kein PWM-Ausgang nach der Abschaltung")
        c.check("state_error", state == STATE_ERROR, "regulator_state = %s (ERROR = 4)" % fmt(state))
        c.check("telemetry_shows_trip", bool(telem) and telem[-1]["supervisor_tripped"] == 1,
                "serielle Telemetrie supervisor_tripped = %s" % (telem[-1]["supervisor_tripped"] if telem else "n/a"))

    if name == "start_stop":
        first = next((r for r in telem if r["angle_valid"] == 1), None)
        c.check("no_start_jump_angle", first is not None and abs(first["angle_mdeg"] - 46000) < 300,
                "erster gueltiger Winkel %s mdeg (46000 +- 300)" % fmt(first["angle_mdeg"] if first else None))
        vel = [abs(r["angle_velocity_mdps"]) for r in telem if r["time_ms"] < 300]
        c.check("no_start_jump_velocity", vel and max(vel) < 500,
                "max |angle_velocity_mdps| bis 0.3 s = %s (< 500)" % fmt(max(vel) if vel else None))
        active = any(r["duty_hb1"] or r["duty_hb2"] for r in plant if r["t"] < 1.5)
        c.check("bridge_activated", active, "Stellgroesse vor 1.5 s aktiv")
        off = [r for r in plant if r["t"] >= 1.55]
        c.check("bridge_deactivated", off and all(r["duty_hb1"] == 0 and r["duty_hb2"] == 0 for r in off),
                "Duty 0 ab 1.55 s (VBUS 12 V)")
        c.check("undervoltage_event", events is not None and (events & EVENT_VBUS_UNDERVOLTAGE) != 0,
                "supervisor_latched_events = 0x%x" % (events or 0))

    if name == "current_step":
        step = next((r for r in plant if r.get("current_setpoint_mA") == 100), None)
        c.check("setpoint_applied", step is not None, "current_setpoint_mA = 100 gesetzt")
        if step is not None:
            t0 = step["t"]
            rise = next((r["t"] for r in plant if r["t"] >= t0 and r["motor_current_A"] >= 0.09), None)
            c.check("rise_time", rise is not None and rise - t0 <= 0.010,
                    "90 mA nach %s ms (<= 10 ms)" % fmt(None if rise is None else (rise - t0) * 1000))
            settled = mean(window(plant, t0 + 0.02, t0 + 0.06, "motor_current_A"))
            c.near("settled_current_mA", None if settled is None else settled * 1000, 100.0, 10.0, " mA")
        text = streams.get(MSG_STEP_RESPONSE, "")
        c.check("step_command_accepted", "#ERR" not in text and ("#" in text),
                "Antwort der Sprungantwort-Applikation: %s" % (text.strip().splitlines()[0][:80] if text.strip() else "keine"))
        c.check("no_trip", tripped == 0, "supervisor_tripped = %s" % fmt(tripped))


def analyze(outdir, name, scenario_dir):
    meta = scenario_meta(os.path.join(scenario_dir, name + ".resc"))
    base = os.path.join(outdir, name)
    c = Checks()
    result = {"scenario": name, "description": meta["description"], "expect": meta["expect"]}
    try:
        with open(base + ".summary.json", encoding="utf-8") as f:
            s = json.load(f)
        version, plant = parse_plant(base + ".plant.csv")
        with open(base + ".uart.bin", "rb") as f:
            streams, crc_errors = decode_transport(f.read())
        telem = parse_telemetry(streams.get(MSG_TELEMETRY, ""))
        with open(base + ".telemetry.csv", "w", encoding="utf-8") as f:
            f.write(streams.get(MSG_TELEMETRY, ""))
        if MSG_STEP_RESPONSE in streams:
            with open(base + ".step_response.txt", "w", encoding="utf-8") as f:
                f.write(streams[MSG_STEP_RESPONSE])
        c.check("log_version", version == "# vcb-virtual-plant-log v1", version)
        c.check("uart_frames_crc", crc_errors == 0, "CRC-Fehler im Transport: %d" % crc_errors)
        c.check("telemetry_present", len(telem) > 0, "%d Telemetriezeilen" % len(telem))
        common_checks(c, s, plant, name)
        scenario_checks(name, c, s, plant, telem, streams)
        result["duration_s"] = s["t_s"]
        result["final_angle_mdeg"] = final_angle(plant) if plant else None
        result["supervisor_latched_events"] = telem[-1]["supervisor_latched_events"] if telem else None
    except (OSError, KeyError, ValueError, StopIteration) as e:
        c.check("artifacts", False, "Auswertung nicht moeglich: %r" % (e,))
    result["checks"] = c.items
    passed = c.ok
    if meta["expect"] == "xfail":
        result["status"] = "xpass" if passed else "xfail"
    else:
        result["status"] = "pass" if passed else "fail"
    return result


def write_junit(results, path):
    suite = ET.Element("testsuite", name="virtual_plant", tests=str(len(results)),
                       failures=str(sum(1 for r in results if r["status"] in ("fail", "xpass"))),
                       skipped=str(sum(1 for r in results if r["status"] == "xfail")))
    for r in results:
        case = ET.SubElement(suite, "testcase", classname="virtual_plant", name=r["scenario"],
                             time="%.3f" % r.get("wall_s", 0.0))
        failed = [i for i in r["checks"] if not i["ok"]]
        text = "\n".join("%s: %s" % (i["name"], i["detail"]) for i in failed)
        if r["status"] == "fail":
            ET.SubElement(case, "failure", message="%d Pruefung(en) fehlgeschlagen" % len(failed)).text = text
        elif r["status"] == "xpass":
            ET.SubElement(case, "failure", message="erwarteter Fehler ist nicht aufgetreten (xpass)")
        elif r["status"] == "xfail":
            ET.SubElement(case, "skipped", message="bekannter Befund (xfail)").text = text
    ET.ElementTree(suite).write(path, encoding="utf-8", xml_declaration=True)


def main():
    outdir = sys.argv[1]
    names = sys.argv[2:]
    scenario_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenarios")
    wall = {}
    wall_path = os.path.join(outdir, "wall_times.json")
    if os.path.exists(wall_path):
        with open(wall_path, encoding="utf-8") as f:
            wall = json.load(f)
    results = []
    for name in names:
        r = analyze(outdir, name, scenario_dir)
        r["wall_s"] = wall.get(name, 0.0)
        results.append(r)

    print("%-15s %-6s %9s %9s  %s" % ("Szenario", "Status", "t_sim[s]", "Wand[s]", "Abweichungen"))
    for r in results:
        failed = [i for i in r["checks"] if not i["ok"]]
        print("%-15s %-6s %9s %9.1f  %s" % (
            r["scenario"], r["status"].upper(), fmt(r.get("duration_s")), r["wall_s"],
            "; ".join("%s: %s" % (i["name"], i["detail"]) for i in failed) or "-"))

    with open(os.path.join(outdir, "results.json"), "w", encoding="utf-8") as f:
        json.dump(results, f, indent=2, ensure_ascii=False)
    write_junit(results, os.path.join(outdir, "junit.xml"))
    return 1 if any(r["status"] in ("fail", "xpass") for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())

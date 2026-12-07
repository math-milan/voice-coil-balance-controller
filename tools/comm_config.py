"""Laufzeitparameter der Firmware lesen und setzen (COMM_MSG_CONFIG_REQUEST).

Protokoll: software/Core/Includes/controllers/comm_config_service.h
Kanal: serieller Port (UART-Build) oder CAN ueber python-can (CAN-Build).

Beispiele:
    python comm_config.py --port COM5 get
    python comm_config.py --port COM5 gains current 52428 1310
    python comm_config.py --port COM5 limit max_abs_current_mA 4000
    python comm_config.py --port COM5 cal current 4096 -12
    python comm_config.py --port COM5 save
    python comm_config.py --can pcan:PCAN_USBBUS1 get
"""

import argparse
import struct
import sys
import time

from transport_frames import (FrameDecoder, MSG_CONFIG_REQUEST,
                              MSG_CONFIG_RESPONSE, encode_frame)

CAN_TX_ID = 0x1F1   # PC -> MCU (COMM_CAN_RX_ID)
CAN_RX_ID = 0x1F0   # MCU -> PC (COMM_CAN_TX_ID)

OP_GET_ALL = 0x01
OP_SET_GAINS = 0x10
OP_SET_CALIBRATION = 0x11
OP_SET_LIMIT = 0x12
OP_SET_STREAMING = 0x13
OP_SAVE = 0x20
OP_RESET_DEFAULTS = 0x21
OP_ACCEPT_DEFAULTS = 0x22

STATUS = {
    0: "OK", 1: "ERR_PARAM", 2: "ERR_RANGE", 3: "ERR_DRIVE_ACTIVE",
    4: "ERR_STORAGE_BUSY", 5: "ERR_STORAGE", 6: "ERR_EMPTY",
    7: "ERR_INVALID_DATA", 8: "ERR_VERSION",
    0x80: "UNKNOWN_OP", 0x81: "BAD_LENGTH", 0x82: "NO_MANAGER",
}

LOOPS = {"current": 0, "position": 1, "speed": 2}
CALIBRATIONS = {"angle": 0, "sincos": 1, "pt1000": 2, "vbus": 3, "current": 4}
LIMITS = [
    ("max_abs_current_mA", "i"), ("max_mosfet_temp_mC", "i"),
    ("max_pt1000_temp_cdeg", "i"), ("min_vbus_mV", "i"), ("max_vbus_mV", "i"),
    ("min_angle_mdeg", "i"), ("max_angle_mdeg", "i"),
    ("max_abs_velocity_mdps", "i"), ("limit_current_mA", "i"),
    ("limit_min_progress_mdeg", "i"), ("limit_stall_time_ms", "I"),
    ("overcurrent_confirm_samples", "H"), ("motion_confirm_samples", "H"),
    ("angle_source", "B"), ("require_valid_flags", "B"),
]


class SerialLink:
    def __init__(self, port, baud):
        import serial
        self.connection = serial.Serial(port, baud, timeout=0.05)

    def write(self, data):
        self.connection.write(data)

    def read(self):
        return self.connection.read(self.connection.in_waiting or 1)


class CanLink:
    def __init__(self, spec):
        import can
        interface, _, channel = spec.partition(":")
        self.bus = can.Bus(interface=interface, channel=channel or None,
                           bitrate=500000)
        self._can = can

    def write(self, data):
        for i in range(0, len(data), 8):
            self.bus.send(self._can.Message(arbitration_id=CAN_TX_ID,
                                            is_extended_id=False,
                                            data=data[i:i + 8]))

    def read(self):
        msg = self.bus.recv(0.05)
        if msg is None or msg.arbitration_id != CAN_RX_ID or msg.is_extended_id:
            return b""
        return bytes(msg.data)


def request(link, sequence, payload, timeout=1.0):
    link.write(encode_frame(MSG_CONFIG_REQUEST, sequence, payload))
    decoder = FrameDecoder()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for msg_type, _seq, data in decoder.feed(link.read()):
            if msg_type != MSG_CONFIG_RESPONSE or len(data) < 4:
                continue
            op, req_seq, status = data[0], data[1] | (data[2] << 8), data[3]
            if op == payload[0] and req_seq == sequence:
                return status, data[4:]
    raise TimeoutError("keine Antwort vom Controller")


def print_config(data):
    flags, blob = data[0], data[1:]
    print(f"dirty={bool(flags & 1)} from_eeprom={bool(flags & 2)} "
          f"motor_release_allowed={bool(flags & 4)}")
    offset = 0
    for name in CALIBRATIONS:
        slope, off = struct.unpack_from("<ii", blob, offset)
        offset += 8
        print(f"cal.{name:<8} slope_q12={slope:>8} offset={off}")
    for name in LOOPS:
        kp, ki = struct.unpack_from("<ii", blob, offset)
        offset += 8
        print(f"gains.{name:<9} kp_q16={kp:>9} ki_q16={ki}")
    for name, fmt in LIMITS:
        (value,) = struct.unpack_from("<" + fmt, blob, offset)
        offset += struct.calcsize(fmt)
        print(f"limit.{name:<28} {value}")


def build_payload(args):
    if args.command == "get":
        return bytes([OP_GET_ALL])
    if args.command == "gains":
        return struct.pack("<BBii", OP_SET_GAINS, LOOPS[args.loop], args.kp_q16, args.ki_q16)
    if args.command == "cal":
        return struct.pack("<BBii", OP_SET_CALIBRATION, CALIBRATIONS[args.sensor],
                           args.slope_q12, args.offset)
    if args.command == "limit":
        names = [name for name, _ in LIMITS]
        return struct.pack("<BBi", OP_SET_LIMIT, names.index(args.name), args.value)
    if args.command == "stream":
        return bytes([OP_SET_STREAMING, 1 if args.state == "on" else 0])
    return bytes([{"save": OP_SAVE, "defaults": OP_RESET_DEFAULTS,
                   "accept": OP_ACCEPT_DEFAULTS}[args.command]])


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    link_group = parser.add_mutually_exclusive_group(required=True)
    link_group.add_argument("--port", help="serieller Port (UART-Build), z. B. COM5")
    link_group.add_argument("--can", help="python-can 'interface:channel' (CAN-Build)")
    parser.add_argument("--baud", type=int, default=115200)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("get", help="alle Parameter lesen")
    p = sub.add_parser("gains", help="PI-Verstaerkungen setzen (Q16)")
    p.add_argument("loop", choices=LOOPS)
    p.add_argument("kp_q16", type=int)
    p.add_argument("ki_q16", type=int)
    p = sub.add_parser("cal", help="Kalibrierung setzen")
    p.add_argument("sensor", choices=CALIBRATIONS)
    p.add_argument("slope_q12", type=int)
    p.add_argument("offset", type=int)
    p = sub.add_parser("limit", help="eine Supervisor-Grenze setzen")
    p.add_argument("name", choices=[name for name, _ in LIMITS])
    p.add_argument("value", type=int)
    p = sub.add_parser("stream", help="zyklische Telemetrie ein/aus")
    p.add_argument("state", choices=["on", "off"])
    sub.add_parser("save", help="aktive Parameter ins EEPROM schreiben")
    sub.add_parser("defaults", help="Defaults laden (ungespeichert)")
    sub.add_parser("accept", help="Defaults nach EEPROM-Fehler akzeptieren")
    args = parser.parse_args()

    link = SerialLink(args.port, args.baud) if args.port else CanLink(args.can)
    sequence = int(time.monotonic() * 1000) & 0xFFFF
    status, data = request(link, sequence, build_payload(args))
    print(STATUS.get(status, f"status 0x{status:02X}"))
    if status == 0 and args.command == "get":
        print_config(data)
    return 0 if status == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

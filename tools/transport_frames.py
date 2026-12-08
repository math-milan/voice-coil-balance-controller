"""Kodierer/Decoder fuer das binaere Rahmenprotokoll der Firmware
(software/Core/Sources/comm/comm_frame.c). Gleiches Format ueber UART und
CAN (bei CAN in 8-Byte-Rahmen zerlegt, TX-ID 0x1F0, RX-ID 0x1F1).

Rahmen (little endian):
    0  0xA5           Magic 0
    1  0x5A           Magic 1
    2  version        TRANSPORT_PROTOCOL_VERSION (1)
    3  type           1 = Telemetrie, 2 = Status, 3 = Kommando, 4 = Text/Sprungantwort,
                      5 = Config-Request, 6 = Config-Response
    4  sequence u16
    6  length   u16   Nutzlastlaenge (max. 208)
    8  reserved
    9  payload[length]
    .. crc16    u16   CRC-16/MODBUS ueber Header + Nutzlast
"""

MAGIC = b"\xA5\x5A"
PROTOCOL_VERSION = 1
HEADER_SIZE = 9
CRC_SIZE = 2
MAX_PAYLOAD_SIZE = 208   # wie COMM_FRAME_MAX_PAYLOAD (comm_frame.h)

MSG_TELEMETRY = 0x01
MSG_STATUS = 0x02
MSG_COMMAND = 0x03
MSG_STEP_RESPONSE = 0x04
MSG_CONFIG_REQUEST = 0x05
MSG_CONFIG_RESPONSE = 0x06


def _make_crc_table():
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
        table.append(crc)
    return table


_CRC_TABLE = _make_crc_table()


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ byte) & 0xFF]
    return crc


def encode_frame(msg_type, sequence, payload=b""):
    """Kodiert einen Rahmen (Gegenstueck zu COMM_FRAME_ENCODE)."""
    payload = bytes(payload)
    if len(payload) > MAX_PAYLOAD_SIZE:
        raise ValueError("payload too long")
    header = bytes([MAGIC[0], MAGIC[1], PROTOCOL_VERSION, msg_type & 0xFF,
                    sequence & 0xFF, (sequence >> 8) & 0xFF,
                    len(payload) & 0xFF, len(payload) >> 8, 0])
    body = header + payload
    crc = crc16(body)
    return body + bytes([crc & 0xFF, crc >> 8])


class FrameDecoder:
    """Sucht Rahmen im Bytestrom; fehlerhafte Daten werden uebersprungen."""

    def __init__(self):
        self._buffer = bytearray()
        self.crc_errors = 0
        self.sequence_gaps = 0
        self._last_sequence = None

    def feed(self, data):
        """Liefert eine Liste von (type, sequence, payload)."""
        self._buffer.extend(data)
        frames = []
        while True:
            start = self._buffer.find(MAGIC)
            if start < 0:
                # Letztes Byte koennte der Anfang eines Magic sein.
                del self._buffer[:-1]
                break
            if start > 0:
                del self._buffer[:start]
            if len(self._buffer) < HEADER_SIZE:
                break

            version = self._buffer[2]
            length = self._buffer[6] | (self._buffer[7] << 8)
            if version != PROTOCOL_VERSION or length > MAX_PAYLOAD_SIZE:
                del self._buffer[:1]
                continue

            total = HEADER_SIZE + length + CRC_SIZE
            if len(self._buffer) < total:
                break

            frame = bytes(self._buffer[:total])
            received_crc = frame[-2] | (frame[-1] << 8)
            if crc16(frame[:-CRC_SIZE]) != received_crc:
                self.crc_errors += 1
                del self._buffer[:1]
                continue

            del self._buffer[:total]
            msg_type = frame[3]
            sequence = frame[4] | (frame[5] << 8)
            if self._last_sequence is not None and \
                    sequence != ((self._last_sequence + 1) & 0xFFFF):
                self.sequence_gaps += 1
            self._last_sequence = sequence
            frames.append((msg_type, sequence, frame[HEADER_SIZE:HEADER_SIZE + length]))
        return frames


class TextStream:
    """Setzt Textnutzlasten (ggf. auf mehrere Rahmen verteilt) zu Zeilen zusammen."""

    def __init__(self):
        self._pending = ""

    def feed(self, payload):
        self._pending += payload.decode("ascii", errors="replace")
        *lines, self._pending = self._pending.split("\n")
        return [line.strip("\r") for line in lines if line.strip()]


class LineReader:
    """Liest Rahmen von einer pyserial-Verbindung und liefert fertige Textzeilen.

    Jeder Nachrichtentyp hat einen eigenen Zeilenpuffer, damit sich verschraenkte
    Telemetrie- und Sprungantwort-Rahmen nicht vermischen.
    """

    def __init__(self, connection):
        self.connection = connection
        self.decoder = FrameDecoder()
        self._streams = {}

    def read_lines(self):
        """Liefert eine Liste von (msg_type, line); leer, wenn nichts ankam."""
        data = self.connection.read(self.connection.in_waiting or 1)
        if not data:
            return []
        lines = []
        for msg_type, _sequence, payload in self.decoder.feed(data):
            stream = self._streams.setdefault(msg_type, TextStream())
            lines.extend((msg_type, line) for line in stream.feed(payload))
        return lines

"""
Minimal AIS (!AIVDM) decoder for the recordings' PuTTY logs.

Decodes position reports (types 1, 2, 3 class A; 18 class B; 19 class B
extended) and static data with ship dimensions (type 5 class A, 19, and
24 part B). Field positions follow ITU-R M.1371.
"""

from dataclasses import dataclass, field

SIXBIT_TEXT = "@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_ !\"#$%&'()*+,-./0123456789:;<=>?"


@dataclass
class Position:
    mmsi: int
    message_type: int
    lat: float
    lon: float
    sog_kn: float
    cog_deg: float
    heading_deg: float
    second: int
    line: int


@dataclass
class Static:
    mmsi: int
    name: str = ""
    to_bow: int = 0
    to_stern: int = 0
    to_port: int = 0
    to_starboard: int = 0
    ship_type: int = 0

    @property
    def length_m(self):
        return self.to_bow + self.to_stern

    @property
    def beam_m(self):
        return self.to_port + self.to_starboard


def _bits(payload, fill):
    bits = []
    for char in payload:
        value = ord(char) - 48
        if value > 40:
            value -= 8
        bits.extend((value >> (5 - i)) & 1 for i in range(6))
    return bits[: len(bits) - fill] if fill else bits


def _uint(bits, start, length):
    value = 0
    for bit in bits[start : start + length]:
        value = (value << 1) | bit
    return value


def _int(bits, start, length):
    value = _uint(bits, start, length)
    return value - (1 << length) if value >> (length - 1) else value


def _text(bits, start, length):
    chars = [SIXBIT_TEXT[_uint(bits, start + i, 6)] for i in range(0, length, 6)]
    return "".join(chars).replace("@", " ").strip()


def _dimensions(bits, start):
    return (
        _uint(bits, start, 9),
        _uint(bits, start + 9, 9),
        _uint(bits, start + 18, 6),
        _uint(bits, start + 24, 6),
    )


def parse(lines):
    """Return (positions, statics by mmsi) from NMEA lines."""
    positions = []
    statics = {}
    fragments = {}

    for number, raw in enumerate(lines):
        line = raw.strip()
        start = line.find("!AIVDM")
        if start < 0:
            continue
        parts = line[start:].split(",")
        if len(parts) < 7:
            continue
        total, index, sequence = int(parts[1]), int(parts[2]), parts[3]
        payload = parts[5]
        fill = int(parts[6].split("*")[0] or 0)

        if total > 1:
            key = (sequence, parts[4])
            fragments.setdefault(key, {})[index] = (payload, fill)
            if len(fragments[key]) < total:
                continue
            pieces = fragments.pop(key)
            payload = "".join(pieces[i][0] for i in range(1, total + 1))
            fill = pieces[total][1]

        bits = _bits(payload, fill)
        if len(bits) < 38:
            continue
        message_type = _uint(bits, 0, 6)
        mmsi = _uint(bits, 8, 30)

        if message_type in (1, 2, 3) and len(bits) >= 143:
            positions.append(
                Position(
                    mmsi, message_type,
                    lat=_int(bits, 89, 27) / 600000.0,
                    lon=_int(bits, 61, 28) / 600000.0,
                    sog_kn=_uint(bits, 50, 10) / 10.0,
                    cog_deg=_uint(bits, 116, 12) / 10.0,
                    heading_deg=_uint(bits, 128, 9),
                    second=_uint(bits, 137, 6),
                    line=number,
                )
            )
        elif message_type in (18, 19) and len(bits) >= 139:
            positions.append(
                Position(
                    mmsi, message_type,
                    lat=_int(bits, 85, 27) / 600000.0,
                    lon=_int(bits, 57, 28) / 600000.0,
                    sog_kn=_uint(bits, 46, 10) / 10.0,
                    cog_deg=_uint(bits, 112, 12) / 10.0,
                    heading_deg=_uint(bits, 124, 9),
                    second=_uint(bits, 133, 6),
                    line=number,
                )
            )
            if message_type == 19 and len(bits) >= 301:
                static = statics.setdefault(mmsi, Static(mmsi))
                static.name = _text(bits, 143, 120)
                static.ship_type = _uint(bits, 263, 8)
                (static.to_bow, static.to_stern,
                 static.to_port, static.to_starboard) = _dimensions(bits, 271)
        elif message_type == 5 and len(bits) >= 270:
            static = statics.setdefault(mmsi, Static(mmsi))
            static.name = _text(bits, 112, 120)
            static.ship_type = _uint(bits, 232, 8)
            (static.to_bow, static.to_stern,
             static.to_port, static.to_starboard) = _dimensions(bits, 240)
        elif message_type == 24 and len(bits) >= 160:
            static = statics.setdefault(mmsi, Static(mmsi))
            if _uint(bits, 38, 2) == 0:
                static.name = _text(bits, 40, 120)
            elif len(bits) >= 162:
                static.ship_type = _uint(bits, 40, 8)
                (static.to_bow, static.to_stern,
                 static.to_port, static.to_starboard) = _dimensions(bits, 132)

    return positions, statics

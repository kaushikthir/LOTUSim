"""
Reader for Navtech .colraw recordings (Colossus protocol).

File layout (worked out from the recordings, not from a spec):

    record = uint32 length (LE) | uint32 type (LE) | 5 bytes | payload
    type 10   payload is a plain Colossus message (configuration)
    type 255  payload is raw-deflate-compressed; it inflates to one
              inner record (13-byte header) holding a Colossus message

Colossus message = 16-byte signature 00 01 03 03 07 07 0F 0F 1F 1F 3F 3F
7F 7F FE FE | version (1) | message id (1) | payload length (uint32 BE).

    id 10  configuration: azimuth samples, bin size (0.1 mm), range in
           bins, encoder size, rotation (mHz), packet rate, range gain,
           range offset (all big-endian), then protobuf settings
    id 30  FFT data: data offset (uint16 BE), sweep counter (uint16 BE),
           azimuth encoder count (uint16 BE), UNIX seconds (uint32,
           little-endian in these files), nanoseconds (uint32, little-
           endian), then one uint8 per range bin
"""

import struct
import zlib
from dataclasses import dataclass, field

import numpy as np

SIGNATURE = bytes.fromhex("000103030707" "0f0f1f1f3f3f7f7ffefe")
CONFIGURATION = 10
FFT_DATA = 30


@dataclass
class Configuration:
    azimuth_samples: int
    bin_size_m: float
    range_in_bins: int
    encoder_size: int
    rotation_hz: float
    packet_rate: int
    range_gain: float
    range_offset: float
    model: str = ""


@dataclass
class Azimuth:
    sweep: int
    encoder: int
    time_s: float
    bins: np.ndarray = field(repr=False)


def _message(buffer):
    """(message id, payload) of a Colossus message, or None."""
    start = buffer.find(SIGNATURE)
    if start < 0 or len(buffer) < start + 22:
        return None
    message_id = buffer[start + 17]
    (length,) = struct.unpack_from(">I", buffer, start + 18)
    return message_id, buffer[start + 22 : start + 22 + length]


def _configuration(payload):
    values = struct.unpack_from(">HHHHHHff", payload, 0)
    model = ""
    marker = payload.find(b"MAR")
    if marker >= 0:
        end = marker
        while end < len(payload) and 32 < payload[end] < 127:
            end += 1
        model = payload[marker:end].decode()
    return Configuration(
        azimuth_samples=values[0],
        bin_size_m=values[1] * 1e-4,
        range_in_bins=values[2],
        encoder_size=values[3],
        rotation_hz=values[4] / 1000.0,
        packet_rate=values[5],
        range_gain=values[6],
        range_offset=values[7],
        model=model,
    )


def _fft(payload):
    offset, sweep, encoder = struct.unpack_from(">HHH", payload, 0)
    seconds, split = struct.unpack_from("<II", payload, 6)
    return Azimuth(
        sweep=sweep,
        encoder=encoder,
        time_s=seconds + split * 1e-9,
        bins=np.frombuffer(payload, dtype=np.uint8, offset=offset),
    )


def read(path, max_azimuths=None):
    """Yield Configuration and Azimuth objects in file order."""
    count = 0
    with open(path, "rb") as stream:
        while True:
            header = stream.read(13)
            if len(header) < 13:
                return
            length, record_type = struct.unpack_from("<II", header, 0)
            payload = stream.read(length)
            if len(payload) < length:
                return
            if record_type == 255:
                payload = zlib.decompress(payload, -15)
            message = _message(payload)
            if message is None:
                continue
            message_id, body = message
            if message_id == CONFIGURATION:
                yield _configuration(body)
            elif message_id == FFT_DATA:
                yield _fft(body)
                count += 1
                if max_azimuths is not None and count >= max_azimuths:
                    return


def rotations(path, max_rotations=None, min_fill=0.85):
    """
    Yield (configuration, time_s, image, filled) per rotation: image of
    shape (azimuth_samples, range_in_bins), row = floor(encoder * N /
    encoder_size); filled marks the rows received (high-range MAS10
    settings drop some azimuths, e.g. 361 of 400 at 7744 bins).
    """
    configuration = None
    image = None
    filled = None
    previous = None
    produced = 0
    start_time = 0.0

    for item in read(path):
        if isinstance(item, Configuration):
            configuration = item
            continue
        if configuration is None:
            continue
        n = configuration.azimuth_samples
        index = (item.encoder * n // configuration.encoder_size) % n
        if image is None:
            image = np.zeros((n, len(item.bins)), dtype=np.uint8)
            filled = np.zeros(n, dtype=bool)
            start_time = item.time_s
        if previous is not None and index < previous:
            if filled.mean() >= min_fill:
                yield configuration, start_time, image.copy(), filled.copy()
                produced += 1
                if max_rotations is not None and produced >= max_rotations:
                    return
            image[:] = 0
            filled[:] = False
            start_time = item.time_s
        image[index] = item.bins
        filled[index] = True
        previous = index

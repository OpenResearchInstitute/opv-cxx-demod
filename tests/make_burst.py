#!/usr/bin/env python3
"""Build the frames of one transmission, as opv-modem puts them on the air.

Writes 134-byte frames to stdout for `opv-mod -R -P`:

    REAL real frames (random payload, numbered so each one is unique)
    DUMMY dummy frames (same header, all-zero payload: the hang time)
    1 postamble frame (same header, Barker-11 fill, 0x00 delimiter)

`opv-mod -P` adds the one-frame preamble in front. Nothing here is a new
frame format: the three kinds are copied from opv-modem.cpp
(make_dummy_frame, make_postamble_frame).

Usage: make_burst.py [REAL [DUMMY [SEED [STATION]]]]   (defaults 20 25 1 W6ORI)
"""
import random
import sys

FRAME_BYTES = 134
HEADER_BYTES = 12
BARKER_11_FILL = bytes([0xE2, 0x5C, 0x4B, 0x89, 0x71, 0x2E,
                        0x25, 0xC4, 0xB8, 0x97, 0x12])


def base40(station):
    """Station identifier to 6 bytes. First character is the least significant."""
    alphabet = {**{chr(ord('A') + i): 1 + i for i in range(26)},
                **{chr(ord('0') + i): 27 + i for i in range(10)},
                '-': 37, '/': 38, '.': 39}
    value = 0
    for ch in reversed(station.upper()):
        value = value * 40 + alphabet[ch]
    return value.to_bytes(6, 'big')


def header(station):
    return base40(station) + bytes([0xBB, 0xAA, 0xDD]) + bytes(3)


def real_frames(count, seed, station):
    rng = random.Random(seed)
    frames = []
    for n in range(count):
        payload = bytearray(rng.getrandbits(8) for _ in range(FRAME_BYTES - HEADER_BYTES))
        payload[0] = n & 0xFF          # frame number, so no two frames are alike
        payload[1] = (n >> 8) & 0xFF
        frames.append(header(station) + bytes(payload))
    return frames


def dummy_frame(station):
    return header(station) + bytes(FRAME_BYTES - HEADER_BYTES)


def postamble_frame(station):
    fill_len = FRAME_BYTES - HEADER_BYTES - 1
    fill = bytes(BARKER_11_FILL[i % 11] for i in range(fill_len))
    return header(station) + fill + b'\x00'


def burst(real=20, dummy=25, seed=1, station='W6ORI'):
    return (real_frames(real, seed, station)
            + [dummy_frame(station)] * dummy
            + [postamble_frame(station)])


if __name__ == '__main__':
    a = sys.argv[1:]
    real = int(a[0]) if len(a) > 0 else 20
    dummy = int(a[1]) if len(a) > 1 else 25
    seed = int(a[2]) if len(a) > 2 else 1
    station = a[3] if len(a) > 3 else 'W6ORI'
    sys.stdout.buffer.write(b''.join(burst(real, dummy, seed, station)))

#!/usr/bin/env python3
"""Send a fixed test pattern of Opulent Voice frames to the local modem.

Usage: python3 traffic.py CALLSIGN

Sends, to the modem's frame port on this machine (UDP 57372):
  - five single-frame transmissions, four seconds apart (like chat messages)
  - one 8 second transmission of 200 frames, one every 40 ms (like voice)
Each frame has a normal header (callsign, default token) and an all-zero
payload, the same payload the modem's own dummy frames carry.
This bypasses Interlocutor: it exercises the modem and the radios only.
"""
import socket
import sys
import time

MODEM_ADDRESS = ('127.0.0.1', 57372)
FRAME_PERIOD = 0.040
BASE40 = {**{chr(ord('A') + i): i + 1 for i in range(26)},
          **{chr(ord('0') + i): i + 27 for i in range(10)},
          '-': 37, '/': 38, '.': 39}


def encode_callsign(callsign):
    """Base-40, six bytes, big-endian: the same rule as opv-modem's encode_base40."""
    value = 0
    for character in reversed(callsign.upper()):
        value = value * 40 + BASE40[character]
    return value.to_bytes(6, 'big')


def send_frames(sock, frame, count):
    """Send count frames on a steady 40 ms schedule."""
    start = time.monotonic()
    for i in range(count):
        delay = start + i * FRAME_PERIOD - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        sock.sendto(frame, MODEM_ADDRESS)


callsign = sys.argv[1]
frame = encode_callsign(callsign) + bytes([0xBB, 0xAA, 0xDD]) + bytes(3) + bytes(122)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for message in range(5):
    send_frames(sock, frame, 1)
    time.sleep(4.0)
send_frames(sock, frame, 200)
time.sleep(3.0)          # let the dummy frames and postamble go out
print('%s: sent 5 single frames and one 200-frame transmission' % callsign)

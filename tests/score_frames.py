#!/usr/bin/env python3
"""Score a receiver's raw output against the frames that were sent.

Usage: score_frames.py SENT.bin RECEIVED.bin [BURSTS]

SENT.bin is one transmission from make_burst.py; BURSTS is how many times it
was sent (default 1). Prints one line:

    intact  expected  garbage  first  map

    intact    received frames that match a sent frame byte for byte, in order
    expected  frames sent (BURSTS x frames per transmission)
    garbage   received frames that match nothing sent
    first     index, within its transmission, of the first frame recovered
              from the FIRST transmission (-1 if none)
    map       one character per received frame: r real, d dummy, P postamble,
              X garbage; '|' marks where the receiver moved on to the next
              transmission
"""
import sys

FRAME = 134


def frames(path):
    data = open(path, 'rb').read()
    return [data[i:i + FRAME] for i in range(0, len(data) - FRAME + 1, FRAME)]


def main():
    sent = frames(sys.argv[1])
    got = frames(sys.argv[2])
    bursts = int(sys.argv[3]) if len(sys.argv) > 3 else 1

    def kind(f):
        if f == sent[-1]:
            return 'P'
        return 'd' if not any(f[12:]) else 'r'

    # Walk the received frames against the sent sequence. Real frames are
    # unique; the dummies are identical, so match each to the next unclaimed
    # position at or after the cursor.
    intact = garbage = 0
    first = -1
    marks = []
    burst, cursor = 0, 0
    for f in got:
        pos = -1
        for b in range(burst, bursts):
            start = cursor if b == burst else 0
            for i in range(start, len(sent)):
                if sent[i] == f:
                    pos = i
                    break
            if pos >= 0:
                if b != burst:
                    marks.append('|' * (b - burst))
                burst = b
                break
        if pos < 0:
            garbage += 1
            marks.append('X')
            continue
        intact += 1
        marks.append(kind(f))
        if burst == 0 and first < 0:
            first = pos
        cursor = pos + 1
        if cursor >= len(sent):
            burst, cursor = burst + 1, 0
            if burst < bursts:
                marks.append('|')
    print(intact, len(sent) * bursts, garbage, first, ''.join(marks) or '-')


if __name__ == '__main__':
    main()

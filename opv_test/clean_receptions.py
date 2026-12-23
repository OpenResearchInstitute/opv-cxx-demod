import csv, sys
from collections import defaultdict
totals = defaultdict(lambda: [0, 0, 0, 0])   # receptions, exact, frames sent, frames heard
for row in csv.DictReader(open(sys.argv[1])):
    clean = row["listener_was_transmitting"] == "no" and row["others_transmitting"] == ""
    if not clean or row["frames_sent"] == "":
        continue
    sent, heard = int(row["frames_sent"]), int(row["frames_heard"])
    for key in (("listener", row["listener"], ""), ("pair", row["sender"], row["listener"])):
        t = totals[key]; t[0] += 1; t[1] += (sent == heard); t[2] += sent; t[3] += heard
for (kind, a, b), (n, exact, sent, heard) in sorted(totals.items()):
    name = f"{a} listening" if kind == "listener" else f"  {a} heard by {b}"
    print(f"{name:34s} {n:3d} clean, {exact:3d} exact, frames {heard}/{sent} ({100*heard/sent:.1f}%)")

# opv_test: over-the-air test of Opulent Voice stations

A repeatable test for a group of stations that can hear each other, each a
computer running `scripts/opv-pluto.sh` with a PlutoSDR. It was written at
Open Research Institute Remote Labs in December 2026 for four Raspberry Pi 4
stations, and it is how the transmitter keying and lead silence changes were
measured.

It sends the same traffic every time and records every frame each station
receives as good or damaged, so two runs can be compared.

**What it does not test:** Interlocutor. The sender hands frames straight to
the modem. It measures the modem and the radios.

## The pieces

| File | Runs on | What it does |
|---|---|---|
| `opv_test.sh` | a control machine | runs the whole test and saves `results_LABEL.txt` |
| `traffic.py` | each station | sends the test pattern to the local modem |
| `rows.awk` | the control machine | turns a modem log into one row of marks per reception |
| `make_figures.py` | anywhere with matplotlib | draws a before/after frame map and summary from two result files |
| `look.py` | a station | finds the strongest signal in a recording, second by second; used to align station frequencies |
| `keyup.py` | a station | shows how a transmitter comes back after being switched off and on |

## The test pattern

`python3 traffic.py CALLSIGN` sends, to UDP port 57372 on the same machine:

- five single-frame transmissions, four seconds apart (like chat messages);
- one transmission of 200 frames, one every 40 ms (like 8 seconds of voice).

Each frame has a normal header and an all-zero payload, the same payload the
modem's own dummy frames carry. On the air each single-frame transmission is
27 frames (1 real, 25 dummy, 1 postamble) and the long one is 226, so a
station sends 361 frames per run.

## Running it

1. Set the station names and callsigns at the top of `opv_test.sh`, and the
   same callsigns in `rows.awk`.
2. Copy the sender to each station:
   `for s in a b c d; do ssh opv-$s.DOMAIN 'cat > ~/traffic.py' < traffic.py; done`
3. On each station, start the modem with its log kept where the test looks
   for it: `./scripts/opv-pluto.sh -u ip:PLUTO -f FREQ -v 2>&1 | tee ~/modem_X.log`
   (`tee` empties the log on every start.)
4. On the control machine, with nobody transmitting: `./opv_test.sh LABEL`

It listens to the idle channel for two minutes, has each station transmit in
turn, and takes about five minutes in all.

## Reading the results

```
IDLE after opv-c 0
ROWS after opv-a cccccccccccccccccccccccccccX
```

- `IDLE`: frames a receiver produced in two minutes with nobody
  transmitting. All of them are false.
- `ROWS`: one reception. A letter (a, b, c, d) is a frame whose callsign
  decoded; X is any other frame. The one or two X's after the last letter
  are the receiver coasting after the postamble.

A station also hears itself, so there are rows for all sixteen
sender-and-receiver pairs. Self-reception rows show extra X's at each end,
from the station's own transmitter switching on and off beside it.

To compare two configurations, run it once for each with different labels,
then `python3 make_figures.py` in the folder holding `results_before.txt` and
`results_after.txt`.

## Reference result

ORI Remote Labs, 17 December 2026, four Raspberry Pi 4 stations with
PlutoSDRs on 431.350 MHz, twelve cross-station paths of 361 frames each:

| Configuration | Frames intact |
|---|---|
| `--carrier-always-on --lead-silence 0` (the behaviour before these changes) | 3,939 of 4,332 (90.9%) |
| defaults (transmitter keyed, 100 ms lead silence) | 4,323 of 4,332 (99.8%) |

## Things learned the hard way

- A one-frame chat message is the hardest thing to deliver and a poor link
  test taken alone. Count frames over several seconds as well.
- Stations must agree in frequency to about 2 kHz. PlutoSDRs of different
  board revisions sat several kilohertz apart at the same setting. Find the
  offset with `look.py`, then confirm it with frame counts.
- Do not judge a station's transmit level with its own receiver.

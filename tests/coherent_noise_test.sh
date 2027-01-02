#!/bin/bash
#------------------------------------------------------------------------------
# coherent_noise_test.sh - does the streaming receiver work when it was already
# listening to noise before the transmission started?
#------------------------------------------------------------------------------
# The loopback tests in the Makefile start a burst at the first sample, with
# nothing in front of it. A radio never sees that: there is receiver noise
# before every transmission, the transmitter is off frequency by some amount,
# and its symbols do not line up with the receiver's sample counter. This test
# supplies all three (tests/channel_sim.cpp) and counts frames.
#
# A transmission here is what opv-modem sends: preamble, 20 real frames, 25
# dummy frames, postamble (46 frames to deliver). Levels are PlutoSDR-like:
# noise 94 counts rms, signal 12 dB above it unless the row says otherwise.
#
# Usage:  tests/coherent_noise_test.sh [quick|full]        (default quick)
#         FLAGS="-s -c -A" tests/coherent_noise_test.sh     # another receiver
#
# FLAGS are the opv-demod options under test (default "-s -c", streaming
# coherent). "-s -c -A" is the coherent receiver as it was before 21 December
# 2026 and fails most rows; "-s" is the non-coherent receiver.
#
# Exit status is 0 only if every row with a requirement meets it.
#------------------------------------------------------------------------------
set -u
cd "$(dirname "$0")/.."
BIN=${BINDIR:-bin}
FLAGS=${FLAGS:-"-s -c"}
MODE=${1:-quick}
if [ "$MODE" = full ]; then SEEDS=10; else SEEDS=3; fi

T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
fail=0

# one transmission, full length and one-frame (a chat message)
python3 tests/make_burst.py 20 25 1 > "$T/sent.bin"
python3 tests/make_burst.py 1 25 1  > "$T/sent1.bin"
$BIN/opv-mod -R -P < "$T/sent.bin"  > "$T/tx.iq"  2>/dev/null
$BIN/opv-mod -R -P < "$T/sent1.bin" > "$T/tx1.iq" 2>/dev/null

# a long transmission with NO preamble, for joining part way through:
# 100 real frames, 25 dummy frames, postamble (126 frames, about 5 seconds)
python3 tests/make_burst.py 100 25 2 > "$T/sentlong.bin"
$BIN/opv-mod -R < "$T/sentlong.bin" > "$T/txlong.iq" 2>/dev/null

# row NAME NEED_PERCENT SENT TX BURSTS channel_sim-options...
#   NEED_PERCENT: least percentage of frames that must arrive intact, with no
#   garbage frames allowed; "-" means report only.
row() {
    local name=$1 need=$2 sent=$3 tx=$4 bursts=$5; shift 5
    local intact=0 expected=0 garbage=0
    for seed in $(seq 1 $SEEDS); do
        $BIN/channel_sim -b "$bursts" -r "$seed" "$@" < "$tx" \
            | $BIN/opv-demod $FLAGS -r -q > "$T/rx.bin" 2>/dev/null
        read -r i e g _ < <(python3 tests/score_frames.py "$sent" "$T/rx.bin" "$bursts")
        intact=$((intact + i)); expected=$((expected + e)); garbage=$((garbage + g))
    done
    local verdict="    "
    if [ "$need" != "-" ]; then
        if [ $((intact * 100)) -ge $((expected * need)) ] && [ "$garbage" -eq 0 ]; then
            verdict="ok  "
        else
            verdict="FAIL"; fail=1
        fi
    fi
    printf "%s %-58s %5d of %5d intact, %3d garbage\n" "$verdict" "$name" "$intact" "$expected" "$garbage"
}

# late_row NAME LEAST SKIP_MS channel_sim-options...
#   The receiver starts listening SKIP_MS into the long transmission, which
#   has no preamble. LEAST is the fewest frames that must arrive intact in
#   every run, with no garbage; "-" means report only. The row prints the
#   worst run.
late_row() {
    local name=$1 least=$2 skip=$3; shift 3
    local worst=999999 garbage=0
    for seed in $(seq 1 $SEEDS); do
        $BIN/channel_sim -l 0 -t 100 -k "$skip" -r "$seed" "$@" < "$T/txlong.iq" \
            | $BIN/opv-demod $FLAGS -r -q > "$T/rx.bin" 2>/dev/null
        read -r i e g _ < <(python3 tests/score_frames.py "$T/sentlong.bin" "$T/rx.bin" 1)
        [ "$i" -lt "$worst" ] && worst=$i
        garbage=$((garbage + g))
    done
    local verdict="    "
    if [ "$least" != "-" ]; then
        if [ "$worst" -ge "$least" ] && [ "$garbage" -eq 0 ]; then verdict="ok  "; else verdict="FAIL"; fail=1; fi
    fi
    printf "%s %-58s %5d intact in the worst run, %3d garbage\n" "$verdict" "$name" "$worst" "$garbage"
}

# idle_row NAME SECONDS channel_sim-options...
#   Nothing is transmitted: noise, plus whatever the options add (a carrier).
#   Any frame at all is a failure.
idle_row() {
    local name=$1 secs=$2; shift 2
    local frames
    frames=$($BIN/channel_sim -b 0 -l $((secs * 1000)) -t 0 "$@" < /dev/null \
             | $BIN/opv-demod $FLAGS -r -q 2>/dev/null | wc -c)
    frames=$((frames / 134))
    local verdict="ok  "
    if [ "$frames" -ne 0 ]; then verdict="FAIL"; fail=1; fi
    printf "%s %-58s %5d frames\n" "$verdict" "$name" "$frames"
}

# The non-coherent receiver needs about 3 dB more signal than the coherent
# one, so the weakest required row is a requirement for coherent only.
case "$FLAGS" in *-c*) weak=97; weak_late=84 ;; *) weak=-; weak_late=- ;; esac

echo "=== Noise-before-burst test: opv-demod $FLAGS  ($MODE, $SEEDS runs per row) ==="
row "burst at the first sample (what test-coherent does)"   100 "$T/sent.bin"  "$T/tx.iq"  1 -l 0 -t 100
row "400 ms of noise first, on frequency"                   100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400
row "400 ms of noise first, 300 Hz high"                    100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 300
row "400 ms of noise first, 1900 Hz high"                   100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 1900
row "400 ms of noise first, 1900 Hz low"                    100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f -1900
row "three stations in turn, 120 ms apart, -800/+100/+1000 Hz" 100 "$T/sent.bin" "$T/tx.iq" 3 -l 120 -g 120 -f -800 -d 900
row "four one-frame messages, 400 ms apart, 1200 Hz low"    100 "$T/sent1.bin" "$T/tx1.iq" 4 -l 400 -g 400 -f -1200
row "bare carrier for 100 ms before the burst (LO leak)"    100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 700 -c -10
row "signal 0 dB over noise, 500 Hz high"                   100 "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -s 0
row "signal 6 dB under noise, 500 Hz high"               $weak "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -s -6
row "signal 8 dB under noise, 500 Hz high"                    - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -s -8
row "signal 10 dB under noise, 500 Hz high"                   - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -s -10


echo "--- a bare carrier must not be taken for a signal"
row "carrier 100 ms before and 280 ms after, one-frame messages" 100 "$T/sent1.bin" "$T/tx1.iq" 4 -l 400 -g 400 -f 700 -c -10 -e 280
row "the same, carrier as strong as the signal"             100 "$T/sent1.bin" "$T/tx1.iq" 4 -l 400 -g 400 -f 700 -c 0 -e 280
# A steady carrier UNDER the signal is reported, not required. The coherent
# receiver decodes through one 6 dB under the signal with no errors to correct,
# but the carrier lifts the Viterbi metric past the 1072 commit limit and the
# frames are not delivered. That limit is a separate, open decision.
row "steady carrier 2 kHz away, 10 dB under the signal"       - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -a 2
row "steady carrier 2 kHz away, 6 dB under the signal"        - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -a 6
row "steady carrier 2 kHz away, as strong as the signal"      - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -a 12
row "steady carrier 2 kHz away, 6 dB over the signal"         - "$T/sent.bin"  "$T/tx.iq"  1 -l 400 -f 500 -a 18

echo "--- joining a transmission already in progress (no preamble to help)"
late_row "join 1.5 s in, on frequency"                       86 1500
late_row "join 1.5 s in, 1900 Hz high"                       86 1500 -f 1900
late_row "join 1.5 s in, signal 6 dB under noise"     $weak_late 1500 -f -600 -s -6
late_row "join 1.5 s in, signal 8 dB under noise"             - 1500 -f -600 -s -8

echo "--- nothing transmitted: no frames at all"
secs=20; [ "$MODE" = full ] && secs=120
idle_row "$secs s of noise and nothing else"                  $secs
idle_row "20 s, steady carrier 10 dB under the noise"         20 -a -10
idle_row "20 s, steady carrier level with the noise"          20 -a 0
idle_row "20 s, steady carrier 20 dB over the noise"          20 -a 20
idle_row "20 s, steady carrier 40 dB over the noise"          20 -a 40 -A -2117

if [ $fail -eq 0 ]; then echo "PASS"; else echo "FAILED"; fi
exit $fail

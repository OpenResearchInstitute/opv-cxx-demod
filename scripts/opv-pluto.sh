#!/bin/bash
#
# opv-pluto.sh - OPV PlutoSDR Transceiver
#
# Copyright 2026 Open Research Institute, Inc.
# SPDX-License-Identifier: MIT
#
# Usage:
#   ./opv-pluto.sh                    # Default: 435 MHz simplex
#   ./opv-pluto.sh -f 435000000       # Specify frequency
#   ./opv-pluto.sh --tx-freq 435000000 --rx-freq 440000000  # Split
#
# Runs full-duplex: Interlocutor ↔ PlutoSDR ↔ RF
#

set -e

# =============================================================================
# CONFIGURATION
# =============================================================================

# Find script directory and repo root
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

# If script is in repo root, use current directory
if [[ -d "$SCRIPT_DIR/bin" ]]; then
    REPO_ROOT="$SCRIPT_DIR"
elif [[ -d "$SCRIPT_DIR/../bin" ]]; then
    REPO_ROOT="$SCRIPT_DIR/.."
fi

PLUTO_URI="ip:192.168.2.1"
TX_FREQ=435000000
RX_FREQ=435000000
SAMPLE_RATE=2168000
TX_GAIN=-20
RX_GAIN=40
# Samples per transfer to and from the PlutoSDR. 43360 is half of one 40 ms
# frame. On Raspberry Pi 4 stations (three tested, PlutoSDR Rev.B and Rev.C,
# libiio 0.26) the earlier value of 346880 (four frames) delivered a fraction
# of real time and then failed with "Unable to refill buffer: Broken pipe",
# which silently killed the receive half of this script. 86720, 43360, 32768
# and 21680 all passed a 10 second read test. Why the large value fails is
# not known.
BUFFER_SIZE=43360
TX_PORT=57372                        # Listen for frames from Interlocutor
RX_PORT=57373                        # Send decoded frames to Interlocutor
PREAMBLE_FRAMES=1                    # Preamble frame periods (each 40ms)
HANG_FRAMES=25                       # Dummy frames before postamble
KEY_TRANSMITTER=1                    # 1: transmitter is off between transmissions
KEY_DOWN_DELAY_MS=200                # Wait after a transmission before switching off
LEAD_SILENCE_MS=100                  # Silence sent ahead of each transmission (40 is too little on a Pi 4)
VERBOSE=0
COHERENT=0                           # 1: coherent receiver (--coherent); default non-coherent

OPV_MODEM="$REPO_ROOT/bin/opv-modem"

# PIDs for cleanup
TX_PID=""
RX_PID=""
IIO_TX_PID=""
IIO_RX_PID=""
TX_FIFO=""

# =============================================================================
# USAGE
# =============================================================================

usage() {
    cat << EOF
Usage: $(basename "$0") [OPTIONS]

OPV PlutoSDR Transceiver - Full duplex Interlocutor integration.

Frequency Options:
  -f, --frequency HZ     Simplex frequency (default: 435 MHz)
  --tx-freq HZ           TX frequency (for split operation)
  --rx-freq HZ           RX frequency (for split operation)

Radio Options:
  --tx-gain DB           TX gain in dB (default: $TX_GAIN)
  --rx-gain DB           RX gain in dB (default: $RX_GAIN)
  -u, --uri URI          PlutoSDR URI (default: $PLUTO_URI)
  --buffer-size SAMPLES  Samples per transfer to and from the PlutoSDR
                         (default: $BUFFER_SIZE, half a frame)

Network Options:
  --tx-port PORT         UDP port to receive from Interlocutor (default: $TX_PORT)
  --rx-port PORT         UDP port to send to Interlocutor (default: $RX_PORT)

Session Options:
  -P, --preamble FRAMES  Preamble frame periods, each 40ms (default: $PREAMBLE_FRAMES)
  -n, --hang FRAMES      Dummy frames before postamble (default: $HANG_FRAMES)

Transmitter Options:
  --key-down-delay MS    Wait after a transmission before switching the
                         transmitter off (default: $KEY_DOWN_DELAY_MS)
  --lead-silence MS      Silence sent ahead of each transmission so the radio
                         always has samples in hand (default: $LEAD_SILENCE_MS)
  --carrier-always-on    Leave the transmitter on between transmissions
                         (the PlutoSDR then radiates a carrier whenever
                         this script is running)

Receive:
  --coherent             Use the coherent receiver. The default is the
                         non-coherent one; see "Streaming coherent" in the
                         README for where coherent stands.

Other:
  -v, --verbose          Verbose output
  -h, --help             Show this help

Examples:
  $(basename "$0")                                    # 435 MHz simplex
  $(basename "$0") -f 905050000                       # 905.05 MHz simplex
  $(basename "$0") --tx-freq 435000000 --rx-freq 440000000  # Split
  $(basename "$0") -f 144390000 --tx-gain -10 --rx-gain 50  # 2m with custom gains
  $(basename "$0") -f 905050000 -P 3 -n 30                  # Longer preamble + hang

This script runs both TX and RX simultaneously:
  - Receives OPV frames from Interlocutor (UDP $TX_PORT) → transmits via Pluto
  - Receives from Pluto → sends decoded frames to Interlocutor (UDP $RX_PORT)

Press Ctrl+C to stop.

EOF
    exit 1
}

# =============================================================================
# PARSE ARGUMENTS
# =============================================================================

while [[ $# -gt 0 ]]; do
    case $1 in
        -f|--frequency)
            TX_FREQ="$2"
            RX_FREQ="$2"
            shift 2
            ;;
        --tx-freq)
            TX_FREQ="$2"
            shift 2
            ;;
        --rx-freq)
            RX_FREQ="$2"
            shift 2
            ;;
        --tx-gain)
            TX_GAIN="$2"
            shift 2
            ;;
        --rx-gain)
            RX_GAIN="$2"
            shift 2
            ;;
        --tx-port)
            TX_PORT="$2"
            shift 2
            ;;
        --rx-port)
            RX_PORT="$2"
            shift 2
            ;;
        -P|--preamble)
            PREAMBLE_FRAMES="$2"
            shift 2
            ;;
        -n|--hang)
            HANG_FRAMES="$2"
            shift 2
            ;;
        -u|--uri)
            PLUTO_URI="$2"
            shift 2
            ;;
        --buffer-size)
            BUFFER_SIZE="$2"
            shift 2
            ;;
        --key-down-delay)
            KEY_DOWN_DELAY_MS="$2"
            shift 2
            ;;
        --lead-silence)
            LEAD_SILENCE_MS="$2"
            shift 2
            ;;
        --carrier-always-on)
            KEY_TRANSMITTER=0
            shift
            ;;
        --coherent)
            COHERENT=1
            shift
            ;;
        -v|--verbose)
            VERBOSE=1
            shift
            ;;
        -h|--help)
            usage
            ;;
        *)
            echo "Unknown option: $1"
            usage
            ;;
    esac
done

# =============================================================================
# VALIDATION
# =============================================================================

if [[ ! -x "$OPV_MODEM" ]]; then
    echo "Error: Cannot find opv-modem at $OPV_MODEM"
    echo "Build with: cd $REPO_ROOT && make"
    exit 1
fi

OPV_DEMOD="$REPO_ROOT/bin/opv-demod"
if [[ ! -x "$OPV_DEMOD" ]]; then
    echo "Error: Cannot find opv-demod at $OPV_DEMOD"
    echo "Build with: cd $REPO_ROOT && make"
    exit 1
fi

if ! command -v iio_attr &> /dev/null; then
    echo "Error: iio_attr not found. Install libiio."
    exit 1
fi

# Detect iio tools
if command -v iio_rwdev &> /dev/null; then
    IIO_WRITE_CMD="iio_rwdev -w"
    IIO_READ_CMD="iio_rwdev"
elif command -v iio_writedev &> /dev/null; then
    IIO_WRITE_CMD="iio_writedev"
    IIO_READ_CMD="iio_readdev"
else
    echo "Error: iio read/write tools not found."
    exit 1
fi

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

format_freq() {
    local freq=$1
    if [[ $freq -ge 1000000000 ]]; then
        printf "%.3f GHz" "$(echo "scale=3; $freq/1000000000" | bc)"
    elif [[ $freq -ge 1000000 ]]; then
        printf "%.3f MHz" "$(echo "scale=3; $freq/1000000" | bc)"
    else
        printf "%d Hz" "$freq"
    fi
}

# Switch the PlutoSDR's transmit oscillator on or off. With it off, the
# PlutoSDR radiates nothing; the receiver is not affected.
TX_ON_CMD=""
TX_OFF_CMD=""

transmitter_off() {
    [[ -n "$TX_OFF_CMD" ]] && $TX_OFF_CMD > /dev/null 2>&1
}

transmitter_on() {
    [[ -n "$TX_ON_CMD" ]] && $TX_ON_CMD > /dev/null 2>&1
}

cleanup() {
    echo ""
    echo "Shutting down..."
    
    # Kill all child processes
    [[ -n "$TX_PID" ]] && kill $TX_PID 2>/dev/null
    [[ -n "$RX_PID" ]] && kill $RX_PID 2>/dev/null
    [[ -n "$IIO_TX_PID" ]] && kill $IIO_TX_PID 2>/dev/null
    [[ -n "$IIO_RX_PID" ]] && kill $IIO_RX_PID 2>/dev/null
    
    # Kill any remaining children
    jobs -p | xargs -r kill 2>/dev/null || true
    
    # Clean up FIFO
    [[ -n "$TX_FIFO" ]] && rm -f "$TX_FIFO"
    
    wait 2>/dev/null
    
    # Never leave the transmitter on after this script has stopped.
    # TX_OFF_CMD is empty if we were interrupted before the radio was set up.
    if [[ -n "$TX_OFF_CMD" ]]; then
        if transmitter_off; then
            echo "✓ Transmitter off"
        else
            echo "✗ Could not switch the transmitter off - it may still be radiating"
        fi
    fi
    
    echo "✓ Stopped"
    exit "${EXIT_STATUS:-0}"    # 1 if a part stopped by itself, 0 for Ctrl+C
}

trap cleanup SIGINT SIGTERM

# =============================================================================
# CHECK PLUTO CONNECTION
# =============================================================================

echo "╔═══════════════════════════════════════════════════════════════════╗"
echo "║              OPV PlutoSDR Transceiver                             ║"
echo "╚═══════════════════════════════════════════════════════════════════╝"
echo ""

if [[ $VERBOSE -eq 1 ]]; then
    echo "  Binaries:   $REPO_ROOT/bin/"
fi

echo "Connecting to PlutoSDR at $PLUTO_URI..."

if ! iio_info -u "$PLUTO_URI" &> /dev/null; then
    echo "Error: Cannot connect to PlutoSDR at $PLUTO_URI"
    exit 1
fi

echo "✓ PlutoSDR connected"
echo ""

# =============================================================================
# CONFIGURE PLUTO
# =============================================================================

echo "Configuring radio..."

# TX settings
TX_ON_CMD="iio_attr -u $PLUTO_URI -c ad9361-phy altvoltage1 powerdown 0"
TX_OFF_CMD="iio_attr -u $PLUTO_URI -c ad9361-phy altvoltage1 powerdown 1"
# The transmitter must be on while the frequency is set: the AD9361 driver's
# transmit quadrature calibration fails if the oscillator is powered down,
# and a previous run of this script leaves it powered down.
transmitter_on
iio_attr -u "$PLUTO_URI" -c ad9361-phy altvoltage1 frequency "$TX_FREQ" > /dev/null
iio_attr -u "$PLUTO_URI" -c ad9361-phy -o voltage0 sampling_frequency "$SAMPLE_RATE" > /dev/null
iio_attr -u "$PLUTO_URI" -c ad9361-phy -o voltage0 hardwaregain "$TX_GAIN" > /dev/null 2>&1 || true

# Disable DDS
iio_attr -u "$PLUTO_URI" -c cf-ad9361-dds-core-lpc voltage0 raw 0 > /dev/null 2>&1 || true
iio_attr -u "$PLUTO_URI" -c cf-ad9361-dds-core-lpc voltage1 raw 0 > /dev/null 2>&1 || true

# RX settings
iio_attr -u "$PLUTO_URI" -c ad9361-phy altvoltage0 frequency "$RX_FREQ" > /dev/null
iio_attr -u "$PLUTO_URI" -c ad9361-phy -i voltage0 sampling_frequency "$SAMPLE_RATE" > /dev/null
iio_attr -u "$PLUTO_URI" -c ad9361-phy -i voltage0 rf_bandwidth "$SAMPLE_RATE" > /dev/null 2>&1 || true
iio_attr -u "$PLUTO_URI" -c ad9361-phy -i voltage0 hardwaregain "$RX_GAIN" > /dev/null 2>&1 || true

# A previous run leaves the transmitter off. With keying, the modem switches
# it on for each transmission; without, switch it on here and leave it on.
if [[ $KEY_TRANSMITTER -eq 1 ]]; then
    transmitter_off
else
    transmitter_on
fi

echo "✓ Radio configured"
echo ""

# =============================================================================
# DISPLAY STATUS
# =============================================================================

if [[ "$TX_FREQ" == "$RX_FREQ" ]]; then
    echo "  Frequency:  $(format_freq $TX_FREQ) (simplex)"
else
    echo "  TX Freq:    $(format_freq $TX_FREQ)"
    echo "  RX Freq:    $(format_freq $RX_FREQ)"
fi
echo "  TX Gain:    $TX_GAIN dB"
echo "  RX Gain:    $RX_GAIN dB"
if [[ $COHERENT -eq 1 ]]; then
    echo "  Receiver:   coherent (--coherent)"
else
    echo "  Receiver:   non-coherent"
fi
echo "  Session:    preamble(${PREAMBLE_FRAMES}×40ms) + hang(${HANG_FRAMES} frames) + postamble"
if [[ $KEY_TRANSMITTER -eq 1 ]]; then
    echo "  Transmitter: off between transmissions (off ${KEY_DOWN_DELAY_MS} ms after each)"
else
    echo "  Transmitter: ALWAYS ON (carrier radiated between transmissions)"
fi
echo "  Lead silence: ${LEAD_SILENCE_MS} ms"
echo ""
echo "  Interlocutor TX → UDP:$TX_PORT → Pluto TX"
echo "  Pluto RX → UDP:$RX_PORT → Interlocutor RX"
echo ""

# =============================================================================
# START TX PATH
# =============================================================================

# Create named pipe for TX
TX_FIFO="/tmp/opv_tx_$$.fifo"
mkfifo "$TX_FIFO"

# Start iio_writedev reading from FIFO
$IIO_WRITE_CMD -u "$PLUTO_URI" -b "$BUFFER_SIZE" cf-ad9361-dds-core-lpc < "$TX_FIFO" &
IIO_TX_PID=$!

# Start opv-modem TX mode writing to FIFO
# IMPORTANT: stderr must NOT go into the FIFO — text bytes corrupt IQ alignment
# The options are an array because the keying commands contain spaces.
MODEM_TX_OPTS=(-t -P "$PREAMBLE_FRAMES" -n "$HANG_FRAMES" -p "$TX_PORT" -L "$LEAD_SILENCE_MS")
if [[ $KEY_TRANSMITTER -eq 1 ]]; then
    MODEM_TX_OPTS+=(-K "$TX_ON_CMD" -U "$TX_OFF_CMD" -D "$KEY_DOWN_DELAY_MS")
fi
if [[ $VERBOSE -eq 1 ]]; then
    MODEM_TX_OPTS+=(-v)
    "$OPV_MODEM" "${MODEM_TX_OPTS[@]}" > "$TX_FIFO" 2>opv-tx.log &
else
    "$OPV_MODEM" "${MODEM_TX_OPTS[@]}" > "$TX_FIFO" 2>/dev/null &
fi
TX_PID=$!

# =============================================================================
# START RX PATH
# =============================================================================

# Start RX pipeline: iio_readdev | opv-modem -R
# opv-modem spawns `opv-demod -s -r` (non-coherent streaming receive), or with
# --coherent `opv-demod -s -c -r`. Non-coherent is the default until coherent
# has been compared live on all the stations.
# Native standalone Pluto runs at 2.168 MSPS / 40 sps, so no channel-rate
# (-R demod) flag is needed.
MODEM_RX_OPTS="-R -r $RX_PORT -d $OPV_DEMOD"
[[ $VERBOSE -eq 1 ]] && MODEM_RX_OPTS="$MODEM_RX_OPTS -v"
[[ $COHERENT -eq 1 ]] && MODEM_RX_OPTS="$MODEM_RX_OPTS -C"

$IIO_READ_CMD -u "$PLUTO_URI" -b "$BUFFER_SIZE" cf-ad9361-lpc | $OPV_MODEM $MODEM_RX_OPTS 2>&1 &
RX_PID=$!

# =============================================================================
# RUN
# =============================================================================

echo "═══════════════════════════════════════════════════════════════════"
echo "  ✓ Transceiver running - Press Ctrl+C to stop"
echo "═══════════════════════════════════════════════════════════════════"
echo ""

# Every part started above is meant to run until this script is stopped. So
# wait until any ONE of them stops (Ctrl+C goes to cleanup through the trap
# and never reaches the lines below).
#
# History (22 December 2026): this was a plain "wait", which returns only when
# ALL the parts have stopped. Twice a station lost its sample streams to the
# PlutoSDR while the transmit modem lived on, and the script sat here saying
# nothing: the station was off the air with Interlocutor still keying it.
wait -n "$IIO_TX_PID" "$TX_PID" "$RX_PID" || true
sleep 1     # parts usually fall together; give the others time to show it

echo ""
echo "═══════════════════════════════════════════════════════════════════"
echo "  ✗ A PART OF THE TRANSCEIVER HAS STOPPED  ($(date '+%Y-%m-%d %H:%M:%S'))"
echo "    This station is OFF THE AIR. Stopping the rest."
kill -0 "$IIO_TX_PID" 2>/dev/null || echo "    stopped: samples to the PlutoSDR (iio_writedev)"
kill -0 "$TX_PID"     2>/dev/null || echo "    stopped: transmit modem (opv-modem -t)"
kill -0 "$RX_PID"     2>/dev/null || echo "    stopped: receive chain (iio_readdev into opv-modem -R)"
echo "═══════════════════════════════════════════════════════════════════"

EXIT_STATUS=1
# Some parts are already gone, so some of the "kill" commands in cleanup will
# fail. With "set -e" still on, the first such failure would end the script
# before it switched the transmitter off.
set +e
cleanup

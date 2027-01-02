#!/bin/bash
# Run one cue sheet on all four stations over the air, and collect the records.
#
# Usage: ./run_cue_sheet.sh SHEET LABEL     (for example: ./run_cue_sheet.sh rehearsal4.csv r4a)
#        ./run_cue_sheet.sh --stop          stop every robot and observer on every station
#
# SHEET must already be in the home directory of every station, with the clips
# in ~/clips, the modem logging to the file named below, and Interlocutor running.
# Everything from the run is collected into the folder run_LABEL here:
#   LABEL_sent_X.csv    what station X's robot sent
#   LABEL_heard_X.csv   what station X's observer heard
#   robot_X.out         what station X's robot printed
#   observer_X.out      what station X's observer printed
#   rows_X.txt          the modem's view at station X, one row per reception
#   results.csv         sent against heard, from score_run.py
#
# The script refuses to start if LABEL has been used before (here, or in the
# file names on any station), if a robot or an observer is already running
# on any station, or if any part of a station's modem is not running. A station whose robot stops with an error, for example
# because the sheet has no cues for it, is reported and left out of the "sent"
# side of the scoring; it is still scored as a listener. If it is interrupted (Ctrl+C),
# it stops the robots and observers it started before it exits.
#
# History (22 December 2026, evening): opv-a lost its sample streams to the
# PlutoSDR in the middle of a run and was off the air for the rest of it,
# while its robot went on reporting every cue as sent. The script now checks
# that every part of each station's modem is running, before and after a run.
#
# History (22 December 2026, later the same day): a run reused a label whose
# folder here had been moved away. The sheet had no cues for one station, so
# its robot stopped at once, and that station's sent log from the earlier run
# with the same label was collected and scored as if it were new. Hence the
# check for the label on the stations and the check of each robot's result.
#
# History (22 December 2026): observers used to be started in the background
# on the station. A program started that way ignores the interrupt signal, so
# the "stop the observers" step did nothing and one more observer was left
# running after every run. They are now started the same way as the robots.

# --- the stations: edit these for your site -------------------------------
domain=${OPV_DOMAIN:-sandiego.openresearch.institute}
stations="a b c d"
declare -A callsign=( [a]=W6ORI-CDR [b]=W5NYV-LMP [c]=KB5MU-CMP [d]=KK6OOZ-CC )
# The file each station's modem is logging to, in that station's home directory.
declare -A modem_log=( [a]=modem_a.log [b]=modem_b.log [c]=modem_c.log [d]=modem_d.log )
python=/home/abraxas3d/.pyenv/versions/opv/bin/python3
generator=/home/abraxas3d/interlocutor/traffic_generator
lead_seconds=75     # time for four browsers to start and settle before the first cue
# --------------------------------------------------------------------------

here=$(cd "$(dirname "$0")" && pwd)
host() { echo "opv-$1.$domain"; }

# The square brackets stop these patterns from matching the command that
# carries them, so a station never reports (or stops) its own search.
robot_pattern='[r]obot_ptt.py'
observer_pattern='[o]bserver.py'

# Robots and observers still running on station $1, one per line.
running_on() {
    ssh "$(host $1)" "pgrep -af '$robot_pattern|$observer_pattern'"
}

# The parts of station $1's modem that are NOT running, one per line. A whole
# modem is iio_readdev, iio_writedev, opv-demod and two copies of opv-modem
# (one transmitting, one receiving). The names are matched exactly, so the
# command that carries this check does not count itself.
modem_parts_missing_on() {
    ssh "$(host $1)" 'for part in iio_readdev iio_writedev opv-demod; do pgrep -x $part > /dev/null || echo $part; done
                      [ "$(pgrep -xc opv-modem)" -eq 2 ] || echo "opv-modem (there should be two: transmit and receive)"'
}

# Ask the robots and observers on station $1 to stop. The interrupt signal
# lets a robot release Push to Talk and lets an observer finish its log.
interrupt_on() {
    ssh "$(host $1)" "pkill -INT -f '$robot_pattern'; pkill -INT -f '$observer_pattern'; true"
}

# Stop whatever is left on station $1, including observers from older runs
# that ignore the interrupt signal.
terminate_on() {
    ssh "$(host $1)" "pkill -f '$robot_pattern'; pkill -f '$observer_pattern'; true"
}

stop_everything() {
    for s in $stations; do interrupt_on $s; done
    sleep 3
    for s in $stations; do terminate_on $s; done
}

if [ "$1" = "--stop" ]; then
    echo "== stopping every robot and observer"
    stop_everything
    sleep 1
    for s in $stations; do
        left=$(running_on $s)
        if [ -n "$left" ]; then echo "STILL RUNNING on opv-$s:"; echo "$left"; fi
    done
    echo "== done"
    exit 0
fi

sheet=$1
label=$2
if [ -z "$sheet" ] || [ -z "$label" ]; then
    echo "Usage: $0 SHEET LABEL      or      $0 --stop"
    exit 1
fi
out=$here/run_$label

# --- checks before anything is started ------------------------------------
if [ -e "$out" ]; then
    echo "STOPPED: $out already exists. Each run needs a label of its own."
    exit 1
fi

problems=0
for s in $stations; do
    busy=$(running_on $s)
    if [ -n "$busy" ]; then
        echo "STOPPED: opv-$s already has a robot or an observer running:"
        echo "$busy"
        problems=1
    fi
    missing=$(modem_parts_missing_on $s)
    if [ -n "$missing" ]; then
        echo "STOPPED: the modem on opv-$s is not all running. Missing:"
        echo "$missing" | sed 's/^/    /'
        problems=1
    fi
    if ! ssh "$(host $s)" "test -f ~/${modem_log[$s]}"; then
        echo "STOPPED: opv-$s has no ~/${modem_log[$s]}. Is its modem logging to another file?"
        problems=1
    fi
    if ! ssh "$(host $s)" "test -f ~/$sheet"; then
        echo "STOPPED: opv-$s has no ~/$sheet"
        problems=1
    fi
    old=$(ssh "$(host $s)" "ls ~/${label}_sent_$s.csv ~/${label}_heard_$s.csv 2>/dev/null")
    if [ -n "$old" ]; then
        echo "STOPPED: opv-$s already has records with the label $label:"
        echo "$old"
        problems=1
    fi
done
if [ $problems -ne 0 ]; then
    echo "Nothing was started. To stop leftover robots and observers: $0 --stop"
    exit 1
fi

mkdir -p "$out"
declare -A mark

# From here on, an interrupted run cleans up after itself.
interrupted() {
    echo
    echo "== interrupted: stopping the robots and observers"
    stop_everything
    echo "== the records of this run are incomplete; what there is, is on the stations"
    exit 1
}
trap interrupted INT TERM

# One start time for everyone, read from a station's clock.
start=$(ssh "$(host a)" "date -d '+$lead_seconds seconds' +%H:%M:%S")
echo "== $label: start time $start (in $lead_seconds seconds)"

for s in $stations; do mark[$s]=$(ssh "$(host $s)" "wc -l < ~/${modem_log[$s]}"); done

echo "== starting an observer on each station"
for s in $stations; do
    ssh "$(host $s)" "$python $generator/observer.py --heard-log ~/${label}_heard_$s.csv" > "$out/observer_$s.out" 2>&1 < /dev/null &
done

echo "== starting a robot on each station; they run until the sheet is finished"
declare -A robot
for s in $stations; do
    ssh "$(host $s)" "$python $generator/robot_ptt.py --cue-sheet ~/$sheet --station ${callsign[$s]} --start-at $start --clips-dir ~/clips --headless --sent-log ~/${label}_sent_$s.csv" > "$out/robot_$s.out" 2>&1 < /dev/null &
    robot[$s]=$!
done

# Wait for the robots only; the observers run until they are stopped below.
senders=""       # the stations whose robots finished without an error
for s in $stations; do
    if wait ${robot[$s]}; then
        senders="$senders $s"
    else
        echo "NOTE: the robot on opv-$s stopped with an error, so opv-$s is not scored as a sender. It said:"
        sed 's/^/    /' "$out/robot_$s.out"
    fi
done
sleep 5          # let the last hang time finish and the observers write their last rows

echo "== stopping the observers and collecting the records"
for s in $stations; do
    ssh "$(host $s)" "pkill -INT -f '$observer_pattern'; true"
done
wait             # the observers close their logs and exit
trap - INT TERM

for s in $stations; do
    left=$(running_on $s)
    if [ -n "$left" ]; then
        echo "WARNING: still running on opv-$s after the run (stop with $0 --stop):"
        echo "$left"
    fi
done

# A modem that lost a part during the run leaves a hole in the results that
# looks like bad reception. Say so here, where the scores are about to print.
for s in $stations; do
    missing=$(modem_parts_missing_on $s)
    if [ -n "$missing" ]; then
        echo "WARNING: the modem on opv-$s lost a part DURING this run. Do not trust opv-$s's results. Missing:"
        echo "$missing" | sed 's/^/    /'
    fi
done

for s in $stations; do
    scp -q "$(host $s):${label}_heard_$s.csv" "$out/"
    ssh "$(host $s)" "tail -n +$(( ${mark[$s]} + 1 )) ~/${modem_log[$s]}" | grep -a '' | awk -f "$here/rows.awk" > "$out/rows_$s.txt"
done

if [ ! -f "$here/score_run.py" ]; then scp -q "$(host a):interlocutor/traffic_generator/score_run.py" "$here/"; fi
sent_logs=()
for s in $senders; do
    scp -q "$(host $s):${label}_sent_$s.csv" "$out/"
    sent_logs+=( "$out/${label}_sent_$s.csv" )
done
heard_logs=()
for s in $stations; do
    heard_logs+=( "${callsign[$s]}=$out/${label}_heard_$s.csv" )
done
if [ ${#sent_logs[@]} -eq 0 ]; then
    echo "STOPPED: no robot finished without an error, so there is nothing to score."
    exit 1
fi
python3 "$here/score_run.py" --sent "${sent_logs[@]}" --heard "${heard_logs[@]}" --output "$out/results.csv"
echo "== everything is in $out"

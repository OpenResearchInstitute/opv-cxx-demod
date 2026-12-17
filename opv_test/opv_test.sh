#!/bin/bash
# Over-the-air test of four Opulent Voice stations.
#
# Usage: ./opv_test.sh LABEL      (for example: ./opv_test.sh after)
#
# Two minutes of idle listening, then each station sends the test pattern in
# turn (traffic.py). Results are printed and saved in results_LABEL.txt:
#   IDLE LABEL station count   frames a receiver produced on an idle channel
#   ROWS LABEL station row     one reception; a letter (a, b, c, d) for each
#                              frame whose callsign decoded, X for any other
#
# Run it from a machine that can ssh to every station without a password.
# Each station must have its modem running and logging to ~/modem_X.log
#   ./scripts/opv-pluto.sh ... -v 2>&1 | tee ~/modem_X.log
# and a copy of traffic.py in its home directory. See README.md here.

# --- the stations: edit these for your site -------------------------------
domain=${OPV_DOMAIN:-sandiego.openresearch.institute}
declare -A callsign=( [a]=W6ORI-CDR [b]=W5NYV-LMP [c]=KB5MU-CMP [d]=KK6OOZ-CC )
# rows.awk holds the same four callsigns and must be kept in step.
# --------------------------------------------------------------------------

label=$1
here=$(dirname "$0")
host()      { echo "opv-$1.$domain"; }
log_lines() { ssh "$(host $1)" "wc -l < ~/modem_$1.log"; }
new_lines() { ssh "$(host $1)" "tail -n +$(( $2 + 1 )) ~/modem_$1.log" | grep -a ''; }
out=results_$label.txt
: > $out
declare -A mark

echo "== $label: listening to an idle channel for 120 seconds"
for s in a b c d; do mark[$s]=$(log_lines $s); done
sleep 120
for s in a b c d; do
    echo "IDLE $label opv-$s $(new_lines $s ${mark[$s]} | grep -ac '^RX ')" | tee -a $out
done

for s in a b c d; do mark[$s]=$(log_lines $s); done
for s in a b c d; do
    echo "== $label: opv-$s transmitting"
    ssh "$(host $s)" "python3 ~/traffic.py ${callsign[$s]}"
done
sleep 3
for s in a b c d; do
    new_lines $s ${mark[$s]} | awk -f "$here/rows.awk" | sed "s/^/ROWS $label opv-$s /" | tee -a $out
done
echo "== saved in $out"

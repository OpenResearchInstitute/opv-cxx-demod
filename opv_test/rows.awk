# Turn a modem log into one row per reception: a letter for each frame whose
# callsign decoded (a, b, c, d for the four stations) and X for any other frame.
/Symbol lock acquired/ { if (row != "") print row; row = "" }
/^RX / {
    if      ($0 ~ /W6ORI-CDR/) row = row "a"
    else if ($0 ~ /W5NYV-LMP/) row = row "b"
    else if ($0 ~ /KB5MU-CMP/) row = row "c"
    else if ($0 ~ /KK6OOZ-CC/) row = row "d"
    else                       row = row "X"
}
END { if (row != "") print row }

#!/bin/sh
# Offline check for the block-rate tone. Needs gcc, python3+numpy and any .sf2. No SDL needed (SDL.h here is a small stand-in).
# usage: tests_tone/run.sh path/to/font.sf2 [layers]    (run from the project root, next to main.c)
set -e
SF=${1:?soundfont}; L=${2:-64}; D=$(dirname "$0"); T=$(mktemp -d)
n=$(grep -n '#include "audio.h"' main.c | head -1 | cut -d: -f1)
{ head -n "$n" main.c; cat "$D/harness_main.inc"; } > "$T/core.c"
gcc -O2 -I "$D" -I . "$T/core.c" -o "$T/h" -lm -pthread
for p in 8 6 5; do   # note period in samples (1 tick = 1 sample): 6000, 8000, 9600 Hz
  python3 "$D/gen2.py" $p 4 60 "$T/e$p.mid"; "$T/h" "$T/o.raw" 4 "$T/e$p.mid" "$SF" "$L" nolimit
  printf "%5d Hz repeat: " $((48000/p)); python3 "$D/score.py" "$T/o.raw"
done
echo "prominence of the 48000/BLOCK Hz tone and harmonics: <~3 dB is clean, >10 dB is audible"

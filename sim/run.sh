#!/bin/bash
# Starts the simulator with one of the frames:  ./run.sh FRAME [SPEED]
# FRAME: standard, 5in, 10in, 22in.  SPEED: 1 by default.
# ARDUPILOT is the folder with the built simulator (see README.md), ~/ardupilot by default.
set -e
here=$(cd "$(dirname "$0")" && pwd)
ap=${ARDUPILOT:-$HOME/ardupilot}
[ -x "$ap/build/sitl/bin/arducopter" ] || { echo "No built simulator in $ap, see README.md"; exit 1; }
ap=$(cd "$ap" && pwd)
frame=$1; model=x:$frame.json
case $frame in      # motor lag and signal delay, s
    standard) model=+; unset RIG_TAU RIG_DELAY ;;
    5in)      export RIG_TAU=0.018 RIG_DELAY=0.002 ;;
    10in)     export RIG_TAU=0.035 RIG_DELAY=0.004 ;;
    22in)     export RIG_TAU=0.080 RIG_DELAY=0.006 ;;
    *) echo "usage: $0 standard|5in|10in|22in [speed]"; exit 1 ;;
esac
grep -q RIG_TAU "$ap/build/sitl/bin/arducopter" || { echo "This simulator is built without motor_lag.patch, see README.md"; exit 1; }
mkdir -p "$here/run_$frame"; cd "$here/run_$frame"      # parameters, scripts and logs of the simulated vehicle
[ "$frame" = standard ] || cp "$here/$frame.json" .      # SITL reads the frame only from its own folder
exec "$ap/build/sitl/bin/arducopter" --model "$model" --speedup "${2:-1}" \
     --defaults "$ap/Tools/autotest/default_params/copter.parm,$here/$frame.parm,$here/noise.parm"

#!/bin/sh
# BENCH ONLY: drive the throttle output and the steering motor from the
# controller with the safety interlocks off, then put the board back in
# vehicle mode.
#
#   sh bench_drive.sh                    # controller
#   sh bench_drive.sh --input keyboard   # extra arguments go to teleop.py
#
# Switches the board to bench mode (python3 mode.py bench), whose throttle
# ignores calibration, sensor and fault interlocks (brake > 5% and the comms
# timeout still cut it), and whose steering runs open loop: stick deflection
# sets the motor's speed (up to BENCH_STEER_MAX_STEPS_PER_S) and direction,
# centered stops it, no travel limits. The brake motor does the same from the
# right stick (up = toward applied, down = toward released). Wheels off the
# ground and both motors uncoupled. Quitting switches back to vehicle mode; so
# does a power cycle. Each switch reboots the RP2040 (clutches released) and
# needs the wheels still. A --port for teleop.py is used for the switches too.
set -eu
cd "$(dirname "$0")"

cat <<'EOF'
BENCH MODE: throttle interlocks OFF, steering and brake motors open loop with NO limits.
  - drive wheels off the ground, nobody near them
  - steering motor NOT coupled to the column (it would drive into the stops)
  - brake motor NOT coupled to the pedal, or watch it (right stick drives it, no limits)
  - e-stop within reach
EOF
printf 'Type BENCH to continue: '
read -r answer
[ "$answer" = BENCH ] || { echo "cancelled"; exit 1; }

port=""
prev=""
for arg in "$@"; do
    [ "$prev" = --port ] && port=$arg
    case $arg in --port=*) port=${arg#--port=} ;; esac
    prev=$arg
done
mode() {  # mode <vehicle|bench|calibrate>
    if [ -n "$port" ]; then python3 mode.py "$1" --port "$port"; else python3 mode.py "$1"; fi
}

. .venv/bin/activate

LOG=$HOME/bench_drive_restore.log
restore() {
    # Runs on quit, Ctrl+C and SSH hang-up; the terminal may be gone, so log to
    # a file and never let a failed echo stop the switch back. mode.py keeps
    # asking for 10 s: the firmware refuses for 3 s after the throttle was on.
    trap - EXIT INT TERM HUP
    set +e
    if mode vehicle >"$LOG" 2>&1; then
        echo "back in vehicle mode"
    else
        echo "SWITCH BACK FAILED (see $LOG): run  python3 mode.py vehicle  or power-cycle the board" >&2
    fi
}

# Trapped before switching, so a switch that half-worked is undone too.
trap restore EXIT
trap 'exit 130' INT TERM HUP
mode bench
python3 teleop.py --max-speed 10 --speed-step 1 "$@" || true

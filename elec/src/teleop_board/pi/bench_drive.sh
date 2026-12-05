#!/bin/sh
# BENCH ONLY: drive the throttle output and the steering motor from the
# controller with the safety interlocks off, then put the normal firmware back.
#
#   sh bench_drive.sh                    # controller
#   sh bench_drive.sh --input keyboard   # extra arguments go to teleop.py
#
# Flashes teleop_board_bench.uf2, whose throttle ignores calibration,
# sensor and fault interlocks (brake > 5% and the comms timeout still cut it),
# and whose steering runs open loop: stick deflection sets the motor's speed
# (up to BENCH_STEER_MAX_STEPS_PER_S) and direction, centered stops it, no
# travel limits. The brake motor does the same from the right stick (up =
# toward applied, down = toward released). Wheels off the ground and both
# motors uncoupled. Quitting restores teleop_board.uf2.
#
# The UF2s come from ~ (deploy_pi.ps1 -Firmware), else, run from the monorepo,
# from elec/build/src/<variant>/. BENCH_UF2 and NORMAL_UF2 override them.
set -eu
cd "$(dirname "$0")"

uf2() {  # uf2 <variant>
    if [ -f "$HOME/$1.uf2" ] || [ ! -f "../../../build/src/$1/$1.uf2" ]; then
        echo "$HOME/$1.uf2"
    else
        echo "$(pwd)/../../../build/src/$1/$1.uf2"
    fi
}
BENCH_UF2=${BENCH_UF2:-$(uf2 teleop_board_bench)}
NORMAL_UF2=${NORMAL_UF2:-$(uf2 teleop_board)}
for f in "$BENCH_UF2" "$NORMAL_UF2"; do
    [ -f "$f" ] || { echo "missing $f (copy it from elec/build/src/<variant>/)" >&2; exit 1; }
done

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

LOG=$HOME/bench_drive_restore.log
restore() {
    # Runs on quit, Ctrl+C and SSH hang-up; the terminal may be gone, so log to
    # a file and never let a failed echo stop the reflash.
    trap - EXIT INT TERM HUP
    set +e
    if sh flash.sh "$NORMAL_UF2" >"$LOG" 2>&1; then
        echo "normal firmware restored"
    else
        echo "RESTORE FAILED (see $LOG): run  sh flash.sh $NORMAL_UF2" >&2
    fi
}

sh flash.sh "$BENCH_UF2"
trap restore EXIT
trap 'exit 130' INT TERM HUP

. .venv/bin/activate
python3 teleop.py --max-speed 10 --speed-step 1 "$@" || true

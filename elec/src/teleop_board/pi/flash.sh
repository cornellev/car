#!/bin/sh
# Flash the RP2040 from the Pi: sh flash.sh [firmware.uf2]
# Reboots the board into BOOTSEL over USB (1200-baud touch), copies the UF2 and
# waits for the firmware to come back. Rebooting releases both clutches, and
# the board starts in vehicle mode (python3 mode.py switches modes).
# Default: ~/teleop_board.uf2 (where deploy_pi.ps1 -Firmware puts it), else,
# run from the monorepo (elec/src/teleop_board/pi), the firmware in
# elec/build/src/teleop_board/. The port is the board's
# /dev/serial/by-id/*CEV_Teleop_Board* link if there is one, else
# /dev/ttyACM0; set PORT to override.
set -eu

UF2=${1:-$HOME/teleop_board.uf2}
BUILT=$(dirname "$0")/../../../build/src/teleop_board/teleop_board.uf2
if [ $# -eq 0 ] && [ ! -f "$UF2" ] && [ -f "$BUILT" ]; then UF2=$BUILT; fi
# The board's own by-id name (USB product "CEV Teleop Board"), so the 1200-baud
# reset never hits another RP2040 such as the merceves board; else ttyACM0.
# PORT=/dev/ttyACMn sh flash.sh overrides it.
if [ -z "${PORT:-}" ]; then
    for p in /dev/serial/by-id/*CEV_Teleop_Board*; do
        if [ -e "$p" ]; then PORT=$p; break; fi
    done
fi
PORT=${PORT:-/dev/ttyACM0}
LABEL=/dev/disk/by-label/RPI-RP2

[ -f "$UF2" ] || { echo "firmware not found: $UF2" >&2; exit 1; }

wait_for() {  # wait_for <path> <seconds>
    i=0
    while [ ! -e "$1" ] && [ "$i" -lt $(($2 * 2)) ]; do sleep 0.5; i=$((i + 1)); done
    [ -e "$1" ]
}

if [ ! -e "$LABEL" ]; then
    [ -e "$PORT" ] || { echo "no RP2040 at $PORT and none in BOOTSEL" >&2; exit 1; }
    echo "rebooting RP2040 into BOOTSEL"
    stty -F "$PORT" 1200 || true
    wait_for "$LABEL" 15 || {
        echo "RP2040 didn't enter BOOTSEL; hold BOOTSEL while replugging it" >&2; exit 1; }
fi

DEV=$(readlink -f "$LABEL")
mount_point() { findmnt -n -o TARGET "$DEV" 2>/dev/null || true; }
MNT=$(mount_point)
if [ -z "$MNT" ]; then
    i=0  # the desktop may auto-mount it a moment later
    while [ -z "$MNT" ] && [ "$i" -lt 6 ]; do sleep 0.5; MNT=$(mount_point); i=$((i + 1)); done
fi
SUDO=""
if [ -z "$MNT" ]; then
    if udisksctl mount --no-user-interaction -b "$DEV" >/dev/null 2>&1; then
        MNT=$(mount_point)
    else
        sudo mkdir -p /mnt/rp2 && sudo mount "$DEV" /mnt/rp2
        MNT=/mnt/rp2
        SUDO=sudo
    fi
fi

echo "copying $(basename "$UF2") to $MNT"
$SUDO cp "$UF2" "$MNT/"
sync
wait_for "$PORT" 15 || { echo "firmware didn't come back on $PORT" >&2; exit 1; }
echo "flashed; RP2040 running again on $PORT in vehicle mode (clutches released)"

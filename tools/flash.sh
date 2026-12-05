#!/bin/sh
# Flash the rover firmware over the FRDM-KL46Z's OpenSDA USB port (P&E firmware),
# using the P&E GDB server that ships inside MCUXpresso IDE. Same probe settings
# as the labs' "PE Debug" launch configs.
#
#   tools/flash.sh                      # flashes Debug/kl46_rover.axf
#   tools/flash.sh path/to/other.axf
#
# Build first (MCUXpresso: Project > Build, Debug configuration).
# Servo battery pack OFF while flashing (PLAN.md wiring rules).
set -eu
IDE=/Applications/MCUXpressoIDE_25.6.136/ide
PE=$(ls -d "$IDE"/plugins/com.pemicro.debug.gdbjtag.pne_*/osx | tail -1)
REPO=$(cd "$(dirname "$0")/.." && pwd)
AXF=${1:-"$REPO/Debug/kl46_rover.axf"}
LOG=$(mktemp -t kl46_flash)

[ -f "$AXF" ] || { echo "No $AXF - build the project first."; exit 1; }
echo "Flashing $AXF ..."
# The server erases, programs, verifies, starts the program, then exits.
# After it starts the program it may print many "DAP IDCODE = 0x00000000" lines:
# harmless, it is only polling the running chip.
"$PE/pegdbserver_console" -startserver -device=NXP_KL4x_KL46Z256M4 -interface=OPENSDA \
    -port=USB1 -flashobjectfile="$AXF" -programmingtype=0 \
    -runafterprogramming -quitafterprogramming > "$LOG" 2>&1 || true

if grep -q "Checksum Verification Successful" "$LOG"; then
    echo "OK: programmed and verified ($(grep -o 'Cumulative CRC-16=\$[0-9A-F]*' "$LOG"))."
    rm -f "$LOG"
else
    echo "FAILED. Log: $LOG"
    grep -v "DAP IDCODE = 0x00000000" "$LOG" | tail -20
    exit 1
fi

#!/bin/bash
# Magnet Arduino in one step:
#   1. attaches the Arduino (USB id 2341:0043, the Uno) to WSL, and keeps
#      re-attaching it whenever it is unplugged and plugged back in
#   2. waits for its serial port (/dev/ttyACM0)
#   3. with "bridge": also starts the magnet bridge (/set_magnet) on that port,
#      to test the magnet without the robot
#
#   bash scripts/start_magnet.sh            # before actuation.launch.py (it runs its own bridge)
#   bash scripts/start_magnet.sh bridge     # bench test, no robot
#
# Keep it open while the magnet is in use. Ctrl+C stops the re-attaching (and
# the bridge, which switches the magnet off); the Arduino stays attached to
# WSL until it is unplugged. Windows can't see it while it is attached, so to
# flash it from the Arduino IDE, stop this script and detach it first:
#   "/mnt/c/Program Files/usbipd-win/usbipd.exe" detach --hardware-id 2341:0043
# usbipd output: ~/.ros/log/magnet_usb.log

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USBIPD="/mnt/c/Program Files/usbipd-win/usbipd.exe"
HW_ID=${MAGNET_USB_ID:-2341:0043}   # USB vendor:product of the Uno (bus numbers change, this doesn't)
WAIT_S=20                           # attaching normally takes a few seconds
LOG=~/.ros/log/magnet_usb.log

MODE=${1:-}
if [ -n "$MODE" ] && [ "$MODE" != bridge ]; then
    echo "usage: bash scripts/start_magnet.sh [bridge]"
    exit 2
fi

# Only one bridge may talk to the Arduino: two on one port take each other's
# replies, so magnet commands fail
if [ "$MODE" = bridge ] && pgrep -f "lib/actuation/gripper_bridge" > /dev/null; then
    echo "A magnet bridge is already running (actuation.launch.py or gripper.launch.py)."
    echo "Use that one, or stop it first."
    exit 1
fi

ATTACH_PID=    # the re-attach loop this script started (empty if another terminal runs one)

# Stops the re-attach loop this script started. Stopping it from WSL also ends
# it on the Windows side; the Arduino stays attached
stop_attach() {
    if [ -n "$ATTACH_PID" ] && kill "$ATTACH_PID" 2> /dev/null; then
        echo "Stopped re-attaching the Arduino (it stays attached until unplugged)"
    fi
}
trap stop_attach EXIT
trap 'exit 130' INT TERM HUP

# Starts the re-attach loop, unless another terminal already runs one
if pgrep -f "usbipd.exe attach --wsl --hardware-id $HW_ID" > /dev/null; then
    echo "Another terminal is already attaching the Arduino; using that"
else
    echo "Attaching the Arduino ($HW_ID) to WSL"
    mkdir -p "$(dirname "$LOG")"
    "$USBIPD" attach --wsl --hardware-id "$HW_ID" --auto-attach > "$LOG" 2>&1 < /dev/null &
    ATTACH_PID=$!
fi

# True once the Arduino's serial port exists (and, for our own loop, usbipd
# has confirmed the attach). Sets PORT
port_ready() {
    PORT=$(ls /dev/ttyACM* 2> /dev/null | head -n 1)
    [ -n "$PORT" ] && { [ -z "$ATTACH_PID" ] || grep -q "is now attached" "$LOG"; }
}

# Waits for the port. Gives up if usbipd exits (not plugged in, not shared)
# or it takes longer than WAIT_S
end=$((SECONDS + WAIT_S))
until port_ready; do
    if { [ -n "$ATTACH_PID" ] && ! kill -0 "$ATTACH_PID" 2> /dev/null; } || [ $SECONDS -ge $end ]; then
        echo "The Arduino could not be attached. usbipd said:"
        [ -n "$ATTACH_PID" ] && tail -n 4 "$LOG"
        echo "- Plugged in? Check:  \"$USBIPD\" list"
        echo "- Never shared on this laptop? Once, in an admin PowerShell:  usbipd bind --hardware-id $HW_ID"
        exit 1
    fi
    sleep 0.5
done
echo "Arduino on $PORT"
if [ "$PORT" != /dev/ttyACM0 ]; then
    echo "Note: not /dev/ttyACM0, so start actuation with gripper_port:=$PORT"
fi

if [ "$MODE" = bridge ]; then
    command -v ros2 > /dev/null || source /opt/ros/humble/setup.bash
    source "$WS/install/setup.bash"
    echo "Test it from another terminal (hold a screw under the magnet):"
    echo "  ros2 service call /set_magnet custom_interfaces/srv/SetMagnet \"{strength_percent: 100.0}\""
    echo "  ros2 service call /set_magnet custom_interfaces/srv/SetMagnet \"{strength_percent: 0.0}\""
    ros2 launch actuation gripper.launch.py port:="$PORT"
elif [ -n "$ATTACH_PID" ]; then
    echo "Keep this open: it re-attaches the Arduino if it is unplugged. Ctrl+C to stop."
    wait "$ATTACH_PID"
fi

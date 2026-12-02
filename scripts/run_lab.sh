#!/bin/bash
# The whole cell on the real robot in one command:
#   1. hands the magnet Arduino (USB 2341:0043) to WSL with usbipd, unless it
#      is already there, and keeps re-attaching it if it drops out
#   2. finds its serial port (/dev/ttyACM*) by that USB id
#   3. ros2 launch c2_bringup lab.launch.py gripper_port:=<that port>, which
#      starts the camera streams, UR driver, MoveIt, detector, tray
#      localiser, task manager and RViz with the control panel
#
#   c2lab                                    (alias in ~/.bashrc for this script)
#   bash scripts/run_lab.sh
#   c2lab workspace_guard:=false             (arguments go to lab.launch.py)
#
# Then press Play on the pendant when the driver waits for the robot.
# Ctrl+C stops everything (E-stop on the pendant first if the arm is moving);
# the Arduino stays attached to WSL. Only the Arduino is attached: the
# cameras must stay on Windows, they are streamed from there.
# usbipd output: ~/.ros/log/magnet_usb.log

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USBIPD="/mnt/c/Program Files/usbipd-win/usbipd.exe"
HW_ID=${MAGNET_USB_ID:-2341:0043}   # USB vendor:product of the Uno (bus numbers change, this doesn't)
WAIT_S=20                           # attaching normally takes a few seconds
LOG=~/.ros/log/magnet_usb.log

# Two copies of the cell would fight over the robot, cameras and magnet
if pgrep -f "c2_bringup lab.launch.py" > /dev/null; then
    echo "lab.launch.py is already running (pid $(pgrep -f "c2_bringup lab.launch.py" | head -n 1))."
    echo "Stop it first (Ctrl+C in its terminal)."
    exit 1
fi

# The serial port (/dev/ttyACMn) of the USB device HW_ID, or nothing
arduino_port() {
    local tty dev
    for tty in /sys/class/tty/ttyACM*; do
        [ -e "$tty" ] || continue
        dev=$(readlink -f "$tty/device/..")
        if [ "$(cat "$dev/idVendor" 2> /dev/null):$(cat "$dev/idProduct" 2> /dev/null)" = "$HW_ID" ]; then
            echo "/dev/${tty##*/}"
            return
        fi
    done
}

# Stops the re-attach loop this script started (from WSL this also ends it
# on the Windows side); the Arduino stays attached
ATTACH_PID=
stop_attach() {
    [ -n "$ATTACH_PID" ] && kill "$ATTACH_PID" 2> /dev/null
}
trap stop_attach EXIT
trap 'exit 130' INT TERM HUP

# ---- 1. Arduino -> WSL ----
PORT=$(arduino_port)
if [ -n "$PORT" ]; then
    echo "Arduino already in WSL on $PORT"
elif pgrep -f "usbipd.exe attach --wsl --hardware-id $HW_ID" > /dev/null; then
    echo "Another terminal is attaching the Arduino (start_magnet.sh?); waiting for it"
else
    echo "Attaching the Arduino ($HW_ID) to WSL"
    mkdir -p "$(dirname "$LOG")"
    "$USBIPD" attach --wsl --hardware-id "$HW_ID" --auto-attach > "$LOG" 2>&1 < /dev/null &
    ATTACH_PID=$!
fi

# ---- 2. wait for its port (and for it to be usable: group dialout) ----
end=$((SECONDS + WAIT_S))
until [ -n "$PORT" ] && [ -r "$PORT" ] && [ -w "$PORT" ]; do
    if { [ -n "$ATTACH_PID" ] && ! kill -0 "$ATTACH_PID" 2> /dev/null; } || [ $SECONDS -ge $end ]; then
        echo "The Arduino could not be attached."
        [ -s "$LOG" ] && { echo "usbipd said:"; tail -n 4 "$LOG"; }
        echo "usbipd list:"
        "$USBIPD" list 2> /dev/null | tr -d '\r' | grep -i "$HW_ID" || echo "  ($HW_ID not plugged in)"
        echo "- Not shared yet? Once, in an admin PowerShell:  usbipd bind --hardware-id $HW_ID"
        echo "- To start without the magnet:  ros2 launch c2_bringup lab.launch.py"
        exit 1
    fi
    sleep 0.5
    PORT=$(arduino_port)
done
[ -n "$ATTACH_PID" ] && echo "Arduino attached on $PORT (re-attached if it drops out)"

# ---- 3. the cell ----
# The same set-up a new terminal gets from ~/.bashrc, so this also works
# from an older terminal: ROS + this workspace, ROS settings, and CLIP's
# Python packages (torch + transformers live in a venv, added last)
command -v ros2 > /dev/null || source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-30}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
CLIP_SITE=$HOME/venvs/clip/lib/python3.10/site-packages
if [ -d "$CLIP_SITE" ]; then
    case ":$PYTHONPATH:" in
        *":$CLIP_SITE:"*) ;;
        *) export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$CLIP_SITE" ;;
    esac
    export USE_TF=0 HF_HUB_OFFLINE=1
fi

echo "Starting the cell (gripper_port:=$PORT). Press Play on the pendant when the driver waits."
ros2 launch c2_bringup lab.launch.py gripper_port:="$PORT" "$@"

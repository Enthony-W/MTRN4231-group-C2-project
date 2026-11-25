#!/bin/bash
# The live camera streams, in one step:
#   1. starts the Windows camera streams that aren't already running
#        overhead LifeCam  -> http://localhost:8081/video
#        wrist RealSense   -> http://localhost:8082/video
#   2. waits until both answer
#   3. keeps them running until Ctrl+C. The fastener detector itself runs
#      headless inside the cell launch (ros2 launch c2_bringup lab.launch.py,
#      control panel Detector tab). lab.launch.py runs this script itself
#      (camera_streams:=true), so running it by hand is only needed without
#      the cell launch.
#
#   bash scripts/start_detector.sh                 # streams only (the normal way)
#   bash scripts/start_detector.sh mode:=gui       # + Tony's detector window on its
#                                                  #   own (not with lab.launch.py,
#                                                  #   which runs the detector too)
#
# Any arguments = also run the fastener detector launch with them.
# Ctrl+C (or closing the window) stops the streams this script started, so
# keep it open while anything needs the cameras. Streams that were already
# running (overheadcam / fastenercam) are left alone.
# Stream output: ~/.ros/log/camstream_<port>.log

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WIN_PYTHON=/mnt/c/Users/madha/anaconda3/python.exe     # Windows Python with opencv + pygrabber
SERVER="$(wslpath -w "$WS/src/CameraPerception/tools/webcam_http_server.py")"
STREAMS=("LifeCam:8081" "RGB Module RGB:8082")         # part of the camera's name : port
WAIT_S=45                                              # opening a camera can take a while
LOG_DIR=~/.ros/log

declare -A PIDS     # port -> process of a stream this script started
STARTED=()          # ports of the streams this script started

# True if something answers on localhost:<port>
port_open() {
    timeout 1 bash -c "exec 3<>/dev/tcp/localhost/$1" 2>/dev/null
}

# Stops the streams this script started. They are Windows processes, so this
# goes through PowerShell and matches them by their --port.
stop_streams() {
    [ ${#STARTED[@]} -eq 0 ] && return
    local ports
    ports=$(IFS='|'; echo "${STARTED[*]}")
    echo "Stopping the camera stream(s) on port ${STARTED[*]}"
    powershell.exe -NoProfile -Command \
        "Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" |
         Where-Object { \$_.CommandLine -match 'webcam_http_server' -and \$_.CommandLine -match '--port ($ports)\b' } |
         ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" > /dev/null 2>&1
}
trap stop_streams EXIT
trap 'exit 130' INT TERM HUP

# Starts the stream for the camera called <name> on <port>, unless one is
# already running there
start_stream() {
    local name=$1 port=$2
    if port_open "$port"; then
        echo "Port $port: already running, leaving it alone"
        return
    fi
    echo "Port $port: starting the \"$name\" camera"
    # -u: write its messages to the log straight away, not only when it exits
    "$WIN_PYTHON" -u "$SERVER" --camera "$name" --port "$port" \
        > "$LOG_DIR/camstream_$port.log" 2>&1 < /dev/null &
    PIDS[$port]=$!
    STARTED+=("$port")
}

# Waits until a stream this script started answers. Gives up (and stops
# everything) if it exits or takes longer than WAIT_S, e.g. camera not found.
wait_for_stream() {
    local port=$1
    local end=$((SECONDS + WAIT_S))
    until port_open "$port"; do
        if ! kill -0 "${PIDS[$port]}" 2>/dev/null || [ $SECONDS -ge $end ]; then
            echo "Port $port: the camera stream did not start. Its output:"
            tail -n 8 "$LOG_DIR/camstream_$port.log"
            exit 1
        fi
        sleep 0.5
    done
    echo "Port $port: ready"
}

mkdir -p "$LOG_DIR"
for entry in "${STREAMS[@]}"; do
    start_stream "${entry%:*}" "${entry##*:}"
done
for port in "${STARTED[@]}"; do
    wait_for_stream "$port"
done

if [ $# -eq 0 ]; then
    if [ -n "$C2_FROM_LAUNCH" ]; then
        echo "Camera streams running (stopped again when the launch stops)."
    else
        echo "Camera streams running. Start the cell in another terminal:"
        echo "    ros2 launch c2_bringup lab.launch.py"
        echo "Ctrl+C here stops the streams this script started."
    fi
    while true; do sleep 3600; done
fi
command -v ros2 > /dev/null || source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
ros2 launch fastener_detector fastener_detector.launch.py "$@"

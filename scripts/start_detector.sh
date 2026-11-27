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
#
# Without arguments it also looks after the streams while it runs: a stream
# that stops is started again, and SIGUSR1 restarts both (the control
# panel's Detector tab -> Restart cameras, after a camera was unplugged):
#   kill -USR1 $(cat ~/.ros/c2_camera_streams.pid)

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WIN_PYTHON=/mnt/c/Users/madha/anaconda3/python.exe     # Windows Python with opencv + pygrabber
SERVER="$(wslpath -w "$WS/src/CameraPerception/tools/webcam_http_server.py")"
STREAMS=("LifeCam:8081" "RGB Module RGB:8082")         # part of the camera's name : port
# The wrist RealSense also serves depth (/depth, for the washer / hex bolt
# thickness check) when started with --realsense (needs pyrealsense2 in the
# Windows Python). If that fails it falls back to DirectShow: colour only,
# the thickness check is then skipped. REALSENSE_PORT= (empty) = never try.
# Depth is not used (detector_params.yaml depth_source ""), so by default the
# wrist camera starts as a colour camera straight away; REALSENSE_PORT=8082
# bash scripts/start_detector.sh = try the RealSense with depth again
REALSENSE_PORT=${REALSENSE_PORT-}
WAIT_S=45                                              # opening a camera can take a while
LOG_DIR=~/.ros/log
PID_FILE=~/.ros/c2_camera_streams.pid                  # for Restart cameras (SIGUSR1)
SOFT=0                                                 # 1 = a camera that fails is retried, not fatal
[ $# -eq 0 ] && SOFT=1

declare -A PIDS     # port -> process of a stream this script started
declare -A NO_RS    # port -> 1 once --realsense failed there (use DirectShow)
declare -A TRIED    # port -> when (SECONDS) it was last started by the watch loop
RETRY_S=10          # a camera that is missing: try to start its stream this often
STARTED=()          # ports of the streams this script started

# True if something answers on localhost:<port>
port_open() {
    timeout 1 bash -c "exec 3<>/dev/tcp/localhost/$1" 2>/dev/null
}

# Stops the stream servers on the given ports. They are Windows processes, so
# this goes through PowerShell and matches them by their --port.
kill_ports() {
    [ $# -eq 0 ] && return
    local ports
    ports=$(IFS='|'; echo "$*")
    powershell.exe -NoProfile -Command \
        "Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" |
         Where-Object { \$_.CommandLine -match 'webcam_http_server' -and \$_.CommandLine -match '--port ($ports)\b' } |
         ForEach-Object { Stop-Process -Id \$_.ProcessId -Force }" > /dev/null 2>&1
}

# Stops the streams this script started (when it exits)
stop_streams() {
    [ $SOFT -eq 1 ] && rm -f "$PID_FILE"
    [ ${#STARTED[@]} -eq 0 ] && return
    echo "Stopping the camera stream(s) on port ${STARTED[*]}"
    kill_ports "${STARTED[@]}"
}
trap stop_streams EXIT
trap 'exit 130' INT TERM HUP
RESTART=0
if [ $SOFT -eq 1 ]; then
    trap 'RESTART=1' USR1           # Restart cameras (handled in the watch loop)
    mkdir -p "$(dirname "$PID_FILE")"
    echo $$ > "$PID_FILE"
fi

# Starts the stream for the camera called <name> on <port>, unless one is
# already running there
start_stream() {
    local name=$1 port=$2
    if port_open "$port"; then
        echo "Port $port: already running, leaving it alone"
        return
    fi
    local extra=()
    if [ "$port" = "$REALSENSE_PORT" ] && [ -z "${NO_RS[$port]}" ]; then
        extra=(--realsense)
        echo "Port $port: starting the RealSense (colour + depth)"
    else
        echo "Port $port: starting the \"$name\" camera"
    fi
    # -u: write its messages to the log straight away, not only when it exits
    "$WIN_PYTHON" -u "$SERVER" --camera "$name" --port "$port" "${extra[@]}" \
        > "$LOG_DIR/camstream_$port.log" 2>&1 < /dev/null &
    PIDS[$port]=$!
    [[ " ${STARTED[*]} " == *" $port "* ]] || STARTED+=("$port")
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
            if [ "$port" = "$REALSENSE_PORT" ] && [ -z "${NO_RS[$port]}" ]; then
                # no pyrealsense2 / RealSense not found: colour only
                echo "Port $port: --realsense failed, using the camera without depth" \
                     "(washer / hex bolt thickness check off)"
                NO_RS[$port]=1
                kill_ports "$port"
                local entry
                for entry in "${STREAMS[@]}"; do
                    [ "${entry##*:}" = "$port" ] && start_stream "${entry%:*}" "$port"
                done
                end=$((SECONDS + WAIT_S))
                continue
            fi
            [ $SOFT -eq 1 ] && { echo "Port $port: trying again in a few seconds"; return 1; }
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

# Kills both stream servers (also ones started elsewhere) and starts them
# again: a camera unplugged and plugged back in is found again by name
restart_streams() {
    local ports=() entry port
    for entry in "${STREAMS[@]}"; do ports+=("${entry##*:}"); done
    echo "Restarting the camera streams (port ${ports[*]})"
    NO_RS=()                    # try the RealSense with depth again
    kill_ports "${ports[@]}"
    for port in "${ports[@]}"; do
        local end=$((SECONDS + 5))
        while port_open "$port" && [ $SECONDS -lt $end ]; do sleep 0.3; done
    done
    for entry in "${STREAMS[@]}"; do
        start_stream "${entry%:*}" "${entry##*:}"
    done
    for port in "${ports[@]}"; do
        [ -n "${PIDS[$port]}" ] && wait_for_stream "$port"
    done
}

if [ $# -eq 0 ]; then
    if [ -n "$C2_FROM_LAUNCH" ]; then
        echo "Camera streams running (stopped again when the launch stops)."
    else
        echo "Camera streams running. Start the cell in another terminal:"
        echo "    ros2 launch c2_bringup lab.launch.py"
        echo "Ctrl+C here stops the streams this script started."
    fi
    echo "Restart them: control panel Detector tab -> Restart cameras"
    while true; do
        sleep 2 &
        wait $!                     # returns at once on SIGUSR1
        if [ $RESTART -eq 1 ]; then
            RESTART=0
            restart_streams
            continue
        fi
        # a stream that stopped (window closed, crashed): start it again,
        # unless the one this script started is still opening its camera
        for entry in "${STREAMS[@]}"; do
            port=${entry##*:}
            if ! port_open "$port" && ! kill -0 "${PIDS[$port]:-0}" 2>/dev/null \
                    && [ $((SECONDS - ${TRIED[$port]:--999})) -ge $RETRY_S ]; then
                echo "Port $port: stream not running, starting it (again)"
                TRIED[$port]=$SECONDS
                start_stream "${entry%:*}" "$port"
            fi
        done
    done
fi
command -v ros2 > /dev/null || source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
ros2 launch fastener_detector fastener_detector.launch.py "$@"

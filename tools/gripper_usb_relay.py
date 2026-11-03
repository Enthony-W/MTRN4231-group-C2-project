#!/usr/bin/env python3
"""
gripper_usb_relay.py - run on the Mac (NOT in Docker).

Docker Desktop on macOS can't pass USB devices into the container, so this
forwards the gripper Arduino's USB serial port over TCP:

    Arduino (USB) <-> this script on the Mac <-> TCP :5555 <-> gripper_bridge in Docker

Usage (Mac Terminal):
    python3 gripper_usb_relay.py                  # auto-finds /dev/cu.usbmodem*
    python3 gripper_usb_relay.py /dev/cu.usbmodem1101 --tcp-port 5555

Then in the container:
    ros2 run actuation gripper_bridge --ros-args -p port:=tcp://host.docker.internal:5555
or  ros2 launch actuation actuation.launch.py gripper_sim:=false gripper_port:=tcp://host.docker.internal:5555

Only the Python standard library is used. The serial port is opened when the bridge
connects (this resets the Uno, so the bridge sees READY) and closed when it disconnects
(the Arduino watchdog then switches the magnet off).
"""
import argparse
import glob
import os
import select
import socket
import sys
import termios
import time
import tty


def find_port():
    ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.usbserial*"))
    if not ports:
        sys.exit("No Arduino found (/dev/cu.usbmodem*). Plug it in or pass the port.")
    if len(ports) > 1:
        print(f"Several ports found, using {ports[0]}: {ports}")
    return ports[0]


def open_serial(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    speed = getattr(termios, f"B{baud}")
    attrs[4] = attrs[5] = speed                              # ispeed, ospeed
    attrs[2] |= termios.CLOCAL | termios.CREAD               # cflag
    attrs[2] &= ~termios.CSTOPB
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def relay(conn, ser):
    conn.setblocking(False)
    while True:
        r, _, _ = select.select([conn, ser], [], [], 1.0)
        if conn in r:
            data = conn.recv(1024)
            if not data:
                return "bridge disconnected"
            os.write(ser, data)
        if ser in r:
            try:
                data = os.read(ser, 1024)
            except BlockingIOError:
                data = b""
            except OSError as e:
                return f"serial error: {e}"
            if data:
                conn.sendall(data)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("serial", nargs="?", help="serial port (default: auto /dev/cu.usbmodem*)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--tcp-port", type=int, default=5555)
    ap.add_argument("--bind", default="127.0.0.1",
                    help="address to listen on (use 0.0.0.0 if Docker can't connect)")
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.bind, args.tcp_port))
    srv.listen(1)
    print(f"Relay listening on {args.bind}:{args.tcp_port}  (Ctrl+C to stop)")

    try:
        while True:
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            path = args.serial or find_port()
            try:
                ser = open_serial(path, args.baud)
            except OSError as e:
                print(f"Cannot open {path}: {e}")
                conn.close()
                time.sleep(1)
                continue
            print(f"Bridge connected from {addr[0]} -> {path} @ {args.baud}")
            try:
                reason = relay(conn, ser)
            except (ConnectionResetError, BrokenPipeError):
                reason = "bridge connection reset"
            print(f"Closed: {reason}")
            os.close(ser)
            conn.close()
    except KeyboardInterrupt:
        print("\nStopped")
    finally:
        srv.close()


if __name__ == "__main__":
    main()

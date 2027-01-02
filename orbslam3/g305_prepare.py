#!/usr/bin/env python3
"""Get the MC-G305 zoom camera ready for SLAM: zoom at the calibrated position, digital zoom and stabiliser off, focus held.

    python3 g305_prepare.py SETTINGS.yaml [--port /dev/ttyACM0]

The zoom position is the one written in the settings file ("VISCA zoom position 0x...."). Commands as in
jetson-tracking-perception/src/zoom/g305_visca.cpp (9600 8N1, address 1). Nothing is stored in the camera.
Exit: 0 ready, 1 the camera answers but is not at the position, 2 no answer (zoom and stabiliser unknown).
"""
import argparse, os, re, select, sys, termios, time, tty

ap = argparse.ArgumentParser()
ap.add_argument("settings")
ap.add_argument("--port", default=None)
a = ap.parse_args()
m = re.search(r"VISCA zoom position (0x[0-9A-Fa-f]+)", open(a.settings, encoding="utf-8").read())
if not m:
    sys.exit("no VISCA zoom position in " + a.settings)
want = int(m.group(1), 16)
port = a.port or ("/dev/zoomcam_ctrl" if os.path.exists("/dev/zoomcam_ctrl") else "/dev/ttyACM0")

try:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    t = termios.tcgetattr(fd)
    t[2] = (t[2] & ~(termios.CSTOPB | termios.PARENB | termios.CRTSCTS)) | termios.CLOCAL | termios.CREAD
    t[4] = t[5] = termios.B9600
    termios.tcsetattr(fd, termios.TCSANOW, t)
    termios.tcflush(fd, termios.TCIOFLUSH)
except (OSError, termios.error) as e:
    print("[g305] no camera control on %s: %s" % (port, e))
    sys.exit(2)

rx = bytearray()


def ask(body, done, timeout=0.5):
    """Send one VISCA packet, return the first reply for which done(reply) is true, or None."""
    os.write(fd, bytes([0x81]) + bytes(body) + b"\xff")
    end = time.monotonic() + timeout
    while True:
        while 0xFF in rx:
            n = rx.index(0xFF)
            packet = bytes(rx[:n])
            del rx[:n + 1]
            if packet and packet[0] & 0xF0 == 0x90 and len(packet) > 1:
                if packet[1] & 0xF0 == 0x60:
                    return None                                                     # the camera refused it
                if done(packet):
                    return packet
        left = end - time.monotonic()
        if left <= 0 or not select.select([fd], [], [], left)[0]:
            return None
        rx.extend(os.read(fd, 64))


def zoom():
    for _ in range(3):
        p = ask([0x09, 0x04, 0x47], lambda p: len(p) == 6 and p[1] == 0x50)
        if p:
            return (p[2] & 15) << 12 | (p[3] & 15) << 8 | (p[4] & 15) << 4 | (p[5] & 15)
    return None


def command(body):
    return ask(body, lambda p: p[1] & 0xF0 in (0x40, 0x50) and len(p) == 2) is not None


now = zoom()
if now is None:
    print("[g305] the camera does not answer on " + port)
    sys.exit(2)
ok_dzoom = command([0x01, 0x04, 0x06, 0x03])
ok_stab = command([0x01, 0x04, 0x34, 0x03])
if abs(now - want) > 8:
    command([0x01, 0x04, 0x47, want >> 12 & 15, want >> 8 & 15, want >> 4 & 15, want & 15])
    end = time.monotonic() + 10
    while time.monotonic() < end and (now is None or abs(now - want) > 8):
        time.sleep(0.2)
        now = zoom()
    time.sleep(2.0)                                                                 # let autofocus settle after the move
ok_focus = command([0x01, 0x04, 0x38, 0x03])
print("[g305] zoom 0x%04X (wanted 0x%04X) | digital zoom %s | stabiliser %s | focus %s" % (
    now if now is not None else 0xFFFF, want, "off" if ok_dzoom else "NOT CONFIRMED", "off" if ok_stab else "NOT CONFIRMED",
    "held" if ok_focus else "NOT CONFIRMED"))
sys.exit(0 if now is not None and abs(now - want) <= 8 else 1)

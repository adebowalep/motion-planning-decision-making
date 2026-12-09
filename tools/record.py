#!/usr/bin/env python3
"""Record the simulator window to video and save periodic screenshots.

Run on the Ubuntu desktop, before or just after starting the simulator:

    python3 tools/record.py [seconds]

It waits for the pygame window, then uses GNOME Shell's built-in recorder, so
nothing has to be installed. Output goes to ~/evidence/.
"""
import os
import re
import subprocess
import sys
import time

from gi.repository import Gio, GLib

SECONDS = int(sys.argv[1]) if len(sys.argv) > 1 else 150
SHOT_EVERY = 3
OUT = os.path.expanduser("~/evidence")


def window_area():
    """(x, y, width, height) of the pygame window, or None if it is not up."""
    try:
        info = subprocess.check_output(["xwininfo", "-name", "pygame window"],
                                       stderr=subprocess.DEVNULL).decode()
    except subprocess.CalledProcessError:
        return None
    fields = ("Absolute upper-left X", "Absolute upper-left Y", "Width", "Height")
    return tuple(int(re.search(f + r":\s+(-?\d+)", info).group(1)) for f in fields)


def screen_size():
    """(width, height) of the X screen, or None if xdpyinfo is unavailable."""
    try:
        out = subprocess.check_output(["xdpyinfo"], stderr=subprocess.DEVNULL).decode()
        m = re.search(r"dimensions:\s+(\d+)x(\d+)", out)
        return (int(m.group(1)), int(m.group(2))) if m else None
    except (OSError, subprocess.CalledProcessError):
        return None


def clamp(area, size):
    """Keep the capture rectangle inside the screen; GNOME rejects anything outside."""
    x, y, w, h = area
    if size:
        x, y = max(0, x), max(0, y)
        w, h = min(w, size[0] - x), min(h, size[1] - y)
    return (x, y, max(w, 1), max(h, 1))


def call(bus, name, method, args):
    path = "/" + name.replace(".", "/")
    return bus.call_sync(name, path, name, method, args, None,
                         Gio.DBusCallFlags.NONE, -1, None).unpack()


def main():
    os.makedirs(OUT, exist_ok=True)
    print("Waiting for the simulator window...")
    for _ in range(300):
        area = window_area()
        if area:
            break
        time.sleep(1)
    else:
        sys.exit("No pygame window appeared.")

    size = screen_size()
    print("Window area %s, screen %s" % (area, size))
    area = clamp(area, size)
    print("Capturing %s" % (area,))
    # The recording stops if this D-Bus connection closes, so keep it open.
    bus = Gio.bus_get_sync(Gio.BusType.SESSION, None)
    video = os.path.join(OUT, "run.webm")
    ok, used = call(bus, "org.gnome.Shell.Screencast", "ScreencastArea",
                    GLib.Variant("(iiiisa{sv})", (*area, video, {
                        "framerate": GLib.Variant("i", 15),
                        "draw-cursor": GLib.Variant("b", False)})))
    if not ok:
        sys.exit("GNOME refused to start the recording.")
    print("Recording %d s to %s" % (SECONDS, used))
    start = time.time()
    try:
        while time.time() - start < SECONDS:
            shot = os.path.join(OUT, "shot_%03d.png" % int(time.time() - start))
            call(bus, "org.gnome.Shell.Screenshot", "ScreenshotArea",
                 GLib.Variant("(iiiibs)", (*area, False, shot)))
            time.sleep(SHOT_EVERY)
    finally:
        call(bus, "org.gnome.Shell.Screencast", "StopScreencast", None)
        print("Done. Files are in " + OUT)


if __name__ == "__main__":
    main()

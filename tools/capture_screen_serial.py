#!/usr/bin/env python3
"""Host side of the SHOT/AREA debug screen-capture protocol.

For each captured frame the device prints::

    SHOT <name> state=<packed>
    AREA <x> <y> <w> <h> <stride>
    <base64 RGB565LE row>
    ... one line per row ...
    SHOT-END

Each ``AREA`` block carries ``h`` base64 lines of ``w * 2`` bytes, little-endian
RGB565. Several ``AREA`` blocks may follow one ``SHOT`` header, because the
sender is free to re-send only the regions that changed; this script keeps one
canvas per frame name and pastes each row into it, so a repeated name updates
just the regions it re-sends.

This is a development tool, not a published protocol. The community-standard
capture path is ``FAP_SCREENSHOT_V1``; its write-up lives in the upstream
repository (FoloToy/ai-passport, ``docs/reference/y2lin/``) and is not
included here.

Requirements: pyserial and Pillow.

Example::

    python3 tools/capture_screen_serial.py \
        --port /dev/cu.usbmodem14101 --out /tmp --seconds 150

Notes learned the hard way:

- The device sends pixels one frame later than the state string, so capture the
  same name twice and let the second write win.
- Keep the device-side capture task below LVGL's priority and yield every few
  rows, otherwise the emit starves IDLE and trips the task watchdog.
- Do not strip the extension while renaming outputs; ``sed 's/ state=.*//'``
  eats ``.png`` too and leaves extensionless files that image viewers ignore.
"""

import argparse
import base64
import os
import sys
import time


def rgb565le_to_rgb(row):
    """Convert one little-endian RGB565 byte string into RGB tuples."""
    out = []
    for i in range(0, len(row) - 1, 2):
        v = row[i] | (row[i + 1] << 8)
        out.append((
            ((v >> 11) & 0x1F) * 255 // 31,
            ((v >> 5) & 0x3F) * 255 // 63,
            (v & 0x1F) * 255 // 31,
        ))
    return out


def capture(port, baud, seconds, width, height):
    import serial
    from PIL import Image

    canvases = {}
    canvas = None        # canvas of the frame being received
    area = None          # (x, y, w, h, stride) of the block being received
    rows_done = 0
    pending = b""
    tail = b""
    deadline = time.time() + seconds

    with serial.Serial(port, baud, timeout=0.3) as ser:
        while time.time() < deadline:
            chunk = ser.read(131072)
            if not chunk:
                continue
            tail += chunk
            while b"\n" in tail:
                line, tail = tail.split(b"\n", 1)
                text = line.decode("latin1").strip()

                if text.startswith("SHOT ") and text != "SHOT-END":
                    name = text[5:].split(" state=")[0].strip()
                    canvas = canvases.setdefault(
                        name, Image.new("RGB", (width, height), (0, 0, 0)))
                    area = None
                    continue
                if text == "SHOT-END":
                    canvas = None
                    area = None
                    continue
                if text.startswith("AREA "):
                    parts = text.split()
                    if len(parts) != 6:
                        continue
                    try:
                        _, x, y, w, h, stride = parts
                        area = (int(x), int(y), int(w), int(h), int(stride))
                    except ValueError:
                        continue
                    rows_done = 0
                    pending = b""
                    continue

                if canvas is None or area is None or rows_done >= area[3] or not text:
                    continue
                try:
                    pending += base64.b64decode(text + "=" * (-len(text) % 4))
                except Exception:
                    continue

                x, y, w, h, stride = area
                while len(pending) >= stride and rows_done < h:
                    row = pending[:w * 2]
                    target_y = y + rows_done
                    if 0 <= target_y < height:
                        strip = Image.new("RGB", (w, 1))
                        strip.putdata(rgb565le_to_rgb(row))
                        canvas.paste(strip, (x, target_y))
                    pending = pending[stride:]
                    rows_done += 1
                if rows_done >= h:
                    area = None

    return canvases


def main():
    ap = argparse.ArgumentParser(description="Capture SHOT/AREA frames to PNG.")
    ap.add_argument("--port", required=True,
                    help="serial device, e.g. /dev/cu.usbmodem14101")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--out", default=".", help="output directory for the PNGs")
    ap.add_argument("--seconds", type=int, default=150, help="how long to listen")
    ap.add_argument("--width", type=int, default=240)
    ap.add_argument("--height", type=int, default=320)
    args = ap.parse_args()

    print("listening on %s for %ds ..." % (args.port, args.seconds), flush=True)
    canvases = capture(args.port, args.baud, args.seconds, args.width, args.height)
    if not canvases:
        print("no frames captured", file=sys.stderr)
        return 1

    os.makedirs(args.out, exist_ok=True)
    for name, image in canvases.items():
        path = os.path.join(args.out, "shot_%s.png" % name.replace(" ", "_"))
        image.save(path)
        print("saved", path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
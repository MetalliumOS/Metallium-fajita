#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Drive the phone from the host over its USB serial port (a debugging image: built with FAJITA_TOUCH_INJECT=1 for the USB `touch` command,
platform/usbdev.rs, and METALLIUM_SCREEN_DEBUG=1 for the screenshots and recordings; anyone with the cable can then touch the screen and read it, so never share such a build) and record what it does.

  scripts/phone-ctl.py [--out DIR] [--wait SECS] ACTION...

Actions (pixels, the screen is 1080x2340):
  tap X Y                    a finger down and up
  swipe X1 Y1 X2 Y2 [MS]     a finger down at X1,Y1, moved to X2,Y2 in MS milliseconds (default 300), lifted
  drag X1 Y1 X2 Y2 MS       like swipe, but slow and uneven as a finger is (reports every 8 ms, a few pixels of wobble)
  hold X Y MS                a finger down, kept there, lifted
  record on|off              switch recording on or off (it is off after boot; each recorded gesture freezes the phone for about a minute while its frames are written out; this is a toggle, so `record on` twice is off)
  pickup X1 Y1 X2 Y2 HOLD MS a finger down at X1,Y1, held HOLD ms (a long press), moved slowly to X2,Y2 in MS ms and NOT lifted: `up X Y` lifts it (a screenshot can be taken in between)
  move X Y MS                a finger held by `pickup` goes on to X,Y in MS ms
  up X Y                     lift a finger held by `pickup`
  pinch AX AY BX BY CX CY DX DY MS   two fingers down at A and B, moved to C and D in MS ms, lifted (A, B far apart and C, D close: a pinch in)
  wait SECS                  nothing for a while
  shot                       a screenshot now: the buffer on the screen, the composed picture and the other buffer (the screen is also dumped by itself about 1.5 s after a kept layer such as the dropdown goes away)

The window service records every frame from the touch down of such a finger to 0.7 s after it lifts (an eighth of the size) and writes them into the log when that is over;
this script reads the log meanwhile, and makes DIR/rec*.png, DIR/swipe.gif (one per action that recorded) and the other screenshots that arrived. DIR defaults to /tmp/phone-ctl.
--wait: how long to keep reading after the last action (default 20 s: the dump is about a second a frame)."""
import os, signal, subprocess, sys, time, importlib.util

DEV = "/dev/ttyACM0"
spec = importlib.util.spec_from_file_location("phone_shot", os.path.join(os.path.dirname(os.path.abspath(__file__)), "phone-shot.py"))
shot = importlib.util.module_from_spec(spec); spec.loader.exec_module(shot)

def send(f, line):
    f.write((line + "\n").encode()); f.flush()

def main():
    a = sys.argv[1:]
    out, wait, gap = "/tmp/phone-ctl", 20.0, 0.3
    while a and a[0].startswith("--"):
        if a[0] == "--out": out = a[1]; a = a[2:]
        elif a[0] == "--wait": wait = float(a[1]); a = a[2:]
        elif a[0] == "--gap": gap = float(a[1]); a = a[2:]
        else: sys.exit("unknown option " + a[0])
    os.makedirs(out, exist_ok=True)
    subprocess.run(["stty", "-F", DEV, "115200", "raw", "-echo"], check=True)
    raw = os.path.join(out, "raw.log")
    reader = subprocess.Popen(["cat", DEV], stdout=open(raw, "wb"))
    time.sleep(0.5)
    w = open(DEV, "wb", buffering=0)
    send(w, "")  # (whatever the port had before this program is dropped as one unknown line)
    time.sleep(0.2)
    i = 0
    last = (0, 0)
    held = False
    pinched = False
    # (stopped from outside: the cleanup below still runs, so no finger stays on the screen)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    signal.signal(signal.SIGHUP, lambda *_: sys.exit(1))
    try:
        while i < len(a):
            c = a[i]
            if c == "tap":
                x, y = a[i + 1], a[i + 2]; i += 3
                send(w, f"touch d {x} {y}"); time.sleep(0.08); send(w, f"touch u {x} {y}")
            elif c == "swipe":
                x1, y1, x2, y2 = (int(v) for v in a[i + 1:i + 5]); i += 5
                ms = 300
                if i < len(a) and a[i].isdigit(): ms = int(a[i]); i += 1
                steps = max(4, ms // 16)
                send(w, f"touch d {x1} {y1}"); time.sleep(0.05)
                for k in range(1, steps + 1):
                    send(w, f"touch m {x1 + (x2 - x1) * k // steps} {y1 + (y2 - y1) * k // steps}"); time.sleep(ms / 1000 / steps)
                send(w, f"touch u {x2} {y2}")
            elif c == "drag":
                # a finger as a person moves one: slowly, unevenly, a little back and forth, a report every 8 ms
                x1, y1, x2, y2, ms = (int(v) for v in a[i + 1:i + 6]); i += 6
                import random
                rnd = random.Random(7)
                steps = max(4, ms // 8)
                send(w, f"touch d {x1} {y1}"); time.sleep(0.05)
                for k in range(1, steps + 1):
                    jx, jy = rnd.randint(-3, 3), rnd.randint(-3, 3)
                    send(w, f"touch m {x1 + (x2 - x1) * k // steps + jx} {y1 + (y2 - y1) * k // steps + jy}"); time.sleep(ms / 1000 / steps)
                send(w, f"touch u {x2} {y2}")
            elif c == "hold":
                x, y, ms = int(a[i + 1]), int(a[i + 2]), int(a[i + 3]); i += 4
                send(w, f"touch d {x} {y}"); time.sleep(ms / 1000); send(w, f"touch u {x} {y}")
            elif c == "pickup":
                x1, y1, x2, y2, hold, ms = (int(v) for v in a[i + 1:i + 7]); i += 7
                steps = max(4, ms // 16)
                send(w, f"touch d {x1} {y1}"); time.sleep(hold / 1000)
                for k in range(1, steps + 1):
                    send(w, f"touch m {x1 + (x2 - x1) * k // steps} {y1 + (y2 - y1) * k // steps}"); time.sleep(ms / 1000 / steps)
                last = (x2, y2)
                held = True
            elif c == "move":
                # (a finger held by `pickup` goes on to X,Y in MS ms, from where `move` last left it)
                x2, y2, ms = int(a[i + 1]), int(a[i + 2]), int(a[i + 3]); i += 4
                x1, y1 = last
                steps = max(4, ms // 16)
                for k in range(1, steps + 1):
                    send(w, f"touch m {x1 + (x2 - x1) * k // steps} {y1 + (y2 - y1) * k // steps}"); time.sleep(ms / 1000 / steps)
                last = (x2, y2)
            elif c == "up":
                x, y = a[i + 1], a[i + 2]; i += 3
                for _ in range(3):
                    # (sent three times: a byte lost on the serial line must not leave a finger on the screen; an Up with no finger down is ignored)
                    send(w, f"touch u {x} {y}"); time.sleep(0.15)
                held = False
            elif c == "pinch":
                ax, ay, bx, by, cx, cy, dx, dy, ms = (int(v) for v in a[i + 1:i + 10]); i += 10
                steps = max(4, ms // 16)
                pinched = True
                send(w, f"touch d {ax} {ay}"); time.sleep(0.03); send(w, f"touch D {bx} {by}"); time.sleep(0.05)
                for k in range(1, steps + 1):
                    send(w, f"touch m {ax + (cx - ax) * k // steps} {ay + (cy - ay) * k // steps}")
                    send(w, f"touch M {bx + (dx - bx) * k // steps} {by + (dy - by) * k // steps}"); time.sleep(ms / 1000 / steps)
                for _ in range(3):
                    send(w, f"touch u {cx} {cy}"); send(w, f"touch U {dx} {dy}"); time.sleep(0.1)
                pinched = False
            elif c == "wait":
                secs = float(a[i + 1]); i += 2
                # (seconds: a number this large was meant as milliseconds, and would hold a finger that long)
                if secs > 60:
                    sys.exit(f"wait {secs}: that is seconds; more than a minute is refused")
                time.sleep(secs)
            elif c == "record":
                i += 2
                # (the phone's switch is a toggle: a finger at 40,0)
                send(w, "touch d 40 0"); time.sleep(0.05); send(w, "touch u 40 0"); time.sleep(0.3)
            elif c == "shot":
                i += 1
                send(w, "touch d 0 0"); time.sleep(0.05); send(w, "touch u 0 0"); time.sleep(12)
            else:
                sys.exit("unknown action " + c)
            time.sleep(gap)
        time.sleep(wait)
    finally:
        # (a finger left down by `pickup` blocks the real one: the phone takes the real finger as a second one and home ignores it)
        if held or pinched:
            for _ in range(3):
                send(w, f"touch u {last[0]} {last[1]}"); send(w, "touch U 0 0"); time.sleep(0.15)
        reader.terminate(); reader.wait()
    lines = open(raw, errors="replace").read().splitlines()
    for path, rows in shot.build(lines, out):
        print(path)
    for g in shot.gif(out):
        print(g)

if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Push a program package to the running phone over the USB serial port, without a new boot (a FAJITA_USB_PUSH build; scripts/phone-push.sh builds and signs the package first).

usage: usb-push.py ID PACKAGE.map [PORT]

The package goes after the line `load <bytes>` (platform/usbdev.rs) into the staging buffer, framed as the conductor reads it (the general tree's user/src/programs.rs, `DevPush`):
"MPKG", version 1, the id (16 bytes, zero padded), the package's length, the package. The conductor writes it into the session's /data/programs beside a `.dev` note, and has
the program manager stop the program and start it again; the manager drops the copy when it next starts (a new boot or login), so the image's own package is back then.
This prints the phone's `[push]` line, and anything the program manager said about the program meanwhile.
"""
import os, struct, sys, termios, time, zlib

image = "--image" in sys.argv  # (the code of the console, the window service, in a new user image: id `console`)
sys.argv = [a for a in sys.argv if a != "--image"]
pid, path = sys.argv[1], sys.argv[2]
port = sys.argv[3] if len(sys.argv) > 3 else "/dev/ttyACM0"
pkg = open(path, "rb").read()
if not (1 <= len(pid) <= 16 and all(c.islower() or c.isdigit() or c in "-_" for c in pid)):
    sys.exit(f"{pid!r}: an id is 1 to 16 of a-z, 0-9, - and _")
data = (b"MIMG" if image else b"MPKG") + struct.pack("<I", 1) + pid.encode().ljust(16, b"\0") + struct.pack("<I", len(pkg)) + pkg

fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd)
a[0] = a[1] = a[3] = 0  # raw: no input or output processing, no echo
a[2] = (a[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
termios.tcsetattr(fd, termios.TCSANOW, a)


def drain(seconds=0.0):
    """What the phone logged since last looked."""
    end, out = time.time() + seconds, b""
    while True:
        os.set_blocking(fd, False)
        try:
            chunk = os.read(fd, 65536)
        except BlockingIOError:
            chunk = b""
        out += chunk
        if time.time() >= end:
            return out
        if not chunk:
            time.sleep(0.05)


drain(0.3)  # (what was logged before: not ours)
t0 = time.time()
os.set_blocking(fd, True)
os.write(fd, b"\n")  # (ends anything half typed)
os.write(fd, b"load %d\n" % len(data))
sent, seen = 0, b""
while sent < len(data):
    os.set_blocking(fd, True)
    sent += os.write(fd, memoryview(data)[sent:sent + 65536])
    seen += drain()
print(f"{pid}: {len(pkg)} bytes sent in {time.time() - t0:.1f} s (CRC-32 {zlib.crc32(data):08x}), waiting for the phone")
# the conductor looks every 200 ms; writing the package and the restart take a few seconds more, and much longer while the phone is busy (a photo being read, a compaction): so the wait
# is long, and it is longer still once the phone has said it received the package (it is then only slow, and sending again would install twice)
crc = f"{zlib.crc32(data):08x}"
base_wait = float(os.environ.get("PUSH_WAIT", "90"))
end = time.time() + base_wait
done = received = False
while time.time() < end and not done:
    seen += drain(0.2)
    lines = seen.decode(errors="replace").splitlines()
    done = any(l.startswith(f"[push] {pid}:") or l.startswith("[push] refused") for l in lines)
    got = [l for l in lines if "[usbdev] load:" in l and f"{len(data)} bytes received" in l]  # (this push's: an earlier load's line may still be in the log)
    if got and not received:
        received = True
        end = max(end, time.time() + 4 * base_wait)
        if crc not in got[-1]:
            print(f"the phone's CRC differs from ours ({crc}): the transfer was damaged, nothing was installed; try again ({got[-1].strip()})")
            sys.exit(1)
seen += drain(1.5)  # (what the program says as it comes up)
for line in seen.decode(errors="replace").splitlines():
    if line.startswith("[push]") or "[usbdev] load" in line or (line.startswith("[progmgr]") and pid in line):
        print("phone:", line)
if not done:
    if received:
        sys.exit("the phone received the package (CRC matches) but has not said it installed it: it may still be busy, look at its log before pushing again")
    sys.exit("no answer from the phone: it did not even receive the package (is \"USB control\" on in Settings > Developer options, with somebody logged in?)")
if not any(l.startswith(f"[push] {pid}:") and ("started again (ok)" in l or "not running" in l or "the task was ended" in l) for l in seen.decode(errors="replace").splitlines()):
    sys.exit(1)

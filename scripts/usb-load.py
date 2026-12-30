#!/usr/bin/env python3
"""Send the modem image's segments to the phone over the USB serial port (FAJITA_MODEM_LOAD builds).

usage: usb-load.py MODEM_DIR [PORT]
       usb-load.py MODEM_DIR --out FILE    (only write the bytes to FILE: scripts/build-metallium.sh puts them in the image, FAJITA_MODEM_BUNDLE)

MODEM_DIR holds modem.mdt and the segment files modem.bNN (the Linux firmware layout). The segments' file bytes are sent back to back in the metadata's order (the
order `modemd` walks them: loadable, not the hash segment, not empty), after the line `load <bytes>`. The phone logs a CRC-32 of what it received and `modemd` one per
segment as it lands in the modem's memory; this prints the same numbers computed here to compare with.
"""
import os, struct, sys, termios, time, zlib

mdt = open(os.path.join(sys.argv[1], "modem.mdt"), "rb").read()
port = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyACM0"
phoff = struct.unpack_from("<I", mdt, 28)[0]
phentsize, phnum = struct.unpack_from("<HH", mdt, 42)
data, segs = bytearray(), []
for i in range(phnum):
    ty, off, va, pa, filesz, memsz, flags, al = struct.unpack_from("<8I", mdt, phoff + i * phentsize)
    kind = (flags >> 24) & 7
    if not (ty == 1 and kind not in (2, 7) and memsz != 0) or filesz == 0:
        continue
    seg = open(os.path.join(sys.argv[1], "modem.b%02d" % i), "rb").read()
    if len(seg) != filesz:
        sys.exit(f"modem.b{i:02d}: {len(seg)} bytes, the metadata says {filesz}")
    segs.append((pa, filesz, zlib.crc32(seg)))
    data += seg
for pa, n, c in segs:
    print(f"segment at {pa:#x}, {n} bytes, CRC-32 {c:08x}")
print(f"{len(segs)} segments, {len(data)} bytes, CRC-32 {zlib.crc32(data):08x}", flush=True)
if port == "--out":
    open(sys.argv[3], "wb").write(data)
    sys.exit(0)

fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd)
a[0] = a[1] = a[3] = 0  # raw: no input or output processing, no echo
a[2] = (a[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
termios.tcsetattr(fd, termios.TCSANOW, a)
os.set_blocking(fd, True)

def drain(seconds=0.0):
    """Print what the phone logged since last looked."""
    end = time.time() + seconds
    out = b""
    while True:
        os.set_blocking(fd, False)
        try:
            chunk = os.read(fd, 65536)
        except BlockingIOError:
            chunk = b""
        os.set_blocking(fd, True)
        out += chunk
        if time.time() >= end:
            return out
        if not chunk:
            time.sleep(0.05)

drain(0.5)  # (the replayed log)
t0 = time.time()
os.write(fd, b"\n")  # (ends anything half typed)
os.write(fd, b"load %d\n" % len(data))
sent, seen = 0, b""
while sent < len(data):
    sent += os.write(fd, memoryview(data)[sent:sent + 65536])
    seen += drain()
    if int(sent / 1048576) != int((sent - 65536) / 1048576):
        print(f"\r{sent >> 20} MiB of {len(data) >> 20} sent, {sent / 1048576 / (time.time() - t0):.1f} MiB/s", end="", flush=True)
print(f"\nsent {sent} bytes in {time.time() - t0:.1f} s")
seen += drain(float(os.environ.get("LOAD_WAIT", "8")))
for line in seen.decode(errors="replace").splitlines():
    if "load: segment" not in line:
        print("phone:", line)

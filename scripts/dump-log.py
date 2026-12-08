# SPDX-License-Identifier: GPL-2.0-only
# Sahara "memory debug" client: the phone in Qualcomm crash dump mode (05c6:900e) offers its memory; this reads the pstore console zone, prints
# the log text on stdout and then asks the phone to restart (RESET). Used by read-dump-log.sh.
import usb.core, usb.util, struct, sys, time
ADDR, LEN = 0xAC440000, 0x40000
d = usb.core.find(idVendor=0x05c6, idProduct=0x900e)
if d is None: sys.exit("no phone in crash dump mode")
d.reset(); time.sleep(2)                       # (a fresh start makes the phone send its HELLO again)
d = usb.core.find(idVendor=0x05c6, idProduct=0x900e)
cfg = d.get_active_configuration()
intf = [i for i in cfg if i.bNumEndpoints >= 2][0]
if d.is_kernel_driver_active(intf.bInterfaceNumber): d.detach_kernel_driver(intf.bInterfaceNumber)
usb.util.claim_interface(d, intf.bInterfaceNumber)
ein = [e for e in intf if e.bEndpointAddress & 0x80][0]
eout = [e for e in intf if not e.bEndpointAddress & 0x80][0]
def rd(n=4096, t=5000): return bytes(ein.read(n, timeout=t))
rd()                                                                              # HELLO
eout.write(struct.pack("<IIIIIIIIIIII", 2, 0x30, 2, 1, 0, 2, 0, 0, 0, 0, 0, 0))   # HELLO_RESP, memory debug mode
p = rd()                                                                          # MEMORY_DEBUG_64 (the region table's address)
def mread(a, n):                                                                  # MEMORY_READ_64
    eout.write(struct.pack("<IIQQ", 0x11, 0x18, a, n))
    b = b""
    while len(b) < n:
        b += rd(min(0x100000, n - len(b)), 10000)
    return b
buf = mread(ADDR, LEN)
sig, start, size = struct.unpack("<III", buf[:12])
txt = buf[12:]
txt = txt[start:] + txt[:start] if size >= len(txt) else txt[:size]
sys.stdout.write(txt.decode("utf8", "replace"))
sys.stdout.flush()
try:
    eout.write(struct.pack("<II", 7, 8), timeout=3000)                            # RESET
except Exception:
    pass

# SPDX-License-Identifier: GPL-2.0-only
# Restarts a phone that is in Qualcomm crash dump mode (05c6:900e): a fresh USB reset makes it send its Sahara HELLO again, and a Sahara RESET then
# restarts it into the normal boot (LineageOS). (The phone ignores RESET at the end of a memory read, hence the separate, fresh session.)
import usb.core, usb.util, struct, sys, time
d = usb.core.find(idVendor=0x05c6, idProduct=0x900e)
if d is None: sys.exit(0)
d.reset(); time.sleep(2)
d = usb.core.find(idVendor=0x05c6, idProduct=0x900e)
cfg = d.get_active_configuration()
intf = [i for i in cfg if i.bNumEndpoints >= 2][0]
if d.is_kernel_driver_active(0): d.detach_kernel_driver(0)
usb.util.claim_interface(d, 0)
ein = [e for e in intf if e.bEndpointAddress & 0x80][0]
eout = [e for e in intf if not e.bEndpointAddress & 0x80][0]
try:
    bytes(ein.read(4096, timeout=3000))                      # HELLO
    eout.write(struct.pack("<II", 7, 8), timeout=3000)       # RESET
    bytes(ein.read(4096, timeout=3000))                      # RESET_RESP (the phone restarts only once the host has taken it)
except Exception as e:
    sys.exit("reset failed: %s" % e)

#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Append a firmware archive to the RAM disk: [FWZSTD=<tools/fwzstd binary>] mkfwarchive.py DISK OUT ID=FILE...

OUT = DISK padded to whole 4 KiB pages, then the archive, then the 16-byte trailer the kernel looks for (platform.rs, `ram_disk`).
The archive: "MFW2", the number of images, per image (id, offset from the archive's start, stored length, real length) as u32 little endian; the images follow, each 8-byte aligned.
An image whose stored length is less than its real length is one Zstandard frame (made by tools/fwzstd, which writes what the kernel's allocation-free decoder reads); the kernel and
the firmware store unpack it. With FWZSTD set, an image is stored packed when that saves at least 5 %.
Image numbers are the firmware store's (user/src/fwd.rs). Empty or missing files are left out; with no image at all OUT is DISK unchanged (no trailer).
"""
import os, struct, subprocess, sys, tempfile

BLOCK = 32768  # the match window of the packer and the scratch the decoder needs: see tools/fwzstd

TRAILER_MAGIC = 0x5452_4157_4657_4D46


def pack(data, tool):
    """The image as a Zstandard frame, or itself when there is no packer or it does not pay."""
    if not tool or len(data) < 4096:
        return data
    with tempfile.TemporaryDirectory() as t:
        src, dst = os.path.join(t, "in"), os.path.join(t, "out")
        open(src, "wb").write(data)
        subprocess.run([tool, str(BLOCK), src, dst], check=True, stdout=subprocess.DEVNULL)  # (it checks the result with the kernel's decoder)
        packed = open(dst, "rb").read()
    return packed if len(packed) * 100 <= len(data) * 95 else data


def build(disk, images, tool=None):
    images = [(i, d) for i, d in images if d]
    if not images:
        return disk
    head = 8 + 16 * len(images)
    off = (head + 7) & ~7
    table, body = b"", b""
    for i, raw in images:
        d = pack(raw, tool)
        table += struct.pack("<IIII", i, off + len(body), len(d), len(raw))
        body += d + b"\0" * (-len(d) % 8)
    archive = b"MFW2" + struct.pack("<I", len(images)) + table
    archive += b"\0" * (off - len(archive)) + body
    assert len(archive) % 8 == 0
    disk += b"\0" * (-len(disk) % 4096)
    return disk + archive + struct.pack("<QQ", TRAILER_MAGIC, len(archive))


def main(argv):
    if len(argv) < 3:
        sys.exit(__doc__)
    disk = open(argv[1], "rb").read()
    images = []
    for a in argv[3:]:
        i, _, path = a.partition("=")
        images.append((int(i), open(path, "rb").read() if path and os.path.exists(path) else b""))
    open(argv[2], "wb").write(build(disk, images, os.environ.get("FWZSTD")))


if __name__ == "__main__":
    main(sys.argv)

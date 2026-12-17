#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Screenshots from the phone, through the USB log (the window service writes them: both volume keys together dump both screen buffers, and the buffer on the screen is dumped by itself
a moment after a kept picture such as the dropdown goes away; only in images built with METALLIUM_SCREEN_DEBUG=1, never shared).

  scripts/phone-shot.py live [seconds [outdir]]   read /dev/ttyACM0 for `seconds` (default 60) and write every screenshot that arrives to outdir (default /tmp/phone-shots)
  scripts/phone-shot.py file log.txt [outdir]     the same from a saved log (scripts/usb-log.sh)

Pictures are a quarter of the screen's size (RGB 5-6-5), named shot-<n>-<front|back>.png."""
import os, subprocess, sys, time

def build(lines, outdir):
    from PIL import Image
    os.makedirs(outdir, exist_ok=True)
    cur = None
    n = 0
    recno = 0
    made = []
    for ln in lines:
        i = ln.find("[shot] ")
        if i < 0:
            continue
        p = ln[i + 7:].split()
        if not p:
            continue
        if p[0] == "recording":
            recno += 1
        elif p[0] == "begin" and len(p) >= 5:
            cur = {"w": int(p[2]), "h": int(p[3]), "tag": p[4], "px": {}}
        elif p[0] == "end" and cur:
            w, h = cur["w"], cur["h"]
            img = Image.new("RGB", (w, h))
            pix = img.load()
            for (row, x0), hexs in cur["px"].items():
                for k in range(len(hexs) // 4):
                    try:
                        v = int(hexs[4 * k:4 * k + 4], 16)
                    except ValueError:
                        continue  # (a character of the log was damaged: that pixel stays black)
                    r, g, b = (v >> 11) & 31, (v >> 5) & 63, v & 31
                    if x0 + k < w and row < h:
                        pix[x0 + k, row] = (r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2)
            n += 1
            tag = cur["tag"]
            path = os.path.join(outdir, f"r{recno}-{tag}.png" if tag.startswith("rec") else f"shot-{n}-{tag}.png")
            img.save(path)
            made.append((path, len(cur["px"])))
            cur = None
        elif cur and len(p) == 3 and p[0].isdigit() and p[1].isdigit() and len(p[2]) % 4 == 0:
            cur["px"][(int(p[0]), int(p[1]))] = p[2]
    return made

def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "live"
    if mode == "file":
        lines = open(sys.argv[2], errors="replace").read().splitlines()
        outdir = sys.argv[3] if len(sys.argv) > 3 else "/tmp/phone-shots"
    else:
        secs = int(sys.argv[2]) if len(sys.argv) > 2 else 60
        outdir = sys.argv[3] if len(sys.argv) > 3 else "/tmp/phone-shots"
        dev = "/dev/ttyACM0"
        subprocess.run(["stty", "-F", dev, "115200", "raw", "-echo"], check=True)
        raw = subprocess.run(["timeout", str(secs), "cat", dev], stdout=subprocess.PIPE).stdout
        os.makedirs(outdir, exist_ok=True)
        open(os.path.join(outdir, "raw.log"), "wb").write(raw)
        lines = raw.decode(errors="replace").splitlines()
    for path, rows in build(lines, outdir):
        print(path, f"({rows} chunks)")

if __name__ == "__main__":
    main()

def gif(outdir):
    """An animated GIF per recording (swipe1.gif, swipe2.gif, ...) from the r<n>-rec<k>_<ms>.png frames in outdir, at the times they were put on the screen, three times the size. Returns the list."""
    import glob, re
    from PIL import Image
    outs = []
    groups = {}
    for f in sorted(glob.glob(os.path.join(outdir, "r*-rec*.png"))):
        groups.setdefault(re.search(r"/r(\d+)-rec", f).group(1), []).append(f)
    for r, fs in groups.items():
        ims, times = [], []
        for f in fs:
            im = Image.open(f).convert("RGB")
            ims.append(im.resize((im.width * 3, im.height * 3), Image.NEAREST))
            times.append(int(re.search(r"_(\d+)\.png$", f).group(1)))
        durs = [max(20, times[i + 1] - times[i]) for i in range(len(times) - 1)] + [400]
        out = os.path.join(outdir, f"swipe{r}.gif")
        ims[0].save(out, save_all=True, append_images=ims[1:], duration=durs, loop=0)
        outs.append(out)
    return outs

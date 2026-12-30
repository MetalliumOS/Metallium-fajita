# OnePlus 6T port plan

**This is the original plan, kept as a record.** The port is past it: the image is flashed to `boot_a`, the desktop runs, data is stored on the UFS flash and the USB port is a serial log by default. See `README.md` for the current state.

Goal: MetalliumOS's console on the 6T's screen, typed into with a USB keyboard, started with `fastboot boot` (nothing flashed).

## Design in one paragraph
ABL (the boot loader) enters at EL1 with the display already running a splash framebuffer. Metallium leaves the first GiB of DRAM (all firmware
carve-outs, the splash, pstore, the loaded initrd and tree) to the firmware, manages RAM from 0xC000_0000 up (so its identity-mapped GiB is one
the general MMU code shares with every address space), and reaches that first GiB only through a kernel-only device-memory window at
0x4000_0000. Output goes to the screen (the kernel log first, then the console through the display driver) and always to the pstore console
zone, which LineageOS shows after a reboot. The display is never reprogrammed: Metallium finds what ABL set up and re-triggers frames on the
command-mode panel. The disk is the boot image's ramdisk. The phone's UFS storage is never touched.

## Milestones (each is one `scripts/boot-ram.sh` run, then `scripts/read-log.sh`)
1. **Kernel starts and logs.** Expect in pstore: the `[fajita]` lines (watchdog, screen, device tree, DRAM banks), the banner, `[mdp]` lines.
   If pstore is empty, the kernel died before `init_machine` (see risks 1-3).
2. **Screen.** The kernel log appears on the phone in white on black. If the log is in pstore but the screen does not change: check the
   `[mdp]` lines (which pipe, which CTL, command mode, autorefresh).
3. **Cores, timer, scheduler.** `[smp]` lines for 8 cores; boot continues past `[timer]`. Hang here = risk 3 (timer) or PSCI.
4. **RAM disk, file systems, console.** `[dev] RAM disk ...`, `[blk] RAM disk ready`, the console drawn by the display driver
   (`[gpu] 1080x2340 panel ...`).
5. **Self-tests** (hold volume-down at start): the suite's results in pstore; compare with QEMU's. Expected failures: the virtio-only fault
   injection tests (`GPU_EVIL`, `GPU_STALL`, `BLK_*`), as on the ROCK 3C.
6. **USB keyboard.** `[usb] DWC3 ... is a host now`, then the xHCI driver's port lines. Needs a powered OTG adapter.

## Risks, most likely first
1. **ABL rejects the minimal tree.** ABL applies an overlay from the `dtbo` partition to the appended tree; `boot/fajita.dts` has no
   `__symbols__`, so the overlay cannot resolve its labels. If `fastboot boot` fails or the phone returns to fastboot, build with
   `PHONE_DTB=1` (the phone's own tree, overlay-compatible). Do not erase `dtbo`: LineageOS needs it.
2. **Load address.** The kernel is position-independent and relocates itself from wherever ABL put it (0x8000_8000 or 0x8008_0000 expected)
   into 0xC008_0000 and up (KASLR), so the load address should not matter. A kernel that dies before printing anything points here or at 1.
3. **Timer and counter under the hypervisor.** The general kernel uses the physical timer (PPI 30, `cntp_*`, `cntpct_el0`); the hypervisor
   may trap EL1's access to it, and Linux on this phone uses the virtual one. The build switches the staged copy to the virtual timer (PPI 27,
   `cntv_*`, `cntvct_el0`) by default (`FAJITA_PHYS_TIMER=1` keeps the physical one). If this works, the general tree could take a platform
   hook for the timer choice instead of the build-time patch.
4. **The panel kick.** CTL_FLUSH + CTL_START on the CTL ABL used is what Linux's DPU driver does for a command-mode frame; whether ABL's
   setup accepts a start without a fresh flush of every block is untested. If the screen stays on the splash while pstore shows `[mdp]` lines,
   try adding the LM and INTF bits to the flush (catalog: LM_0 = bit 6, INTF_1 = bit 30), or enable PP autorefresh.
5. **The splash buffer's pixel format.** Assumed opaque 32-bit (as mainline's `simple-framebuffer` a8r8g8b8), with a 24-bit fallback chosen
   from the stride. Colours could come out with red and blue swapped: the kernel log is white, so it reads either way.
6. **USB.** In order: ABL may have powered the controller down at hand-off (the GDSC and clocks are switched back on, but the QUSB2 PHY would
   then need its init table, not written yet); the phone does not supply VBUS (the PMI8998 OTG boost is not switched on: use a powered OTG
   adapter); DMA must pass the SMMU (stream 0x740): `[usb] SMMU ...` reports whether ABL left a stream-match entry for it.
7. **SMMU reads.** `usb::smmu_report` reads the apps SMMU's global registers; Linux does the same at EL1, but if it faults the report can be
   removed from `init_devices`.

## Next
Since done: the buttons (`user/src/buttons.rs`), the touchscreen, the SoC's random generator, the QUSB2 PHY (for USB device mode) and UFS storage. The OTG boost is still not switched on.

- Phone buttons as input (volume up/down/power through `spmi.rs`), so the console is usable without a keyboard.
- Touchscreen (Synaptics S3706 over RMI4 on a GENI I2C engine; needs its power rails from the PMIC).
- The SoC's random generator (PRNG at 0x0079_3000) for entropy beyond ABL's kaslr-seed.
- QUSB2 PHY initialisation and the OTG boost, so USB works whatever state ABL leaves it in.
- Persistent storage: a partition of the UFS storage, only after the read path is proven and with write protection for every other partition.

## Following the general tree, 2026-12-11 (compiled, not run on the phone)
The overlay was behind the general tree's driver protocol, and the kernel did not compile (`make_sessions` takes the session size now). Brought up to date the way the ROCK 3C was:
`platform.rs` allocates real buffers (`BLK_BUF_PAGES` + the ring page per block client, multi-page VFS sessions); `blk.rs` serves the request rings (`dring`: read, write, flush, attach/version, kick) besides the old one-request calls, over the RAM disk (still not persistent); `gpu.rs` answers `GPU_HELLO`. The touch screen is read by the general `kbd.rs`, which already answers `INPUT_HELLO`. Not done: `GPU_FLIP` and the second scanout buffer (the general stage 7c; the driver keeps the synchronous present), and no run on the phone, so `boot.img` builds but is untested.

### First run on the phone, 2026-12-11
`fastboot boot` was refused ("Failed to load/authenticate boot image: Load Error", the phone stays in fastboot) with the minimal `boot/fajita.dts` appended, whatever the image size, ramdisk offset, header version or patch level (LineageOS 22.2-20261027 boots from RAM with its own image). Appending the phone's own tree (`boot/live/fdt.dtb`, risk 1 above) is accepted, so the build now does that by default (`PHONE_DTB=0` for the minimal tree).
With it the phone shows (by eye) the ring block driver and the display driver starting, "client online" and the touch driver ("synaptics rmi4 ready"), then idles at the console. Not read back: the log (a power + volume-up reset clears pstore; volume-down at start did not end the run by itself), so the self-test results on the phone are still unknown.

### Self-test on the phone, 2026-12-11 (log read from crash dump mode)
Build: `FAJITA_SELFTEST=1 FAJITA_WATCHDOG=20 FAJITA_CRASH_DUMP=240 scripts/build-metallium.sh`, then `scripts/boot-ram.sh` and `scripts/read-dump-log.sh` (the run stops itself in crash dump mode after 240 s and the script reads the log out of RAM and restarts the phone; `FAJITA_SELFTEST=1` alone ends only when the suite does, and a hung run needs a power + volume-up reset that wipes the log). 40 PASS, 2 FAIL in the first 240 s: both are the virtio-only block fault-injection tests that fail on the ROCK 3C too ("blk driver crash surfaces as error", "blk rings: the driver crashes with four reads and four writes in flight"). Everything else that ran passes: multi-page VFS sessions and file tests, the block rings (batches, 64 KiB reads, malformed requests, flush, garbage index, kick as a call, per-request watchdog), the block protocol version check, fences, zram. The suite is slower here than the 240 s allowed: it had reached the block protocol tests when time ran out, so the later tests (display, input, network) are not read yet. Touch panel: `[touch] Synaptics RMI4 ready`.

### Whole suite on the phone, 2026-12-11
The first runs stopped after the block protocol test (40 PASS), in the same place whether the limit was 240 s or 900 s: the driver loop skipped a client whose completion ring reported `space() == None` (its consumer index corrupt: the protocol test rewrites the ring page) and then never reached `recv`, so the next call waited for ever. A corrupt completion ring now drops the client, as the general driver does. With that the suite runs to its end and the phone restarts itself (`[fajita] stopped (code 101)`): **117 PASS, 14 FAIL, 2 SKIPPED**. The FAILs are the tests that need what the phone's drivers do not have: fault injection in the block and display drivers (crash, stall, IOMMU escape: 7), fences and the async present in the display driver (2), and the three swap tests (0 pages swapped in; not looked at). Compaction and swap stress are skipped by the suite itself (RAM too large, no heap).

### Stage 7c on the phone, 2026-12-11
`gpu.rs`: `GPU_FLIP`, `GPU_FENCE` and the async present (`PRESENT_ASYNC` with a fence), as the general driver, over the phone's way of presenting: the second buffer of tty 0 (`OBJ_GPU_FB_BACK`, made by `platform.rs` where the ttys' buffers are, mapped in slot 10 after the scanned-out buffer) is copied into the scanned-out buffer the same way a present copies buffer 0, so a flip copies only its rectangles (the screen holds the last frame and the buffer drawn in that frame plus this frame's damage); `GPU_ACTIVE` names which of the two tty 0 shows (1 or 13), a plain present of buffer 0 takes the screen back to it, and a driver restart gives a new generation. The normal self-test no longer fails the two display fence tests (they were in the 14 FAILs: now 12 expected-class ones). The flip test lives in the tty test, which the phone runs in a `FAJITA_TTY_TEST=1` build (it makes `only()` 15 and allocates the ttys' and the second buffer): `FAJITA_TTY_TEST=1 FAJITA_SELFTEST=1 FAJITA_WATCHDOG=20 FAJITA_CRASH_DUMP=240 scripts/build-metallium.sh`, then `boot-ram.sh` and `read-dump-log.sh`. Result on the phone: all the tty and flip tests PASS (flip: generation refused with the driver's, back buffer shown as 13, buffer 0 back as 1, wrong buffer and rectangle refused, a plain present takes the screen back), except the one that needs keys typed by a harness. The general tty test put its second buffer at a fixed 0xBC40_0000, inside a phone's 10 MB first buffer; it now puts it one framebuffer further in whole 4 MiB (unchanged for QEMU). Not run: the Eclipse desktop on the phone (a `DESKTOP=` build), so a real compositor flipping is untested.

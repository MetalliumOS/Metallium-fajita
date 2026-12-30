# MetalliumOS drivers: OnePlus 6T (fajita)

> Part of [MetalliumOS](https://github.com/MetalliumOS). A board port: it is not in the top-level [MetalliumOS](https://github.com/MetalliumOS/MetalliumOS) clone, because the QEMU build does not need it.

The port of [MetalliumOS](https://github.com/MetalliumOS/Metallium-kernel) to the OnePlus 6T (Qualcomm SDM845, codename *fajita*): the kernel's
platform layer for the phone, its drivers (as user tasks), the device tree the boot loader needs, and scripts that build a
boot image, flash it and read its log over the USB cable.

**Status: it is the phone's system** (the image is flashed; no other OS is needed). Working today:
the display (two scanned-out buffers, tear-free flips), touch (ten fingers), the volume and power keys, the USB-C port as a live log and command
serial port, persistent encrypted data in the data partition (guarded UFS writes), Wi-Fi (scan, join, a saved network rejoined after login) with DHCP, DNS and HTTPS, the camera viewfinder, battery status, the Metallium-window-service
desktop (its lock screen is the login screen), and the Adreno 630 GPU: 2D fills and copies, the 3D pipeline (blends, textures, triangles, meshes), blur and glass panes, and kept pictures
that the compositor draws parts of (the home screen's pages slide as GPU pictures). The modem is started from its signed firmware and reports READY;
the data stack on top of it (mobile data) is not done. Audio is experimental: the loudspeaker plays, and the handset microphone records (WCD9340 over SLIMbus into the ADSP's capture path; the audio service's on-demand record service, the SDK's `audio::Recorder`, the kernel-enforced microphone permission and the Recorder app; details in `docs/mic-oneplus6t-wiring.md`). Not audited, and it is one developer's phone: expect rough edges.
`PORT-PLAN.md` has the plan, the risks and the order things were tested in.

Like the ROCK 3C port, the drivers were written using Linux sources as reference for register offsets and sequences, so **this whole repository is
licensed GPL-2.0-only** (`LICENSE`). Every source file carries an SPDX header, and where each fact comes from is in `PROVENANCE-FAJITA.md`.
MetalliumOS itself (Apache-2.0 OR MIT) contains none of this code, and nothing from here goes back into it.

## What is here

| Path | What |
|---|---|
| `metallium/overlay/kernel/src/platform.rs` | the phone's platform: memory layout, cores, GICv3, PSCI, every hook the general kernel calls, the kernel objects for the drivers |
| `metallium/overlay/kernel/src/platform/fdt.rs` | reads the device tree ABL passes (DRAM banks, reserved ranges, initrd, kaslr-seed), byte by byte, MMU on or off |
| `…/platform/mdp.rs` | finds the display pipe ABL left scanning the splash framebuffer and "kicks" the command-mode panel to show a new frame |
| `…/platform/fbcon.rs` | the kernel log drawn on the screen until the display driver takes over |
| `…/platform/ramlog.rs` | the kernel log written into the pstore console zone, readable after a reboot through the crash dump (`scripts/read-dump-log.sh`; the 6T has no serial port) |
| `…/platform/spmi.rs` | read-only access to the PM8998 PMIC over SPMI: the volume keys at boot (the self-test chord) |
| `metallium/overlay/user/src/buttons.rs` | the input task's hardware keys: volume up, volume down and power, polled through the PMIC arbiter's read-only observer channels (kernel objects 62 and 63, slots 16 and 17), debounced, reported as the key numbers 115, 114 and 116 |
| `metallium/overlay/user/src/touch.rs` | the touchscreen (Synaptics S3706, RMI4): up to ten fingers as multitouch contacts, the first finger down also as the pointer the console uses |
| `…/platform/usb.rs` | powers the USB-C controller (DWC3); with `FAJITA_USB_HOST=1` it also switches it to host mode for the general xHCI driver and reports the SMMU state |
| `…/platform/usbdev.rs` | the USB-C port as a **device**, the default: a serial port (CDC-ACM) to the build computer that streams the kernel log live and takes commands (see "The USB cable" below) |
| `…/platform/wdog.rs` | switches off the APSS watchdog |
| `…/platform/geni.rs` | the debug UART (QUP SE9), **off** by default (the pads are inside the phone) |
| `metallium/overlay/user/src/gpu.rs` | display driver (role 12): 1080x2340, back buffers in RAM, copy to the splash buffer + panel kick |
| `metallium/overlay/user/src/blk.rs` | block driver (role 4): the system partition on a RAM disk from the boot image's ramdisk; with `FAJITA_UFS=1` the data partition is on the phone's flash |
| `metallium/overlay/user/src/ufsd.rs` | the UFS flash driver `blk.rs` uses; it writes only the data region (all of `userdata`) and, with `FAJITA_UFS_MARK=1`, the boot slot flags |
| `…/user/src/powerd.rs`, `fwd.rs` | the power service (role 24: clocks, pins, supplies) and the firmware store (role 26) |
| `…/user/src/modemd.rs`, `wlannet.rs` | the modem and Wi-Fi task (role 25) and the network driver `netd` uses (role 18) |
| `…/user/src/audiod.rs` (and `audiod/`), `camerad.rs` | the audio service (role 20: loudspeaker, microphone) and the camera service (role 28) |
| `…/user/src/gauge.rs`, `power.rs`, `haptics.rs` | battery gauge, battery status, vibration motor (in the input task) |
| `boot/fajita.dts` | the minimal device tree appended to the kernel (board ids for ABL, memory and chosen for ABL to fill in) |
| `scripts/build-metallium.sh` | stage the general tree, lay the overlay over it, build, pack `boot.img` |
| `scripts/pull-device-info.sh` | read-only: copy the phone's device tree and key facts into `boot/live/` (git-ignored) |
| `scripts/boot-ram.sh` | flash the image to `boot_a` and reboot (this phone's boot loader refuses a RAM-only `fastboot boot` of it) |
| `scripts/gui-image.sh`, `scripts/phone-flash.sh` | build the image with the desktop; flash it |
| `scripts/phone-push.sh` | replace programs, the window service or drivers on the running phone |

Input is the general tree's input driver with the touchscreen and the keys hooked in by the build script. In a `FAJITA_USB_HOST=1` build it also
drives the DWC3 as an xHCI host, so a USB keyboard on a **powered** OTG adapter should work if the USB bring-up succeeds (see PORT-PLAN.md).

## Building

```sh
git clone https://github.com/MetalliumOS/Metallium-kernel.git
git clone https://github.com/MetalliumOS/Metallium-networking.git   # next to Metallium-kernel, like the four below
git clone https://github.com/MetalliumOS/Metallium-entropy.git
git clone https://github.com/MetalliumOS/Metallium-audio.git
git clone https://github.com/MetalliumOS/Metallium-qcom.git
git clone https://github.com/MetalliumOS/Metallium-graphics.git
(cd Metallium-kernel && make programs)                                                # the programs packed into the RAM disk
METALLIUM_OS=$PWD/Metallium-kernel Metallium-fajita/scripts/build-metallium.sh        # -> Metallium-fajita/metallium/out/boot.img
```

Needs: the Rust toolchain the general tree uses (`aarch64-unknown-none-softfloat`), `aarch64-linux-gnu-objcopy`, `dtc`, `mkbootimg`, `gzip`, `python3`, `xxd`.
The system partition has no fixed size (it is as big as its contents); the limit is the 64 MiB boot partition, which the build checks.
Options: `PHONE_DTB=1` appends the phone's own device tree (from `scripts/pull-device-info.sh`) instead of `boot/fajita.dts`;
`FAJITA_PHYS_TIMER=1` keeps the general tree's physical timer (see PORT-PLAN.md); `DESKTOP=<checkout>` (e.g. `../Metallium-window-service`) links a desktop into the screen task and puts its programs on the RAM disk; `FAJITA_WFE_IDLE=1` idles with `wfe` and an event stream instead of `wfi` (the old workaround, see below); `METALLIUM_NET` / `METALLIUM_ENTROPY` point at the
sibling repositories when they are not next to the general tree (`METALLIUM_AUDIO`, `METALLIUM_QCOM` and `METALLIUM_GRAPHICS` likewise); `DISK` names another disk image.

## Running

```sh
scripts/gui-image.sh         # the image with the desktop and all drivers (pulls the latest repos; --no-pull does not; needs the vendor firmware, see the script)
scripts/to-bootloader.sh     # to fastboot, without buttons
scripts/phone-flash.sh       # flash and boot
```

The modem firmware is inside the image (`FAJITA_MODEM_BUNDLE`), so no computer is needed after a reboot; such a `boot.img` holds proprietary firmware and must not be shared. An image built without the bundle waits for `python3 -I scripts/usb-load.py <firmware dir>/modem` after every boot. `scripts/usb-cmd.sh reboot` restarts the phone. Hold **volume-down** while it starts to run the self-test suite instead of the console.

**USB control.** A computer on the cable gets nothing and can do nothing until the switch in Settings > Developer options > USB control is on: no log (screen dumps travel in it), no pushes, injected touches or restart commands. It is off by default and then remembered. The kernel enforces it (`platform/usbdev.rs`). It does not cover fastboot, which the unlocked boot loader offers to whoever holds the buttons.

**Internal storage over USB (MTP).** Settings > Developer options > **Internal storage access** shows the logged-in user's shared media folder (`/data/home/<name>/media`: Pictures, Videos, ...) to a computer on the cable as "Internal storage", in its file manager: copy both ways, delete, rename, move, new folders. It is off until turned on, remembered for each account over restarts, shows nothing while nobody is logged in and is hidden while the phone is locked. It does not need USB control, and programs and their data are not in it. The port is now two functions, the serial log and MTP (`usbdev.rs` moves the bytes; the protocol is the general tree's `libs/metallium-mtp` and `user/src/mtpd.rs`). Limits: a file is at most 16 MiB (the file system's), a path under the folder 90 bytes, a folder's listing about 3800 bytes of names, and the home at most 768 files and folders.

## Debug builds
`FAJITA_SCREENLOG=1` keeps the kernel log on the screen for the whole run (a restart cannot carry the log out: the phone resets cold and the pstore header decays, so LineageOS
discards it). `FAJITA_PMIC_SURVEY=1` dumps the power chips' registers (charger, fuel gauge, haptics, PON: first in full, then what changes every 2 s) and prints the battery gauge every 5 s; `FAJITA_ADSP_START=1` (with `FAJITA_ADSP_FW=<directory with adsp.mdt and adsp.b00..b13 from the phone's /vendor/firmware_mnt/image>` and `FAJITA_TFA_CNT=<the amplifier's tfa98xx.cnt from /vendor/etc/firmware>`) turns the loudspeaker on: the kernel clocks I2C engine 4 and sets the amplifier and MI2S pins, and the audio service (role 20, `metallium/overlay/user/src/audiod.rs`) starts the audio DSP through `COPROC_START` at the first sound, speaks to it (shared memory, GLINK, APR), loads the amplifier's protection DSP and plays the shell's audio ring (neither file is committed; the build puts them in the firmware archive after the RAM disk). `FAJITA_AUDIO_TEST=1` (debug) has the service queue one second of 1 kHz at 50 % at start. The service implements `Output` of `Metallium-audio`, so the build needs `Metallium-audio` next to this repository or `METALLIUM_AUDIO=<checkout>`, and `Metallium-qcom` (shared memory, SMP2P, GLINK, APR, SLIMbus) likewise or `METALLIUM_QCOM=<checkout>`; `FAJITA_BACKLIGHT_TEST=1` has the display driver dim the panel to 10 % for a second at start and back; `FAJITA_TOUCH_LOG=1` prints a line for every finger that goes down or up (slot, position, pressure); the keys always log their presses (`[buttons] power pressed`). `FAJITA_TOUCH_STATUS=1` prints a status line of the touch driver every 5 s (reads, finger samples, how often it is polled, how long a sleep really takes);
`FAJITA_GPU3D=1` brings the Adreno 630 up (the display driver's `user/src/gpu/adreno.rs`: GPU power through the power service, the GMU's firmware and boot, the HFI exchange, the CP's microcode and ring, a command that writes memory; the kernel's `platform/gpu_sec.rs` sets up the GPU's SMMU and loads the zap shader (`ZAP_FW=<the phone's own a630_zap.elf>`); each step is logged before the next block is touched, so the last line says where a hang stopped); `FAJITA_GPU_TIMING=1` prints one line every 5 s from the display driver (presents, slowest copy and kick). `FAJITA_MODEM=1` starts the modem task (with the `FAJITA_MODEM_*` and `FAJITA_WLAN` options of `scripts/gui-image.sh` it loads the modem and brings up Wi-Fi); `FAJITA_MODEM_POWER_TEST=1` turns the modem's clocks and rails on and off again and logs the branches; `FAJITA_HAPTIC_TEST=1` plays three buzzes at boot and logs what the haptics peripheral reports; `FAJITA_WATCHDOG=<seconds>` restarts the phone after that time.

## Reading the log without a screen photo
`FAJITA_WATCHDOG=20 FAJITA_CRASH_DUMP=<seconds>` runs the image for that long, then stops the phone in Qualcomm crash dump mode on purpose; `scripts/read-dump-log.sh` then reads the whole kernel log
(the pstore console zone, via Sahara memory debug over USB) and restarts the phone. Use the phone normally during the wait. A real crash ends in the same mode, so its log is readable too.
`FAJITA_SHOW_POINTER=1` draws the mouse arrow (hidden by default: a phone has no mouse). A full-screen app window needs 4936 pages of buffers on this screen (see `SHM_MAX_PAGES` in the
general kernel and `MAX_POOL_PAGES` in the old desktop's protocol), which is why those limits are 16384 pages and the console's quota (`CONSOLE_HEAP_PAGES`) is 40000.

## Entropy
The kernel seeds its generator from the SoC's own random generator (`qrng@793000`, `prng.rs`): the driver votes `gcc_prng_ahb_clk` on in the GCC (reading the page with the clock off
crashes the phone into crash dump mode), then only reads `STATUS` / `DATA_OUT` (the secure side configured the block, `qcom,no-qrng-config`). Four 64-bit words are mixed with ABL's `kaslr-seed`
(when it gives one) and the counter. Only if the generator does not answer, the 32 random bytes the build script drew on the build computer (`FAJITA_BUILD_SEED`) are used instead (every boot of that
image shares them). `FAJITA_NO_PRNG=1` leaves the generator alone; `FAJITA_PRNG_TEST=1` logs each step, prints four words and stops in crash dump mode.

## Late interrupts (found on the first run of the old greeter, fixed 2026-12-07)
Every sleep took about 5.85 s instead of its time. Cause: the kernel waited for the generic timer's interrupt on the usual ARM numbers (27 virtual, 30 physical), but this SoC wires
the timers to interrupt ids **19 (virtual) and 18 (physical)** (the device tree says `GIC_PPI 3` / `GIC_PPI 2`; Linux's `/proc/interrupts` shows `arch_timer` on hwirq 19). Nothing drives 27/30,
so no timer interrupt ever arrived and an idle core woke only for something else about every 5.85 s. `FAJITA_TIMER_TEST=1` (with `FAJITA_SCREENLOG=1`) is the test that found it: it arms
10 ms, watches the timer's own status, the redistributor and the CPU interface, and times a `wfi`; with ids 19/18 the interrupt is pending after 10 ms and `wfi` sleeps 10 ms. It ends by reading a
register the hypervisor refuses, which puts the phone into Qualcomm crash dump mode, where the log can be read from the host without photographing the screen (Sahara memory debug: read the
pstore zone at 0xAC440000). `FAJITA_WFE_IDLE=1` brings back the old `wfe` workaround.

The display's scanout buffer is mapped as normal cached memory and each copied row is cleaned to memory (`gpu.rs`); as device memory a full-screen copy was far too slow.

The window service's two screen buffers (`OBJ_GPU_FB`, `OBJ_GPU_FB_BACK`) are different: they are **write-combining** (normal non-cacheable memory, the kernel's `AUX_WRITE_COMBINE` flag on a DMA object, `Perm::WriteCombine`), so the CPU's stores stream out and nothing of them is in the caches: the display driver does no cache cleaning around the GPU's draws into them (it was most of the cost of a draw: about 1.3 ms of 1.5 per call), and the window service waits for its own writes to finish (`dsb sy`) before it asks the GPU to read them.


**The GPU compositor is the default.** `scripts/build-metallium.sh` turns `FAJITA_GPU3D` on by itself whenever the three firmware files can be found: the GMU firmware and the CP microcode (`GMU_FW=`, `SQE_FW=`, or the system's `/usr/lib/firmware/qcom/a630_gmu.bin[.zst]` and `a630_sqe.fw[.zst]`) and the phone's own zap shader (`ZAP_FW=`, or `local-firmware/a630_zap.elf`, a folder git ignores). They are proprietary and are never committed. Without them the build says so and uses the CPU compositor; `FAJITA_GPU3D=0` turns the GPU off, `FAJITA_GPU3D=1` insists on it.

`FAJITA_GPU3D` (with `ZAP_FW=<the phone's own a630_zap.elf>`): the display driver task brings the Adreno 630 up when it starts (before it serves anyone); the kernel only sets up the GPU's SMMU, its memory and the zap shader.

With `FAJITA_GPU3D=1` the display driver also fills rectangles of its buffers with the GPU's 2D engine (`GPU_FILL`, op 41); `FAJITA_GPU2D=<n>` (debug) sends only part of the fill's command list.

The driver builds its GPU command lists with `metallium-a6xx` from the Metallium-graphics repository (checked out next to this one, or `METALLIUM_GRAPHICS=<path>`); the GPU's power, firmware and memory protection stay here.

## The GPU's 3D pipeline

Done (it was parked once): solid and blended fills, textured copies and blends, triangles and meshes run on the 3D pipeline (`GPU_BLEND_FILL`, `GPU_BLIT`, `GPU_TRIANGLE`, and the picture ops built on them); glass panes (`GPU_GLASS`) and kept pictures (`GPU_LAYER`: a finished picture stays on the GPU, and parts of it are drawn, blended, in one call) sit on top. The notes below are the original scoping, kept for the reasoning. Alpha blending, textured quads and triangles would need the 3D pipeline, which is not needed for the accelerated desktop (the CPU compositor blends correctly, only slower). Scoping done so far: Turnip's blitter (`tu_clear_blit.cc`, `r3d_*`) draws a rectangle as a 2-vertex RECTLIST with two tiny shaders (clear VS: 8 instructions, FS: 4 moves; both fit one 128-byte block; `Metallium-graphics/tools/ir3asm/ir3gen.c` compiles them). The remaining work is the state: `tu6_init_hw`, the shader/varying/stage registers, render-target, blend and scissor state, CCU/cache flushes (a few hundred lines from `tu_shader.cc`, `tu_pipeline.cc`, `tu_cmd_buffer.cc`), best done by compiling the real Mesa functions against a small shim rather than copying by hand. Expect many phone runs: a wrong register can hang the GPU and reset the phone without a log.

## Tear-free display: two scanned-out buffers

The panel is a command-mode panel on autorefresh, so the display processor reads the framebuffer on its own schedule. Drawing into the buffer it reads tears. The kernel therefore reserves a second scanned-out buffer 10 MiB after the first inside the splash region (`OBJ_FRONT2`, slot 27 of the display driver) and gives the driver the pipe's register block (`OBJ_MDP_PIPE`, slot 26). The driver draws into the hidden buffer (the rectangle plus what the previous frame changed), points `SSPP_SRC0_ADDR` at it and flushes the CTL; the display processor takes the new address between frames. `FAJITA_NOFLIP=1` builds the old single-buffer behaviour. Only when exactly one pipe reads the screen (the 6T has VIG0). Register offsets: Linux `dpu_hw_sspp.c`, `dpu_hw_ctl.c`.

## GPU copy into the hidden buffer

With the flip, the driver draws each frame into the hidden scanned-out buffer. The GPU's 2D engine does the copy from the display buffers (`Gpu3d::copy_to_front`; about 2.2 ms for a full screen against 8.8 ms for the CPU). The GPU's SMMU maps the splash region as a third region and has one second-level table per GiB (the splash region and the ring lie in different GiB). If the GPU fails once, the driver stops using it and the CPU copy takes over. `FAJITA_NOGPUCOPY=1` forces the CPU copy. The command ring places each list with `metallium_a6xx::place`: a list that does not fit before the end pads with NOPs (cleaned to memory, the GPU is not coherent) and starts at 0; a list ending exactly at the end wraps the write pointer to 0. A boot-time test wraps the ring 300 times.

## The USB cable: live log and commands (no timers)

The USB-C port is a USB device by default (`platform/usbdev.rs`). Plugged into the build computer, the running phone appears as `1209:0001 "Metallium-OS serial log"`, a serial port
(`/dev/ttyACM0`) that carries the whole kernel log: everything since boot is replayed when a program opens the port, then new lines arrive live. It works before the desktop is up, so a boot
that hangs can be read where it stopped, and it needs no watchdog, crash dump mode or timer.

- `scripts/usb-log.sh [seconds [file]]` reads the log into a file. `scripts/usb-cmd.sh reboot` restarts the phone; `scripts/usb-cmd.sh bootloader` marks both boot slots
  unbootable and restarts it, so that the boot loader enters fastboot (images built with `FAJITA_UFS_MARK`; older ones stop in crash dump mode). `scripts/to-bootloader.sh` gets to fastboot from either (no buttons).
- `scripts/phone-run.sh [seconds [file]]` is one whole cycle: to fastboot, flash the built image to `boot_a` and reboot, read the log.
- The port is a host or a device, not both: `FAJITA_USB_HOST=1` builds the old host mode (a keyboard on a powered OTG adapter). Debug: `FAJITA_USB_RUN=<seconds>` polls the device that long during boot and prints its state.
- At boot the kernel waits for the host to enumerate the device (until 0.3 s after it configured it; 1 s with no cable, 5 s at most), because user programs start later and a device that does not answer is given up on. The host's later requests (the port being opened) are answered from the interrupt, and the log is replayed on every open, so nothing is lost. A transfer that keeps failing logs its first few errors and then one in 512.
- The ABL leaves the USB PHY off and the SMMU without an entry for the controller's stream (0x740), so `usbdev.rs` starts the PHY itself (Linux's `phy-qcom-qusb2.c` sequence) and lets the stream
  through the way Linux's Qualcomm SMMU driver does when the firmware turns a bypass entry into a fault: the stream goes to the last context bank, with its translation off.
- ModemManager may open the new serial port first and take part of the log: a udev rule `ENV{ID_MM_DEVICE_IGNORE}="1"` for 1209:0001 stops that.
- The device uses the open test pair 1209:0001 (pid.codes); a released system needs its own VID:PID.
- **Updating programs without a new boot** (`FAJITA_USB_PUSH=1`, debug: never share such a build): `scripts/phone-push.sh [--no-build]` (no ID: whatever changed since the last push; `all`; or named programs such as `start systemui`) builds the desktop's programs (`DESKTOP`, default
  `../Metallium-window-service`), makes each named program's package signed with the general tree's dev key (the image must come from the same checkout) and sends it (`scripts/usb-push.py`,
  the `load` command). The conductor (slot 31: the staging buffer, read-only) writes it into the logged-in session's `/data/programs` with a `.dev` note, and the program manager stops the
  program and starts it from the new package; a push takes a few seconds. The pushed copy lasts until the next boot or login: the manager then drops it and the image's own package is back. A push brings a program's new code, not what its manifest newly declares (`sends`, `handles`, permissions): the manager keeps the manifest it read at login, so those need an image. There is no way yet to fetch a file from the phone over the cable; a log line is cut at 200 characters.
  Named `window-service` or a driver (`gpu touch wlannet netd audio power modem camera`), it replaces that task instead (on a kernel that takes it, until the next boot); the kernel and storage still need a new image. `modem` sends the modem's firmware again; a restarted `modemd` stops the old modem first and leaves the IPA as it is (see *Restarting a driver* in `HARDWARE-NOTES.md`).

## Debug options for the boot address

`FAJITA_NOKASLR=1` leaves the kernel at its link address. `FAJITA_KASLR_AT=0x<address>` forces the randomised address. They were used to find the intermittent boot failure: the kernel maps its image with one 4 KiB table per 2 MiB block, and an image of about 10.6 MB that started late in a block needed more tables than there were, so `mmu::init` panicked before anything could be printed and the phone restarted into LineageOS. The kernel now has 8 tables and KASLR skips addresses where the image would not fit.

## Placement rule

Drivers and stacks are never kernel code. A driver is a confined user task (`metallium/overlay/user/src`); a stack lives in its own repository and knows no driver. The kernel overlay may hold only machine description and mechanism, plus the interim items listed in `PLACEMENT-AUDIT.md`. `scripts/check-placement.sh` enforces this: the build runs it, and `.githooks/pre-commit` runs it on every commit (`git config core.hooksPath .githooks` once per clone).

# MetalliumOS drivers: OnePlus 6T (fajita)

> Part of [MetalliumOS](https://github.com/MetalliumOS). A board port: it is not in the top-level [MetalliumOS](https://github.com/MetalliumOS/MetalliumOS) clone, because the QEMU build does not need it.

The port of [MetalliumOS](https://github.com/MetalliumOS/Metallium-kernel) to the OnePlus 6T (Qualcomm SDM845, codename *fajita*): the kernel's
platform layer for the phone, its drivers (as user tasks), the device tree the boot loader needs, and scripts that build a
boot image, flash it and read its log over the USB cable.

**Status: it is the phone's system** (the image is flashed; no other OS is needed). Working today:
- display (tear-free, two scanned-out buffers), touch (ten fingers), volume and power keys, vibration motor, battery status;
- the Metallium-window-service desktop (its lock screen is the login screen), drawn by the Adreno 630 GPU: 2D fills and copies, the 3D pipeline (blends, textures, triangles, meshes), blur, and kept pictures that the compositor draws parts of or turns (page slides, the app launch turnstile);
- persistent encrypted data on the phone's flash (guarded UFS writes);
- Wi-Fi (scan, join, a saved network rejoined after login) with DHCP, DNS and HTTPS;
- camera (viewfinder and stills);
- the USB-C port as a log and command serial port, plus file transfer (MTP), each behind a switch in Settings;
- audio (experimental): the loudspeaker plays, and the handset microphone records (`docs/mic-oneplus6t-wiring.md`).

The modem is started from its signed firmware and reports READY; mobile data on top of it is not done. Nothing here is audited, and it is tried on one developer's phone: expect rough edges.
`HARDWARE-NOTES.md` has the measured hardware facts.

The drivers were written using Linux sources as reference for register offsets and sequences, so **this whole repository is
licensed GPL-2.0-only** (`LICENSE`). Every source file carries an SPDX header, and where each fact comes from is in `PROVENANCE-FAJITA.md`.
MetalliumOS itself (Apache-2.0 OR MIT) contains none of this code, and nothing from here goes back into it.

## What is here

| Path | What |
|---|---|
| `metallium/overlay/kernel/src/platform.rs` | the phone's platform: memory layout, cores, GICv3, PSCI, every hook the general kernel calls, the kernel objects for the drivers |
| `…/platform/fdt.rs` | reads the device tree ABL passes (DRAM banks, reserved ranges, initrd, kaslr-seed) |
| `…/platform/mdp.rs` | finds the display pipe ABL left scanning the splash framebuffer and kicks the command-mode panel to show a new frame |
| `…/platform/fbcon.rs` | the kernel log drawn on the screen until the display driver takes over |
| `…/platform/ramlog.rs` | the kernel log written into the pstore console zone, readable after a restart through the crash dump (`scripts/read-dump-log.sh`; the phone has no serial port) |
| `…/platform/spmi.rs` | the PMIC arbiter: the volume keys at boot (the self-test chord) and the haptics write channel |
| `…/user/src/usbd.rs` | the USB device driver: the serial log and commands, and file transfer (MTP) |
| `…/platform/usbdev.rs`, `usb.rs` | what the kernel keeps of the USB-C port (SMMU entry, the driver's pages; power and PHY are `powerd.rs`'s), or host mode with `FAJITA_USB_HOST=1` |
| `…/platform/gpu_sec.rs`, `scm.rs`, `audio.rs` | what only EL1 can do: the GPU's SMMU set-up and zap shader, secure-monitor calls, the audio DSP's and IPA's start |
| `…/platform/prng.rs`, `wdog.rs`, `geni.rs`, `timertest.rs` | random generator, watchdog off, debug UART (off), timer test (debug) |
| `metallium/overlay/user/src/gpu.rs`, `gpu/` | display and GPU driver (role 12): GPU compositor, CPU fallback, backlight |
| `…/user/src/blk.rs`, `ufsd.rs` | block driver (role 4): the system partition on a RAM disk, the data partition on the phone's flash; `ufsd` writes only the data region (all of `userdata`) and, with `FAJITA_UFS_MARK=1`, the boot slot flags |
| `…/user/src/touch.rs`, `buttons.rs`, `haptics.rs`, `gauge.rs`, `power.rs`, `i2c.rs` | the input task's hardware: touchscreen (Synaptics S3706), keys (115, 114, 116), vibration motor, battery |
| `…/user/src/powerd.rs`, `fwd.rs` | the power service (role 24: clocks, pins, supplies) and the firmware store (role 26) |
| `…/user/src/modemd.rs`, `wlannet.rs` | the modem and Wi-Fi task (role 25) and the network driver `netd` uses (role 18) |
| `…/user/src/audiod.rs` (and `audiod/`), `camerad.rs` | the audio service (role 20: loudspeaker, microphone) and the camera service (role 28) |
| `boot/fajita.dts` | the minimal device tree (board ids for ABL, memory and chosen for ABL to fill in) |
| `scripts/` | build, flash, push and log scripts (see below) |
| `tools/fwzstd`, `tests/fdt-host` | the packer for the firmware archive; host tests of the device tree reader |

Input is the general tree's input driver with the touchscreen and the keys hooked in by the build script. In a `FAJITA_USB_HOST=1` build it also
drives the DWC3 as an xHCI host, so a USB keyboard on a **powered** OTG adapter should work if the USB bring-up succeeds (not verified on the phone).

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
The boot loader rejects the minimal `boot/fajita.dts` tree, so the phone's own tree is used once it has been pulled into `boot/live/` (`scripts/pull-device-info.sh`; needs the phone under Android with root adb). `PHONE_DTB=0` forces the minimal one.
Other options: `FAJITA_PHYS_TIMER=1` keeps the general tree's physical timer; `DESKTOP=<checkout>` (e.g. `../Metallium-window-service`) links a desktop into the screen task and puts its programs on the RAM disk; `FAJITA_WFE_IDLE=1` idles with `wfe` and an event stream instead of `wfi` (the old workaround, see below); `METALLIUM_NET` / `METALLIUM_ENTROPY` point at the
sibling repositories when they are not next to the general tree (`METALLIUM_AUDIO`, `METALLIUM_QCOM` and `METALLIUM_GRAPHICS` likewise); `DISK` names another disk image.

The build script above makes a kernel with the console only; the full image with the desktop and all drivers is `scripts/gui-image.sh`, which builds from the sibling `Metallium-*` checkouts and needs the phone's vendor firmware (paths in the script; never committed).

## Running

```sh
scripts/gui-image.sh         # pull the sibling repositories and build the image (--no-pull builds the working trees)
scripts/phone-flash.sh       # go to fastboot, flash boot_a, restart, read 40 s of log
```

The image from `gui-image.sh` is a debugging build (USB push, touch injection, screen dumps): do not share it. The modem firmware is inside it (`FAJITA_MODEM_BUNDLE`), so no computer is needed after a restart, and such a `boot.img` holds proprietary firmware. An image built without the bundle waits for `python3 -I scripts/usb-load.py <firmware dir>/modem` after every boot.

Hold **volume-down** while the phone starts to run the self-test suite instead of the console.

To get to fastboot: `scripts/to-bootloader.sh` (needs USB control on), Settings > Developer options > **Restart to fastboot** (two taps), or Vol Up + Power. The first two mark both boot slots unbootable, so the phone stays in fastboot until a computer runs `fastboot set_active a` (`scripts/boot-ram.sh` does it). `scripts/usb-cmd.sh reboot` restarts the phone.

**USB control.** A computer on the cable gets nothing and can do nothing until the switch in Settings > Developer options > USB control is on: no log (screen dumps travel in it), no pushes, injected touches or restart commands. It is off by default and then remembered. The kernel enforces it (`platform/usbdev.rs`). It does not cover fastboot, which the unlocked boot loader offers to whoever holds the buttons.

**Internal storage over USB (MTP).** Settings > Developer options > **Internal storage access** shows the logged-in user's shared media folder (`/data/home/<name>/media`: Pictures, Videos, ...) to a computer on the cable as "Internal storage", in its file manager: copy both ways, delete, rename, move, new folders. It is off until turned on, remembered for each account over restarts, shows nothing while nobody is logged in and is hidden while the phone is locked. It does not need USB control, and programs and their data are not in it. The port has two functions, the serial log and MTP (`usbdev.rs` moves the bytes; the protocol is the general tree's `libs/metallium-mtp` and `user/src/mtpd.rs`). Limits: a file is at most 16 MiB (the file system's), a path under the folder 90 bytes, a folder's listing about 3800 bytes of names, and the home at most 768 files and folders.

**The log in files.** With Settings > Developer options > **Enable logs** on (off by default, then remembered), the kernel log is kept in `/data/logs/log-<number>.txt`, one file for each start or switching on (the highest number is the newest, the last ten stay), written every 2 s, so it outlives a freeze or a restart by the buttons (`user/src/logd.rs` of the general tree). With Internal storage access on, a computer finds them in "Internal storage" under `logs`, to read and copy only.

## Debug builds
`FAJITA_SCREENLOG=1` keeps the kernel log on the screen for the whole run (a restart cannot carry the log out: the phone resets cold and the pstore header decays). `FAJITA_PMIC_SURVEY=1` dumps the power chips' registers (charger, fuel gauge, haptics, PON: first in full, then what changes every 2 s) and prints the battery gauge every 5 s; `FAJITA_ADSP_START=1` (with `FAJITA_ADSP_FW=<directory with adsp.mdt and adsp.b00..b13 from the phone's /vendor/firmware_mnt/image>` and `FAJITA_TFA_CNT=<the amplifier's tfa98xx.cnt from /vendor/etc/firmware>`) turns the loudspeaker on: the kernel clocks I2C engine 4 and sets the amplifier and MI2S pins, and the audio service (role 20, `metallium/overlay/user/src/audiod.rs`) starts the audio DSP through `COPROC_START` at the first sound, speaks to it (shared memory, GLINK, APR), loads the amplifier's protection DSP and plays the shell's audio ring (neither file is committed; the build puts them in the firmware archive after the RAM disk). `FAJITA_AUDIO_TEST=1` (debug) has the service queue one second of 1 kHz at 50 % at start. The service implements `Output` of `Metallium-audio`, so the build needs `Metallium-audio` next to this repository or `METALLIUM_AUDIO=<checkout>`, and `Metallium-qcom` (shared memory, SMP2P, GLINK, APR, SLIMbus) likewise or `METALLIUM_QCOM=<checkout>`; `FAJITA_BACKLIGHT_TEST=1` has the display driver dim the panel to 10 % for a second at start and back; `FAJITA_TOUCH_LOG=1` prints a line for every finger that goes down or up (slot, position, pressure); the keys always log their presses (`[buttons] power pressed`). `FAJITA_TOUCH_STATUS=1` prints a status line of the touch driver every 5 s (reads, finger samples, how often it is polled, how long a sleep really takes);
`FAJITA_GPU_TIMING=1` prints one line every 5 s from the display driver (presents, slowest copy and kick). `FAJITA_MODEM=1` starts the modem task (with the `FAJITA_MODEM_*` and `FAJITA_WLAN` options of `scripts/gui-image.sh` it loads the modem and brings up Wi-Fi); `FAJITA_MODEM_POWER_TEST=1` turns the modem's clocks and rails on and off again and logs the branches; `FAJITA_HAPTIC_TEST=1` plays three buzzes at boot and logs what the haptics peripheral reports; `FAJITA_WATCHDOG=<seconds>` restarts the phone after that time.

## Reading the log without a screen photo
`FAJITA_WATCHDOG=20 FAJITA_CRASH_DUMP=<seconds>` runs the image for that long, then stops the phone in Qualcomm crash dump mode on purpose; `scripts/read-dump-log.sh` then reads the whole kernel log
(the pstore console zone, via Sahara memory debug over USB) and restarts the phone. Use the phone normally during the wait. A real crash ends in the same mode, so its log is readable too. `scripts/read-log.sh` (the pstore zone read from a phone running Android) only works with that other system on the phone.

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

## The GPU

**The GPU compositor is the default.** `scripts/build-metallium.sh` turns `FAJITA_GPU3D` on by itself whenever the three firmware files can be found: the GMU firmware and the CP microcode (`GMU_FW=`, `SQE_FW=`, or the system's `/usr/lib/firmware/qcom/a630_gmu.bin[.zst]` and `a630_sqe.fw[.zst]`) and the phone's own zap shader (`ZAP_FW=`, or `local-firmware/a630_zap.elf`, a folder git ignores). They are proprietary and are never committed. Without them the build says so and uses the CPU compositor; `FAJITA_GPU3D=0` turns the GPU off, `FAJITA_GPU3D=1` insists on it.

The display driver task brings the Adreno 630 up when it starts, before it serves anyone (`user/src/gpu/adreno.rs`: GPU power through the power service, the GMU, the CP and its ring); the kernel only sets up the GPU's SMMU, its memory and the zap shader (`platform/gpu_sec.rs`). Command lists are built with `metallium-a6xx` from Metallium-graphics (checked out next to this repository, or `METALLIUM_GRAPHICS=<path>`). `FAJITA_GPU2D=<n>` (debug) sends only part of the 2D fill's command list. A wrong register can hang the GPU and reset the phone without a log.

## Tear-free display: two scanned-out buffers

The panel is a command-mode panel on autorefresh, so the display processor reads the framebuffer on its own schedule. Drawing into the buffer it reads tears. The kernel therefore reserves a second scanned-out buffer 10 MiB after the first inside the splash region (`OBJ_FRONT2`, slot 27 of the display driver) and gives the driver the pipe's register block (`OBJ_MDP_PIPE`, slot 26). The driver draws into the hidden buffer (the rectangle plus what the previous frame changed), points `SSPP_SRC0_ADDR` at it and flushes the CTL; the display processor takes the new address between frames. `FAJITA_NOFLIP=1` builds the old single-buffer behaviour. Only when exactly one pipe reads the screen (on this phone VIG0). Register offsets: Linux `dpu_hw_sspp.c`, `dpu_hw_ctl.c`.

## GPU copy into the hidden buffer

With the flip, the driver draws each frame into the hidden scanned-out buffer. The GPU's 2D engine does the copy from the display buffers (`Gpu3d::copy_to_front`; about 2.2 ms for a full screen against 8.8 ms for the CPU). The GPU's SMMU maps the splash region as a third region and has one second-level table per GiB (the splash region and the ring lie in different GiB). If the GPU fails once, the driver stops using it and the CPU copy takes over. `FAJITA_NOGPUCOPY=1` forces the CPU copy. The command ring places each list with `metallium_a6xx::place`: a list that does not fit before the end pads with NOPs (cleaned to memory, the GPU is not coherent) and starts at 0; a list ending exactly at the end wraps the write pointer to 0. A boot-time test wraps the ring 300 times.

## The USB cable: live log and commands (no timers)

The USB-C port is a USB device by default, driven by a user task (`user/src/usbd.rs`). Plugged into the build computer, the running phone appears as `1209:0001 "Metallium-OS serial log"`, a serial port
(`/dev/ttyACM0`) that carries the whole kernel log: everything since boot is replayed when a program opens the port, then new lines arrive live. The driver starts before the other services and replays what
the kernel logged before it, so it needs no watchdog, crash dump mode or timer. It needs a running scheduler: after a kernel crash nothing more arrives (the message is on the screen).

- All of this works only while **USB control** is on (above).
- `scripts/usb-log.sh [seconds [file]]` reads the log into a file. `scripts/usb-cmd.sh reboot` restarts the phone; `scripts/usb-cmd.sh bootloader` marks both boot slots
  unbootable and restarts it, so that the boot loader enters fastboot (images built with `FAJITA_UFS_MARK`; older ones stop in crash dump mode). `scripts/to-bootloader.sh` gets to fastboot from either (no buttons).
- `scripts/phone-run.sh [seconds [file]]` is one whole cycle: to fastboot, flash the built image to `boot_a` and reboot, read the log.
- The port is a host or a device, not both: `FAJITA_USB_HOST=1` builds the old host mode (a keyboard on a powered OTG adapter).
- **Watchdog.** If a computer resets the bus and has not configured the device after 8 s, the port is built again and connects anew (with no computer seen, every 30 s), so a failed enumeration does not need a restart. The command `wedge` makes the port deaf, to test it.
- The driver sleeps on the controller's interrupt; the kernel raises that line from software when the log has grown. A driver that dies is started again.
- The ABL leaves the USB PHY off and the SMMU without an entry for the controller's stream (0x740), so the kernel (`usbdev.rs`) starts the PHY (Linux's `phy-qcom-qusb2.c` sequence) and lets the stream
  through the way Linux's Qualcomm SMMU driver does when the firmware turns a bypass entry into a fault: the stream goes to the last context bank, with its translation off.
- ModemManager may open the new serial port first and take part of the log: a udev rule `ENV{ID_MM_DEVICE_IGNORE}="1"` for 1209:0001 stops that.
- The device uses the open test pair 1209:0001 (pid.codes); a released system needs its own VID:PID.
- **Updating programs without a new boot** (`FAJITA_USB_PUSH=1`, debug: never share such a build): `scripts/phone-push.sh [--no-build] [ID...|all]` (no ID: whatever changed since the last push; `all`; or named programs such as `start systemui`) builds the desktop's programs (`DESKTOP`, default
  `../Metallium-window-service`), makes each named program's package signed with the general tree's dev key (the image must come from the same checkout) and sends it (`scripts/usb-push.py`,
  the `load` command). The conductor (slot 31: the staging buffer, read-only) writes it into the logged-in session's `/data/programs` with a `.dev` note, and the program manager stops the
  program and starts it from the new package; a push takes a few seconds. A program the image does not have is **sideloaded** instead: installed for the logged-in user, to stay over restarts (`cargo metallium install`, or `scripts/usb-push.py ID FILE.map`; see *Sideloading* in the general tree's `docs/PROGRAMS.md`). It may not take a system role or see all files: such a program needs a new image. A pushed copy of a program the image does have lasts until the next boot or login: the manager then drops it and the image's own package is back. A push brings a program's new code, not what its manifest newly declares (`sends`, `handles`, permissions): the manager keeps the manifest it read at login, so those need an image. There is no way yet to fetch a file from the phone over the cable; a log line is cut at 200 characters.
  Named `window-service` or a driver (`gpu touch wlannet netd audio power modem camera`), it replaces that task instead (on a kernel that takes it, until the next boot); the kernel and storage still need a new image. `modem` sends the modem's firmware again; a restarted `modemd` stops the old modem first and leaves the IPA as it is (see *Restarting a driver* in `HARDWARE-NOTES.md`). Known issue: after a `window-service` push, the USB switches in Settings show "Not available" (and the chosen theme is not applied) until the phone restarts.
- Other host tools: `scripts/phone-ctl.py` (inject touches, record) and `scripts/phone-shot.py` (screenshots), for debugging builds.

## Debug options for the boot address

`FAJITA_NOKASLR=1` leaves the kernel at its link address. `FAJITA_KASLR_AT=0x<address>` forces the randomised address. They were used to find the intermittent boot failure: the kernel maps its image with one 4 KiB table per 2 MiB block, and an image of about 10.6 MB that started late in a block needed more tables than there were, so `mmu::init` panicked before anything could be printed and the phone just restarted. The kernel now has 8 tables and KASLR skips addresses where the image would not fit.

## Placement rule

Drivers and stacks are never kernel code. A driver is a confined user task (`metallium/overlay/user/src`); a stack lives in its own repository and knows no driver. The kernel overlay may hold only machine description and mechanism, plus the interim items listed in `PLACEMENT-AUDIT.md`. `scripts/check-placement.sh` enforces this: the build runs it, and `.githooks/pre-commit` runs it on every commit (`git config core.hooksPath .githooks` once per clone).

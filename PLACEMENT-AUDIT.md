# Placement audit: what lives where (2026-12-14)

The rule (docs/DRIVER-PLAN.md of the general tree, and the user's own): **drivers are confined user tasks behind their IOMMU stream, no services in kernel space; a driver is
device specific and lives in the device repository; a stack (a protocol or framework above drivers) lives in its own repository and never depends on a driver.**
The kernel keeps mechanism: interrupts, memory, capabilities, scheduling, the early console, and the few things only the highest privilege level can do
(secure-monitor calls, the boot-time device tree, switching things off that the boot loader left running).

This audit lists every file of `metallium/overlay/` (this repository's kernel and user parts) with a verdict.

## Kernel overlay (`overlay/kernel/src/`)

| File (lines) | What it is | Verdict |
|---|---|---|
| `platform.rs` (838) | the platform hooks the kernel calls | stays (the hook layer); `set_backlight` and the per-device `set(OBJ_..)` plumbing only hand out objects |
| `platform/fdt.rs` (241) | boot loader's tree: memory banks, initrd | stays (needed with the MMU off, before any task) |
| `platform/ramlog.rs` (125), `fbcon.rs` (154), `geni.rs` (56, off) | early kernel console: pstore log, screen text, debug UART | stays (console before user space exists) |
| `platform/wdog.rs` (43) | switches the boot loader's watchdog off | stays (must happen before the first timer tick) |
| `platform/prng.rs` (75) | SoC random generator for the kernel's seed | stays (seeding before tasks exist; the entropy driver task adds more) |
| `platform/mdp.rs` (203) | finds the splash framebuffer the boot loader left | stays (fbcon needs it; hands the framebuffer to the display driver task) |
| `platform/timertest.rs` (256) | debug build only | stays, debug only |
| `platform/usb.rs` (145) | power-up of the USB host controller (the general tree's `xhci.rs` is the driver) | **interim**, debug console / OTG: a clock/regulator service in the kernel; moves to the power service when the USB path is worked on |
| `platform/touch.rs`, `gauge.rs`, `rpmh.rs`, `adreno.rs`, `dsi.rs` | — | **gone** (2026-12-14): the power service (`user/src/powerd.rs`) and the display driver's bring-up (`user/src/gpu/adreno.rs`) took them |
| `platform/spmi.rs` | boot-log of the volume keys, and `write_channel` (the arbiter's APID and ownership lookup for the power service's haptics window) | the lookup is machine description (like the device tree reader); the volume-key boot log is debug only (the real driver is `user/src/buttons.rs`) and can go |
| `platform/gpu_sec.rs`, `scm.rs` | the GPU's SMMU context banks (`IOMMU_SETUP`), the zap shader's load through the secure monitor (`COPROC_START` 2), the secure-monitor call convention | **correct as kernel mechanism**: a task must not program the IOMMU that confines it, and only EL1 reaches the secure monitor; each is one narrow call. The GPU driver itself is the display driver's (`user/src/gpu/adreno.rs`) |
| `platform.rs` firmware archive (`OBJ_FW_ARCHIVE`, `fw_with`), used by `platform/audio.rs` and `gpu_sec.rs` | the build appends the signed blobs, zstd-packed, after the RAM disk; the kernel splits the archive off as a read-only object for the store task, and unpacks the three images only EL1 can use (ADSP, zap shader, and the IPA's firmware, image 9, started by the modem service as `COPROC_START` 3 behind `powerd`'s IPA clock vote) straight from it | **correct as kernel mechanism, interim like `audio.rs`**: the kernel never holds a blob in its image any more, but it still reads three ids itself because their loaders (`COPROC_START`, `IOMMU_SETUP`) run at EL1; a decoder (`metallium-zstd` `lite`, allocation-free) is kernel code for that. Moves to the store task if the secure-monitor calls ever take a user-supplied physical range |
| `platform/usbdev.rs` (~990) | USB device mode CDC-ACM serial that streams the kernel log | **wrong placement, debug only**: a USB device driver in the kernel. Acceptable only as the debug console; a user task is the end state |
| `platform/adsp.rs` (1020), `smem.rs` (88) | audio DSP start, SMEM, SMP2P, GLINK, APR, AFE/ASM/ADM, the `Speaker` | **wrong**: a whole driver and protocol stack in the kernel. Moves to the audio service task (role 20); the kernel keeps one narrow call to start the DSP through the secure monitor |
| `platform/amp.rs` (239), `tfa9894.rs` (480) | I2C master and the amplifier driver | **wrong**: a device driver in the kernel. Moves to the audio service task |

## User overlay (`overlay/user/src/`)

| File (lines) | Verdict |
|---|---|
| `gpu.rs` (1029) display + GPU driver, `touch.rs` (574) Synaptics RMI4 driver, `buttons.rs` (267), `gauge.rs` (99), `power.rs` (107), `i2c.rs` (175) GENI I2C master, `blk.rs` (184) RAM disk | right place: device drivers of this phone, as user tasks |
| `fwd.rs` (new, role 26) | the firmware store: parses the archive, unpacks an image into a per-client shared object and grants it read-only; role-checked (modem 25: ids 1-3, display/GPU 12: 6-7, audio 20: 8); refuses the console slot | right place: a board user task, confined, no hardware access; the general tree only has the stub (`user/src/fwd.rs`) and `EP_FWD` |
| `powerd.rs` (role 24), `camerad.rs` + `camerad_tables.rs` (role 28), `audiod.rs` + `audiod/` (role 20), added after this audit | power service, camera driver, audio driver | right place: board user tasks |
| `ufsd.rs` (in `blk.rs`'s task, and the survey task, role 27), `wlannet.rs` (role 18), `haptics.rs`, added after this audit | UFS flash driver, the network driver over `modemd`, vibration motor | right place |
| `modemd.rs` (role 25) | now takes its images from the store, and the AOSS reset waits as Linux does (`pulse`) | right place |

Nothing in them is a stack. (The RMI4 and bq27xxx register layouts are specific to these chips.)

## Other repositories

| Repository | Verdict |
|---|---|
| Metallium-audio | right: the stack (format, mixer, tone, `Output` trait); depends on no driver |
| Metallium-camera, Metallium-qcom | right: a camera stack and the Qualcomm protocols; they depend on no driver |
| Metallium-networking, -entropy, -input | right: stacks and services in their own repositories |
| MetalliumOS-rock3c | right: board drivers (its `audiod.rs` is the model for the 6T's) |
| Metallium-kernel (general tree) | `uart`, `gic`, `smmu`, `pci`: interrupt controller, IOMMU, bus enumeration: kernel mechanism, right. Drivers there are user tasks (`blk`, `gpu`, `kbd`, `xhci`, virtio) |
| Metallium-window-service / Metallium-graphics | desktop and drawing: no drivers (graphics holds the Adreno command streams, which touch no hardware) |

## Work list (in this order)

1. **Audio service**: move `adsp.rs`, `smem.rs`, `amp.rs`, `tfa9894.rs` into the role 20 user task (`overlay/user/src/audiod.rs`), behind the general tree's audio ring protocol
   (`user/src/audio.rs`), with a kernel call that only starts the DSP. **Done 2026-12-14.** The kernel keeps `platform/audio.rs`: serial engine 4's clock, the I2C and MI2S pins (interim, like item 5) and `COPROC_START` (the secure-monitor calls). The driver is `user/src/audiod.rs` + `audiod/{dsp,amp,tfa9894}.rs`; phone-tested, same tone, no amplifier faults. `adsp.rs`, `smem.rs`, `amp.rs`, `tfa9894.rs` are gone from the kernel.
2. **Backlight** (done 2026-12-14): the panel's brightness command is the display driver's (`user/src/gpu/dsi.rs`, op `GPU_BACKLIGHT`); the kernel's `POWER` op 3, `set_backlight` and `dsi.rs` are gone; Eclipse asks the display driver.
3. **GPU** (done 2026-12-14): `adreno.rs` is gone from the kernel. The display driver task does the whole bring-up (`user/src/gpu/adreno.rs`: RSC/PDC, GMU boot, HFI, GX power through the GMU, CP and ring); the power service switches on the CX side and reads the voltage level lists; the kernel keeps `platform/gpu_sec.rs` (SMMU banks, memory set aside, zap shader) and `scm.rs`. Phone-tested: bring-up 1 s, fences, 2D fills, copies, ring wrap, performance levels all pass.
4. **USB device log**: user task (or stays as an explicitly debug-only console).
5. **Clock, regulator and pin control** (started 2026-12-14): the power service (`user/src/powerd.rs`, role 24, `EP_POWERD`) holds narrow clock and pin windows and answers role-checked requests. First client: the audio service (the kernel no longer clocks serial engine 4 or sets its pins). Done too: the touchscreen's and the gauge's engine clocks and pins (the input task, role 14, asks; `kernel/src/platform/gauge.rs` is down to an address). Done too: the RPMh supplies (the power service is the RSC's one owner: the touchscreen's LDO 28 and 1.8 V switch; kernel `touch.rs` and `gauge.rs` are gone, `rpmh.rs` only reads the command database's level lists for the GPU until that moves). The GPU's CX side and level lists are the power service's too (item 3).
7. (was: GPU, see 3.) `usb.rs`/`usbdev.rs` stay debt (debug console).
8. **Vibration** (done 2026-12-14, born in user space): `user/src/haptics.rs` in the input task, the PMIC write channel in the power service, no kernel driver.
9. **Modem** (2026-12-14): `user/src/modemd.rs` (role 25) does the reset, the MBA load and the metadata step, and knows the modem's memory and the secure side's ids. The kernel holds only what needs EL1: the general `MEM_ASSIGN` call (the range is checked against the caller's memory capability) and the board's `mem_assign` (`platform.rs`: an allow-list of two environment ids, then `scm.rs` `assign_mem`). The modem's regions appear in the kernel only as capability objects, like any device window.
10. **Firmware store** (2026-12-14/15): signed blobs left the driver images. One archive after the RAM disk (`scripts/mkfwarchive.py`, zstd by `tools/fwzstd`), served by `user/src/fwd.rs` (role 26, `EP_FWD`) to the modem, display/GPU and audio tasks; the kernel keeps the two ids it needs at EL1 (ADSP, zap). Open: GMU/SQE, the TFA container and the zap path are not yet exercised on hardware; the QEMU and ROCK 3C trees have not been built against the `BOARD-SYNC.md` change (`EP_FIRST_DYNAMIC` 36).

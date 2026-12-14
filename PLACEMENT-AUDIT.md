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
| `platform/touch.rs` (98), `gauge.rs` (47), `usb.rs` (145), `rpmh.rs` (177) | power-up of regulators, clocks and pins for devices whose drivers are user tasks (`user/src/touch.rs`, `gauge.rs`, the general tree's `xhci.rs`) | **interim**: it is a clock/regulator/pin-control service in the kernel. Acceptable until those exist as a task; the drivers themselves are already in user space |
| `platform/spmi.rs` (88) | boot-log of the volume keys | debug only (the real driver is `user/src/buttons.rs`); candidate for removal |
| `platform/dsi.rs` (143) | DSI survey and the DCS brightness command (`set_backlight`) | **wrong**: a display function (backlight) in the kernel reached by a power syscall; belongs to the display driver task (`user/src/gpu.rs`) |
| `platform/adreno.rs` (970) | GPU power, clocks, GMU start, zap shader load through the secure monitor, ring set-up | **wrong**: a GPU driver in the kernel. Only the secure-monitor part must stay in the kernel (one narrow call); the rest belongs to the GPU task (`user/src/gpu.rs` already drives the GPU from there) |
| `platform/usbdev.rs` (977) | USB device mode CDC-ACM serial that streams the kernel log | **wrong placement, debug only**: a USB device driver in the kernel. Acceptable only as the debug console; a user task is the end state |
| `platform/adsp.rs` (1020), `smem.rs` (88) | audio DSP start, SMEM, SMP2P, GLINK, APR, AFE/ASM/ADM, the `Speaker` | **wrong**: a whole driver and protocol stack in the kernel. Moves to the audio service task (role 20); the kernel keeps one narrow call to start the DSP through the secure monitor |
| `platform/amp.rs` (239), `tfa9894.rs` (480) | I2C master and the amplifier driver | **wrong**: a device driver in the kernel. Moves to the audio service task |

## User overlay (`overlay/user/src/`)

| File (lines) | Verdict |
|---|---|
| `gpu.rs` (1029) display + GPU driver, `touch.rs` (574) Synaptics RMI4 driver, `buttons.rs` (267), `gauge.rs` (99), `power.rs` (107), `i2c.rs` (175) GENI I2C master, `blk.rs` (184) RAM disk | right place: device drivers of this phone, as user tasks |

Nothing in them is a stack. (The RMI4 and bq27xxx register layouts are specific to these chips.)

## Other repositories

| Repository | Verdict |
|---|---|
| Metallium-audio | right: the stack (format, mixer, tone, `Output` trait); depends on no driver |
| Metallium-networking, -entropy, -input | right: stacks and services in their own repositories |
| Metallium-os-rock3c | right: board drivers (its `audiod.rs` is the model for the 6T's) |
| Metallium-kernel (general tree) | `uart`, `gic`, `smmu`, `pci`: interrupt controller, IOMMU, bus enumeration: kernel mechanism, right. Drivers there are user tasks (`blk`, `gpu`, `kbd`, `xhci`, virtio) |
| Eclipse-shell / Eclipse-ui | desktop and UI: no drivers |

## Work list (in this order)

1. **Audio service**: move `adsp.rs`, `smem.rs`, `amp.rs`, `tfa9894.rs` into the role 20 user task (`overlay/user/src/audiod.rs`), behind the general tree's audio ring protocol
   (`user/src/audio.rs`), with a kernel call that only starts the DSP. **Done 2026-12-14.** The kernel keeps `platform/audio.rs`: serial engine 4's clock, the I2C and MI2S pins (interim, like item 5) and `COPROC_START` (the secure-monitor calls). The driver is `user/src/audiod.rs` + `audiod/{dsp,amp,tfa9894}.rs`; phone-tested, same tone, no amplifier faults. `adsp.rs`, `smem.rs`, `amp.rs`, `tfa9894.rs` are gone from the kernel.
2. **Backlight** (done 2026-12-14): the panel's brightness command is the display driver's (`user/src/gpu/dsi.rs`, op `GPU_BACKLIGHT`); the kernel's `POWER` op 3, `set_backlight` and `dsi.rs` are gone; Eclipse asks the display driver.
3. **GPU**: `adreno.rs`: clocks, power domain and GMU are done by the GPU task with register windows; the kernel keeps only the secure-monitor call for the zap shader.
4. **USB device log**: user task (or stays as an explicitly debug-only console).
5. **Clock, regulator and pin control** (started 2026-12-14): the power service (`user/src/powerd.rs`, role 24, `EP_POWERD`) holds narrow clock and pin windows and answers role-checked requests. First client: the audio service (the kernel no longer clocks serial engine 4 or sets its pins). Done too: the touchscreen's and the gauge's engine clocks and pins (the input task, role 14, asks; `kernel/src/platform/gauge.rs` is down to an address). Done too: the RPMh supplies (the power service is the RSC's one owner: the touchscreen's LDO 28 and 1.8 V switch; kernel `touch.rs` and `gauge.rs` are gone, `rpmh.rs` only reads the command database's level lists for the GPU until that moves). To move next: the GPU's clocks and power domain.
7. **GPU** (after 5): the GPU task asks the power service for clocks and the power domain and takes the GMU boot, HFI, OOB and DCVS (about 450 lines of `adreno.rs`); the kernel keeps the SMMU context banks (mechanism: a task must not program the IOMMU that confines it) and the zap shader's secure-monitor call. `usb.rs`/`usbdev.rs` stay debt (debug console).

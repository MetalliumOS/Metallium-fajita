# Placement audit: what lives where

The rule (`docs/DRIVER-PLAN.md` of the general tree, and the user's own): **drivers are confined user tasks behind their IOMMU stream, no services in kernel space; a driver is
device specific and lives in the device repository; a stack (a protocol or framework above drivers) lives in its own repository and never depends on a driver.**
The kernel keeps mechanism: interrupts, memory, capabilities, scheduling, the early console, and the few things only the highest privilege level can do
(secure-monitor calls, the boot-time device tree, switching things off that the boot loader left running).

This lists the files of `metallium/overlay/` with a verdict. `scripts/check-placement.sh` enforces the kernel part.

## Kernel overlay (`overlay/kernel/src/`)

| File | What it is | Verdict |
|---|---|---|
| `platform.rs` | the platform hooks the kernel calls, the objects handed to driver tasks, the SMMU stream entries (`COPROC_START`) | stays (the hook layer) |
| `platform/fdt.rs` | boot loader's tree: memory banks, initrd | stays (needed with the MMU off, before any task) |
| `platform/ramlog.rs`, `fbcon.rs`, `geni.rs` (off) | early kernel console: pstore log, screen text, debug UART | stays (console before user space exists) |
| `platform/wdog.rs` | switches the boot loader's watchdog off | stays (must happen before the first timer tick) |
| `platform/prng.rs` | SoC random generator for the kernel's seed | stays (seeding before tasks exist) |
| `platform/mdp.rs` | finds the splash framebuffer the boot loader left | stays (fbcon needs it; hands the framebuffer to the display driver task) |
| `platform/timertest.rs` | debug build only | stays, debug only |
| `platform/spmi.rs` | volume keys in the boot log, and `write_channel` (the PMIC arbiter's channel and ownership lookup for the haptics window) | the lookup is machine description; the key boot log is debug only (the driver is `user/src/buttons.rs`) |
| `platform/gpu_sec.rs`, `scm.rs` | the GPU's SMMU context banks, the zap shader through the secure monitor, the secure-monitor call convention | correct as kernel mechanism: a task must not program the IOMMU that confines it, and only EL1 reaches the secure monitor |
| `platform/audio.rs`, the firmware archive in `platform.rs` | starting the audio DSP and the IPA through the secure monitor; the kernel unpacks the images only it can load, and the modem's segments | interim: kernel code only because the secure-monitor calls take the images |
| `platform/usb.rs` | power-up of the USB host controller (the general tree's `xhci.rs` is the driver) | **interim** (debug / OTG): belongs in the power service |
| `platform/usbdev.rs` | the USB device port's power-up, PHY, SMMU entry, the driver task's pages and the switches' page | stays (the driver is `user/src/usbd.rs`); the PHY start-up is interim and belongs in the power service with `usb.rs` |

## User overlay (`overlay/user/src/`)

All of these are board drivers or board services, confined user tasks, which is the right place. None is a stack.

| File | Role |
|---|---|
| `gpu.rs`, `gpu/` | display and GPU driver |
| `touch.rs`, `buttons.rs`, `haptics.rs`, `gauge.rs`, `power.rs`, `i2c.rs` | the input task's hardware |
| `blk.rs`, `ufsd.rs` | block driver (RAM disk and flash) |
| `powerd.rs` (role 24) | the power service: clocks, pins, supplies |
| `fwd.rs` (role 26) | the firmware store: hands each role only its own images, no hardware access |
| `modemd.rs` (role 25), `wlannet.rs` (role 18) | modem and Wi-Fi; the network driver over `modemd` |
| `audiod.rs`, `audiod/` (role 20) | audio driver |
| `camerad.rs`, `camerad_tables.rs` (role 28) | camera driver |
| `usbd.rs` (role 30) | USB device driver: the serial log and commands, and the MTP function's pipes |

## Other repositories

| Repository | Verdict |
|---|---|
| Metallium-audio, -camera, -qcom, -networking, -entropy, -input | stacks and services in their own repositories; they depend on no driver |
| Metallium-kernel (general tree) | `uart`, `gic`, `smmu`, `pci`: kernel mechanism; drivers there are user tasks |
| Metallium-window-service, -graphics | desktop and drawing: no drivers (graphics holds the Adreno command streams, which touch no hardware) |

## Open

1. `platform/usb.rs` and the USB PHY start-up in `usbdev.rs`: into the power service.

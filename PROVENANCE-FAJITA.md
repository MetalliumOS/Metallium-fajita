# Provenance: OnePlus 6T port

Everything here is GPL-2.0-only (`LICENSE`). Update this table whenever a file is added.

| File | Written from | Notes |
|---|---|---|
| `metallium/overlay/kernel/src/platform.rs` | original, in the shape of the general tree's `kernel/src/platform/qemu_virt.rs` and the ROCK 3C port's `platform.rs` (same author's projects); memory map and ids from the phone's own device tree; PSCI function ids from Arm DEN0022 | |
| `…/platform/fdt.rs` | original; the flattened device tree format from the Devicetree Specification v0.4 | host-tested against the phone's tree and `boot/fajita.dts` |
| `…/platform/mdp.rs` | register offsets and the command-mode kick sequence from Linux `drivers/gpu/drm/msm/disp/dpu1/` (`dpu_hw_ctl.c`, `dpu_hw_sspp.c`, `dpu_hw_pingpong.c`, `catalog/dpu_4_0_sdm845.h`) and the phone's tree (`qcom,sde-*-off`) | GPL-2.0 sources |
| `…/platform/fbcon.rs` | original | the font is the general tree's `libs/metallium-gfx/src/font.rs` (Apache-2.0 OR MIT), copied in at build time |
| `…/platform/ramlog.rs` | the `persistent_ram_buffer` header from Linux `fs/pstore/ram_core.c`; the zone layout from `fs/pstore/ram.c` and the phone's `ramoops` node and module parameters | GPL-2.0 sources |
| `…/platform/geni.rs` | Linux `drivers/tty/serial/qcom_geni_serial.c`, `include/linux/soc/qcom/geni-se.h` | GPL-2.0 sources |
| `…/platform/spmi.rs` | Linux `drivers/spmi/spmi-pmic-arb.c`, `drivers/pinctrl/qcom/pinctrl-spmi-gpio.c`; key wiring from `sdm845-oneplus-common.dtsi` and the phone's tree | GPL-2.0 sources |
| `…/platform/usb.rs` | GCC offsets from Linux `drivers/clk/qcom/gcc-sdm845.c` and `gdsc.c`; DWC3 registers from `drivers/usb/dwc3/core.h`; wrapper bits from `drivers/usb/dwc3/dwc3-qcom.c`; SMMU registers from the Arm SMMU v2 architecture | GPL-2.0 sources |
| `…/platform/wdog.rs` | Linux `drivers/watchdog/qcom-wdt.c` | GPL-2.0 source |
| `…/platform/adreno.rs` | GPUCC and GCC clock and GDSC offsets from Linux `drivers/clk/qcom/gpucc-sdm845.c`, `gcc-sdm845.c`, `gdsc.c`; GMU register numbers from `drivers/gpu/drm/msm/adreno/a6xx_gmu.xml.h` (read as Mesa's `a6xx_gmu.xml`); addresses from the phone's tree (`qcom,kgsl-3d0`, `qcom,gmu`, `qcom,gpucc`); stage 2: the RSC and PDC sequencer programs and boot order from `a6xx_gmu.c` (`a6xx_gmu_rpmh_init`, `a6xx_gmu_fw_start`, `a6xx_gmu_start`), PDC addresses from `sdm845.dtsi`, register numbers from `a6xx_gmu.xml.h` / `a6xx.xml.h` (v6.4); stage 3: HFI queue layout and messages from `a6xx_hfi.c`/`a6xx_hfi.h`, the 630's fixed bandwidth table, out-of-band bits and GX/MX vote construction from `a6xx_gmu.c`, level lists from the command database (`drivers/soc/qcom/cmd-db.c` layout, already used by `rpmh.rs`), GPU and GMU operating points from `sdm845.dtsi`, the GMU's SMMU context bank from the Arm SMMU v2 architecture and Linux `arm-smmu.c`; stage 4: GPU register offsets from Mesa's `a6xx.xml` and Linux `a6xx_gpu.c` (`hw_init`, `a6xx_cp_init`, ring and `CP_RB_CNTL` values from `msm_gpu.h`), packet formats from `adreno_pm4.xml`; the secure-monitor calls and the zap shader's metadata and load order from `qcom_scm.c`, `qcom_scm-smc.c`, `mdt_loader.c` and `adreno_gpu.c`; the zap shader is the phone's own `/vendor/firmware/a630_zap.elf` (signed for this device; read with `adb root`, never committed); the display driver's 2D solid fill and copy (now in Metallium-graphics' `metallium-a6xx` crate, MIT/Apache, which the driver calls: its provenance is there; register numbers, values and packet order from Mesa 24.3.4 `fd6_blitter.cc` `fd6_clear_surface`/`emit_blit_setup`/`emit_blit_fini` and `a6xx.xml`; the a630 numbers from `freedreno_devices.py`: Mesa is MIT-licensed), the display driver's ring submission (packet headers, write-pointer protocol, `CACHE_FLUSH_TS` fence) follows Linux `a6xx_gpu.c` `a6xx_submit` and `a6xx_flush`; the GMU firmware (linux-firmware's `a630_gmu.bin`, proprietary) is read from the build computer at build time and never committed | GPL-2.0 sources |
| `metallium/overlay/user/src/gpu.rs` | original, following the general tree's `user/src/gpu.rs` protocol (`proto::gpu`) | |
| `metallium/overlay/user/src/blk.rs` | original, after the ROCK 3C port's RAM-disk driver (same author) | |
| `boot/fajita.dts` | original; ids and addresses from the phone's tree and mainline `sdm845.dtsi` / `sdm845-oneplus-fajita.dts` (GPL-2.0 OR BSD-3-Clause) | |
| `scripts/*` | original | |
| `HARDWARE-NOTES.md` | measured on the phone, cross-checked with the sources above | |

Not in the repository: the phone's device tree (`boot/live/`, pulled by `scripts/pull-device-info.sh`: it carries the phone's serial number),
and the build output.

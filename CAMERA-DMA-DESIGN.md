# Camera DMA: VFE write master and the apps SMMU (design, for approval)

Status: **built** (2026-12-21): stages 0 to 4 passed on the phone and the real sensor's frames land in the pool (`HARDWARE-NOTES.md`, *Camera DMA* and stage 3i). It uses the bypass bank; the pool is now 16 MiB.
The text below is the proposal as written. Written 2026-12-20. The rest of the camera chain (clocks, GDSC, CSID, CSID test pattern generator) is proven on the phone; this is the part that can hurt it.

## Why this part is dangerous

The IFE's write master (WM) is a bus master on the **apps SMMU** (`iommu@15000000`, Arm MMU-500, shared with UFS, USB, the IPA, Wi-Fi, display). Camera stream ids from the mainline device tree: `0x808`, `0x810` (mask 8: also `0x818`), `0xC08`, `0xC10` (mask 8: also `0xC18`). A DMA from a stream no SMMU entry covers is an *unidentified stream fault*, and on this phone that ends in the firmware's crash-dump mode (USB controller, 2026-11-24). So **no WM is enabled until the entries exist and are verified by readback.**

## What the repo already does (reused, not invented)

`smmu_pass(tag, sids)` in `overlay/kernel/src/platform.rs` (USB, IPA, Wi-Fi): one stream-match entry per stream (mask 0: the hypervisor drops masked SMRs), S2CR first, SMR last, routed through the firmware's last context bank with translation off ("bypass by emulation", exactly what Linux's `arm-smmu-qcom.c` does), then a global TLB sync. Streams that already have an entry are left alone. `COPROC_START id 6` is how the Wi-Fi task asks for it. That path is proven on this phone for three other masters.

## Proposal

### 1. Kernel (fajita platform only, `FAJITA_CAMERA` builds)
- `camera_smmu_setup()`: `smmu_pass("camera", &[0x808, 0x810, 0x818, 0xC08, 0xC10, 0xC18])`; reachable as `COPROC_START id 7`, allowed for role 28 only (same pattern as `wlan_smmu_setup`). No new syscall.
- `camera_smmu_report()` (read only, same style as `ipa_smmu_report`): which entries already cover the six streams and their S2CR; printed *before* any change. Step 0 below is this alone.
- A **capture pool**: one object (`OBJ_CAM_POOL`), allocated at boot like the GPU's (`gpu_sec::prepare`): contiguous, below 4 GiB, zeroed, cache-cleaned; **2 MiB + guard pages** (a 1280x720 RAW10 packed frame is 1600 B x 720 = 1.15 MB). Granted to role 28 as R_MAP | R_WRITE | R_INFO. Nothing else of the system is ever reachable by a name camerad can give the kernel.

### 2. camerad
- Maps the pool; **fills it with a canary** (0xA5 words everywhere), then asks for the SMMU setup, then checks the report again (readback of SMR/S2CR) and **refuses to go on if anything differs**.
- VFE 0 (Linux `camss-vfe-17x.c`, `vfe_ops_170`): global reset (0x18, wait for the reset ack in IRQ status 0 bit 31), bus setup (WM CGC override, address sync, burst limit 0xF, packer, `WM_CFG`: enable + MIPI RAW mode), RDI 0's WM: `IMAGE_ADDR` = pool address, width/height/stride from the mode, `REG_UPDATE_CMD` (0x4AC) bit for RDI 0, bus IRQ masks, **polling** status registers (no interrupt handling in the first versions).
- CSID RDI 0 is already configured (raw dump of RAW10 payload, data type 0x2B).
- Source of pixels for the first captures: **the CSID's test pattern generator** (proven), not the sensor.

### 3. Verification and containment
- Before: pool canary. After: the frame area must hold the incrementing test pattern (we know exactly what it is: payload mode 1), and **every byte outside it must still be the canary** (guard pages included). Anything else = DMA went somewhere unexpected, stop, report.
- Only one WM enabled; it is switched off (`WM_CFG` = 0, CSID RDI halted) on every exit path.
- Frame size limited to the pool by construction (camerad checks width x stride x height against the pool before enabling).

### 4. Staged test plan (each stage is one test image, idle check first, GUI restored afterwards, you told each time)
0. **Report only**: dump the apps SMMU's state for the six streams. No writes. If the firmware already has entries, say so and adjust.
1. SMMU setup + readback, WM still off. Check that USB log, UFS, display, Wi-Fi still work.
2. VFE reset + WM programmed but not enabled; read back registers.
3. One frame from the test pattern into the pool; compare against the expected pattern and the canary.
4. Repeat for N frames, ping/pong buffers; measure frame time.
5. Only then: look at the real sensor again.

## Risks and how this answers them

| Risk | Answer |
|---|---|
| Unmapped DMA -> crash-dump mode / frozen phone | entries exist and are verified before any WM is enabled; stage 0/1 prove it without DMA |
| "Bypass" = the camera can reach all memory | true for all four other masters too (USB, IPA, Wi-Fi). The kernel only ever gives camerad the pool as a *name*; the WM address is camerad's own register write, so camerad (a trusted driver task, own capability set) is in the trusted base. A **translating** context bank confined to the pool is the better end state, but USB's attempt at one faulted for an unknown reason; I propose to try it only after capture works with bypass, as a separate stage |
| Shared-SMMU side effects | only streams with no entry are added; existing entries untouched; free entries used (as for IPA/Wi-Fi); report printed |
| Cache coherency (device writes, CPU reads) | pool mapped the way the GPU/display buffers are (non-cacheable for the task); if not available, clean/invalidate before reading |
| Phone resets on a hang | timeouts on every wait (as in the CCI code), no interrupts used at first |

## What I need from you
1. OK for the **bypass-by-emulation** approach (reusing `smmu_pass`) for the first captures, with the translating bank as a later stage?
2. OK for the **2 MiB pool** allocated at boot in camera builds only (cost: 2 MiB of RAM)?
3. OK to start with **stage 0 (read-only report)** as the next test image?

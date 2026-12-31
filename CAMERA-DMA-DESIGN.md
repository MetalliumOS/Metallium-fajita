# Camera DMA: VFE write master and the apps SMMU

How the camera writes frames to memory, and why it is built this way. Built and tried on the phone (2026-12-21); the bring-up record is in `HARDWARE-NOTES.md` (*Camera DMA* stages 1 to 4, and stage 3i).

## The danger

The IFE's write master (WM) is a bus master on the **apps SMMU** (`iommu@15000000`, Arm MMU-500, shared with UFS, USB, the IPA, Wi-Fi, display). Camera stream ids from the mainline device tree: `0x808`, `0x810` (mask 8: also `0x818`), `0xC08`, `0xC10` (mask 8: also `0xC18`). A DMA from a stream no SMMU entry covers is an *unidentified stream fault*, and on this phone that ends in the firmware's crash-dump mode. So no WM is enabled until the entries exist and have been read back.

## What is built

- **SMMU entries** (kernel, `platform.rs`, `FAJITA_CAMERA` builds): one stream-match entry per stream, routed through the firmware's last context bank with translation off ("bypass by emulation", what Linux's `arm-smmu-qcom.c` does), as for USB, the IPA and Wi-Fi. `COPROC_START` 7 reports the state (reads only), 8 adds the entries; both for role 28 only.
- **Capture pool** (`OBJ_CAM_POOL`): 16 MiB of contiguous memory below 4 GiB, allocated at boot, filled with a canary (0xA5), mapped write-combining by `camerad`. Three viewfinder buffers lie in the first 4 MiB, a still from 4 MiB. Programs with the camera permission get a read-only copy of the capability.
- **One write master** (RDI 0), polled, with a VFE reset before every frame; it is switched off on every exit path, and `camerad` checks the frame size against the pool before enabling it.

## Trust

"Bypass" means the camera block can reach all memory, as the other masters on that bank can. The kernel only gives `camerad` the pool, but the WM address is `camerad`'s own register write, so `camerad` is in the trusted base. A translating context bank confined to the pool would be the better end state; it is not done.

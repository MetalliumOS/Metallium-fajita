// SPDX-License-Identifier: GPL-2.0-only
//! The SDM845's GPU (Adreno 630, chip id 0x06030001): stage 1 of its driver. Power and clocks for the GPU's always-on "CX" side and the GMU
//! (the Cortex-M3 that powers the GPU up and down), then a read-back of the GMU's registers. Nothing is loaded or started yet.
//!
//! Sources: clock and power-domain offsets from Linux `drivers/clk/qcom/gpucc-sdm845.c`, `gcc-sdm845.c` (the `gcc_gpu_*` branches) and `gdsc.c` (what a
//! votable GDSC's enable writes); GMU register numbers from `drivers/gpu/drm/msm/adreno/a6xx_gmu.xml.h` (Mesa's copy: offsets are dwords from the
//! GPU's base 0x0500_0000); the phone's own tree gives the addresses (`qcom,kgsl-3d0@5000000`, `qcom,gmu`, `qcom,gpucc@5090000`).
//!
//! The registers sit behind clocks and power domains: a read with its domain off does not fault, it hangs the bus and the phone ends in Qualcomm's
//! crash dump mode (an earlier probe of this block did that at 0x0506_B000). So every step switches its dependency on first and **logs before it
//! touches the next block**: the last line in the log says where it stopped. Run it in a debug build (`FAJITA_GPU_PROBE=1`, see README).
use core::ptr::{read_volatile, write_volatile};

const GCC: usize = 0x0010_0000;
const GPU: usize = 0x0500_0000;
const GPUCC: usize = 0x0509_0000;
const GMU: usize = 0x0506_A000;
/// The GMU's RSCC block (inside the GMU's registers: `a6xx_gmu_init`, `gmu->mmio + 0x23000`) and the two PDC blocks of the GPU (`sdm845.dtsi`).
const RSCC: usize = GMU + 0x23000;
const PDC: usize = 0x0B28_0000;
const PDC_SEQ: usize = 0x0B48_0000;
/// The GPU's SMMU (`qcom,kgsl-iommu`).
const SMMU: usize = 0x0504_0000;
/// linux-firmware's GMU image (empty unless the build was made with `FAJITA_GPU_PROBE=1`; see `scripts/build-metallium.sh`).
static GMU_FW: &[u8] = include_bytes!("a630_gmu.bin");
/// linux-firmware's CP microcode (empty unless built with `FAJITA_GPU_PROBE=1`).
static SQE_FW: &[u8] = include_bytes!("a630_sqe.fw");
/// The zap shader: a signed Qualcomm ELF, which the secure side checks against the device's fused keys, so it must be the phone's own
/// (`/vendor/firmware/a630_zap.elf`; linux-firmware's is signed for development boards and is refused). Empty unless built with `FAJITA_GPU_PROBE=1`.
static ZAP_FW: &[u8] = include_bytes!("a630_zap.mbn");

const CBCR_ENABLE: u32 = 1;
const CBCR_OFF: u32 = 1 << 31;
/// (name, GCC branch register, is the status bit a vote -- then it is not polled).
const GCC_CLOCKS: [(&str, usize, bool); 5] = [
    ("gcc_ddrss_gpu_axi", 0x44038, true),
    ("gcc_gpu_cfg_ahb", 0x71004, false),
    ("gcc_gpu_iref", 0x8C010, false),
    ("gcc_gpu_memnoc_gfx", 0x7100C, true),
    ("gcc_gpu_snoc_dvm_gfx", 0x71018, false),
];
/// GCC's PLL vote register: bit 15 gpu_gpll0, bit 16 gpu_gpll0_div (parents of the GMU's clock source).
const GCC_PLL_VOTE: usize = 0x52004;

const GPUCC_CX_GDSCR: usize = 0x106C;
const GPUCC_CX_GDSC_HW_CTRL: usize = 0x1540;
const GPUCC_CX_GMU_CBCR: usize = 0x1098;
const GPUCC_CXO_CBCR: usize = 0x109C;
const GPUCC_GMU_RCG: usize = 0x1120;
const GDSC_PWR_ON: u32 = 1 << 31;
const GDSC_SW_COLLAPSE: u32 = 1;

/// GMU registers, dwords from the GPU base (`a6xx_gmu.xml`).
const GMU_CM3_ITCM_START: usize = 0x1B400;
const GMU_CM3_SYSRESET: usize = 0x1F800;
const GMU_CM3_BOOT_CONFIG: usize = 0x1F801;
const GMU_CM3_FW_INIT_RESULT: usize = 0x1F81C;
const GMU_CM3_CFG: usize = 0x1F82D;
const GMU_GENERAL_7: usize = 0x1F9CC;
const GMU_SPTPRAC_PWR_CLK_STATUS: usize = 0x1F8D0;
const GMU_AO_HOST_INTERRUPT_STATUS: usize = 0x23B05;
const GMU_AO_GPU_CX_BUSY_STATUS: usize = 0x23B0C;
const GMU_AHB_FENCE_RANGE_0: usize = 0x23B11;

fn r(pa: usize) -> u32 {
    // SAFETY: callers pass a register of the GCC, the GPUCC or the GMU's block, all in the device block `map_devices` maps; the GPUCC's and the
    // GMU's are read only after the clocks and the CX domain they sit behind are on (`power_cx`). Aligned volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write: only the clock branches, the vote bits and the CX domain's control registers named above.
    unsafe { write_volatile(pa as *mut u32, v) }
}

fn wait(mut done: impl FnMut() -> bool) -> bool {
    (0..2_000_000).any(|_| done())
}

fn branch_on(name: &str, reg: usize, voted: bool) -> Result<(), &'static str> {
    let c = r(reg);
    w(reg, c | CBCR_ENABLE);
    if voted {
        crate::kprintln!("[gpu] clock {name} enabled (status {:#x}, a vote: not polled)", r(reg));
        return Ok(());
    }
    if !wait(|| r(reg) & CBCR_OFF == 0) {
        crate::kprintln!("[gpu] clock {name} did not start: {:#x}", r(reg));
        return Err("a GPU clock did not start");
    }
    crate::kprintln!("[gpu] clock {name} on ({:#x})", r(reg));
    Ok(())
}

/// Switch on what the CX side needs: GCC's GPU branches and PLL votes, the CX power domain, the GMU's clocks (from the 19.2 MHz crystal).
fn power_cx() -> Result<(), &'static str> {
    for (name, reg, voted) in GCC_CLOCKS {
        // the SNOC DVM clock feeds the GPU's own memory path (stage 3); it stays "off" until the GX side is up, which the CX side does not need
        if let Err(e) = branch_on(name, GCC + reg, voted) {
            if reg != 0x71018 {
                return Err(e);
            }
            crate::kprintln!("[gpu] (continuing: {name} is not needed before the GX domain)");
        }
    }
    w(GCC + GCC_PLL_VOTE, r(GCC + GCC_PLL_VOTE) | 3 << 15);
    // the CX domain (`VOTABLE`, status polled at `gds_hw_ctrl`): wait times as `gdsc_init` sets them, hardware control and software override off,
    // then the collapse bit cleared in GDSCR itself (`gdsc_update_collapse_bit`)
    let g = r(GPUCC + GPUCC_CX_GDSCR);
    crate::kprintln!("[gpu] GPUCC answers: CX GDSCR {g:#x}, status register {:#x}", r(GPUCC + GPUCC_CX_GDSC_HW_CTRL));
    let keep = g & !(0xFFF << 12 | 1 << 2 | 1 << 1);
    w(GPUCC + GPUCC_CX_GDSCR, keep | 2 << 20 | 2 << 16 | 8 << 12);
    w(GPUCC + GPUCC_CX_GDSCR, (keep | 2 << 20 | 2 << 16 | 8 << 12) & !GDSC_SW_COLLAPSE);
    if !wait(|| r(GPUCC + GPUCC_CX_GDSC_HW_CTRL) & GDSC_PWR_ON != 0) {
        crate::kprintln!("[gpu] CX domain did not come on: GDSCR {:#x}, status {:#x}", r(GPUCC + GPUCC_CX_GDSCR), r(GPUCC + GPUCC_CX_GDSC_HW_CTRL));
        return Err("the GPU CX power domain did not come on");
    }
    crate::kprintln!("[gpu] CX power domain on (GDSCR {:#x}, status {:#x})", r(GPUCC + GPUCC_CX_GDSCR), r(GPUCC + GPUCC_CX_GDSC_HW_CTRL));
    // the GMU's clock source: the crystal (source 0), through the RCG's update handshake
    let (cmd, cfg) = (r(GPUCC + GPUCC_GMU_RCG), r(GPUCC + GPUCC_GMU_RCG + 4));
    crate::kprintln!("[gpu] GMU clock source: cmd {cmd:#x} cfg {cfg:#x}");
    w(GPUCC + GPUCC_GMU_RCG + 4, cfg & !(7 << 8 | 0x1F));
    w(GPUCC + GPUCC_GMU_RCG, r(GPUCC + GPUCC_GMU_RCG) | 1);
    if !wait(|| r(GPUCC + GPUCC_GMU_RCG) & 1 == 0) {
        return Err("the GMU clock source did not update");
    }
    branch_on("gpu_cc_cxo", GPUCC + GPUCC_CXO_CBCR, false)?;
    branch_on("gpu_cc_cx_gmu", GPUCC + GPUCC_CX_GMU_CBCR, false)?;
    Ok(())
}

fn gmu(reg: usize) -> u32 {
    r(GPU + reg * 4)
}

fn gmu_w(reg: usize, v: u32) {
    w(GPU + reg * 4, v)
}

fn rscc(reg: usize, v: u32) {
    w(RSCC + reg * 4, v)
}

fn pdc(base: usize, reg: usize, v: u32) {
    w(base + reg * 4, v)
}

/// Report (read only) how the GPU's SMMU treats the GMU's streams (4 and 5) and the GPU's (0): the M3 reads and writes memory (its log, the HFI
/// queues) through it, and a transaction it does not map is a fault that ends in crash dump mode.
fn smmu_report() {
    let (scr0, idr0) = (r(SMMU), r(SMMU + 0x20));
    crate::kprintln!("[gpu] SMMU at {SMMU:#x}: sCR0 {scr0:#x} (CLIENTPD {}, USFCFG {}), IDR0 {idr0:#x}", scr0 & 1, scr0 >> 10 & 1);
    for i in 0..(idr0 & 0xFF) as usize {
        let (smr, s2cr) = (r(SMMU + 0x800 + 4 * i), r(SMMU + 0xC00 + 4 * i));
        if smr & 1 << 31 != 0 || s2cr != 0 {
            crate::kprintln!("[gpu] SMMU stream {i}: SMR {smr:#x}, S2CR {s2cr:#x} (type {}, context bank {})", s2cr >> 16 & 3, s2cr & 0xFF);
        }
    }
}

/// `a6xx_gmu_rpmh_init`: the RSC's and the PDC's sequencer programs for the GPU's sleep and wake-up (SDM845: the PDC is ours, not the AOP's).
fn rpmh_init() {
    const PDC_ADDRESS_OFFSET: u32 = 0x30080;
    rscc(0x0004, 1 << 24); // GPU_RSCC_RSC_STATUS0_DRV0: disable SDE clock gating
    rscc(0x000B, 1); // PDC_SLAVE_ID_DRV0
    for (reg, v) in [(0x0E, 0), (0x0D, 0), (0x10, 0), (0x0F, 0), (0x12, 0x8000_0000), (0x11, 0)] {
        rscc(reg, v); // HIDDEN_TCS_CMD0 data and address, three commands
    }
    rscc(0x0100, 0); // OVERRIDE_START_ADDR
    rscc(0x0008, 0x4520); // PDC_SEQ_START_ADDR
    rscc(0x0009, 0x4510);
    rscc(0x000A, 0x4514);
    for (i, v) in [0xa7a5_06a0u32, 0xa1e6_a6e7, 0xa2e0_81e1, 0xe9a9_82e2, 0x0020_e8a8].into_iter().enumerate() {
        rscc(0x0180 + i, v); // RSC sequencer microcode
    }
    for (i, v) in [0xfebe_a1e1u32, 0xa5a4_a3a2, 0x8382_a6e0, 0xbce3_e284, 0x0020_81fc].into_iter().enumerate() {
        pdc(PDC_SEQ, i, v); // PDC_GPU_SEQ_MEM_0
    }
    // TCS 1 and TCS 3: the commands the PDC sequence sends for the low-power modes
    for (tcs, d0, d1, d2) in [(0x1572usize, 1u32, 0u32, 0u32), (0x15d6, 2, 3, 3)] {
        pdc(PDC, tcs + 1, 7); // CMD_ENABLE_BANK
        pdc(PDC, tcs + 2, 0); // CMD_WAIT_FOR_CMPL_BANK
        pdc(PDC, tcs, 0); // CONTROL
        for (k, (addr, data)) in [(0x30010u32, d0), (0x30000, d1), (PDC_ADDRESS_OFFSET, d2)].into_iter().enumerate() {
            pdc(PDC, tcs + 3 + 4 * k, 0x10108); // CMDk_MSGID (the commands are 4 words apart)
            pdc(PDC, tcs + 4 + 4 * k, addr);
            pdc(PDC, tcs + 5 + 4 * k, data);
        }
    }
    pdc(PDC, 0x1148, 0); // PDC_GPU_SEQ_START_ADDR
    pdc(PDC, 0x1140, 0x8000_0001); // PDC_GPU_ENABLE_PDC
    // the RSC off: `a6xx_rpmh_stop`
    gmu_w(0x23B07, 1);
    let ok = wait(|| r(RSCC + 4 * 4) & 1 << 16 != 0);
    gmu_w(0x23B07, 0);
    crate::kprintln!("[gpu] RSC and PDC programmed; RSC {} (STATUS0 {:#x})", if ok { "off" } else { "did not report off" }, r(RSCC + 4 * 4));
}

/// Stage 1: power the CX side, then read the GMU's registers (each line is logged before the next block is touched).
pub fn probe() -> Result<(), &'static str> {
    crate::kprintln!("[gpu] Adreno 630 (chip id 0x06030001): stage 1, power and read-back");
    power_cx()?;
    crate::kprintln!("[gpu] reading the GMU's first register ({GMU:#x})");
    let first = r(GMU);
    crate::kprintln!("[gpu] GMU block answers: {first:#x}");
    for (name, reg) in [
        ("CM3_SYSRESET", GMU_CM3_SYSRESET),
        ("CM3_BOOT_CONFIG", GMU_CM3_BOOT_CONFIG),
        ("CM3_FW_INIT_RESULT", GMU_CM3_FW_INIT_RESULT),
        ("CM3_CFG", GMU_CM3_CFG),
        ("GENERAL_7", GMU_GENERAL_7),
        ("SPTPRAC_PWR_CLK_STATUS", GMU_SPTPRAC_PWR_CLK_STATUS),
        ("AO_HOST_INTERRUPT_STATUS", GMU_AO_HOST_INTERRUPT_STATUS),
        ("AO_GPU_CX_BUSY_STATUS", GMU_AO_GPU_CX_BUSY_STATUS),
        ("AHB_FENCE_RANGE_0", GMU_AHB_FENCE_RANGE_0),
    ] {
        crate::kprintln!("[gpu] GMU {name} ({:#x}) = {:#x}", GPU + reg * 4, gmu(reg));
    }
    crate::kprintln!("[gpu] stage 1 done: the GMU answers with its clocks on; GX domain not touched");
    stage2a()
}

/// Stage 2a: the SMMU's state (read only), the RSC and PDC programs, and the firmware into the M3's instruction memory. The M3 is **not** started.
fn stage2a() -> Result<(), &'static str> {
    smmu_report();
    if GMU_FW.len() != 0x8000 {
        crate::kprintln!("[gpu] GMU firmware: {} bytes (the legacy A630 image is 32768): not loaded", GMU_FW.len());
        return Err("no usable GMU firmware in this build");
    }
    rpmh_init();
    // the legacy image is one block for the instruction memory (`a6xx_gmu_fw_load`, gmu->legacy)
    for (i, c) in GMU_FW.chunks_exact(4).enumerate() {
        gmu_w(GMU_CM3_ITCM_START + i, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    let bad = GMU_FW.chunks_exact(4).enumerate().filter(|(i, c)| gmu(GMU_CM3_ITCM_START + i) != u32::from_le_bytes([c[0], c[1], c[2], c[3]])).count();
    crate::kprintln!("[gpu] GMU firmware: 8192 words written to the M3's instruction memory, {bad} read back differently; first words {:#x} {:#x}", gmu(GMU_CM3_ITCM_START), gmu(GMU_CM3_ITCM_START + 1));
    crate::kprintln!("[gpu] stage 2a done: firmware loaded");
    stage2b()
}

const SMMU_STLBIALL: usize = 0x60;
const SMMU_STLBGSYNC: usize = 0x70;
const SMMU_STLBGSTATUS: usize = 0x74;
/// GMU registers (`a6xx_gmu.xml`, dwords from the GPU base) for the boot sequence.
const GMU_ICACHE_CONFIG: usize = 0x1F400;
const GMU_DCACHE_CONFIG: usize = 0x1F401;
const GMU_SYS_BUS_CONFIG: usize = 0x1F40F;
const GMU_CM3_DTCM_START: usize = 0x1C400;
const GMU_PWR_COL_INTER_FRAME_CTRL: usize = 0x1F8C0;
const GMU_RPMH_CTRL: usize = 0x1F8E8;
const GMU_PWR_COL_CP_MSG: usize = 0x1F900;
const GMU_PWR_COL_CP_RESP: usize = 0x1F901;
const GMU_HFI_SFR_ADDR: usize = 0x1F982;
const GMU_HFI_QTBL_INFO: usize = 0x1F984;
const GMU_HFI_QTBL_ADDR: usize = 0x1F985;
const GMU_RSCC_CONTROL_REQ: usize = 0x23B07;
const GMU_RSCC_CONTROL_ACK: usize = 0x23B08;
const RSCC_SEQ_BUSY_DRV0: usize = 0x0101;
const CHIP_ID: u32 = 0x0603_0001;
/// Memory the M3 is given: the HFI table (16 KiB, queue headers and queues) and its log (4 KiB). Physical = what the M3 addresses
/// (its SMMU streams are set to bypass), so both must be below 4 GiB.
const HFI_PAGES: usize = 4;
const LOG_PAGES: usize = 1;

fn micros_wait(mut done: impl FnMut() -> bool, us: u64) -> bool {
    let start = super::counter();
    loop {
        if done() {
            return true;
        }
        if super::counter().wrapping_sub(start) > us * 19 {
            return false;
        }
    }
}

/// This SMMU does not take "bypass" (a bypass S2CR reads back as fault), so a master's streams get a stage-1 context bank (translation, 4 KiB granule,
/// 32-bit input) whose page table identity-maps the 2 MiB blocks holding the memory handed to it (`a6xx_gmu_memory_alloc` + the arm-smmu setup).
/// `streams` are (stream-match group, stream id) pairs; all of `memory` must lie in one GiB.
fn smmu_bank(cb_index: usize, streams: &[(usize, u32)], memory: &[usize]) -> Result<(), &'static str> {
    use crate::{frame::phys, mem};
    let idr1 = r(SMMU + 0x24);
    let ncb = (idr1 & 0xFF) as usize;
    let page = if idr1 >> 31 != 0 { 0x10000 } else { 0x1000 };
    let numpage = 1usize << ((idr1 >> 28 & 7) + 1);
    let cb = SMMU + numpage * page + cb_index * page;
    crate::kprintln!("[gpu] SMMU IDR1 {idr1:#x}: {ncb} context banks, page {page:#x}, {numpage} global pages: context bank {cb_index} at {cb:#x}");
    if cb_index >= ncb {
        return Err("no such SMMU context bank");
    }
    // the page table: level 1 (4 entries), and a level 2 table (the 2 MiB blocks) for each GiB the memory touches
    let tables = mem::alloc_contig(5, mem::OWNER_KERNEL).ok_or("no memory for the page table")?;
    phys::zero(tables, 5 * 4096);
    let l1 = tables;
    for &addr in memory {
        if addr >> 32 != 0 {
            return Err("the memory is above 4 GiB");
        }
        let l2 = tables + 4096 * (1 + (addr >> 30 & 3));
        phys::write_u64(l1 + 8 * (addr >> 30 & 3), l2 as u64 | 3); // table descriptor
        // block descriptor: valid block, attribute 0, unprivileged access allowed (the masters are not privileged), inner shareable, access flag
        phys::write_u64(l2 + 8 * (addr >> 21 & 511), (addr & !0x1F_FFFF) as u64 | 1 | 1 << 6 | 3 << 8 | 1 << 10);
    }
    crate::cache::clean(tables, 5 * 4096);
    // the context bank's configuration, then the stream mapping
    w(SMMU + 0x1000 + 4 * cb_index, 1 << 16); // CBAR: stage 1 translation, stage 2 bypass
    w(SMMU + 0x1800 + 4 * cb_index, 1); // CBA2R: AArch64
    w(cb + 0x30, 32 | 3 << 12 | 1 << 23); // TCR: T0SZ 32, inner shareable, non-cacheable walks, 4 KiB granule, TTBR1 off
    w(cb + 0x10, 2 | 1 << 4 | 7 << 15); // TCR2: 40-bit output, 64-bit, sign-extension bit "upstream" (else bit 31 of 0xC...... picks the disabled TTBR1)
    w(cb + 0x20, l1 as u32);
    w(cb + 0x24, (l1 >> 32) as u32);
    w(cb + 0x38, 0x44); // MAIR0: attribute 0 normal, non-cacheable
    w(cb + 0x34, 0);
    w(cb + 0x618, 0); // TLBIALL
    w(cb + 0x7F0, 0);
    w(cb, 1 << 6 | 1 << 5 | 1 << 2 | 1 << 1 | 1); // SCTLR: fault reporting, access flag, TRE, MMU on
    for &(grp, sid) in streams {
        w(SMMU + 0x800 + 4 * grp, 1 << 31 | sid); // SMR: valid, id, mask 0
        w(SMMU + 0xC00 + 4 * grp, cb_index as u32); // S2CR: translation through the context bank
    }
    w(SMMU + SMMU_STLBIALL, 0);
    w(SMMU + SMMU_STLBGSYNC, 0);
    let synced = micros_wait(|| r(SMMU + SMMU_STLBGSTATUS) & 1 == 0, 1000);
    crate::kprintln!("[gpu] SMMU: context bank {cb_index} SCTLR {:#x} TTBR0 {:#x} TCR {:#x} (sync {})", r(cb), r(cb + 0x20), r(cb + 0x30), if synced { "done" } else { "timed out" });
    Ok(())
}

fn gmu_context_bank(a: usize, b: usize) -> Result<(), &'static str> {
    smmu_bank(3, &[(3, 4), (4, 5)], &[a, b])
}

/// Stage 2b: the GMU's boot (`a6xx_gmu_fw_start`): its SMMU streams to bypass, memory for its HFI table and log, the registers Linux sets before
/// the start, the M3 out of reset, and the wait for the firmware's "initialised" word. The GX domain and the HFI messages are not touched.
fn stage2b() -> Result<(), &'static str> {
    use crate::{frame::phys, mem};
    let pages = HFI_PAGES + LOG_PAGES;
    let pa = mem::alloc_contig(pages, mem::OWNER_KERNEL).ok_or("no memory for the GMU")?;
    let dbg = mem::alloc_contig(7, mem::OWNER_KERNEL).ok_or("no memory for the GMU's debug region")?;
    DEBUG_PA.store(dbg, core::sync::atomic::Ordering::Relaxed);
    gmu_context_bank(pa, dbg)?;
    if pa as u64 + (pages * 4096) as u64 > 1 << 32 {
        return Err("the GMU's memory is above 4 GiB");
    }
    let (hfi, log) = (pa as u32, (pa + HFI_PAGES * 4096) as u32);
    phys::zero(pa, pages * 4096);
    hfi_init(pa);
    crate::cache::clean(pa, pages * 4096);
    crate::kprintln!("[gpu] GMU memory: HFI table {hfi:#x} ({} KiB), log {log:#x} (4 KiB)", HFI_PAGES * 4);

    gmu_w(0x1F9CC, 1); // GMU_GENERAL_7: keep the TCM contents through power collapse
    // a6xx_rpmh_start: wake the GPU's RSC
    gmu_w(GMU_RSCC_CONTROL_REQ, 2);
    if !micros_wait(|| gmu(GMU_RSCC_CONTROL_ACK) & 2 != 0, 10_000) {
        return Err("the GPU RSC did not wake");
    }
    if !micros_wait(|| r(RSCC + RSCC_SEQ_BUSY_DRV0 * 4) == 0, 10_000) {
        return Err("the RSC sequence is stuck waking the GPU");
    }
    gmu_w(GMU_RSCC_CONTROL_REQ, 0);
    crate::kprintln!("[gpu] RSC awake");
    gmu_w(GMU_CM3_FW_INIT_RESULT, 0);
    gmu_w(GMU_CM3_BOOT_CONFIG, 2);
    gmu_w(GMU_HFI_QTBL_ADDR, hfi);
    gmu_w(GMU_HFI_QTBL_INFO, 1);
    gmu_w(GMU_AHB_FENCE_RANGE_0, 1 << 31 | 0xA << 18 | 0xA0);
    gmu_w(GMU_CM3_CFG, 0x4052);
    // the GMU's chip id word: major.minor in the upper half as the chip id has them, minor and patch packed in four bits each below
    let chip = CHIP_ID & 0xFFFF_0000 | (CHIP_ID << 4) & 0xF000 | (CHIP_ID << 8) & 0x0F00;
    gmu_w(GMU_HFI_SFR_ADDR, chip);
    gmu_w(GMU_PWR_COL_CP_MSG, log | (LOG_PAGES as u32 - 1));
    // a6xx_gmu_power_config, idle level "active": no collapse, the RPMh client on
    gmu_w(GMU_SYS_BUS_CONFIG, 1);
    gmu_w(GMU_ICACHE_CONFIG, 1);
    gmu_w(GMU_DCACHE_CONFIG, 1);
    gmu_w(GMU_PWR_COL_INTER_FRAME_CTRL, 0x09C4_0400);
    gmu_w(GMU_RPMH_CTRL, gmu(GMU_RPMH_CTRL) | 1 | 1 << 4 | 1 << 8 | 1 << 9 | 1 << 10 | 1 << 11);
    // a6xx_gmu_start
    let v = gmu(GMU_CM3_DTCM_START + 0xFF8);
    let (mask, ok) = if v <= 0x2001_0004 { (0xFFFF_FFFF, 0xBABE_FACE) } else { (0x1FF, 0x100) };
    crate::kprintln!("[gpu] firmware version word {v:#x}: waiting for {ok:#x}");
    gmu_w(GMU_CM3_SYSRESET, 1);
    gmu_w(GMU_PWR_COL_CP_RESP, 0);
    gmu_w(GMU_CM3_SYSRESET, 0);
    let up = micros_wait(|| gmu(GMU_CM3_FW_INIT_RESULT) & mask == ok, 100_000);
    crate::cache::invalidate(phys::va(pa), pages * 4096);
    crate::kprintln!("[gpu] GMU {}: FW_INIT_RESULT {:#x}, BOOT_CONFIG {:#x}, CM3_CFG {:#x}, SYSRESET {:#x}", if up { "FIRMWARE IS UP" } else { "firmware did not initialise" }, gmu(GMU_CM3_FW_INIT_RESULT), gmu(GMU_CM3_BOOT_CONFIG), gmu(GMU_CM3_CFG), gmu(GMU_CM3_SYSRESET));
    crate::kprintln!("[gpu] GMU interrupt status {:#x}, CX busy {:#x}, GENERAL_7 {:#x}, SPTPRAC {:#x}; log words {:#x} {:#x} {:#x} {:#x}", gmu(GMU_AO_HOST_INTERRUPT_STATUS), gmu(GMU_AO_GPU_CX_BUSY_STATUS), gmu(GMU_GENERAL_7), gmu(GMU_SPTPRAC_PWR_CLK_STATUS), phys::read_u32(log as usize), phys::read_u32(log as usize + 4), phys::read_u32(log as usize + 8), phys::read_u32(log as usize + 12));
    if !up {
        return Err("the GMU firmware did not report initialised");
    }
    stage3(pa)
}

use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
static DEBUG_PA: AtomicUsize = AtomicUsize::new(0);

// ---- stage 3: HFI, the GX domain and the GMU's boot messages --------------------------------------------------------------------------------

const GMU_HFI_CTRL_STATUS: usize = 0x1F980;
const GMU_HFI_CTRL_INIT: usize = 0x1F986;
const GMU_GMU2HOST_INTR_CLR: usize = 0x1F991;
const GMU_GMU2HOST_INTR_INFO: usize = 0x1F992;
const GMU_HOST2GMU_INTR_SET: usize = 0x1F994;
const GMU_GX_SPTPRAC_POWER_CONTROL: usize = 0x1A881;
const GMU_BOOT_SLUMBER_OPTION: usize = 0x1CBF8;
const GMU_GX_VOTE_IDX: usize = 0x1CBF9;
const GMU_MX_VOTE_IDX: usize = 0x1CBFA;
/// The out-of-band request for "boot slumber" (legacy GMUs): the request bit, the acknowledge bit.
const OOB_BOOT_SLUMBER: (u32, u32) = (22, 30);

/// The GPU's and the GMU's frequencies in Hz, "off" first (`a6xx_gmu_build_freq_table`), and their RPMh levels (`sdm845.dtsi`'s OPP tables).
const GPU_FREQS: [(u32, u32); 8] = [(0, 0), (257_000_000, 64), (342_000_000, 128), (414_000_000, 192), (520_000_000, 256), (596_000_000, 320), (675_000_000, 384), (710_000_000, 416)];
const GMU_FREQS: [(u32, u32); 3] = [(0, 0), (200_000_000, 48), (400_000_000, 128)];

const HFI_MSG_INIT: u32 = 0;
const HFI_MSG_FW_VERSION: u32 = 1;
const HFI_MSG_BW_TABLE: u32 = 3;
const HFI_MSG_PERF_TABLE: u32 = 4;
const HFI_MSG_TEST: u32 = 5;
const HFI_QUEUE_BYTES: usize = 4096;

fn hfi_w(pa: usize, dword: usize, v: u32) {
    crate::frame::phys::write_u32(pa + 4 * dword, v);
}

fn hfi_r(pa: usize, dword: usize) -> u32 {
    crate::frame::phys::read_u32(pa + 4 * dword)
}

/// `a6xx_hfi_init`: the queue table header, then the command queue's header (queue 0, data at +4 KiB) and the response queue's (queue 1, +8 KiB).
fn hfi_init(pa: usize) {
    let table = 6 + 2 * 12; // header words plus two 12-word queue headers
    for (i, v) in [0u32, table as u32, 6, 12, 2, 2].into_iter().enumerate() {
        hfi_w(pa, i, v);
    }
    for (q, id) in [(0usize, 0u32), (1, 4)] {
        let h = 6 + 12 * q;
        let iova = (pa + HFI_QUEUE_BYTES * (1 + q)) as u32;
        for (i, v) in [1u32, iova, 10 << 8 | id, (HFI_QUEUE_BYTES / 4) as u32, 0, 0, 1, 1, 1, 0, 0, 0].into_iter().enumerate() {
            hfi_w(pa, h + i, v); // status, iova, type, size, msg_size, dropped, rx_wm, tx_wm, rx_request, tx_request, read, write
        }
    }
}

/// Send one message on the command queue and wait for its acknowledgement on the response queue (`a6xx_hfi_send_msg`, `a6xx_hfi_wait_for_ack`).
fn hfi_send(pa: usize, seq: &mut u32, id: u32, body: &mut [u32]) -> Result<[u32; 4], &'static str> {
    use crate::cache;
    *seq = *seq % 0xFFF + 1;
    body[0] = *seq << 20 | (body.len() as u32) << 8 | id;
    let (h0, d0) = (pa + 4 * 6, pa + HFI_QUEUE_BYTES);
    let size = HFI_QUEUE_BYTES / 4;
    let mut idx = hfi_r(pa, 6 + 11) as usize;
    for &v in body.iter() {
        crate::frame::phys::write_u32(d0 + 4 * idx, v);
        idx = (idx + 1) % size;
    }
    hfi_w(pa, 6 + 11, idx as u32);
    cache::clean(pa, 3 * 4096);
    let _ = h0;
    gmu_w(GMU_HOST2GMU_INTR_SET, 1);
    if !micros_wait(|| gmu(GMU_GMU2HOST_INTR_INFO) & 1 != 0, 5_000) {
        return Err("no response from the GMU");
    }
    gmu_w(GMU_GMU2HOST_INTR_CLR, 1);
    cache::invalidate(pa, 3 * 4096);
    let (rh, rd) = (6 + 12, pa + 2 * HFI_QUEUE_BYTES);
    loop {
        let (rd_i, wr_i) = (hfi_r(pa, rh + 10) as usize, hfi_r(pa, rh + 11) as usize);
        if rd_i == wr_i {
            return Err("the response queue is empty");
        }
        let word = |k: usize| crate::frame::phys::read_u32(rd + 4 * ((rd_i + k) % size));
        let n = (word(0) >> 8 & 0xFF) as usize;
        if n == 0 || n > 19 {
            return Err("a malformed response");
        }
        let (kind, ret_header, error) = (word(0) & 0xFF, word(1), word(2));
        let payload = [word(3), word(4), word(5), word(6)];
        hfi_w(pa, rh + 10, ((rd_i + n) % size) as u32);
        cache::clean(pa + 4 * rh, 48);
        if kind == 100 {
            crate::kprintln!("[gpu] GMU firmware error {}", word(1));
            continue;
        }
        if ret_header >> 20 != *seq {
            crate::kprintln!("[gpu] (response for message {} while waiting for {})", ret_header >> 20, *seq);
            continue;
        }
        if error != 0 {
            crate::kprintln!("[gpu] message {id} returned error {error}");
            return Err("the GMU refused a message");
        }
        return Ok(payload);
    }
}

/// A vote word for each frequency from the RPMh level lists (`a6xx_gmu_rpmh_arc_votes_init`): primary list `lvl`, secondary the MX list.
fn arc_votes(freqs: &[(u32, u32)], lvl: &[u8], votes: &mut [u32]) -> Result<(), &'static str> {
    let (mut pri, mut sec) = ([0u16; 16], [0u16; 16]);
    let (np, mut ns) = (super::rpmh::aux_u16(lvl, &mut pri).min(16), 0);
    for name in [&b"gmxc.lvl"[..], b"mx.lvl"] {
        ns = super::rpmh::aux_u16(name, &mut sec).min(16);
        if ns != 0 {
            break;
        }
    }
    crate::kprintln!("[gpu] RPMh levels {}: {:?}; MX: {:?}", core::str::from_utf8(lvl).unwrap_or("?"), &pri[..np], &sec[..ns]);
    if np == 0 || ns == 0 {
        return Err("the command database has no level list");
    }
    for (i, &(_, level)) in freqs.iter().enumerate() {
        let pindex = pri[..np].iter().position(|&p| p as u32 >= level).ok_or("a level is not in the RPMh list")?;
        let mut sindex = 0;
        for (j, &s) in sec[..ns].iter().enumerate() {
            if s as u32 >= level {
                sindex = j;
                break;
            } else if s != 0 {
                sindex = j;
            }
        }
        votes[i] = (pri[pindex] as u32) << 16 | (sindex as u32) << 8 | pindex as u32;
    }
    Ok(())
}

fn oob_set(bits: (u32, u32)) -> bool {
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << bits.0);
    let ok = micros_wait(|| gmu(GMU_GMU2HOST_INTR_INFO) & 1 << bits.1 != 0, 10_000);
    gmu_w(GMU_GMU2HOST_INTR_CLR, 1 << bits.1);
    ok
}

/// Stage 3: with the firmware up, `a6xx_gmu_fw_start`'s remainder and the HFI exchange of `a6xx_hfi_start_v1`: the GX and MX level votes, the boot-slumber
/// request (the GMU powers the GX domain), the SPTP power rail, the queue start, then init, version, performance table, bandwidth table and test messages.
fn stage3(pa: usize) -> Result<(), &'static str> {
    let (mut gx, mut cx) = ([0u32; 8], [0u32; 3]);
    arc_votes(&GPU_FREQS, b"gfx.lvl", &mut gx)?;
    arc_votes(&GMU_FREQS, b"cx.lvl", &mut cx)?;
    crate::kprintln!("[gpu] GX votes {gx:x?} CX votes {cx:x?}");
    // a6xx_gmu_gfx_rail_on
    let top = gx[GPU_FREQS.len() - 1];
    gmu_w(GMU_BOOT_SLUMBER_OPTION, 0);
    gmu_w(GMU_GX_VOTE_IDX, top & 0xFF);
    gmu_w(GMU_MX_VOTE_IDX, top >> 8 & 0xFF);
    crate::kprintln!("[gpu] asking the GMU to power the GX domain (boot slumber)");
    if !oob_set(OOB_BOOT_SLUMBER) {
        crate::kprintln!("[gpu] boot slumber: no acknowledgement; interrupt info {:#x}, SPTPRAC {:#x}", gmu(GMU_GMU2HOST_INTR_INFO), gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
        return Err("the GMU did not acknowledge boot slumber");
    }
    crate::kprintln!("[gpu] boot slumber acknowledged; SPTPRAC status {:#x}", gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
    // a6xx_sptprac_enable (legacy)
    gmu_w(GMU_GX_SPTPRAC_POWER_CONTROL, 0x77_8000);
    let sp = micros_wait(|| gmu(GMU_SPTPRAC_PWR_CLK_STATUS) & 0x38 == 0x28, 100);
    crate::kprintln!("[gpu] SPTPRAC {} (status {:#x})", if sp { "on" } else { "did not come on" }, gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
    // a6xx_gmu_hfi_start
    crate::kprintln!("[gpu] reading HFI_CTRL_STATUS ({:#x})", GPU + GMU_HFI_CTRL_STATUS * 4);
    crate::kprintln!("[gpu] HFI_CTRL_STATUS = {:#x}; writing HFI_CTRL_INIT", gmu(GMU_HFI_CTRL_STATUS));
    gmu_w(GMU_HFI_CTRL_INIT, 1);
    crate::kprintln!("[gpu] HFI_CTRL_INIT written");
    if !micros_wait(|| gmu(GMU_HFI_CTRL_STATUS) & 1 != 0, 200_000) {
        let cb = SMMU + 8 * 0x1000 + 3 * 0x1000;
        crate::kprintln!("[gpu] HFI start failed: CTRL_STATUS {:#x}, GMU2HOST info {:#x}, SPTPRAC {:#x}, FW_INIT_RESULT {:#x}", gmu(GMU_HFI_CTRL_STATUS), gmu(GMU_GMU2HOST_INTR_INFO), gmu(GMU_SPTPRAC_PWR_CLK_STATUS), gmu(GMU_CM3_FW_INIT_RESULT));
        crate::kprintln!("[gpu] SMMU: GFSR {:#x} GFSYNR0 {:#x}, context bank 3 FSR {:#x} FSYNR0 {:#x} FAR {:#x}", r(SMMU + 0x48), r(SMMU + 0x50), r(cb + 0x58), r(cb + 0x68), r(cb + 0x60));
        crate::kprintln!("[gpu] HFI table in memory: {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}; queue 0 header {:#x} {:#x} {:#x} {:#x}", hfi_r(pa, 0), hfi_r(pa, 1), hfi_r(pa, 2), hfi_r(pa, 3), hfi_r(pa, 4), hfi_r(pa, 5), hfi_r(pa, 6), hfi_r(pa, 7), hfi_r(pa, 8), hfi_r(pa, 9));
        return Err("the HFI queues did not start");
    }
    crate::kprintln!("[gpu] HFI queues started");
    let mut seq = 0;
    let dbg = DEBUG_PA.load(Ordering::Relaxed) as u32;
    hfi_send(pa, &mut seq, HFI_MSG_INIT, &mut [0, 0, dbg, 7 * 4096, 1])?; // seg_id 0, debug buffer, boot state: cold
    crate::kprintln!("[gpu] HFI: init acknowledged");
    let v = hfi_send(pa, &mut seq, HFI_MSG_FW_VERSION, &mut [0, 1 << 28 | 1 << 19 | 1 << 17])?;
    crate::kprintln!("[gpu] HFI: firmware version {:#x}", v[0]);
    let mut perf = [0u32; 3 + 32 + 8];
    perf[1] = GPU_FREQS.len() as u32;
    perf[2] = GMU_FREQS.len() as u32;
    for (i, &(hz, _)) in GPU_FREQS.iter().enumerate() {
        perf[3 + 2 * i] = gx[i];
        perf[4 + 2 * i] = hz / 1000;
    }
    for (i, &(hz, _)) in GMU_FREQS.iter().enumerate() {
        perf[35 + 2 * i] = cx[i];
        perf[36 + 2 * i] = hz / 1000;
    }
    hfi_send(pa, &mut seq, HFI_MSG_PERF_TABLE, &mut perf)?;
    crate::kprintln!("[gpu] HFI: performance table acknowledged");
    // a6xx_build_bw_table: one "off" level (the 630's GMU does no bus scaling)
    let mut bw = [0u32; 160];
    bw[1] = 1; // bw_level_num
    bw[2] = 3; // cnoc_cmds_num
    bw[3] = 3; // ddr_cmds_num
    bw[4] = 0x05; // cnoc_wait_bitmask
    bw[5] = 0x07; // ddr_wait_bitmask
    bw[6..9].copy_from_slice(&[0x50034, 0x5007C, 0x5004C]); // cnoc_cmds_addrs[6]
    bw[12..15].copy_from_slice(&[0x4000_0000, 0, 0x4000_0000]); // cnoc_cmds_data[0]
    bw[18..21].copy_from_slice(&[0x6000_0001, 0x2000_0001, 0x6000_0001]); // cnoc_cmds_data[1]
    bw[24..27].copy_from_slice(&[0x50000, 0x5005C, 0x5000C]); // ddr_cmds_addrs[8]
    bw[32..35].copy_from_slice(&[0x4000_0000; 3]); // ddr_cmds_data[0]
    hfi_send(pa, &mut seq, HFI_MSG_BW_TABLE, &mut bw)?;
    crate::kprintln!("[gpu] HFI: bandwidth table acknowledged");
    let _ = hfi_send(pa, &mut seq, HFI_MSG_TEST, &mut [0]);
    crate::kprintln!("[gpu] stage 3 done: GX powered by the GMU, SPTPRAC status {:#x}", gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
    let r = stage4a();
    // the GMU leaves its special boot mode (a6xx_hw_init's last step) whatever happened
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_BOOT_SLUMBER.1);
    r
}

// ---- stage 4a: the GPU's own registers -------------------------------------------------------------------------------------------------------

/// The out-of-band request that keeps the GPU powered while the host touches it: request bit, acknowledge bit (cleared by writing the acknowledge bit).
const OOB_GPU_SET: (u32, u32) = (16, 24);

fn gpu_reg(reg: usize) -> usize {
    GPU + reg * 4
}

/// Read a GPU register, logging the access first (a hang leaves this line as the last one).
fn gpu_read_logged(name: &str, reg: usize) -> u32 {
    crate::kprintln!("[gpu] reading {name} ({:#x})", gpu_reg(reg));
    let v = r(gpu_reg(reg));
    crate::kprintln!("[gpu] {name} = {v:#x}");
    v
}

/// Stage 4a: with GX powered and the GMU told to keep it on, read the GPU's status registers and clear what Linux clears first (the GBIF halts and
/// the secure-video trust window). Nothing is started: the CP's microcode and the ringbuffer need the GPU's own SMMU context bank (4b).
const GMU_DCVS_ACK_OPTION: usize = 0x1CBFC;
const GMU_DCVS_PERF_SETTING: usize = 0x1CBFD;
const GMU_DCVS_BW_SETTING: usize = 0x1CBFE;
const GMU_DCVS_RETURN: usize = 0x1CBFF;
/// The out-of-band request for a new performance level (`GMU_OOB_DCVS_SET`): the request bit and the acknowledge bit (which is also cleared to finish).
const OOB_DCVS_SET: (u32, u32) = (23, 31);

/// `a6xx_gmu_set_freq` for a legacy GMU: ask for GPU performance level `index` (an index into `GPU_FREQS`) and let the firmware choose the memory bandwidth vote
/// (an invalid index, 0xff). The GMU raises the GX rail and the GPU clock itself.
fn set_perf(index: usize) {
    gmu_w(GMU_DCVS_ACK_OPTION, 0);
    gmu_w(GMU_DCVS_PERF_SETTING, 3 << 28 | index as u32);
    gmu_w(GMU_DCVS_BW_SETTING, 0xFF);
    let ok = oob_set(OOB_DCVS_SET);
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_DCVS_SET.1);
    crate::kprintln!("[gpu] performance level {index} ({} MHz) asked for: {}; the GMU answers {}", GPU_FREQS[index].0 / 1_000_000, if ok { "acknowledged" } else { "NOT acknowledged" }, gmu(GMU_DCVS_RETURN));
}

fn stage4a() -> Result<(), &'static str> {
    if !oob_set(OOB_GPU_SET) {
        return Err("the GMU did not acknowledge GPU_SET");
    }
    crate::kprintln!("[gpu] GMU keeps the GPU on (GPU_SET acknowledged)");
    if option_env!("FAJITA_GPU_NOFREQ").is_none() {
        set_perf(GPU_FREQS.len() - 1);
    }
    let status = gpu_read_logged("RBBM_STATUS", 0x210);
    gpu_read_logged("RBBM_STATUS3", 0x213);
    gpu_read_logged("RBBM_INT_0_STATUS", 0x201);
    gpu_read_logged("CP_SQE_CNTL", 0x808);
    gpu_read_logged("CP_HW_FAULT", 0x821);
    gpu_read_logged("CP_STATUS_1", 0x825);
    gpu_read_logged("RBBM_SECVID_TRUST_CNTL", 0xF400);
    // Linux's first writes (a6xx hw_init): the secure-video trust window off. (The GBIF halts are for A640 and later: the A630 has the older VBIF, and
    // its block is not there: reading GBIF_HALT hung the bus.)
    for (name, reg) in [("RBBM_SECVID_TSB_CNTL", 0xF803usize)] {
        crate::kprintln!("[gpu] writing 0 to {name}");
        w(gpu_reg(reg), 0);
        let _ = r(gpu_reg(reg));
    }
    crate::kprintln!("[gpu] stage 4a done: the GPU answers (RBBM_STATUS {status:#x})");
    let r = stage4b();
    // (a service keeps the GMU's "GPU_SET" request: the GPU stays powered for the driver that now owns the ring)
    if !(KEEP.load(Ordering::Relaxed) && r.is_ok()) {
        gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_GPU_SET.1);
    }
    r
}

/// Run the whole bring-up for a driver task and leave the GPU on: the ring the CP reads (its first `wptr` dwords are consumed), and the scratch page
/// after it (`ring + RING_BYTES`; the kernel's own self-test used its first 16 bytes), both inside the 2 MiB the GPU's SMMU context bank maps.
pub struct Gpu {
    pub ring: usize,
    pub wptr: u32,
}

/// The page of GPU registers holding CP_RB_RPTR (+0x18) and CP_RB_WPTR (+0x1C).
pub const REGS_PAGE: usize = 0x0500_2000;
/// The GPU's SMMU context bank 0 (`smmu_bank`: SMMU + 8 pages of 4 KiB).
pub const CB0_PAGE: usize = SMMU + 8 * 0x1000;
pub const RING_DWORDS: u32 = (RING_BYTES / 4) as u32;
/// A drawing surface after the scratch page (the driver's 2D fill tests): 64 KiB, which the GPU's context bank maps with the ring.
pub const SURFACE_PAGES: usize = 16;

static KEEP: AtomicBool = AtomicBool::new(false);
static RING_PA: AtomicUsize = AtomicUsize::new(0);
static WPTR: AtomicUsize = AtomicUsize::new(0);

/// Memory the GPU may also reach (the display's buffers): (physical address, length), mapped one to one in its context bank.
static EXTRA: [AtomicUsize; 8] = [const { AtomicUsize::new(0) }; 8];

pub fn service(extra: &[(usize, usize)]) -> Result<Gpu, &'static str> {
    for (i, &(pa, len)) in extra.iter().take(4).enumerate() {
        EXTRA[2 * i].store(pa, Ordering::Relaxed);
        EXTRA[2 * i + 1].store(len, Ordering::Relaxed);
    }
    KEEP.store(true, Ordering::Relaxed);
    probe()?;
    match RING_PA.load(Ordering::Relaxed) {
        0 => Err("the GPU did not report its ring"),
        ring => Ok(Gpu { ring, wptr: WPTR.load(Ordering::Relaxed) as u32 }),
    }
}

// ---- stage 4b: microcode, ringbuffer, CP start -------------------------------------------------------------------------------------------

fn gpu_w(reg: usize, v: u32) {
    w(gpu_reg(reg), v)
}

fn gpu_w64(reg: usize, v: u64) {
    gpu_w(reg, v as u32);
    gpu_w(reg + 1, (v >> 32) as u32);
}

/// A type-7 packet header (`pkt7_hdr`): opcode and dword count, each with its odd-parity bit.
fn pkt7(opcode: u32, count: u32) -> u32 {
    let parity = |v: u32| (!v.count_ones() & 1) as u32;
    0x7000_0000 | count & 0x3FFF | parity(count) << 15 | (opcode & 0x7F) << 16 | parity(opcode) << 23
}

const CP_ME_INIT: u32 = 72;
const CP_SET_SECURE_MODE: u32 = 102;
const RING_BYTES: usize = 32768;

/// Stage 4b: the GPU's SMMU context bank, the CP's microcode in memory, the setup registers `hw_init` writes before the CP starts (the clock-gating,
/// access-protection and UBWC tables are left out: not needed to run commands), the ringbuffer, and the CP's first packet (`CP_ME_INIT`).
/// The GPU is still in secure mode: the zap shader is the next step.
fn stage4b() -> Result<(), &'static str> {
    use crate::{frame::phys, mem};
    if SQE_FW.len() < 4096 {
        return Err("no CP microcode in this build");
    }
    let ucode = &SQE_FW[4..]; // (`adreno_fw_create_bo`: the first dword is not part of the image)
    let ucode_pages = ucode.len().div_ceil(4096);
    let ring_pages = RING_BYTES / 4096;
    let total = ucode_pages + ring_pages + 1 + SURFACE_PAGES;
    let pa = mem::alloc_contig(total, mem::OWNER_KERNEL).ok_or("no memory for the GPU")?;
    let (sqe, ring, scratch) = (pa, pa + ucode_pages * 4096, pa + (ucode_pages + ring_pages) * 4096);
    phys::zero(pa, total * 4096);
    phys::copy_to(sqe, ucode);
    let v0 = u32::from_le_bytes([ucode[0], ucode[1], ucode[2], ucode[3]]);
    let v2 = u32::from_le_bytes([ucode[8], ucode[9], ucode[10], ucode[11]]);
    let ok = (v0 & 0xF == 0xA && v2 & 0xF >= 1) || v0 & 0xFFF >= 0x190;
    crate::kprintln!("[gpu] CP microcode: {} bytes at {sqe:#x}, version word {v0:#x} (patched or >= 1.90: {})", ucode.len(), if ok { "yes" } else { "NO" });
    if !ok {
        return Err("the CP microcode is too old");
    }
    crate::cache::clean(pa, total * 4096);
    // the GPU's stream 0 (user), through its own context bank 0
    let mut blocks = [0usize; 32];
    let mut n = 0;
    for a in [sqe, ring, pa + total * 4096 - 1] {
        blocks[n] = a;
        n += 1;
    }
    for i in 0..4 {
        let (at, len) = (EXTRA[2 * i].load(Ordering::Relaxed), EXTRA[2 * i + 1].load(Ordering::Relaxed));
        let mut a = at;
        while len != 0 && a < at + len && n < blocks.len() {
            blocks[n] = a;
            n += 1;
            a += 2 << 20;
        }
        if len != 0 && n < blocks.len() {
            blocks[n] = at + len - 1;
            n += 1;
        }
    }
    smmu_bank(0, &[(0, 0)], &blocks[..n])?;
    // a6xx hw_init, the parts a command needs
    for reg in [0x842usize, 0xC01, 0x8601, 0x8E05, 0x9E01, 0xBE05, 0xA601, 0x9601, 0xE00, 0xAE01, 0xB601, 0xF810] {
        gpu_w(reg, 1); // 64-bit addressing for every block
    }
    gpu_w(0x10, 3); // RBBM_VBIF_CLIENT_QOS_CNTL
    gpu_w(0x302A, 9); // VBIF_GATE_OFF_WRREQ_EN (A630)
    gpu_w(0x50B, 0xFFFF_FFFF); // RBBM_PERFCTR_GPU_BUSY_MASKED
    gpu_w64(0xE05, 0x0001_FFFF_FFFF_FFC0); // UCHE_WRITE_RANGE_MAX
    gpu_w64(0xE09, 0x0001_FFFF_FFFF_F000); // UCHE_TRAP_BASE
    gpu_w64(0xE07, 0x0001_FFFF_FFFF_F000); // UCHE_WRITE_THRU_BASE
    gpu_w64(0xE0B, 0x10_0000); // UCHE_GMEM_RANGE_MIN: GMEM at 1 MiB ...
    gpu_w64(0xE0D, 0x10_0000 + 0x10_0000 - 1); // ... 1 MiB of it (the 630's)
    gpu_w(0xE18, 0x804); // UCHE_FILTER_CNTL
    gpu_w(0xE17, 4); // UCHE_CACHE_WAYS
    gpu_w(0x8C2, 0x010000C0); // CP_ROQ_THRESHOLDS_2
    gpu_w(0x8C1, 0x8040362C); // CP_ROQ_THRESHOLDS_1
    gpu_w(0x8C3, 128); // CP_MEM_POOL_SIZE
    gpu_w(0x9E00, 0x0018_0000); // PC_DBG_ECO_CNTL: the 630's primitive FIFO threshold
    gpu_w(0x98D, 1); // CP_AHB_CNTL: default slave response "error"
    gpu_w(0x500, 1); // RBBM_PERFCTR_CNTL
    gpu_w(0x1F, 1 << 30 | 0x1F_FFFF); // RBBM_INTERFACE_HANG_INT_CNTL
    gpu_w(0xE19, 1 << 7 | 1); // UCHE_CLIENT_PF
    gpu_w(0x38, 0); // RBBM_INT_0_MASK: no interrupts (this stage polls)
    crate::kprintln!("[gpu] GPU setup registers written");
    gpu_w64(0x830, sqe as u64); // CP_SQE_INSTR_BASE
    gpu_w64(0x800, ring as u64); // CP_RB_BASE
    gpu_w(0x802, 12 | 2 << 8 | 0x0800_0000); // CP_RB_CNTL: 32 KiB, 32-byte blocks, no read-pointer write-back
    crate::kprintln!("[gpu] ring {ring:#x}, scratch {scratch:#x}; starting the CP's SQE");
    gpu_w(0x808, 1); // CP_SQE_CNTL: run
    // CP_ME_INIT
    let init = [pkt7(CP_ME_INIT, 8), 0x2F, 3, 0x2000_0000, 0, 0, 0, 0, 0];
    for (i, v) in init.into_iter().enumerate() {
        phys::write_u32(ring + 4 * i, v);
    }
    crate::cache::clean(ring, 4096);
    gpu_w(0x807, init.len() as u32); // CP_RB_WPTR
    let done = micros_wait(|| r(gpu_reg(0x806)) == init.len() as u32, 100_000);
    crate::kprintln!("[gpu] CP_ME_INIT {}: RPTR {} WPTR {}, RBBM_STATUS {:#x}, INT_0_STATUS {:#x}, CP_HW_FAULT {:#x}, CP_STATUS_1 {:#x}", if done { "consumed" } else { "NOT consumed" }, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0x210)), r(gpu_reg(0x201)), r(gpu_reg(0x821)), r(gpu_reg(0x825)));
    if !done {
        return Err("the CP did not consume its first packet");
    }
    zap_shader()?;
    // the CP leaves secure mode (`hw_init`: CP_SET_SECURE_MODE 0, flush, idle)
    let at = init.len();
    for (i, v) in [pkt7(CP_SET_SECURE_MODE, 1), 0].into_iter().enumerate() {
        phys::write_u32(ring + 4 * (at + i), v);
    }
    crate::cache::clean(ring, 4096);
    gpu_w(0x807, (at + 2) as u32);
    let done = micros_wait(|| r(gpu_reg(0x806)) == (at + 2) as u32, 100_000);
    crate::kprintln!("[gpu] CP_SET_SECURE_MODE 0 {}: RPTR {} WPTR {}, RBBM_SECVID_TRUST_CNTL {:#x}, RBBM_STATUS {:#x}, CP_HW_FAULT {:#x}", if done { "consumed" } else { "NOT consumed" }, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0xF400)), r(gpu_reg(0x210)), r(gpu_reg(0x821)));
    if !done {
        return Err("the CP did not leave secure mode");
    }
    // the first real work: the CP writes a word into memory (CP_MEM_WRITE: address low, address high, data), and the host reads it back
    const CP_MEM_WRITE: u32 = 61;
    const MAGIC: u32 = 0xC0FF_EE42;
    let at = at + 2;
    // then the fence Linux uses: CP_EVENT_WRITE with CACHE_FLUSH_TS (flush the GPU's caches, then write the value), to the next word
    const CP_EVENT_WRITE: u32 = 70;
    const CACHE_FLUSH_TS: u32 = 4;
    const FENCE: u32 = 0x1234_5678;
    let fence_at = scratch + 8;
    let cmds = [pkt7(CP_MEM_WRITE, 3), scratch as u32, (scratch >> 32) as u32, MAGIC, pkt7(CP_EVENT_WRITE, 4), CACHE_FLUSH_TS, fence_at as u32, (fence_at >> 32) as u32, FENCE];
    for (i, v) in cmds.into_iter().enumerate() {
        phys::write_u32(ring + 4 * (at + i), v);
    }
    crate::cache::clean(ring, 4096);
    gpu_w(0x807, (at + cmds.len()) as u32);
    let done = micros_wait(|| r(gpu_reg(0x806)) == (at + cmds.len()) as u32, 100_000);
    let mut got = (0, 0);
    micros_wait(|| {
        crate::cache::invalidate(scratch, 4096);
        got = (phys::read_u32(scratch), phys::read_u32(fence_at));
        got.1 == FENCE
    }, 100_000);
    let cb0 = SMMU + 8 * 0x1000;
    crate::kprintln!("[gpu] commands {}: mem-write word {:#x} (wanted {MAGIC:#x}), fence word {:#x} (wanted {FENCE:#x}); RPTR {} WPTR {}, RBBM_STATUS {:#x}, CP_HW_FAULT {:#x}, INT_0_STATUS {:#x}; SMMU context bank 0 FSR {:#x} FAR {:#x}", if done { "consumed" } else { "NOT consumed" }, got.0, got.1, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0x210)), r(gpu_reg(0x821)), r(gpu_reg(0x201)), r(cb0 + 0x58), r(cb0 + 0x60));
    if done && got.0 == MAGIC && got.1 == FENCE {
        RING_PA.store(ring, Ordering::Relaxed);
        WPTR.store(at + cmds.len(), Ordering::Relaxed);
        Ok(())
    } else {
        Err("the GPU did not write to memory")
    }
}

// ---- the zap shader --------------------------------------------------------------------------------------------------------------------------

/// A secure-monitor call, standard convention (`qcom_scm_call`, ARM64 SMCCC): function id from service and command, `arginfo` in x1, up to 4 arguments
/// in x2..x5. Returns (error, results 1..3); a call the monitor interrupted (error 1) is repeated.
pub(super) fn scm(svc: u64, cmd: u64, arginfo: u64, args: [u64; 4]) -> (i64, [u64; 3]) {
    scm_with(0x4200_0000, svc, cmd, arginfo, args) // standard call, SMC64, owner SIP
}

fn scm_with(base: u64, svc: u64, cmd: u64, arginfo: u64, args: [u64; 4]) -> (i64, [u64; 3]) {
    let mut fid = base | svc << 8 | cmd;
    loop {
        let (mut a0, mut a1, mut a2, mut a3) = (fid, arginfo, args[0], args[1]);
        let (mut a4, mut a5) = (args[2], args[3]);
        // SAFETY: an SMC to the secure monitor with the SMCCC register convention: x0..x5 in, x0..x3 out; the clobber list covers x6..x17.
        unsafe {
            core::arch::asm!("smc #0", inout("x0") a0, inout("x1") a1, inout("x2") a2, inout("x3") a3, inout("x4") a4, inout("x5") a5,
                lateout("x6") _, lateout("x7") _, lateout("x8") _, lateout("x9") _, lateout("x10") _, lateout("x11") _, lateout("x12") _,
                lateout("x13") _, lateout("x14") _, lateout("x15") _, lateout("x16") _, lateout("x17") _, options(nostack));
        }
        let _ = (a4, a5);
        if a0 as i64 == 1 {
            fid = a0; // QCOM_SCM_INTERRUPTED: call again with x0 = 1 (`__scm_smc_do_quirk`)
            continue;
        }
        return (a0 as i64, [a1, a2, a3]);
    }
}

const PAS_ID_GPU: u64 = 13;
pub(super) const SVC_PIL: u64 = 2;
/// DRAM the kernel does not manage and the firmware has not reserved (0x97D0_0000..0x9D40_0000 is free), reached through the device-mapped window
/// (so nothing caches or speculates into it): the buffer the secure side protects while it checks the image's metadata.
pub(super) const SCM_BUF: u64 = 0x9800_0000;
/// The phone's GPU region (`/reserved-memory/gpu_region@0x8c415000`, 8 KiB, no-map): where the zap shader's code is loaded.
const ZAP_REGION: u64 = 0x8C41_5000;

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Load the zap shader the way `qcom_mdt_load` and `adreno_zap_shader_load` do: the metadata (ELF header, program headers, hash segment) to the secure
/// side, memory setup for the region, the code segment into the region, then authenticate and release it. After it the GPU may leave secure mode.
fn zap_shader() -> Result<(), &'static str> {
    use super::fdt::low_ptr;
    let fw = ZAP_FW;
    if fw.len() < 52 + 32 || &fw[..4] != b"\x7fELF" {
        return Err("no zap shader in this build");
    }
    let (phoff, phentsize, phnum) = (le32(fw, 0x1C) as usize, u16::from_le_bytes([fw[0x2A], fw[0x2B]]) as usize, u16::from_le_bytes([fw[0x2C], fw[0x2D]]) as usize);
    let ph = |i: usize| -> [u32; 8] {
        let mut v = [0u32; 8];
        for (k, x) in v.iter_mut().enumerate() {
            *x = le32(fw, phoff + i * phentsize + 4 * k); // type, offset, vaddr, paddr, filesz, memsz, flags, align
        }
        v
    };
    let (mut hash, mut code, mut min_addr, mut max_addr) = (None, None, u32::MAX, 0u32);
    for i in 0..phnum {
        let p = ph(i);
        if p[0] != 1 || p[6] & 0x0700_0000 == 0x0200_0000 {
            if p[6] & 0x0700_0000 == 0x0200_0000 {
                hash = Some(p); // the hash segment (QCOM_MDT_TYPE_HASH)
            }
            continue;
        }
        code = Some(p);
        min_addr = min_addr.min(p[3] & !0xFFF);
        max_addr = max_addr.max((p[3] + p[5] + 0xFFF) & !0xFFF);
    }
    let (hash, code) = (hash.ok_or("no hash segment in the zap shader")?, code.ok_or("no code segment in the zap shader")?);
    let head = ph(0)[4] as usize; // the first segment's file size: the ELF header and the program headers
    let meta_len = head + hash[4] as usize;
    if code[4] > code[5] || code[3] < min_addr || (code[3] - min_addr + code[5]) as u64 > 0x2000 || code[1] as usize + code[4] as usize > fw.len() || hash[1] as usize + hash[4] as usize > fw.len() {
        return Err("a malformed zap shader image");
    }
    crate::kprintln!("[gpu] zap shader: {} bytes; metadata {meta_len:#x} bytes, code {:#x} bytes at {:#x}, region size {:#x}", fw.len(), code[4], code[3], max_addr - min_addr);
    // the metadata into the unmanaged DRAM, byte by byte through the device window
    let buf = low_ptr(SCM_BUF) as *mut u8;
    for (i, &b) in fw[..head].iter().chain(&fw[hash[1] as usize..hash[1] as usize + hash[4] as usize]).enumerate() {
        // SAFETY: SCM_BUF..+meta_len lies in DRAM nothing else uses (checked against the memory map), mapped through the device window.
        unsafe { core::ptr::write_volatile(buf.add(i), b) };
    }
    let (e, res) = scm(SVC_PIL, 0x01, 0x82, [PAS_ID_GPU, SCM_BUF, 0, 0]); // PAS_INIT_IMAGE: ARGS(2, VAL, RW)
    crate::kprintln!("[gpu] SCM PAS_INIT_IMAGE: error {e:#x}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the zap shader's metadata");
    }
    let (e, res) = scm(SVC_PIL, 0x02, 0x3, [PAS_ID_GPU, ZAP_REGION, (max_addr - min_addr) as u64, 0]); // PAS_MEM_SETUP
    crate::kprintln!("[gpu] SCM PAS_MEM_SETUP: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the zap shader's memory");
    }
    let dst = low_ptr(ZAP_REGION + (code[3] - min_addr) as u64) as *mut u8;
    for (i, &b) in fw[code[1] as usize..code[1] as usize + code[4] as usize].iter().enumerate() {
        // SAFETY: inside the 8 KiB GPU region (size checked above), mapped through the device window.
        unsafe { core::ptr::write_volatile(dst.add(i), b) };
    }
    let (e, res) = scm(SVC_PIL, 0x05, 0x1, [PAS_ID_GPU, 0, 0, 0]); // PAS_AUTH_AND_RESET
    crate::kprintln!("[gpu] SCM PAS_AUTH_AND_RESET: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor did not authenticate the zap shader");
    }
    crate::kprintln!("[gpu] zap shader authenticated and released");
    Ok(())
}

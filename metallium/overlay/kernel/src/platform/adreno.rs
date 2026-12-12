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

const CBCR_ENABLE: u32 = 1;
const CBCR_OFF: u32 = 1 << 31;
/// (name, GCC branch register, is the status bit a vote -- then it is not polled).
const GCC_CLOCKS: [(&str, usize, bool); 4] = [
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

/// Stage 2b: the GMU's boot (`a6xx_gmu_fw_start`): its SMMU streams to bypass, memory for its HFI table and log, the registers Linux sets before
/// the start, the M3 out of reset, and the wait for the firmware's "initialised" word. The GX domain and the HFI messages are not touched.
fn stage2b() -> Result<(), &'static str> {
    use crate::{frame::phys, mem};
    // the GMU's two streams (4 user, 5 kernel) bypass the translation: stream-match groups 3 and 4, which are unused (S2CR type 2 = fault)
    for (grp, sid) in [(3usize, 4u32), (4, 5)] {
        w(SMMU + 0x800 + 4 * grp, 1 << 31 | sid); // SMR: valid, id, mask 0
        w(SMMU + 0xC00 + 4 * grp, 1 << 16); // S2CR: type 1, bypass
    }
    w(SMMU + SMMU_STLBIALL, 0);
    w(SMMU + SMMU_STLBGSYNC, 0);
    let synced = micros_wait(|| r(SMMU + SMMU_STLBGSTATUS) & 1 == 0, 1000);
    crate::kprintln!("[gpu] SMMU streams 4 and 5 set to bypass (sync {}); SMR3 {:#x} S2CR3 {:#x} SMR4 {:#x} S2CR4 {:#x}", if synced { "done" } else { "timed out" }, r(SMMU + 0x80C), r(SMMU + 0xC0C), r(SMMU + 0x810), r(SMMU + 0xC10));
    let pages = HFI_PAGES + LOG_PAGES;
    let pa = mem::alloc_contig(pages, mem::OWNER_KERNEL).ok_or("no memory for the GMU")?;
    if pa as u64 + (pages * 4096) as u64 > 1 << 32 {
        return Err("the GMU's memory is above 4 GiB");
    }
    let (hfi, log) = (pa as u32, (pa + HFI_PAGES * 4096) as u32);
    phys::zero(pa, pages * 4096);
    crate::cache::clean(phys::va(pa), pages * 4096);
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
    if up { Ok(()) } else { Err("the GMU firmware did not report initialised") }
}

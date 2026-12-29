// SPDX-License-Identifier: GPL-2.0-only
//! The SDM845's GPU (Adreno 630, chip id 0x06030001): its bring-up, a task's code (the display driver, role 12). It powers the GPU's always-on "CX" side through the power service, loads the
//! GMU (the Cortex-M3 that powers the GPU up and down) and talks to it through the HFI message queues, has the GMU power the GX domain, starts the CP (the command processor) on its
//! microcode and ringbuffer, and leaves the GPU running for `gpu.rs`, which owns the ring and the GMU's performance requests.
//!
//! What it asks of others: the power service (`powerd.rs`) switches on the clocks and the CX power domain and reads the RPMh voltage level lists; the kernel (`platform/gpu_sec.rs`) sets up
//! the GPU's SMMU (`IOMMU_SETUP`: a task must not program the IOMMU that confines it) and releases the zap shader through the secure monitor (`COPROC_START` 2). The memory is set aside by
//! the kernel (`gpu_sec.rs` has the layout), the registers are the windows it granted.
//!
//! Sources: GMU register numbers from `drivers/gpu/drm/msm/adreno/a6xx_gmu.xml.h` (Mesa's copy: offsets are dwords from the GPU's base 0x0500_0000), the sequences from Linux's `a6xx_gmu.c`,
//! `a6xx_hfi.c` and `a6xx_gpu.c`; the phone's own tree gives the addresses (`qcom,kgsl-3d0@5000000`, `qcom,gmu`). Every step logs before it touches the next block: a read with its domain
//! off does not fault, it hangs the bus and the phone ends in Qualcomm's crash dump mode, so the last line in the log says where it stopped.
use crate::powerd::{ask, ask2, GPU_CX, LIST_CX, LIST_GFX, LIST_GMXC, LIST_MX, OP_GPU_POWER, OP_LEVELS};
use core::sync::atomic::{AtomicUsize, Ordering};
use metallium_driver_rt::*;

/// The power service's endpoint, in the display driver's slot table.
const SLOT_POWERD: u64 = 20;

const GPU: usize = 0x0500_0000;
const GMU: usize = 0x0506_A000;
/// The GMU's RSCC block (inside the GMU's registers: `a6xx_gmu_init`, `gmu->mmio + 0x23000`) and the two PDC blocks of the GPU (`sdm845.dtsi`).
const RSCC: usize = GMU + 0x23000;
const PDC: usize = 0x0B28_0000;
const PDC_SEQ: usize = 0x0B48_0000;
const GPU_SIZE: usize = 0x4_0000;
const GMU_SIZE: usize = 0x26_000;
const PDC_SIZE: usize = 0x6000;
const PDC_SEQ_SIZE: usize = 0x1000;
/// linux-firmware's GMU image and CP microcode (empty unless the build was made with `FAJITA_GPU3D=1`; see `scripts/build-metallium.sh`).
/// They come from the firmware store (role 26): the endpoint in slot 21, each image in a slot of its own (22, 23). Empty when the build had none.
const SLOT_FWD: u64 = 21;
fn gmu_fw() -> &'static [u8] { crate::fwd::open(SLOT_FWD, crate::fwd::FW_GMU, 22) }
fn sqe_fw() -> &'static [u8] { crate::fwd::open(SLOT_FWD, crate::fwd::FW_SQE, 23) }

/// Where the windows are mapped (the caller maps the slots first) and the memory the kernel set aside, with its parts (from the kernel's words in the command page).
pub struct Setup {
    pub gpu: usize,
    pub gmu: usize,
    pub pdc: usize,
    pub pdc_seq: usize,
    /// The memory: its address in this task, its physical address, and the offsets of the microcode's room (and its size), the GMU's table and the GMU's debug region.
    pub mem: usize,
    pub mem_pa: usize,
    pub ucode_off: usize,
    pub ucode_bytes: usize,
    pub gmu_off: usize,
    pub debug_off: usize,
}

static LAYOUT: core::sync::atomic::AtomicPtr<Setup> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());

fn layout() -> &'static Setup {
    // SAFETY: set once in `bring_up` from a `Setup` that lives for the rest of the task (a static in `bring_up`).
    unsafe { &*LAYOUT.load(Ordering::Relaxed) }
}

/// The address in this task of physical address `pa` of a register block, from the windows.
fn reg_va(pa: usize) -> usize {
    let s = layout();
    if (GPU..GPU + GPU_SIZE).contains(&pa) {
        s.gpu + (pa - GPU)
    } else if (GMU..GMU + GMU_SIZE).contains(&pa) {
        s.gmu + (pa - GMU)
    } else if (PDC..PDC + PDC_SIZE).contains(&pa) {
        s.pdc + (pa - PDC)
    } else if (PDC_SEQ..PDC_SEQ + PDC_SEQ_SIZE).contains(&pa) {
        s.pdc_seq + (pa - PDC_SEQ)
    } else {
        println!("[gpu] internal error: register {pa:#x} is in no window");
        exit(1)
    }
}

/// Physical address of byte `off` of the memory set aside.
fn mem_pa(off: usize) -> usize {
    layout().mem_pa + off
}

fn mem_va(pa: usize) -> usize {
    layout().mem + (pa - layout().mem_pa)
}

/// Access to the memory set aside by physical address (the GMU, the CP and the SMMU see physical addresses).
mod phys {
    use super::mem_va;
    use core::ptr::{read_volatile, write_volatile};

    pub fn write_u32(pa: usize, v: u32) {
        // SAFETY: inside the memory object mapped for this task (callers pass addresses of its parts); aligned.
        unsafe { write_volatile(mem_va(pa) as *mut u32, v) }
    }

    pub fn read_u32(pa: usize) -> u32 {
        // SAFETY: as `write_u32`, for a read.
        unsafe { read_volatile(mem_va(pa) as *const u32) }
    }

    pub fn copy_to(pa: usize, bytes: &[u8]) {
        for (i, c) in bytes.chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            write_u32(pa + 4 * i, u32::from_le_bytes(w));
        }
    }
}

/// Cache maintenance for what the GMU and the CP read and write (the memory is cached here, they read memory).
mod cache {
    use super::mem_va;

    pub fn clean(pa: usize, len: usize) {
        metallium_driver_rt::dma::clean(mem_va(pa), len);
    }

    pub fn invalidate(pa: usize, len: usize) {
        metallium_driver_rt::dma::flush(mem_va(pa), len);
    }
}

fn counter() -> u64 {
    let v: u64;
    // SAFETY: CNTVCT_EL0 is readable at EL0 (the kernel sets CNTKCTL_EL1 for it); no memory is touched.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) v, options(nomem, nostack)) };
    v
}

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
    // SAFETY: a register of one of the windows (`reg_va` checks which); the GMU's and the GPU's are read only after the CX side is powered (`bring_up`). Aligned volatile read.
    unsafe { read_volatile(reg_va(pa) as *const u32) }
}

fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write: the GMU's, the GPU's and the PDCs' registers the sequences below name.
    unsafe { write_volatile(reg_va(pa) as *mut u32, v) }
}

fn micros_wait(mut done: impl FnMut() -> bool, us: u64) -> bool {
    let start = counter();
    loop {
        if done() {
            return true;
        }
        if counter().wrapping_sub(start) > us * 19 {
            return false;
        }
    }
}

fn wait(mut done: impl FnMut() -> bool) -> bool {
    (0..2_000_000).any(|_| done())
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

/// `a6xx_gmu_rpmh_init`: the RSC's and the PDC's sequencer programs for the GPU's sleep and wake-up (SDM845: the PDC is ours, not the AOP's).
/// Power down a GPU that is running, as Linux does before it takes power away (`a6xx_gmu_shutdown`, legacy GMU): the graphics core reset while it is still powered,
/// its shader power off, the GMU asked to slumber (it takes the core's power off), its processor held in reset and the RSC stopped. Every step goes on when one fails.
fn shut_down_running() {
    const GMU_RPMH_POWER_STATE: usize = 0x1F8EC;
    const GMU_AO_AHB_FENCE_CTRL: usize = 0x23B10;
    const GMU_AHB_FENCE_STATUS_CLR: usize = 0x23B14;
    const RBBM_SW_RESET_CMD: usize = 0x43;
    println!("[gpu] the GPU is running already: shutting it down first");
    gmu_w(GMU_GMU2HOST_INTR_CLR, !0);
    // (the core is powered while the GMU is told it is in use)
    let awake = oob_set(OOB_GPU_SET);
    if awake {
        w(GPU + RBBM_SW_RESET_CMD * 4, 1);
        let _ = r(GPU + RBBM_SW_RESET_CMD * 4);
        sleep_us(200);
        w(GPU + RBBM_SW_RESET_CMD * 4, 0);
        gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_GPU_SET.1);
    }
    gmu_w(GMU_GX_SPTPRAC_POWER_CONTROL, 0x77_8001);
    let sptprac_off = micros_wait(|| gmu(GMU_SPTPRAC_PWR_CLK_STATUS) & 4 != 0, 10_000);
    gmu_w(GMU_BOOT_SLUMBER_OPTION, 1);
    let asked = oob_set(OOB_BOOT_SLUMBER);
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_BOOT_SLUMBER.1);
    let slumbers = micros_wait(|| gmu(GMU_RPMH_POWER_STATE) == 0x0F, 10_000);
    gmu_w(GMU_AHB_FENCE_STATUS_CLR, 7);
    gmu_w(GMU_AO_AHB_FENCE_CTRL, 0);
    gmu_w(GMU_HFI_CTRL_INIT, 0);
    gmu_w(GMU_CM3_SYSRESET, 1);
    gmu_w(0x23B07, 1);
    let rsc_off = wait(|| r(RSCC + 4 * 4) & 1 << 16 != 0);
    gmu_w(0x23B07, 0);
    gmu_w(GMU_GMU2HOST_INTR_CLR, !0);
    println!("[gpu] shut down: awake {awake}, shader power off {sptprac_off}, slumber asked {asked} done {slumbers}, RSC off {rsc_off}");
}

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
    println!("[gpu] RSC and PDC programmed; RSC {} (STATUS0 {:#x})", if ok { "off" } else { "did not report off" }, r(RSCC + 4 * 4));
}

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

/// Stage 2b: the GMU's boot (`a6xx_gmu_fw_start`): its SMMU streams to bypass, memory for its HFI table and log, the registers Linux sets before
/// the start, the M3 out of reset, and the wait for the firmware's "initialised" word. The GX domain and the HFI messages are not touched.
fn stage2b() -> Result<(), &'static str> {
    let pages = HFI_PAGES + LOG_PAGES;
    // the memory the kernel set aside (below 4 GiB, which is what the GMU addresses): the table and log, and the debug region
    let (pa, dbg) = (mem_pa(layout().gmu_off), mem_pa(layout().debug_off));
    DEBUG_PA.store(dbg, core::sync::atomic::Ordering::Relaxed);
    if iommu_setup(0, 0) != 0 {
        return Err("the kernel did not set up the GMU's IOMMU context bank");
    }
    // (the CPU reaches the memory at its physical address; the GMU at its own, `gmu_iova`)
    let log = (pa + HFI_PAGES * 4096) as u32;
    let (hfi_at, log_at) = (gmu_iova(pa), gmu_iova(log as usize));
    hfi_init(pa);
    cache::clean(pa, pages * 4096);
    println!("[gpu] GMU memory: HFI table {pa:#x} ({} KiB), log {log:#x} (4 KiB); the GMU sees them at {hfi_at:#x} and {log_at:#x}", HFI_PAGES * 4);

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
    println!("[gpu] RSC awake");
    gmu_w(GMU_CM3_FW_INIT_RESULT, 0);
    gmu_w(GMU_CM3_BOOT_CONFIG, 2);
    gmu_w(GMU_HFI_QTBL_ADDR, hfi_at);
    gmu_w(GMU_HFI_QTBL_INFO, 1);
    gmu_w(GMU_AHB_FENCE_RANGE_0, 1 << 31 | 0xA << 18 | 0xA0);
    gmu_w(GMU_CM3_CFG, 0x4052);
    // the GMU's chip id word: major.minor in the upper half as the chip id has them, minor and patch packed in four bits each below
    let chip = CHIP_ID & 0xFFFF_0000 | (CHIP_ID << 4) & 0xF000 | (CHIP_ID << 8) & 0x0F00;
    gmu_w(GMU_HFI_SFR_ADDR, chip);
    gmu_w(GMU_PWR_COL_CP_MSG, log_at | (LOG_PAGES as u32 - 1));
    // a6xx_gmu_power_config, idle level "active": no collapse, the RPMh client on
    gmu_w(GMU_SYS_BUS_CONFIG, 1);
    gmu_w(GMU_ICACHE_CONFIG, 1);
    gmu_w(GMU_DCACHE_CONFIG, 1);
    gmu_w(GMU_PWR_COL_INTER_FRAME_CTRL, 0x09C4_0400);
    gmu_w(GMU_RPMH_CTRL, gmu(GMU_RPMH_CTRL) | 1 | 1 << 4 | 1 << 8 | 1 << 9 | 1 << 10 | 1 << 11);
    // a6xx_gmu_start
    let v = gmu(GMU_CM3_DTCM_START + 0xFF8);
    let (mask, ok) = if v <= 0x2001_0004 { (0xFFFF_FFFF, 0xBABE_FACE) } else { (0x1FF, 0x100) };
    println!("[gpu] firmware version word {v:#x}: waiting for {ok:#x}");
    gmu_w(GMU_CM3_SYSRESET, 1);
    gmu_w(GMU_PWR_COL_CP_RESP, 0);
    gmu_w(GMU_CM3_SYSRESET, 0);
    let up = micros_wait(|| gmu(GMU_CM3_FW_INIT_RESULT) & mask == ok, 100_000);
    cache::invalidate(pa, pages * 4096);
    println!("[gpu] GMU {}: FW_INIT_RESULT {:#x}, BOOT_CONFIG {:#x}, CM3_CFG {:#x}, SYSRESET {:#x}", if up { "FIRMWARE IS UP" } else { "firmware did not initialise" }, gmu(GMU_CM3_FW_INIT_RESULT), gmu(GMU_CM3_BOOT_CONFIG), gmu(GMU_CM3_CFG), gmu(GMU_CM3_SYSRESET));
    println!("[gpu] GMU interrupt status {:#x}, CX busy {:#x}, GENERAL_7 {:#x}, SPTPRAC {:#x}; log words {:#x} {:#x} {:#x} {:#x}", gmu(GMU_AO_HOST_INTERRUPT_STATUS), gmu(GMU_AO_GPU_CX_BUSY_STATUS), gmu(GMU_GENERAL_7), gmu(GMU_SPTPRAC_PWR_CLK_STATUS), phys::read_u32(log as usize), phys::read_u32(log as usize + 4), phys::read_u32(log as usize + 8), phys::read_u32(log as usize + 12));
    if !up {
        return Err("the GMU firmware did not report initialised");
    }
    stage3(pa)
}

static DEBUG_PA: AtomicUsize = AtomicUsize::new(0);

// ---- stage 3: HFI, the GX domain and the GMU's boot messages --------------------------------------------------------------------------------

const GMU_HFI_CTRL_STATUS: usize = 0x1F980;
const GMU_HFI_CTRL_INIT: usize = 0x1F986;
const GMU_GMU2HOST_INTR_CLR: usize = 0x1F991;
const GMU_GMU2HOST_INTR_INFO: usize = 0x1F992;
/// For the HFI failure report (`hfi_report`): the GMU's always-on counter (19.2 MHz), the M3's busy flag, the interrupt mask, the general registers, the AHB fence.
const GMU_ALWAYS_ON_COUNTER_L: usize = 0x1F888;
const GMU_ALWAYS_ON_COUNTER_H: usize = 0x1F889;
const GMU_CM3_FW_BUSY: usize = 0x1F81A;
const GMU_GMU2HOST_INTR_MASK: usize = 0x1F990;
const GMU_GENERAL_0: usize = 0x1F9C5;
const GMU_AHB_FENCE_STATUS: usize = 0x23B13;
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
    phys::write_u32(pa + 4 * dword, v);
}

/// Where the GMU sees physical address `pa` of its memory (the message table, the log, the debug region): the kernel maps the 2 MiB block holding the table, and
/// the blocks after it, from `GMU_IOVA` up in the GMU's context bank (`gpu_sec.rs`), because the GMU's M3 cannot use addresses from 0xE0000000 up, where the
/// memory may be. The same reckoning as the kernel's `gmu_block`.
const GMU_IOVA: usize = 0x6000_0000;
fn gmu_iova(pa: usize) -> u32 {
    let base = mem_pa(layout().gmu_off) & !0x1F_FFFF;
    (GMU_IOVA + (pa - base)) as u32
}

fn hfi_r(pa: usize, dword: usize) -> u32 {
    phys::read_u32(pa + 4 * dword)
}

/// `a6xx_hfi_init`: the queue table header, then the command queue's header (queue 0, data at +4 KiB) and the response queue's (queue 1, +8 KiB).
fn hfi_init(pa: usize) {
    let table = 6 + 2 * 12; // header words plus two 12-word queue headers
    for (i, v) in [0u32, table as u32, 6, 12, 2, 2].into_iter().enumerate() {
        hfi_w(pa, i, v);
    }
    for (q, id) in [(0usize, 0u32), (1, 4)] {
        let h = 6 + 12 * q;
        let iova = gmu_iova(pa + HFI_QUEUE_BYTES * (1 + q));
        for (i, v) in [1u32, iova, 10 << 8 | id, (HFI_QUEUE_BYTES / 4) as u32, 0, 0, 1, 1, 1, 0, 0, 0].into_iter().enumerate() {
            hfi_w(pa, h + i, v); // status, iova, type, size, msg_size, dropped, rx_wm, tx_wm, rx_request, tx_request, read, write
        }
    }
}

/// Send one message on the command queue and wait for its acknowledgement on the response queue (`a6xx_hfi_send_msg`, `a6xx_hfi_wait_for_ack`).
fn hfi_send(pa: usize, seq: &mut u32, id: u32, body: &mut [u32]) -> Result<[u32; 4], &'static str> {
    *seq = *seq % 0xFFF + 1;
    body[0] = *seq << 20 | (body.len() as u32) << 8 | id;
    let (h0, d0) = (pa + 4 * 6, pa + HFI_QUEUE_BYTES);
    let size = HFI_QUEUE_BYTES / 4;
    let mut idx = hfi_r(pa, 6 + 11) as usize;
    for &v in body.iter() {
        phys::write_u32(d0 + 4 * idx, v);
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
        let word = |k: usize| phys::read_u32(rd + 4 * ((rd_i + k) % size));
        let n = (word(0) >> 8 & 0xFF) as usize;
        if n == 0 || n > 19 {
            return Err("a malformed response");
        }
        let (kind, ret_header, error) = (word(0) & 0xFF, word(1), word(2));
        let payload = [word(3), word(4), word(5), word(6)];
        hfi_w(pa, rh + 10, ((rd_i + n) % size) as u32);
        cache::clean(pa + 4 * rh, 48);
        if kind == 100 {
            println!("[gpu] GMU firmware error {}", word(1));
            continue;
        }
        if ret_header >> 20 != *seq {
            println!("[gpu] (response for message {} while waiting for {})", ret_header >> 20, *seq);
            continue;
        }
        if error != 0 {
            println!("[gpu] message {id} returned error {error}");
            return Err("the GMU refused a message");
        }
        return Ok(payload);
    }
}

/// A level list from the RPMh command database, through the power service (four entries a request).
fn levels(list: u64, out: &mut [u16; 16]) -> usize {
    let mut n = 0;
    for chunk in 0..4u64 {
        let Ok((packed, count)) = ask2(SLOT_POWERD, OP_LEVELS, list | chunk << 8) else { return 0 };
        n = count as usize;
        for k in 0..4 {
            out[chunk as usize * 4 + k] = (packed >> (16 * k)) as u16;
        }
        if n <= chunk as usize * 4 + 4 {
            break;
        }
    }
    n.min(16)
}

/// A vote word for each frequency from the RPMh level lists (`a6xx_gmu_rpmh_arc_votes_init`): primary list `lvl`, secondary the MX list.
fn arc_votes(freqs: &[(u32, u32)], lvl: u64, votes: &mut [u32]) -> Result<(), &'static str> {
    let (mut pri, mut sec) = ([0u16; 16], [0u16; 16]);
    let (np, mut ns) = (levels(lvl, &mut pri), 0);
    for list in [LIST_GMXC, LIST_MX] {
        ns = levels(list, &mut sec);
        if ns != 0 {
            break;
        }
    }
    println!("[gpu] RPMh levels {}: {:?}; MX: {:?}", lvl, &pri[..np], &sec[..ns]);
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

/// The GMU's always-on counter (19.2 MHz) and this CPU's (CNTVCT, also 19.2 MHz): read together at the HFI start, they tell whether the GMU's faulting address
/// follows a clock (the failures' addresses end in 0xbc4 and their upper bits grow from boot to boot).
fn clocks() -> (u64, u64) {
    let (h, l) = (gmu(GMU_ALWAYS_ON_COUNTER_H), gmu(GMU_ALWAYS_ON_COUNTER_L));
    ((h as u64) << 32 | l as u64, counter())
}

/// Everything about the GMU's side worth having when the HFI start fails (the GMU took an SMMU fault, about one boot in ten): one block of lines, all starting
/// `[gpu] HFI REPORT`, so the next failure shows its cause in the log at once. `at_init`: the clocks read just before `HFI_CTRL_INIT`.
fn hfi_report(pa: usize, at_init: (u64, u64)) {
    let now = clocks();
    let log = pa + HFI_PAGES * 4096;
    let dbg = DEBUG_PA.load(Ordering::Relaxed);
    println!("[gpu] HFI REPORT: GMU memory: HFI table {pa:#x}..{:#x}, log {log:#x}..{:#x}, debug {dbg:#x}..{:#x}; the GMU sees them at {:#x}, {:#x}, {:#x}", pa + HFI_PAGES * 4096, log + LOG_PAGES * 4096, dbg + 7 * 4096, gmu_iova(pa), gmu_iova(log), gmu_iova(dbg));
    println!(
        "[gpu] HFI REPORT: clocks at CTRL_INIT: GMU always-on {:#x}, CPU {:#x}; now: GMU {:#x}, CPU {:#x} (19.2 MHz both; compare the SMMU FAR below with these: low 32 bits GMU at init {:#x}, now {:#x})",
        at_init.0, at_init.1, now.0, now.1, at_init.0 as u32, now.0 as u32
    );
    println!(
        "[gpu] HFI REPORT: registers: CTRL_STATUS {:#x} GMU2HOST info {:#x} mask {:#x} AO int status {:#x} CX busy {:#x} FW busy {:#x} FW_INIT_RESULT {:#x} BOOT_CONFIG {:#x} SYSRESET {:#x} CM3_CFG {:#x} SPTPRAC {:#x} AHB fence {:#x}",
        gmu(GMU_HFI_CTRL_STATUS), gmu(GMU_GMU2HOST_INTR_INFO), gmu(GMU_GMU2HOST_INTR_MASK), gmu(GMU_AO_HOST_INTERRUPT_STATUS), gmu(GMU_AO_GPU_CX_BUSY_STATUS), gmu(GMU_CM3_FW_BUSY),
        gmu(GMU_CM3_FW_INIT_RESULT), gmu(GMU_CM3_BOOT_CONFIG), gmu(GMU_CM3_SYSRESET), gmu(GMU_CM3_CFG), gmu(GMU_SPTPRAC_PWR_CLK_STATUS), gmu(GMU_AHB_FENCE_STATUS)
    );
    println!(
        "[gpu] HFI REPORT: written before start, read back: QTBL_ADDR {:#x} (want {:#x}) QTBL_INFO {:#x} SFR_ADDR {:#x} CP_MSG {:#x} (want {:#x}) INTER_FRAME {:#x} RPMH_CTRL {:#x}",
        gmu(GMU_HFI_QTBL_ADDR), gmu_iova(pa), gmu(GMU_HFI_QTBL_INFO), gmu(GMU_HFI_SFR_ADDR), gmu(GMU_PWR_COL_CP_MSG), gmu_iova(log) | (LOG_PAGES as u32 - 1), gmu(GMU_PWR_COL_INTER_FRAME_CTRL), gmu(GMU_RPMH_CTRL)
    );
    let general: [u32; 8] = core::array::from_fn(|i| gmu(GMU_GENERAL_0 + i));
    println!("[gpu] HFI REPORT: GENERAL_0..7 {general:x?}");
    // (what the GMU wrote to memory: it reads and writes through the SMMU, past this CPU's cache)
    cache::invalidate(pa, (HFI_PAGES + LOG_PAGES) * 4096);
    let table: [u32; 6] = core::array::from_fn(|i| hfi_r(pa, i));
    println!("[gpu] HFI REPORT: table header {table:x?}");
    for q in 0..3 {
        let h: [u32; 12] = core::array::from_fn(|i| hfi_r(pa, 6 + 12 * q + i));
        println!("[gpu] HFI REPORT: queue {q} header (status, iova, type, size, msg_size, dropped, rx_wm, tx_wm, rx_req, tx_req, read, write) {h:x?}");
    }
    let mut shown = 0;
    let mut line = alloc::string::String::new();
    for i in 0..LOG_PAGES * 1024 {
        let v = phys::read_u32(log + 4 * i);
        if v != 0 && shown < 48 {
            line.push_str(&alloc::format!(" +{:#x}:{v:#x}", 4 * i));
            shown += 1;
        }
    }
    println!("[gpu] HFI REPORT: GMU log page, non-zero words (first 48):{}", if line.is_empty() { " none" } else { line.as_str() });
    println!("[gpu] HFI REPORT: SMMU state follows (the kernel's lines; FAR = the address the GMU used, FSYNR0 = how)");
    let _ = iommu_setup(0, 1);
}

/// Stage 3: with the firmware up, `a6xx_gmu_fw_start`'s remainder and the HFI exchange of `a6xx_hfi_start_v1`: the GX and MX level votes, the boot-slumber
/// request (the GMU powers the GX domain), the SPTP power rail, the queue start, then init, version, performance table, bandwidth table and test messages.
fn stage3(pa: usize) -> Result<(), &'static str> {
    let (mut gx, mut cx) = ([0u32; 8], [0u32; 3]);
    arc_votes(&GPU_FREQS, LIST_GFX, &mut gx)?;
    arc_votes(&GMU_FREQS, LIST_CX, &mut cx)?;
    println!("[gpu] GX votes {gx:x?} CX votes {cx:x?}");
    // a6xx_gmu_gfx_rail_on
    let top = gx[GPU_FREQS.len() - 1];
    gmu_w(GMU_BOOT_SLUMBER_OPTION, 0);
    gmu_w(GMU_GX_VOTE_IDX, top & 0xFF);
    gmu_w(GMU_MX_VOTE_IDX, top >> 8 & 0xFF);
    println!("[gpu] asking the GMU to power the GX domain (boot slumber)");
    if !oob_set(OOB_BOOT_SLUMBER) {
        println!("[gpu] boot slumber: no acknowledgement; interrupt info {:#x}, SPTPRAC {:#x}", gmu(GMU_GMU2HOST_INTR_INFO), gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
        return Err("the GMU did not acknowledge boot slumber");
    }
    println!("[gpu] boot slumber acknowledged; SPTPRAC status {:#x}", gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
    // a6xx_sptprac_enable (legacy)
    gmu_w(GMU_GX_SPTPRAC_POWER_CONTROL, 0x77_8000);
    let sp = micros_wait(|| gmu(GMU_SPTPRAC_PWR_CLK_STATUS) & 0x38 == 0x28, 100);
    println!("[gpu] SPTPRAC {} (status {:#x})", if sp { "on" } else { "did not come on" }, gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
    // a6xx_gmu_hfi_start
    println!("[gpu] reading HFI_CTRL_STATUS ({:#x})", GPU + GMU_HFI_CTRL_STATUS * 4);
    println!("[gpu] HFI_CTRL_STATUS = {:#x}; writing HFI_CTRL_INIT", gmu(GMU_HFI_CTRL_STATUS));
    let at_init = clocks();
    gmu_w(GMU_HFI_CTRL_INIT, 1);
    println!("[gpu] HFI_CTRL_INIT written (GMU always-on counter {:#x}, CPU counter {:#x})", at_init.0, at_init.1);
    // (asking again does not help: a GMU that took a fault does not answer; see `hfi_report`)
    let started = micros_wait(|| gmu(GMU_HFI_CTRL_STATUS) & 1 != 0, 200_000);
    if !started {
        println!("[gpu] HFI start failed: CTRL_STATUS {:#x}, GMU2HOST info {:#x}, SPTPRAC {:#x}, FW_INIT_RESULT {:#x}", gmu(GMU_HFI_CTRL_STATUS), gmu(GMU_GMU2HOST_INTR_INFO), gmu(GMU_SPTPRAC_PWR_CLK_STATUS), gmu(GMU_CM3_FW_INIT_RESULT));
        hfi_report(pa, at_init);
        return Err("the HFI queues did not start");
    }
    println!("[gpu] HFI queues started");
    let mut seq = 0;
    let dbg = gmu_iova(DEBUG_PA.load(Ordering::Relaxed));
    hfi_send(pa, &mut seq, HFI_MSG_INIT, &mut [0, 0, dbg, 7 * 4096, 1])?; // seg_id 0, debug buffer, boot state: cold
    println!("[gpu] HFI: init acknowledged");
    let v = hfi_send(pa, &mut seq, HFI_MSG_FW_VERSION, &mut [0, 1 << 28 | 1 << 19 | 1 << 17])?;
    println!("[gpu] HFI: firmware version {:#x}", v[0]);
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
    println!("[gpu] HFI: performance table acknowledged");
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
    println!("[gpu] HFI: bandwidth table acknowledged");
    let _ = hfi_send(pa, &mut seq, HFI_MSG_TEST, &mut [0]);
    println!("[gpu] stage 3 done: GX powered by the GMU, SPTPRAC status {:#x}", gmu(GMU_SPTPRAC_PWR_CLK_STATUS));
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
    println!("[gpu] reading {name} ({:#x})", gpu_reg(reg));
    let v = r(gpu_reg(reg));
    println!("[gpu] {name} = {v:#x}");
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
fn set_perf_logged(index: usize) {
    gmu_w(GMU_DCVS_ACK_OPTION, 0);
    gmu_w(GMU_DCVS_PERF_SETTING, 3 << 28 | index as u32);
    gmu_w(GMU_DCVS_BW_SETTING, 0xFF);
    let ok = oob_set(OOB_DCVS_SET);
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_DCVS_SET.1);
    println!("[gpu] performance level {index} ({} MHz) asked for: {}; the GMU answers {}", GPU_FREQS[index].0 / 1_000_000, if ok { "acknowledged" } else { "NOT acknowledged" }, gmu(GMU_DCVS_RETURN));
}

fn stage4a() -> Result<(), &'static str> {
    if !oob_set(OOB_GPU_SET) {
        return Err("the GMU did not acknowledge GPU_SET");
    }
    println!("[gpu] GMU keeps the GPU on (GPU_SET acknowledged)");
    if option_env!("FAJITA_GPU_NOFREQ").is_none() {
        set_perf_logged(GPU_FREQS.len() - 1);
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
        println!("[gpu] writing 0 to {name}");
        w(gpu_reg(reg), 0);
        let _ = r(gpu_reg(reg));
    }
    println!("[gpu] stage 4a done: the GPU answers (RBBM_STATUS {status:#x})");
    let r = stage4b();
    // (a service keeps the GMU's "GPU_SET" request: the GPU stays powered for the driver that now owns the ring)
    if r.is_err() {
        gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_GPU_SET.1);
    }
    r
}

/// What the bring-up leaves: the ring the CP reads (its first `wptr` dwords are consumed), and the scratch page after it (`ring + RING_BYTES`), both inside the 2 MiB the GPU's SMMU
/// context bank maps.
pub struct Gpu {
    pub wptr: u32,
}

static WPTR: AtomicUsize = AtomicUsize::new(0);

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
const RING_BYTES: usize = 32768; // (the kernel's `gpu_sec::RING_BYTES`)

/// Stage 4b: the GPU's SMMU context bank, the CP's microcode in memory, the setup registers `hw_init` writes before the CP starts (the clock-gating,
/// access-protection and UBWC tables are left out: not needed to run commands), the ringbuffer, and the CP's first packet (`CP_ME_INIT`).
/// The GPU is still in secure mode: the zap shader is the next step.
fn stage4b() -> Result<(), &'static str> {
    if sqe_fw().len() < 4096 {
        return Err("no CP microcode in this build");
    }
    let ucode = &sqe_fw()[4..]; // (`adreno_fw_create_bo`: the first dword is not part of the image)
    if ucode.len() > layout().ucode_bytes {
        return Err("the CP microcode does not fit the memory set aside for it");
    }
    let (sqe, ring, scratch) = (mem_pa(layout().ucode_off), mem_pa(0), mem_pa(RING_BYTES));
    phys::copy_to(sqe, ucode);
    let v0 = u32::from_le_bytes([ucode[0], ucode[1], ucode[2], ucode[3]]);
    let v2 = u32::from_le_bytes([ucode[8], ucode[9], ucode[10], ucode[11]]);
    let ok = (v0 & 0xF == 0xA && v2 & 0xF >= 1) || v0 & 0xFFF >= 0x190;
    println!("[gpu] CP microcode: {} bytes at {sqe:#x}, version word {v0:#x} (patched or >= 1.90: {})", ucode.len(), if ok { "yes" } else { "NO" });
    if !ok {
        return Err("the CP microcode is too old");
    }
    cache::clean(sqe, ucode.len());
    // the GPU's stream 0 (user), through its own context bank 0 (the kernel's: it maps this memory and the display's buffers)
    if iommu_setup(1, 0) != 0 {
        return Err("the kernel did not set up the GPU's IOMMU context bank");
    }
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
    println!("[gpu] GPU setup registers written");
    gpu_w64(0x830, sqe as u64); // CP_SQE_INSTR_BASE
    gpu_w64(0x800, ring as u64); // CP_RB_BASE
    gpu_w(0x802, 12 | 2 << 8 | 0x0800_0000); // CP_RB_CNTL: 32 KiB, 32-byte blocks, no read-pointer write-back
    println!("[gpu] ring {ring:#x}, scratch {scratch:#x}; starting the CP's SQE");
    gpu_w(0x808, 1); // CP_SQE_CNTL: run
    // CP_ME_INIT
    let init = [pkt7(CP_ME_INIT, 8), 0x2F, 3, 0x2000_0000, 0, 0, 0, 0, 0];
    for (i, v) in init.into_iter().enumerate() {
        phys::write_u32(ring + 4 * i, v);
    }
    cache::clean(ring, 4096);
    gpu_w(0x807, init.len() as u32); // CP_RB_WPTR
    let done = micros_wait(|| r(gpu_reg(0x806)) == init.len() as u32, 100_000);
    println!("[gpu] CP_ME_INIT {}: RPTR {} WPTR {}, RBBM_STATUS {:#x}, INT_0_STATUS {:#x}, CP_HW_FAULT {:#x}, CP_STATUS_1 {:#x}", if done { "consumed" } else { "NOT consumed" }, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0x210)), r(gpu_reg(0x201)), r(gpu_reg(0x821)), r(gpu_reg(0x825)));
    if !done {
        return Err("the CP did not consume its first packet");
    }
    // the secure side releases the GPU from secure mode with the zap shader (the kernel does the secure-monitor calls)
    if coproc_start(2) != 0 {
        return Err("the zap shader was not authenticated");
    }
    // the CP leaves secure mode (`hw_init`: CP_SET_SECURE_MODE 0, flush, idle)
    let at = init.len();
    for (i, v) in [pkt7(CP_SET_SECURE_MODE, 1), 0].into_iter().enumerate() {
        phys::write_u32(ring + 4 * (at + i), v);
    }
    cache::clean(ring, 4096);
    gpu_w(0x807, (at + 2) as u32);
    let done = micros_wait(|| r(gpu_reg(0x806)) == (at + 2) as u32, 100_000);
    println!("[gpu] CP_SET_SECURE_MODE 0 {}: RPTR {} WPTR {}, RBBM_SECVID_TRUST_CNTL {:#x}, RBBM_STATUS {:#x}, CP_HW_FAULT {:#x}", if done { "consumed" } else { "NOT consumed" }, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0xF400)), r(gpu_reg(0x210)), r(gpu_reg(0x821)));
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
    cache::clean(ring, 4096);
    gpu_w(0x807, (at + cmds.len()) as u32);
    let done = micros_wait(|| r(gpu_reg(0x806)) == (at + cmds.len()) as u32, 100_000);
    let mut got = (0, 0);
    micros_wait(|| {
        cache::invalidate(scratch, 4096);
        got = (phys::read_u32(scratch), phys::read_u32(fence_at));
        got.1 == FENCE
    }, 100_000);
    let _ = iommu_setup(1, 1);
    println!("[gpu] commands {}: mem-write word {:#x} (wanted {MAGIC:#x}), fence word {:#x} (wanted {FENCE:#x}); RPTR {} WPTR {}, RBBM_STATUS {:#x}, CP_HW_FAULT {:#x}, INT_0_STATUS {:#x}", if done { "consumed" } else { "NOT consumed" }, got.0, got.1, r(gpu_reg(0x806)), r(gpu_reg(0x807)), r(gpu_reg(0x210)), r(gpu_reg(0x821)), r(gpu_reg(0x201)));
    if done && got.0 == MAGIC && got.1 == FENCE {
        WPTR.store(at + cmds.len(), Ordering::Relaxed);
        Ok(())
    } else {
        Err("the GPU did not write to memory")
    }
}


/// Bring the GPU up: power, the GMU's firmware, the HFI exchange, the CP. `Ok` leaves it running with the first packets consumed.
pub fn bring_up(setup: Setup) -> Result<Gpu, &'static str> {
    // SAFETY-free: a leaked box would do; the task keeps its setup for good in a static.
    static mut KEEP_SETUP: Option<Setup> = None;
    // SAFETY: written once, here, before anything reads `LAYOUT`; the task is one thread.
    let s = unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(KEEP_SETUP);
        *slot = Some(setup);
        slot.as_mut().unwrap() as *mut Setup
    };
    LAYOUT.store(s, Ordering::Relaxed);
    println!("[gpu] Adreno 630 (chip id 0x06030001): power, then the GMU");
    ask(SLOT_POWERD, OP_GPU_POWER, GPU_CX).map_err(|_| "the power service did not power the GPU's CX side")?;
    let first = r(GMU);
    println!("[gpu] GMU block answers: {first:#x}");
    for (name, reg) in [
        ("CM3_SYSRESET", GMU_CM3_SYSRESET),
        ("CM3_BOOT_CONFIG", GMU_CM3_BOOT_CONFIG),
        ("CM3_FW_INIT_RESULT", GMU_CM3_FW_INIT_RESULT),
        ("CM3_CFG", GMU_CM3_CFG),
        ("GENERAL_7", GMU_GENERAL_7),
        ("SPTPRAC_PWR_CLK_STATUS", GMU_SPTPRAC_PWR_CLK_STATUS),
    ] {
        println!("[gpu] GMU {name} ({:#x}) = {:#x}", GPU + reg * 4, gmu(reg));
    }
    if gmu_fw().len() != 0x8000 {
        println!("[gpu] GMU firmware: {} bytes (the legacy A630 image is 32768): not loaded", gmu_fw().len());
        return Err("no usable GMU firmware in this build");
    }
    // a driver that was restarted finds the GMU its predecessor left running: a start over that is not acknowledged
    if gmu(GMU_CM3_SYSRESET) == 0 && gmu(GMU_CM3_FW_INIT_RESULT) == 0xBABE_FACE {
        shut_down_running();
    }
    rpmh_init();
    // the legacy image is one block for the instruction memory (`a6xx_gmu_fw_load`, gmu->legacy)
    for (i, c) in gmu_fw().chunks_exact(4).enumerate() {
        gmu_w(GMU_CM3_ITCM_START + i, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    let bad = gmu_fw().chunks_exact(4).enumerate().filter(|(i, c)| gmu(GMU_CM3_ITCM_START + i) != u32::from_le_bytes([c[0], c[1], c[2], c[3]])).count();
    println!("[gpu] GMU firmware: 8192 words written to the M3's instruction memory, {bad} read back differently");
    stage2b()?;
    match WPTR.load(Ordering::Relaxed) {
        0 => Err("the GPU did not report its ring"),
        wptr => Ok(Gpu { wptr: wptr as u32 }),
    }
}

/// Ask the GMU for GPU performance level `index` (an index into the frequency table: 1 is 257 MHz, 7 is 710 MHz) the way `set_perf_logged` does, quietly. Returns whether the GMU
/// acknowledged within 10 ms, and its answer.
pub fn set_perf(index: usize) -> (bool, u32) {
    gmu_w(GMU_DCVS_ACK_OPTION, 0);
    gmu_w(GMU_DCVS_PERF_SETTING, 3 << 28 | index as u32);
    gmu_w(GMU_DCVS_BW_SETTING, 0xFF);
    let ok = oob_set(OOB_DCVS_SET);
    gmu_w(GMU_HOST2GMU_INTR_SET, 1 << OOB_DCVS_SET.1);
    (ok, gmu(GMU_DCVS_RETURN))
}

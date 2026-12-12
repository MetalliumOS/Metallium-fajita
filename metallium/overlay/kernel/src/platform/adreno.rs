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
    crate::kprintln!("[gpu] stage 1 done: the GMU answers with its clocks on; firmware not loaded, GX domain not touched");
    Ok(())
}

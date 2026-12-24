// SPDX-License-Identifier: GPL-2.0-only
//! The display the boot loader left running: the SDM845's display processor (MDP / "DPU" 4.0) scanning a "continuous splash" framebuffer out to
//! the 6T's Samsung S6E3FC2X01 panel over DSI.
//!
//! That panel is a **command-mode** panel: it keeps its own copy of the picture and shows it until the display processor sends a new frame, so
//! writing into the framebuffer changes nothing on the glass by itself. A frame is sent by "kicking" the control path the boot loader set up
//! (CTL_FLUSH with the source pipes' bits, then CTL_START), which is all this file does. It never changes a mode, a clock or a pipe: it finds
//! what ABL configured by reading the registers and re-triggers it.
//!
//! Register offsets: Linux `drivers/gpu/drm/msm/disp/dpu1/` (`dpu_hw_ctl.c`, `dpu_hw_sspp.c`, `dpu_hw_pingpong.c`, catalog `dpu_4_0_sdm845.h`)
//! and the phone's own device tree (`qcom,sde-*-off`, relative to 0x0AE0_0000). See HARDWARE-NOTES.md.
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering::Relaxed};

/// The MDSS block (the downstream tree's `mdp_phys`); every offset below is relative to it.
pub const MDSS: usize = 0x0AE0_0000;
/// The page with the five CTL paths (CTL_n at 0x2000 + n * 0x200).
pub const CTL_PAGE: usize = MDSS + 0x2000;
const CTL: [usize; 5] = [0x2000, 0x2200, 0x2400, 0x2600, 0x2800];
const CTL_TOP: usize = 0x14;
const CTL_FLUSH: usize = 0x18;
const CTL_START: usize = 0x1C;
/// The source pipes (four VIG, four DMA) and their CTL_FLUSH bits.
const SSPP: [(usize, u32, &str); 8] = [
    (0x05000, 0, "VIG0"),
    (0x07000, 1, "VIG1"),
    (0x09000, 2, "VIG2"),
    (0x0B000, 18, "VIG3"),
    (0x25000, 11, "DMA0"),
    (0x27000, 12, "DMA1"),
    (0x29000, 24, "DMA2"),
    (0x2B000, 25, "DMA3"),
];
const SSPP_SRC_SIZE: usize = 0x00;
const SSPP_SRC0_ADDR: usize = 0x14;
const SSPP_SRC_YSTRIDE0: usize = 0x24;
const SSPP_SRC_FORMAT: usize = 0x30;
/// The ping-pong blocks (tear check, autorefresh), PP_n at 0x71000 + n * 0x800.
const PP: [usize; 4] = [0x71000, 0x71800, 0x72000, 0x72800];
const PP_AUTOREFRESH_CONFIG: usize = 0x30;
/// CTL_FLUSH bit 17: the CTL itself.
const FLUSH_CTL: u32 = 1 << 17;

/// The continuous-splash framebuffer the phone's tree reserves (`cont_splash_region@9d400000`): where a pipe must be reading from for this file
/// to touch anything.
pub const SPLASH_PA: usize = 0x9D40_0000;
pub const SPLASH_BYTES: usize = 0x0240_0000;

/// What was found (0: nothing usable): the framebuffer, its geometry, the CTL that drives it and the flush bits of its pipes.
static FB_PA: AtomicUsize = AtomicUsize::new(0);
static WIDTH: AtomicUsize = AtomicUsize::new(0);
static HEIGHT: AtomicUsize = AtomicUsize::new(0);
static STRIDE: AtomicUsize = AtomicUsize::new(0);
static CTL_IDX: AtomicUsize = AtomicUsize::new(usize::MAX);
static FLUSH_BITS: AtomicU32 = AtomicU32::new(0);
static FORMAT: AtomicU32 = AtomicU32::new(0);
static AUTOREFRESH: AtomicU32 = AtomicU32::new(0);
static LAST_KICK: AtomicU64 = AtomicU64::new(0);
/// The register block of the one pipe that reads the screen (0: none, or more than one: the picture is then not flipped).
static PIPE_BLOCK: AtomicUsize = AtomicUsize::new(0);

fn r32(off: usize) -> u32 {
    // SAFETY: `off` is one of the MDSS register offsets above; the MDSS sits in the device block `map_devices` maps (identity, first GiB), and
    // the boot loader left its clocks and power domain on (it is scanning out). Aligned 32-bit volatile read.
    unsafe { read_volatile((MDSS + off) as *const u32) }
}

fn w32(off: usize, v: u32) {
    // SAFETY: as `r32`, for a write; only CTL_FLUSH and CTL_START of the CTL found in use are ever written (and, in a FAJITA_TEARCHECK build, PP_TEAR_CHECK_EN).
    unsafe { write_volatile((MDSS + off) as *mut u32, v) }
}

/// The geometry of the screen the boot loader set up.
#[derive(Clone, Copy)]
pub struct Screen {
    pub pa: usize,
    pub width: usize,
    pub height: usize,
    /// Bytes per row.
    pub stride: usize,
    /// Bytes per pixel (4 for the 32-bit formats, 3 for RGB888).
    pub bpp: usize,
}

/// Find the pipe(s) that read the splash framebuffer and the CTL that drives the DSI interface. Returns what was found.
/// (Boot core, MMU on.)
pub fn probe() -> Option<Screen> {
    let mut bits = 0u32;
    // every pipe that reads the splash buffer: (address, width, height, stride)
    let mut pipes = [(0usize, 0usize, 0usize, 0usize); SSPP.len()];
    let mut n = 0;
    for &(off, bit, name) in SSPP.iter() {
        let addr = r32(off + SSPP_SRC0_ADDR) as usize;
        if !(SPLASH_PA..SPLASH_PA + SPLASH_BYTES).contains(&addr) {
            continue;
        }
        let size = r32(off + SSPP_SRC_SIZE);
        let (w, h) = ((size & 0xFFFF) as usize, (size >> 16) as usize);
        let stride = (r32(off + SSPP_SRC_YSTRIDE0) & 0xFFFF) as usize;
        let format = r32(off + SSPP_SRC_FORMAT);
        crate::kprintln!("[mdp] pipe {name} reads {addr:#x}: {w}x{h}, stride {stride}, format {format:#x}");
        if w == 0 || h == 0 || stride < w * 3 {
            continue;
        }
        bits |= 1 << bit;
        FORMAT.store(format, Relaxed);
        pipes[n] = (addr, w, h, stride);
        n += 1;
    }
    // Two pipes side by side may split one screen (each reads half of every row): the screen starts at the lowest address, and its width
    // reaches the right edge of the pipe that ends furthest right.
    if n == 1 {
        if let Some(&(off, _, _)) = SSPP.iter().find(|&&(off, _, _)| r32(off + SSPP_SRC0_ADDR) as usize == pipes[0].0) {
            PIPE_BLOCK.store(MDSS + off, Relaxed);
        }
    }
    let first = *pipes[..n].iter().min_by_key(|p| p.0)?;
    let (pa, stride) = (first.0, first.3);
    let bpp = if stride >= first.1 * 4 { 4 } else { 3 };
    let width = pipes[..n].iter().map(|p| (p.0 - pa) % stride / bpp + p.1).max().unwrap_or(first.1).min(stride / bpp);
    let height = pipes[..n].iter().map(|p| p.2).max().unwrap_or(first.2);
    let s = Screen { pa, width, height, stride, bpp };
    // the CTL in use names an interface in CTL_TOP bits 7:4 (DSI0 is INTF_1)
    let ctl = (0..CTL.len()).find(|&i| r32(CTL[i] + CTL_TOP) & 0xF0 != 0)?;
    let top = r32(CTL[ctl] + CTL_TOP);
    for (i, &pp) in PP.iter().enumerate() {
        let a = r32(pp + PP_AUTOREFRESH_CONFIG);
        if a & 1 << 31 != 0 {
            crate::kprintln!("[mdp] ping-pong {i}: autorefresh is on (every {} frames)", a & 0xFFFF);
            AUTOREFRESH.store(1, Relaxed);
        }
    }
    // (read only: what the ping-pong blocks' tear check holds: TEAR_CHECK_EN, SYNC_CONFIG_VSYNC, SYNC_CONFIG_HEIGHT, SYNC_WRCOUNT, VSYNC_INIT_VAL, INT_COUNT_VAL,
    // SYNC_THRESH, START_POS, RD_PTR_IRQ, WR_PTR_IRQ, OUT_LINE_COUNT, LINE_COUNT, AUTOREFRESH_CONFIG: Linux `dpu_hw_pingpong.c`, offsets 0x00 to 0x30)
    for (i, &pp) in PP.iter().enumerate().take(2) {
        let mut v = [0u32; 13];
        for (k, w) in v.iter_mut().enumerate() {
            *w = r32(pp + k * 4);
        }
        crate::kprintln!("[mdp] ping-pong {i} registers 0x00..0x30: {:08x?}", v);
    }
    // Debug (FAJITA_TEARCHECK builds): switch on ping-pong 0's tear check, which ABL configures (sync height, thresholds, vsync counter) but leaves disabled, so the
    // panel is sent frames on the display processor's own timer and the flip lands mid-refresh. Linux enables it (`dpu_hw_pingpong.c`, `PP_TEAR_CHECK_EN` = 1).
    if option_env!("FAJITA_TEARCHECK").is_some() && AUTOREFRESH.load(Relaxed) != 0 {
        w32(PP[0], 1);
        crate::kprintln!("[mdp] tear check enabled on ping-pong 0 (was {:#x}, now {:#x})", 0, r32(PP[0]));
    } else {
        crate::kprintln!("[mdp] tear check left as ABL set it ({:#x})", r32(PP[0]));
    }
    crate::kprintln!(
        "[mdp] CTL_{ctl} drives the panel (CTL_TOP {top:#x}: interface {}, {} mode); kick = CTL_FLUSH {:#x} + CTL_START",
        top >> 4 & 0xF,
        if top & 1 << 17 != 0 { "command" } else { "video" },
        bits | FLUSH_CTL
    );
    FB_PA.store(s.pa, Relaxed);
    WIDTH.store(s.width, Relaxed);
    HEIGHT.store(s.height, Relaxed);
    STRIDE.store(s.stride, Relaxed);
    CTL_IDX.store(ctl, Relaxed);
    FLUSH_BITS.store(bits | FLUSH_CTL, Relaxed);
    Some(s)
}

/// What `probe` found, if anything.
pub fn screen() -> Option<Screen> {
    let pa = FB_PA.load(Relaxed);
    (pa != 0).then(|| {
        let (width, stride) = (WIDTH.load(Relaxed), STRIDE.load(Relaxed));
        Screen { pa, width, height: HEIGHT.load(Relaxed), stride, bpp: if stride >= width * 4 { 4 } else { 3 } }
    })
}

/// The CTL index and its flush bits, for the display driver (it kicks the same path).
pub fn ctl() -> Option<(usize, u32)> {
    let c = CTL_IDX.load(Relaxed);
    (c != usize::MAX).then(|| (c, FLUSH_BITS.load(Relaxed)))
}

/// The physical address of the register block of the screen's pipe, when one pipe alone reads it: the display driver points `SRC0_ADDR` (offset 0x14) at another
/// buffer and flushes the CTL to flip, which the display processor does between two frames.
pub fn pipe_block() -> Option<usize> {
    let b = PIPE_BLOCK.load(Relaxed);
    (b != 0).then_some(b)
}

/// Whether ABL left the ping-pong's autorefresh on: then the panel follows the framebuffer by itself and must not be kicked.
pub fn autorefresh() -> bool {
    AUTOREFRESH.load(Relaxed) != 0
}

pub fn format() -> u32 {
    FORMAT.load(Relaxed)
}

fn now() -> u64 {
    let c: u64;
    // SAFETY: reads CNTPCT_EL0, the system counter; no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntpct_el0", out(reg) c, options(nomem, nostack)) };
    c
}

/// Send the framebuffer to the panel once. Unless `force`, at most one kick per 20 ms (a frame takes about 16 ms at 60 Hz; a kick while one is
/// still being sent is not needed: the next one carries the newer picture).
pub fn kick(force: bool) {
    // With autorefresh on (ABL leaves it on: the panel is re-sent the buffer every frame by the hardware), nothing is needed, and a CTL_START
    // on top of it froze the picture (third run on the phone: the screen stopped after the first line). Linux never kicks with it on.
    if autorefresh() {
        return;
    }
    let Some((ctl, bits)) = ctl() else { return };
    let t = now();
    // 19.2 MHz counter: 20 ms = 384 000 ticks
    if !force && t.wrapping_sub(LAST_KICK.load(Relaxed)) < 384_000 {
        return;
    }
    LAST_KICK.store(t, Relaxed);
    w32(CTL[ctl] + CTL_FLUSH, bits);
    w32(CTL[ctl] + CTL_START, 1);
}

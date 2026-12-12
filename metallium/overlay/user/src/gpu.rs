// SPDX-License-Identifier: GPL-2.0-only
//! Display: the OnePlus 6T's screen (role 12), 1080x2340, through the framebuffer the boot loader left scanning out.
//!
//! The console (and every other client) draws into a back buffer in ordinary RAM (slot 4; the other ttys' in slots 7..9) and asks for a
//! rectangle to be presented. Presenting copies the rectangle into the splash framebuffer the display processor reads (slot 2, device memory)
//! and then sends the panel a frame: the 6T's panel is a command-mode panel, so a picture only reaches the glass when the display processor's
//! CTL path is kicked (CTL_FLUSH, then CTL_START; slot 1 is the page of CTL registers). The kernel found the screen's geometry and the CTL the
//! boot loader uses (`platform/mdp.rs`) and left them in this driver's command page (slot 3) at 0x100; writing `TAKEN` into its first word
//! tells the kernel to stop drawing its log on the screen.
use metallium_driver_rt::proto::gpu::*;
use metallium_driver_rt::*;

/// The screen size: the 6T's panel, portrait.
pub const W: usize = 1080;
pub const H: usize = 2340;

const CTL_VA: usize = 0x8020_0000;
const CMD_VA: usize = 0x8022_0000;
/// The buffers in the large shared-memory window: four back buffers (10 MiB apart), then the scanned-out one.
const FB_VA: usize = 0xBC00_0000;
const FB_STRIDE: usize = 0xA0_0000;
const FRONT_VA: usize = 0xBE80_0000;
const MAX_BUFFERS: usize = 4;
/// The compositor's second buffer for tty 0 (stage 7c): after the scanned-out one (slot 10, `OBJ_GPU_FB_BACK`). Its buffer number inside the driver is `BACK_ID`.
const BACK_SLOT: u64 = 10;
const BACK_VA: usize = FRONT_VA + FB_STRIDE;
const BACK_ID: usize = MAX_BUFFERS;

/// The handshake with the kernel (`platform.rs`: `HANDOVER_INFO`, `INFO_MAGIC`; `platform/fbcon.rs`: `TAKEN`).
const TAKEN: u32 = 0x444C_544D;
const INFO: usize = 0x100;
const INFO_MAGIC: u32 = 0x4154_4A46;
/// CTL registers, from the CTL's base (`dpu_hw_ctl.c`).
const CTL_FLUSH: usize = 0x18;
const CTL_START: usize = 0x1C;

struct Panel {
    stride: usize,
    bpp: usize,
    /// The CTL's offset in the CTL page and its flush bits.
    ctl: usize,
    flush: u32,
    buffers: usize,
    active: usize,
    /// The second buffer of tty 0 exists, and which of the two (0 or `BACK_ID`) holds the picture the screen shows (or would, were tty 0 in front).
    back: bool,
    shown0: usize,
    /// A number that is new every time the driver starts (`GPU_FLIP`'s generation: a client that flips must know this run's buffers).
    generation: u64,
}

/// The system counter (19.2 MHz) for the timing lines below.
fn counter() -> u64 {
    let v: u64;
    // SAFETY: CNTVCT_EL0 is readable at EL0 (the kernel sets CNTKCTL_EL1 for it); no memory is touched.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) v, options(nomem, nostack)) };
    v
}

/// Debug (FAJITA_GPU_TIMING builds): every 5 s one short line: presents since the last line, the slowest copy and kick (microseconds), the longest
/// gap between two presents (milliseconds). A frozen display driver shows as the line not coming.
static mut STATS: (u32, u64, u64, u64, u64, u64) = (0, 0, 0, 0, 0, 0); // (count, max copy, max kick, max gap, last end, last line)

fn cmd32(off: usize) -> u32 {
    // SAFETY: CMD_VA is the command page mapped in `init` (4096 bytes); callers pass 4-aligned offsets below 0x120.
    unsafe { read_volatile((va(CMD_VA) + off) as *const u32) }
}

impl Panel {
    fn ctl_write(&self, off: usize, v: u32) {
        // SAFETY: the CTL page (slot 1, device memory) mapped in `init`; `self.ctl + off` < 0xA00, inside the page.
        unsafe { write_volatile((va(CTL_VA) + self.ctl + off) as *mut u32, v) }
    }

    fn ctl_read(&self, off: usize) -> u32 {
        // SAFETY: as `ctl_write`, for a read.
        unsafe { read_volatile((va(CTL_VA) + self.ctl + off) as *const u32) }
    }

    /// Send the scanned-out buffer to the panel: wait (at most ~30 ms) for a frame still being sent, then flush and start.
    fn kick(&self) {
        if self.flush == 0 {
            return; // (autorefresh: the hardware re-sends the buffer every frame by itself)
        }
        let deadline = ticks() + 3;
        while self.ctl_read(CTL_START) & 1 != 0 && ticks() < deadline {}
        self.ctl_write(CTL_FLUSH, self.flush);
        self.ctl_write(CTL_START, 1);
    }

    /// Copy a rectangle of back buffer `b` to the scanned-out buffer (the panel's pixel format: opaque, 32 or 24 bits). The scanned-out buffer
    /// is mapped as normal cached memory (`platform.rs`: a `Dma` object, not device memory, where every store was a separate bus transaction
    /// and a full screen took far too long), so the copy is plain stores, and each row is cleaned to memory (`dma::clean`, which ends with a
    /// barrier) before the caller kicks the panel: the display processor reads memory, not the CPU's caches.
    fn copy(&self, b: usize, x: usize, y: usize, w: usize, h: usize) {
        let back = va(if b == BACK_ID { BACK_VA } else { FB_VA + b * FB_STRIDE }) as *const u32;
        let front = va(FRONT_VA);
        for row in y..y + h {
            let at = front + row * self.stride + x * self.bpp;
            // SAFETY: (x..x+w, row) is inside the W x H screen (the callers check), so the reads are inside back buffer `b` (W*H words, mapped in
            // `init`) and the writes inside the scanned-out buffer (stride * H bytes, mapped in `init`, normal memory, 4-aligned rows for 32-bit).
            unsafe {
                let src = core::slice::from_raw_parts(back.add(row * W + x), w);
                if self.bpp == 4 {
                    let dst = core::slice::from_raw_parts_mut(at as *mut u32, w);
                    for (d, s) in dst.iter_mut().zip(src) {
                        *d = *s | 0xFF00_0000;
                    }
                } else {
                    let dst = core::slice::from_raw_parts_mut(at as *mut u8, w * 3);
                    for (d, s) in dst.chunks_exact_mut(3).zip(src) {
                        d[0] = *s as u8;
                        d[1] = (*s >> 8) as u8;
                        d[2] = (*s >> 16) as u8;
                    }
                }
            }
            metallium_driver_rt::dma::clean(at, w * self.bpp);
        }
    }

    fn present(&self, b: usize, x: usize, y: usize, w: usize, h: usize) {
        if b == self.active {
            let t0 = counter();
            self.copy(if b == 0 { self.shown0 } else { b }, x, y, w, h);
            let t1 = counter();
            self.kick();
            let t2 = counter();
            self.log_timing(x, y, w, h, t0, t1, t2);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn log_timing(&self, _x: usize, _y: usize, _w: usize, _h: usize, t0: u64, t1: u64, t2: u64) {
        if option_env!("FAJITA_GPU_TIMING").is_none() {
            return;
        }
        // SAFETY: the display driver is one single-threaded task; STATS is only used here.
        unsafe {
            let st = &mut *(&raw mut STATS);
            st.0 += 1;
            st.1 = st.1.max((t1 - t0) / 19);
            st.2 = st.2.max((t2 - t1) / 19);
            if st.4 != 0 {
                st.3 = st.3.max((t0 - st.4) / 19200);
            }
            st.4 = t2;
            if t2 - st.5 >= 5 * 19_200_000 {
                println!("[gpu] {} presents, slowest copy {} us, kick {} us, longest gap {} ms", st.0, st.1, st.2, st.3);
                *st = (0, 0, 0, 0, t2, t2);
            }
        }
    }
}

fn init() -> Result<Panel, &'static str> {
    if mem_map(1, CTL_VA, true) != 0 || mem_map(3, CMD_VA, true) != 0 || mem_map(2, FRONT_VA, true) != 0 || mem_map(4, FB_VA, true) != 0 {
        return Err("mapping failed");
    }
    if cmd32(INFO) != INFO_MAGIC {
        return Err("the kernel left no description of the screen");
    }
    let (w, h, stride, bpp, ctl, flush) = (cmd32(INFO + 4) as usize, cmd32(INFO + 8) as usize, cmd32(INFO + 12) as usize, cmd32(INFO + 16) as usize, cmd32(INFO + 20) as usize, cmd32(INFO + 24));
    if (w, h) != (W, H) || !(bpp == 3 || bpp == 4) || stride < W * bpp || ctl > 4 {
        return Err("the screen is not the one this driver is built for");
    }
    let (s2, _, front_pages, _) = cap_info(2);
    let (s4, _, back_pages, _) = cap_info(4);
    if s2 != 0 || s4 != 0 || (front_pages as usize) * 4096 < stride * H || (back_pages as usize) * 4096 < W * H * 4 {
        return Err("a buffer is too small");
    }
    let mut p = Panel { stride, bpp, ctl: ctl * 0x200, flush, buffers: 1, active: 0, back: false, shown0: 0, generation: (ticks() << 8 | 1) & 0x7FFF_FFFF | 1 };
    for b in 1..MAX_BUFFERS {
        if mem_map(7 + b as u64 - 1, FB_VA + b * FB_STRIDE, true) != 0 {
            break;
        }
        p.buffers = b + 1;
    }
    // the compositor's second buffer for tty 0, where the machine has one (it has the tty buffers too)
    if mem_map(BACK_SLOT, BACK_VA, true) == 0 {
        let (s, _, pages, _) = cap_info(BACK_SLOT);
        p.back = s == 0 && (pages as usize) * 4096 >= W * H * 4;
    }
    // from here on the screen is this driver's: the kernel stops drawing its log on it
    // SAFETY: the first word of the command page mapped above.
    unsafe { write_volatile(va(CMD_VA) as *mut u32, TAKEN) };
    println!("[gpu] {W}x{H} panel, {bpp} bytes a pixel, {stride} a row; CTL_{ctl}, flush bits {flush:#x}; {} buffer(s){}", p.buffers, if p.back { ", second buffer for tty 0" } else { "" });
    Ok(p)
}

/// The Adreno's command queue, when the kernel brought the GPU up (`FAJITA_GPU3D` builds: slot 14 the page holding CP_RB_RPTR/WPTR, slot 30 the ring
/// and the scratch page after it; the ring's physical address, the write pointer and the ring size are in the command page at `G3D_INFO`).
const G3D_INFO: usize = 0x140;
const G3D_MAGIC: u32 = 0x4433_5047;
const G3D_REGS_VA: usize = 0x8024_0000;
const G3D_RING_VA: usize = 0x8030_0000;
const G3D_RBBM_VA: usize = 0x8026_0000;
const G3D_CB0_VA: usize = 0x8028_0000;
const G3D_GMU_DCVS_VA: usize = 0x802A_0000;
const G3D_GMU_INTR_VA: usize = 0x802C_0000;
/// GPU performance levels (indexes into the GMU's frequency table: 1 is 257 MHz, 7 is 710 MHz) and how long the GPU may sit unused at the high one (100 ms in counter ticks).
const PERF_LOW: u32 = 1;
const PERF_HIGH: u32 = 7;
const PERF_IDLE_TICKS: u64 = 1_920_000;
const CP_RB_RPTR: usize = 0x18;
const CP_RB_WPTR: usize = 0x1C;
const CP_EVENT_WRITE: u32 = 70;
const CACHE_FLUSH_TS: u32 = 4;
const CP_WAIT_FOR_IDLE: u32 = 38;
/// Debug (`FAJITA_GPU2D=<n>`): how much of the fill's command list is sent (1 none: only the memory side is exercised, 2 the cache events and the CCU layout, 3 the blit's setup,
/// 4 the end markers and the blit-mode switch, 5 and up all of it). A hung GPU can reset the phone without a log, so a step at a time.
const STEP: u32 = match option_env!("FAJITA_GPU2D") {
    Some(s) => (s.as_bytes()[0] - b'0') as u32,
    None => 5,
};
const CP_BLIT: u32 = 44;

/// The CP's packet header: opcode and dword count, each with its odd-parity bit (`pkt7_hdr`).
fn pkt7(opcode: u32, count: u32) -> u32 {
    let parity = |v: u32| !v.count_ones() & 1;
    0x7000_0000 | count & 0x3FFF | parity(count) << 15 | (opcode & 0x7F) << 16 | parity(opcode) << 23
}

/// A register write packet: `count` values for the registers from `reg`.
fn pkt4(reg: u32, count: u32) -> u32 {
    let parity = |v: u32| !v.count_ones() & 1;
    0x4000_0000 | count | parity(count) << 7 | (reg & 0x3FFFF) << 8 | parity(reg) << 27
}

/// The engine ignores the low 6 bits of a surface's address: round it down and say how many pixels (4 bytes) the surface's x origin moves.
fn align64(addr: u64) -> (u64, u32) {
    (addr & !63, (addr & 63) as u32 / 4)
}

struct Gpu3d {
    /// The display buffers' physical addresses: tty 0's (0) and its twin (0 if none).
    fb: [u64; 2],
    seq: u32,
    /// Whether the GPU is at `PERF_HIGH`, and when it was last used.
    high: bool,
    last_use: u64,
    switches: u32,
    /// Debug: microseconds spent in cache maintenance and in the GPU (submit to fence) by `fill_rect`.
    t_cache: u64,
    t_gpu: u64,
    ring_pa: u64,
    size: u32,
    wptr: u32,
}

impl Gpu3d {
    fn init() -> Option<Gpu3d> {
        if cmd32(G3D_INFO) != G3D_MAGIC || mem_map(14, G3D_REGS_VA, true) != 0 || mem_map(30, G3D_RING_VA, true) != 0 || mem_map(24, G3D_GMU_DCVS_VA, true) != 0 || mem_map(25, G3D_GMU_INTR_VA, true) != 0 {
            return None;
        }
        Some(Gpu3d { fb: [cmd32(G3D_INFO + 16) as u64, cmd32(G3D_INFO + 20) as u64], seq: 0, high: true, last_use: counter(), switches: 0, t_cache: 0, t_gpu: 0, ring_pa: cmd32(G3D_INFO + 4) as u64, wptr: cmd32(G3D_INFO + 8), size: cmd32(G3D_INFO + 12) })
    }

    /// Ask the GMU for performance level `index` (`a6xx_gmu_set_freq`, legacy GMU: the DCVS words, then the out-of-band request bit 23, acknowledged in bit 31 of the interrupt
    /// status and cleared by writing bit 31). Returns whether it was acknowledged within 10 ms.
    fn set_perf(&mut self, index: u32) -> bool {
        let rd = |base: usize, off: usize| {
            // SAFETY: the GMU register pages mapped in `init`; the offsets are words inside them.
            unsafe { read_volatile((va(base) + off) as *const u32) }
        };
        let wr = |base: usize, off: usize, v: u32| {
            // SAFETY: as above.
            unsafe { write_volatile((va(base) + off) as *mut u32, v) }
        };
        // (GMU register numbers 0x1CBFC.. are at byte 0x72FF0.. from the GPU's base: the DCVS page holds them at 0xFF0; the interrupt words 0x1F991, 0x1F992, 0x1F994 at 0x644, 0x648, 0x650 of the other)
        wr(G3D_GMU_DCVS_VA, 0xFF0, 0); // GMU_DCVS_ACK_OPTION
        wr(G3D_GMU_DCVS_VA, 0xFF4, 3 << 28 | index); // GMU_DCVS_PERF_SETTING
        wr(G3D_GMU_DCVS_VA, 0xFF8, 0xFF); // GMU_DCVS_BW_SETTING: the firmware chooses
        wr(G3D_GMU_INTR_VA, 0x650, 1 << 23); // GMU_HOST2GMU_INTR_SET: DCVS_SET
        let start = counter();
        let mut ok = false;
        while counter() - start < 192_000 {
            if rd(G3D_GMU_INTR_VA, 0x648) & 1 << 31 != 0 {
                ok = true;
                break;
            }
        }
        wr(G3D_GMU_INTR_VA, 0x644, 1 << 31); // GMU_GMU2HOST_INTR_CLR
        wr(G3D_GMU_INTR_VA, 0x650, 1 << 31); // clear the request
        let ret = rd(G3D_GMU_DCVS_VA, 0xFFC); // GMU_DCVS_RETURN
        if self.switches < 6 {
            println!("[gpu3d] performance level {index}: {} in {} us, GMU answers {ret}", if ok { "acknowledged" } else { "NOT acknowledged" }, (counter() - start) / 19);
        }
        self.switches += 1;
        ok
    }

    /// Before GPU work: back to the high level if it was lowered.
    fn wake(&mut self) {
        if !self.high && self.set_perf(PERF_HIGH) {
            self.high = true;
        }
        self.last_use = counter();
    }

    /// After a while without GPU work, lower the level. Returns whether it is lowered (or already was).
    fn doze(&mut self) -> bool {
        if self.high && counter() - self.last_use > PERF_IDLE_TICKS && self.set_perf(PERF_LOW) {
            self.high = false;
        }
        !self.high
    }

    /// What the GPU says about itself (debug windows: slot 12 the RBBM page, slot 13 the SMMU context bank): status words and the SMMU's fault registers.
    fn report(&self, what: &str) {
        let (a, b) = (mem_map(12, G3D_RBBM_VA, true), mem_map(13, G3D_CB0_VA, true));
        if a != 0 || b != 0 {
            println!("[gpu3d] {what}: the debug windows did not map ({a}, {b})");
            return;
        }
        let rd = |base: usize, off: usize| {
            // SAFETY: device pages mapped just above, offsets inside them.
            unsafe { read_volatile((va(base) + off) as *const u32) }
        };
        println!(
            "[gpu3d] {what}: RBBM_STATUS {:#x}, RBBM_STATUS3 {:#x}, INT_0 {:#x}, CP_HW_FAULT {:#x}; SMMU FSR {:#x}, FAR {:#x}, FSYNR0 {:#x}",
            rd(G3D_RBBM_VA, 0x840), rd(G3D_RBBM_VA, 0x84C), rd(G3D_RBBM_VA, 0x804), self.reg(0x84), rd(G3D_CB0_VA, 0x58), rd(G3D_CB0_VA, 0x60), rd(G3D_CB0_VA, 0x68)
        );
    }

    fn reg(&self, off: usize) -> u32 {
        // SAFETY: the GPU register page (slot 14, device memory) mapped in `init`; `off` is 0x18 or 0x1C.
        unsafe { read_volatile((va(G3D_REGS_VA) + off) as *const u32) }
    }

    /// Put `words` on the ring and tell the CP (wraps with NOPs when they do not fit before the end). Returns the new write pointer.
    fn submit(&mut self, words: &[u32]) -> u32 {
        let ring = va(G3D_RING_VA) as *mut u32;
        let n = words.len() as u32;
        if self.wptr + n > self.size {
            let pad = self.size - self.wptr; // (one NOP packet filling up to the end)
            // SAFETY: indices below `size` dwords, inside the ring mapped in `init`.
            unsafe { write_volatile(ring.add(self.wptr as usize), pkt7(16, pad - 1)) };
            for i in 1..pad {
                unsafe { write_volatile(ring.add((self.wptr + i) as usize), 0) };
            }
            self.wptr = 0;
        }
        for (i, &w) in words.iter().enumerate() {
            // SAFETY: as above: `wptr + n <= size`.
            unsafe { write_volatile(ring.add(self.wptr as usize + i), w) };
        }
        metallium_driver_rt::dma::clean(va(G3D_RING_VA) + self.wptr as usize * 4, words.len() * 4);
        self.wptr += n;
        // SAFETY: CP_RB_WPTR in the register page mapped in `init`; the clean above ended with a barrier, so the CP sees the packets first.
        unsafe { write_volatile((va(G3D_REGS_VA) + CP_RB_WPTR) as *mut u32, self.wptr) };
        self.wptr
    }

    /// Wait (at most 100 ms) until the CP has read everything up to `wptr`.
    fn idle(&self, wptr: u32) -> bool {
        let start = counter();
        while self.reg(CP_RB_RPTR) != wptr {
            if counter() - start > 1_920_000 {
                return false;
            }
        }
        true
    }

    /// The 2D engine's solid fill (Mesa `fd6_clear_surface`, `emit_blit_setup`, `emit_blit_fini`): a rectangle of an RGBA8 linear surface at GPU address `dst`
    /// (rows `pitch` bytes apart) in `rgba` (bytes in memory order). Returns whether the CP read it all.
    fn fill(&mut self, dst: u64, pitch: u32, rect: (u32, u32, u32, u32), rgba: [u8; 4]) -> bool {
        self.blit2d(dst, pitch, rect, Some(rgba), None)
    }

    /// The 2D engine's copy (Mesa `emit_blit_texture`): the rectangle `(sx, sy)` of the surface at `src` (same pitch) to `rect` of the one at `dst`, same size, no scaling.
    fn copy(&mut self, dst: u64, pitch: u32, rect: (u32, u32, u32, u32), src: u64, (sx, sy): (u32, u32)) -> bool {
        self.blit2d(dst, pitch, rect, None, Some((src, sx, sy)))
    }

    /// One 2D-engine operation: a solid fill (`solid`) or a copy from `src` = (address, x, y), into the rectangle `(x, y, w, h)` of the surface at `dst`.
    fn blit2d(&mut self, dst: u64, pitch: u32, (x, y, w, h): (u32, u32, u32, u32), solid: Option<[u8; 4]>, src: Option<(u64, u32, u32)>) -> bool {
        const FMT_8888_UNORM: u32 = 48;
        const R2D_UNORM8: u32 = 16;
        let blit_cntl = 0xF << 20 | FMT_8888_UNORM << 8 | R2D_UNORM8 << 24 | if solid.is_some() { 1 << 7 } else { 0 }; // mask, colour format, ifmt, solid colour
        let rgba = solid.unwrap_or([0; 4]);
        struct Cmds {
            c: [u32; 128],
            n: usize,
        }
        impl Cmds {
            fn put(&mut self, v: u32) {
                self.c[self.n] = v;
                self.n += 1;
            }
            /// A progress mark: the CP writes `v` at GPU address `at` once everything before it has run.
            fn mark(&mut self, at: u64, v: u32) {
                for w in [pkt7(CP_EVENT_WRITE, 4), CACHE_FLUSH_TS, at as u32, (at >> 32) as u32, v] {
                    self.put(w);
                }
            }
            fn reg(&mut self, reg: u32, vals: &[u32]) {
                self.put(pkt4(reg, vals.len() as u32));
                for &v in vals {
                    self.put(v);
                }
            }
        }
        let scratch = self.ring_pa + self.size as u64 * 4;
        let mark_at = scratch + 32; // (words 8, 10, 12, 14 of the scratch page)
        let mut k = Cmds { c: [0; 128], n: 0 };
        // flush and invalidate the colour and depth caches (the CCU), wait for the engine, set the CCU's layout (sysmem, 2 CCUs of 64 KiB)
        for ev in [25u32, 24] {
            k.put(pkt7(CP_EVENT_WRITE, 1));
            k.put(ev);
        }
        if src.is_some() {
            k.put(pkt7(CP_EVENT_WRITE, 1));
            k.put(49); // CACHE_INVALIDATE: the texture cache must not hold the source's old contents
        }
        k.put(pkt7(CP_WAIT_FOR_IDLE, 0));
        k.reg(0x8E07, &[0x1000_0000]); // RB_CCU_CNTL: colour cache at 128 KiB, full size
        k.mark(mark_at, 0xA1);
        let m0 = k.n;
        k.reg(0x8405, &[x | y << 16, (x + w - 1) | (y + h - 1) << 16]); // GRAS_2D_DST_TL, _BR
        if let Some((_, sx, sy)) = src {
            k.reg(0x8401, &[sx << 8, (sx + w - 1) << 8, sy << 8, (sy + h - 1) << 8]); // GRAS_2D_SRC_TL_X, BR_X, TL_Y, BR_Y
        }
        if solid.is_some() {
            k.reg(0x8C2C, &[rgba[0] as u32, rgba[1] as u32, rgba[2] as u32, rgba[3] as u32]); // RB_2D_SRC_SOLID_C0..3
        }
        k.reg(0x8C00, &[blit_cntl]); // RB_2D_BLIT_CNTL
        k.reg(0x8400, &[blit_cntl]); // GRAS_2D_BLIT_CNTL
        k.reg(0xACC0, &[1 | FMT_8888_UNORM << 3 | 0xF << 12]); // SP_2D_DST_FORMAT: normalised, format, mask
        k.reg(0x8C01, &[0]); // RB_2D_UNKNOWN_8C01
        if let Some((sa, _, sy)) = src {
            // SP_PS_2D_SRC_INFO (format, "unk20", "unk22"), _SIZE (width, height), _SRC (64 bit), _PITCH (in units of 64 bytes, from bit 9)
            k.reg(0xB4C0, &[FMT_8888_UNORM | 1 << 20 | 1 << 22, pitch / 4 | (sy + h) << 15, sa as u32, (sa >> 32) as u32, (pitch >> 6) << 9]);
        }
        k.reg(0x8C17, &[FMT_8888_UNORM, dst as u32, (dst >> 32) as u32, pitch >> 6]); // (the pitch in units of 64 bytes) // RB_2D_DST_INFO, RB_2D_DST (64 bit), RB_2D_DST_PITCH
        k.mark(mark_at + 8, 0xB2);
        let m1 = k.n;
        k.put(pkt7(CP_EVENT_WRITE, 1));
        k.put(63); // LABEL
        k.put(pkt7(CP_WAIT_FOR_IDLE, 0));
        k.reg(0x8E04, &[0x0510_0000]); // RB_DBG_ECO_CNTL for blits (a630)
        k.mark(mark_at + 16, 0xC3);
        let m2 = k.n;
        k.put(pkt7(CP_BLIT, 1));
        k.put(3); // BLIT_OP_SCALE
        k.put(pkt7(CP_WAIT_FOR_IDLE, 0));
        k.reg(0x8E04, &[0x0410_0000]);
        k.mark(mark_at + 24, 0xD4);
        // the engine wrote through the colour cache (CCU): flush it to memory, then the GPU's other caches (events with a timestamp write a word when done)
        let fence = scratch + 16;
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        for (ev, at) in [(29u32, fence), (CACHE_FLUSH_TS, fence + 8)] {
            k.put(pkt7(CP_EVENT_WRITE, 4));
            k.put(ev);
            k.put(at as u32);
            k.put((at >> 32) as u32);
            k.put(seq);
        }
        k.mark(scratch + 64, seq); // (the completion word `fill` waits for)
        let (c, n) = (k.c, k.n);
        let _ = (m0, m1, m2);
        let w = self.submit(&c[..n]);
        if !self.idle(w) {
            return false;
        }
        // the completion mark lands after the GPU has run the blit and flushed its caches
        let word = (va(G3D_RING_VA) + self.size as usize * 4 + 64) as *const u32;
        let start = counter();
        loop {
            metallium_driver_rt::dma::flush(word as usize, 4);
            // SAFETY: a word of the scratch page, inside slot 30's mapping.
            if unsafe { read_volatile(word) } == seq {
                return true;
            }
            if counter() - start > 1_920_000 {
                return false;
            }
        }
    }

    /// Fill a rectangle of display buffer `buffer` (0 or `BACK_ID`; `fb` holds their physical addresses, which are also GPU addresses) with `argb` (0xAARRGGBB). The screen's rows are 4320 bytes
    /// and the engine's pitch is in units of 64, so the even rows and the odd rows are filled separately as surfaces of 8640 bytes a row.
    fn fill_rect(&mut self, buffer: usize, (x, y, w, h): (usize, usize, usize, usize), argb: u32) -> bool {
        let pa = match buffer {
            0 => self.fb[0],
            BACK_ID => self.fb[1],
            _ => 0,
        };
        let base = if buffer == BACK_ID { va(BACK_VA) } else { va(FB_VA) };
        if pa == 0 || w == 0 || h == 0 || x + w > W || y + h > H {
            return false;
        }
        self.wake();
        // the CPU's cached copy of the rectangle must not hide, or later overwrite, what the GPU writes
        let t0 = counter();
        for r in y..y + h {
            metallium_driver_rt::dma::flush(base + (r * W + x) * 4, w * 4);
        }
        let [a, rr, g, b] = [(argb >> 24) as u8, (argb >> 16) as u8, (argb >> 8) as u8, argb as u8];
        let t1 = counter();
        let mut ok = true;
        for parity in 0..2 {
            let r0 = y + (y + parity) % 2; // the first row of this parity at or below `y`
            let r0 = if r0 % 2 == parity { r0 } else { r0 + 1 };
            if r0 >= y + h {
                continue;
            }
            let rows = (y + h - r0).div_ceil(2);
            let (base, off) = align64(pa + (r0 * W * 4) as u64);
            ok &= self.fill(base, 2 * W as u32 * 4, (x as u32 + off, 0, w as u32, rows as u32), [b, g, rr, a]);
        }
        let t2 = counter();
        for r in y..y + h {
            metallium_driver_rt::dma::flush(base + (r * W + x) * 4, w * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// Copy a rectangle between display buffers (0 or `BACK_ID`): `w` x `h` pixels from (`sx`, `sy`) of `sbuf` to (`dx`, `dy`) of `dbuf`. Overlapping rectangles of one buffer are refused (the engine does
    /// not order its reads and writes). Rows go in two groups as for `fill_rect`: the screen's 4320-byte rows are not a multiple of 64.
    fn copy_rect(&mut self, sbuf: usize, dbuf: usize, (sx, sy): (usize, usize), (dx, dy): (usize, usize), (w, h): (usize, usize)) -> bool {
        let pa = |b: usize| match b {
            0 => self.fb[0],
            BACK_ID => self.fb[1],
            _ => 0,
        };
        let (spa, dpa) = (pa(sbuf), pa(dbuf));
        if spa == 0 || dpa == 0 || w == 0 || h == 0 || sx + w > W || dx + w > W || sy + h > H || dy + h > H {
            return false;
        }
        if sbuf == dbuf && sx < dx + w && dx < sx + w && sy < dy + h && dy < sy + h {
            return false;
        }
        self.wake();
        let va_of = |b: usize| if b == BACK_ID { va(BACK_VA) } else { va(FB_VA) };
        // the GPU reads what the CPU wrote (write it back) and writes where the CPU may hold lines (drop them)
        let t0 = counter();
        for r in 0..h {
            metallium_driver_rt::dma::flush(va_of(sbuf) + ((sy + r) * W + sx) * 4, w * 4);
            metallium_driver_rt::dma::flush(va_of(dbuf) + ((dy + r) * W + dx) * 4, w * 4);
        }
        let t1 = counter();
        let mut ok = true;
        for g in 0..2 {
            if h <= g {
                continue;
            }
            let rows = (h - g).div_ceil(2);
            let (dbase, doff) = align64(dpa + ((dy + g) * W * 4) as u64);
            let (sbase, soff) = align64(spa + ((sy + g) * W * 4) as u64);
            ok &= self.copy(dbase, 2 * W as u32 * 4, (dx as u32 + doff, 0, w as u32, rows as u32), sbase, (sx as u32 + soff, 0));
        }
        let t2 = counter();
        for r in 0..h {
            metallium_driver_rt::dma::flush(va_of(dbuf) + ((dy + r) * W + dx) * 4, w * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// A fence: flush the GPU's caches, then write `value` at `iova` (inside the scratch page after the ring).
    fn fence(&mut self, iova: u64, value: u32) -> bool {
        let w = self.submit(&[pkt7(CP_EVENT_WRITE, 4), CACHE_FLUSH_TS, iova as u32, (iova >> 32) as u32, value]);
        self.idle(w)
    }
}

pub fn gpu_driver() -> ! {
    println!("[gpu] driver starting (OnePlus 6T panel)");
    let mut p = match init() {
        Ok(p) => p,
        Err(e) => {
            println!("[gpu] init failed: {e}");
            exit(1)
        }
    };
    // the Adreno (builds with FAJITA_GPU3D): prove the queue works from here, then keep it for the clients
    let mut g3d = Gpu3d::init();
    if let Some(g) = g3d.as_mut() {
        let scratch = g.ring_pa + g.size as u64 * 4;
        let word = (va(G3D_RING_VA) + g.size as usize * 4 + 64) as *const u32;
        metallium_driver_rt::dma::flush(word as usize, 4);
        let ok = g.fence(scratch + 64, 0xFEED_0001);
        // the fence's write lands after the CP has read the packet (the cache flush comes first): poll for it, at most 100 ms
        let start = counter();
        let mut got = 0;
        while got != 0xFEED_0001 && counter() - start < 1_920_000 {
            metallium_driver_rt::dma::flush(word as usize, 4);
            // SAFETY: a word of the scratch page, inside slot 30's mapping.
            got = unsafe { read_volatile(word) };
        }
        println!("[gpu3d] fence from the driver task: {} (wrote {got:#x}), ring read {} of {}", if ok && got == 0xFEED_0001 { "ok" } else { "FAILED" }, g.reg(CP_RB_RPTR), g.wptr);
    }
    // the 2D engine: fill a rectangle of the test surface and look at the pixels
    if let Some(g) = g3d.as_mut() {
        const SURF_PITCH: u32 = 1024; // 256 pixels
        let surf_off = g.size as usize * 4 + 4096;
        let surf = g.ring_pa + surf_off as u64;
        let px = |x: usize, y: usize| (va(G3D_RING_VA) + surf_off + y * SURF_PITCH as usize + x * 4) as *const u32;
        // (the surface starts zeroed; the CPU's lines must not hide what the GPU writes)
        metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
        println!("[gpu3d] 2D fill test starting (surface at {surf:#x})");
        let ok = g.fill(surf, SURF_PITCH, (8, 4, 32, 16), [0x11, 0x22, 0x33, 0xFF]);
        println!("[gpu3d] 2D fill: the CP {} the commands", if ok { "read" } else { "did NOT read" });
        let start = counter();
        let (mut inside, mut outside) = (0, 0);
        while inside != 0xFF33_2211 && counter() - start < 1_920_000 {
            metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
            // SAFETY: inside the 64 KiB surface mapped with slot 30.
            unsafe {
                inside = read_volatile(px(20, 10));
                outside = read_volatile(px(40, 10)) | read_volatile(px(20, 3)) | read_volatile(px(7, 10)) | read_volatile(px(20, 20));
            }
        }
        // where did the fences land, and did anything at all reach the surface?
        let scratch_word = |o: usize| {
            metallium_driver_rt::dma::flush(va(G3D_RING_VA) + g.size as usize * 4, 4096);
            // SAFETY: the scratch page, in slot 30's mapping.
            unsafe { read_volatile((va(G3D_RING_VA) + g.size as usize * 4 + o) as *const u32) }
        };
        let (mut first, mut count) = (usize::MAX, 0);
        for i in 0..65536 / 4 {
            // SAFETY: inside the 64 KiB surface.
            let v = unsafe { read_volatile((va(G3D_RING_VA) + surf_off + i * 4) as *const u32) };
            if v != 0 {
                count += 1;
                if first == usize::MAX {
                    first = i * 4;
                }
            }
        }
        g.report("after the fill");
        println!("[gpu3d] 2D fill: marks after the CCU layout {:#x}, the setup {:#x}, the markers {:#x}, the blit {:#x} (wanted 0xa1, 0xb2, 0xc3, 0xd4); CCU-flush fence {:#x}, cache-flush fence {:#x}; {count} non-zero words in the surface, first at byte {}", scratch_word(32), scratch_word(40), scratch_word(48), scratch_word(56), scratch_word(16), scratch_word(24), first as isize);
        println!("[gpu3d] 2D fill {}: pixel inside {inside:#x} (wanted 0xff332211), outside {outside:#x} (wanted 0), ring read {} of {}", if ok && inside == 0xFF33_2211 && outside == 0 { "ok" } else { "FAILED" }, g.reg(CP_RB_RPTR), g.wptr);
    }
    // a rectangle of the real display buffer, through `fill_rect` (odd and even rows, an odd first row)
    if let Some(g) = g3d.as_mut() {
        let at = |x: usize, y: usize| (va(FB_VA) + (y * W + x) * 4) as *const u32;
        let (rx, ry, rw, rh) = (100, 101, 200, 50);
        let colour = 0xFF33_6699u32;
        // SAFETY: pixels inside the 1080x2340 buffer mapped in `init`.
        let before = unsafe { [read_volatile(at(rx - 1, ry + 5)), read_volatile(at(rx + rw, ry + 5)), read_volatile(at(rx + 5, ry - 1)), read_volatile(at(rx + 5, ry + rh)), read_volatile(at(rx - 1, ry + 4)), read_volatile(at(rx + rw, ry + 4)), read_volatile(at(rx - 9, ry + 3)), read_volatile(at(rx + rw + 8, ry + 3))] };
        let ok = g.fill_rect(0, (rx, ry, rw, rh), colour);
        // SAFETY: as above.
        let (inside, outside) = unsafe {
            let ins = [read_volatile(at(rx, ry)), read_volatile(at(rx + rw - 1, ry + rh - 1)), read_volatile(at(rx + 7, ry + 1)), read_volatile(at(rx + 7, ry + 2)), read_volatile(at(rx + rw - 1, ry)), read_volatile(at(rx, ry + 1)), read_volatile(at(rx + rw - 1, ry + 1)), read_volatile(at(rx, ry + rh - 1))];
            let out = [read_volatile(at(rx - 1, ry + 5)), read_volatile(at(rx + rw, ry + 5)), read_volatile(at(rx + 5, ry - 1)), read_volatile(at(rx + 5, ry + rh)), read_volatile(at(rx - 1, ry + 4)), read_volatile(at(rx + rw, ry + 4)), read_volatile(at(rx - 9, ry + 3)), read_volatile(at(rx + rw + 8, ry + 3))];
            (ins, out)
        };
        let good = ok && inside.iter().all(|&p| p == colour) && outside == before;
        println!("[gpu3d] display-buffer fill {}: inside {inside:x?} (wanted {colour:#x}), outside {outside:x?} (was {before:x?})", if good { "ok" } else { "FAILED" });
        g.report("after the display-buffer fill");
        // a copy: a pattern the CPU draws, copied from an odd row to an even row at another x, and compared pixel for pixel
        {
            let (sx, sy, dx, dy, w, h) = (20usize, 301usize, 500usize, 400usize, 130usize, 61usize);
            for r in 0..h {
                for c in 0..w {
                    // SAFETY: inside the 1080x2340 buffer mapped in `init`.
                    unsafe { write_volatile(at(sx + c, sy + r) as *mut u32, 0xFF00_0000 | (r as u32) << 12 | c as u32 * 3 + r as u32) };
                }
            }
            let ok = g.copy_rect(0, 0, (sx, sy), (dx, dy), (w, h));
            let mut bad = 0;
            for r in 0..h {
                for c in 0..w {
                    // SAFETY: as above.
                    if unsafe { read_volatile(at(dx + c, dy + r)) } != 0xFF00_0000 | (r as u32) << 12 | c as u32 * 3 + r as u32 {
                        bad += 1;
                    }
                }
            }
            // SAFETY: as above.
            let edge = unsafe { [read_volatile(at(dx - 1, dy + 3)), read_volatile(at(dx + w, dy + 3)), read_volatile(at(dx + 3, dy - 1)), read_volatile(at(dx + 3, dy + h))] };
            println!("[gpu3d] copy {}: {bad} of {} pixels differ; just outside {edge:x?} (wanted 0)", if ok && bad == 0 && edge == [0; 4] { "ok" } else { "FAILED" }, w * h);
            g.report("after the copy");
        }
        // how fast is a copy: 1080 x 1000, 540 x 400 and 100 x 40 from the top of the buffer to further down, by the GPU and by the CPU
        for (name, (w, h)) in [("1080x1000", (W, 1000)), ("540x400", (540, 400)), ("100x40", (100, 40))] {
            (g.t_cache, g.t_gpu) = (0, 0);
            let t0 = counter();
            let ok = g.copy_rect(0, 0, (0, 0), (0, 1200), (w, h));
            let gpu = (counter() - t0) / 19;
            let t1 = counter();
            for r in 0..h {
                // SAFETY: rows inside the buffer mapped in `init`; source and destination do not overlap.
                unsafe { core::ptr::copy_nonoverlapping((va(FB_VA) + r * W * 4) as *const u32, (va(FB_VA) + (1200 + r) * W * 4) as *mut u32, w) };
            }
            let cpu = (counter() - t1) / 19;
            println!("[gpu3d] copy {name}: GPU {gpu} us (cache work {} us, GPU {} us; {}), CPU {cpu} us (cached stores, not yet written back)", g.t_cache, g.t_gpu, if ok { "ok" } else { "FAILED" });
        }
        // the idle governor: lower the level, then time a full-screen fill (which raises it again first), and one more at the high level
        {
            let lowered = g.set_perf(PERF_LOW);
            // (for the measurement: a fill that stays at the low level, by telling the driver the level is high so that `wake` leaves it)
            g.high = true;
            (g.t_cache, g.t_gpu) = (0, 0);
            let ok = g.fill_rect(0, (0, 0, W, H), 0xFF20_4060);
            println!("[gpu3d] full-screen fill staying at the low level: GPU {} us ({})", g.t_gpu, if ok { "ok" } else { "FAILED" });
            g.high = !lowered;
            for pass in 0..2 {
                (g.t_cache, g.t_gpu) = (0, 0);
                let t0 = counter();
                let ok = g.fill_rect(0, (0, 0, W, H), 0xFF20_4060);
                println!("[gpu3d] full-screen fill, {}: {} us in all (cache work {} us, GPU {} us; {})", if pass == 0 { "from the low level (includes raising it)" } else { "at the high level" }, (counter() - t0) / 19, g.t_cache, g.t_gpu, if ok { "ok" } else { "FAILED" });
            }
        }
        // how fast: a whole screen, and a small rectangle, by the GPU and by the CPU (microseconds)
        for (name, (w, h)) in [("full screen", (W, H)), ("540x400", (540, 400)), ("100x40", (100, 40))] {
            (g.t_cache, g.t_gpu) = (0, 0);
            let t0 = counter();
            let ok = g.fill_rect(0, (0, 0, w, h), 0xFF10_2030);
            let gpu = (counter() - t0) / 19;
            let t1 = counter();
            for r in 0..h {
                // SAFETY: row `r`, `w` pixels, inside the buffer mapped in `init`.
                let row = unsafe { core::slice::from_raw_parts_mut((va(FB_VA) + r * W * 4) as *mut u32, w) };
                row.fill(0xFF40_5060);
            }
            let cpu = (counter() - t1) / 19;
            println!("[gpu3d] fill {name}: GPU {gpu} us (cache work {} us, GPU {} us; {}), CPU {cpu} us (cached stores, not yet written back)", g.t_cache, g.t_gpu, if ok { "ok" } else { "FAILED" });
        }
    }
    // which buffer a task is bound to (`GPU_BIND`): its presents go to that buffer whatever they name
    let mut bound = [(u16::MAX, 0u8); 8];
    let unpack = |v: u64| (v as usize & 0xffff, (v >> 16) as usize & 0xffff, (v >> 32) as usize & 0xffff, (v >> 48) as usize);
    let valid = |&(x, y, w, h): &(usize, usize, usize, usize)| w != 0 && h != 0 && x + w <= W && y + h <= H;
    // the fence the presenting task asked for (`GPU_FENCE`, a slot of this task's table; 0: none) and how many async presents have been taken
    let (mut fence, mut frames) = (0u64, 0u64);
    loop {
        // while the GPU is at its high level, look for requests without blocking so that it can be lowered when unused for a while; otherwise sleep in `recv`
        let m = loop {
            match g3d.as_mut().filter(|g| g.high) {
                Some(g) => match try_recv(0) {
                    Some(m) => break m,
                    None if g.doze() => {}
                    None => sleep_us(5000),
                },
                None => break recv(0),
            }
        };
        let (op, mut buffer) = (m.w[0] & 0xFF, (m.w[0] >> BUFFER_SHIFT) as usize & 0xFF);
        if let Some(b) = bound.iter().find(|b| b.0 as u64 == m.sender) {
            buffer = b.1 as usize;
        }
        // another client's present of tty 0's own buffer after a flip: the screen goes back to that buffer first, all of it (a greeter after the desktop ended)
        if (op == GPU_FLUSH || op == GPU_FLUSH2) && buffer == 0 && p.shown0 != 0 {
            p.shown0 = 0;
            if p.active == 0 {
                p.copy(0, 0, 0, W, H);
                p.kick();
            }
        }
        match op {
            GPU_FLUSH | GPU_FLUSH2 if buffer >= p.buffers => {
                reply([1, 0, 0]);
            }
            GPU_FLUSH => {
                let r = unpack(m.w[1]);
                if !valid(&r) {
                    reply([1, 0, 0]);
                    continue;
                }
                p.present(buffer, r.0, r.1, r.2, r.3);
                reply([0, 0, 0]);
            }
            GPU_FLUSH2 => {
                let rects = [unpack(m.w[1]), unpack(m.w[2])];
                // a rectangle that is all zero is "none"; anything else that is off the screen refuses the whole call
                if rects.iter().any(|r| (r.2 != 0 || r.3 != 0) && !valid(r)) {
                    reply([1, 0, 0]);
                    continue;
                }
                // an async present is answered now and the fence says when the copying is done (without a fence: as always, after it)
                let n = if m.w[0] & PRESENT_ASYNC != 0 && fence != 0 {
                    frames += 1;
                    reply([0, frames, 0]);
                    frames
                } else {
                    0
                };
                if buffer == p.active {
                    let t0 = counter();
                    for r in rects.iter().filter(|r| valid(r)) {
                        p.copy(if buffer == 0 { p.shown0 } else { buffer }, r.0, r.1, r.2, r.3);
                    }
                    let t1 = counter();
                    p.kick();
                    let t2 = counter();
                    let r = rects.iter().find(|r| valid(r)).copied().unwrap_or((0, 0, 0, 0));
                    p.log_timing(r.0, r.1, r.2, r.3, t0, t1, t2);
                }
                if n == 0 {
                    reply([0, 0, 0]);
                } else if fence_signal(fence, n) < 0 {
                    fence = 0; // (the fence is gone, or was never ours to raise: from now on presents are answered when done)
                }
            }
            GPU_FLIP => {
                let role = sysinfo_at(3, m.sender)[5];
                if m.sender != 0 && role != 13 {
                    reply([2, 0, 0]);
                    continue;
                }
                // (the buffer is named, not looked up: a task bound to another tty's buffer cannot flip)
                let named = (m.w[0] >> BUFFER_SHIFT) as usize & 0xFF;
                if !p.back || (named != 0 && named as u64 != BACK_BUFFER) || bound.iter().any(|b| b.0 as u64 == m.sender && b.1 != 0) {
                    reply([1, 0, 0]);
                    continue;
                }
                if (m.w[0] >> 32) != p.generation {
                    reply([4, p.generation, 0]);
                    continue;
                }
                let rects = [unpack(m.w[1]), unpack(m.w[2])];
                if rects.iter().any(|r| (r.2 != 0 || r.3 != 0) && !valid(r)) {
                    reply([1, 0, 0]);
                    continue;
                }
                let n = if m.w[0] & PRESENT_ASYNC != 0 && fence != 0 {
                    frames += 1;
                    reply([0, frames, 0]);
                    frames
                } else {
                    0
                };
                // The picture the screen shows is what the last flip left in the scanned-out buffer, and the buffer drawn in holds that picture with this frame's damage on it
                // (the client sees to that), so the rectangles are all that has to be copied. With another tty in front nothing is copied: its return copies the whole buffer.
                let src = if named == 0 { 0 } else { BACK_ID };
                if p.active == 0 {
                    let mut any = false;
                    for r in rects.iter().filter(|r| valid(r)) {
                        p.copy(src, r.0, r.1, r.2, r.3);
                        any = true;
                    }
                    if any {
                        p.kick();
                    }
                }
                p.shown0 = src;
                if n == 0 {
                    reply([0, 0, 0]);
                } else if fence_signal(fence, n) < 0 {
                    fence = 0;
                }
            }
            GPU_FENCE => {
                let role = sysinfo_at(3, m.sender)[5];
                if m.sender != 0 && role != 13 && role != 22 {
                    reply([2, 0, 0]);
                    continue;
                }
                // (a raise to 0 changes nothing: it only finds out that the slot is a fence this task may signal)
                if m.w[1] != 0 && fence_signal(m.w[1], 0) >= 0 {
                    fence = m.w[1];
                    reply([0, 0, 0]);
                } else {
                    reply([1, 0, 0]);
                }
            }
            GPU_FILL => {
                let r = unpack(m.w[1]);
                let done = valid(&r) && g3d.as_mut().is_some_and(|g| g.fill_rect(buffer, r, m.w[2] as u32));
                reply([if done { 0 } else { 1 }, 0, 0]);
            }
            GPU_HELLO => {
                reply(if m.w[1] == crate::proto::gpu::VERSION as u64 { [0, crate::proto::gpu::VERSION as u64, 0] } else { [crate::proto::HELLO_VERSION, crate::proto::gpu::VERSION as u64, 0] });
            }
            GPU_INFO => {
                reply([W as u64 | (H as u64) << 32, 1, p.buffers as u64]);
            }
            GPU_SCANOUT => {
                // the tty switch is the input driver's (role 14); the conductor (task 0) stands in for it in tests
                let role = sysinfo_at(3, m.sender)[5];
                if m.sender != 0 && role != 14 {
                    reply([2, 0, 0]);
                    continue;
                }
                let b = m.w[1] as usize;
                if b >= p.buffers {
                    reply([1, 0, 0]);
                    continue;
                }
                p.active = b;
                p.present(b, 0, 0, W, H);
                println!("[gpu] tty {b} is in front");
                reply([0, 0, 0]);
            }
            GPU_ACTIVE => {
                reply([p.active as u64, p.buffers as u64, if p.shown0 == 0 { 1 } else { BACK_BUFFER + 1 }]);
            }
            GPU_BIND => {
                // only the conductor binds; w2 = BIND_NONE frees the task's entry
                let (task, b) = (m.w[1], m.w[2]);
                let slot = bound.iter().position(|e| e.0 as u64 == task).or_else(|| bound.iter().position(|e| e.0 == u16::MAX));
                match slot {
                    Some(i) if m.sender == 0 && task < u16::MAX as u64 && b == BIND_NONE => {
                        bound[i] = (u16::MAX, 0);
                        reply([0, 0, 0]);
                    }
                    Some(i) if m.sender == 0 && task < u16::MAX as u64 && (b as usize) < p.buffers => {
                        bound[i] = (task as u16, b as u8);
                        reply([0, 0, 0]);
                    }
                    _ => {
                        reply([1, 0, 0]);
                    }
                }
            }
            // (no fault-injection tools: this display does no DMA of its own to misdirect, and has no command queue to stall)
            _ => {
                reply([1, 0, 0]);
            }
        }
    }
}

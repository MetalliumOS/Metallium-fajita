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
const CP_RB_RPTR: usize = 0x18;
const CP_RB_WPTR: usize = 0x1C;
const CP_EVENT_WRITE: u32 = 70;
const CACHE_FLUSH_TS: u32 = 4;

/// The CP's packet header: opcode and dword count, each with its odd-parity bit (`pkt7_hdr`).
fn pkt7(opcode: u32, count: u32) -> u32 {
    let parity = |v: u32| !v.count_ones() & 1;
    0x7000_0000 | count & 0x3FFF | parity(count) << 15 | (opcode & 0x7F) << 16 | parity(opcode) << 23
}

struct Gpu3d {
    ring_pa: u64,
    size: u32,
    wptr: u32,
}

impl Gpu3d {
    fn init() -> Option<Gpu3d> {
        if cmd32(G3D_INFO) != G3D_MAGIC || mem_map(14, G3D_REGS_VA, true) != 0 || mem_map(30, G3D_RING_VA, true) != 0 {
            return None;
        }
        Some(Gpu3d { ring_pa: cmd32(G3D_INFO + 4) as u64, wptr: cmd32(G3D_INFO + 8), size: cmd32(G3D_INFO + 12) })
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
    // which buffer a task is bound to (`GPU_BIND`): its presents go to that buffer whatever they name
    let mut bound = [(u16::MAX, 0u8); 8];
    let unpack = |v: u64| (v as usize & 0xffff, (v >> 16) as usize & 0xffff, (v >> 32) as usize & 0xffff, (v >> 48) as usize);
    let valid = |&(x, y, w, h): &(usize, usize, usize, usize)| w != 0 && h != 0 && x + w <= W && y + h <= H;
    // the fence the presenting task asked for (`GPU_FENCE`, a slot of this task's table; 0: none) and how many async presents have been taken
    let (mut fence, mut frames) = (0u64, 0u64);
    loop {
        let m = recv(0);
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

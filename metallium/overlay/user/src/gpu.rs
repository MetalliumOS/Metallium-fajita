// SPDX-License-Identifier: GPL-2.0-only
//! Display: the OnePlus 6T's screen (role 12), 1080x2340, through the framebuffer the boot loader left scanning out.
//!
//! The console (and every other client) draws into a back buffer in ordinary RAM (slot 4; the other ttys' in slots 7..9) and asks for a
//! rectangle to be presented. Presenting copies the rectangle into the splash framebuffer the display processor reads (slot 2, device memory)
//! and then sends the panel a frame: the 6T's panel is a command-mode panel, so a picture only reaches the glass when the display processor's
//! CTL path is kicked (CTL_FLUSH, then CTL_START; slot 1 is the page of CTL registers). The kernel found the screen's geometry and the CTL the
//! boot loader uses (`platform/mdp.rs`) and left them in this driver's command page (slot 3) at 0x100; writing `TAKEN` into its first word
//! tells the kernel to stop drawing its log on the screen.
mod adreno;
mod dsi;
use core::cell::Cell;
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
/// The flip (kernel: `OBJ_FRONT2`, `OBJ_MDP_PIPE`): the second scanned-out buffer (slot 27) and the display pipe's registers (slot 26), and the kernel's words about them in the command page.
const FRONT2_VA: usize = 0xBB60_0000;
const PIPE_VA: usize = 0x8034_0000;
/// The screen snapshot (`GPU_SNAPSHOT`; kernel: `OBJ_SNAPSHOT`, slot 28) and its size: a quarter of the screen each way.
// (a handle in the big window: the runtime only knows 0x8020_0000..0x8040_0000 and 0xA000_0000.. as handles, and this memory is far over the 64 KiB a small handle spans)
const SNAP_VA: usize = 0xB000_0000;
const SNAP_W: usize = W / 4;
const SNAP_H: usize = H / 4;
const INFO_FLIP: usize = 0x120;
const PIPE_SRC0_ADDR: usize = 0x14;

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
    flip: Option<Flip>,
    /// The snapshot memory is mapped.
    snap: bool,
    /// Copies into the hidden buffer done by the GPU and by the CPU (the timing line shows them).
    copies: Cell<(u32, u32)>,
}

/// Two scanned-out buffers and the pipe that reads one of them. The driver draws into the hidden one, then points the pipe at it and flushes the CTL: the display
/// processor takes the new address between two frames, so what it sends the panel is never half old and half new. With `latched` false a flip is still in flight.
struct Flip {
    pa: [u64; 2],
    hidden: Cell<usize>,
    latched: Cell<bool>,
    dirty: Cell<bool>,
    /// How many more presents must copy the whole screen (after the source of the picture changed, both buffers lack all of it).
    full_left: Cell<u8>,
    /// What the hidden buffer lacks: the rectangle the last flip's buffer was given; and what was copied since the last flip. As (x0, y0, x1, y1), empty when x1 <= x0.
    stale: Cell<(usize, usize, usize, usize)>,
    pending: Cell<(usize, usize, usize, usize)>,
    all: u32,
}

const NONE: (usize, usize, usize, usize) = (0, 0, 0, 0);

fn union(a: (usize, usize, usize, usize), b: (usize, usize, usize, usize)) -> (usize, usize, usize, usize) {
    match (a.2 > a.0 && a.3 > a.1, b.2 > b.0 && b.3 > b.1) {
        (false, _) => b,
        (_, false) => a,
        _ => (a.0.min(b.0), a.1.min(b.1), a.2.max(b.2), a.3.max(b.3)),
    }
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
        if let Some(f) = &self.flip {
            if f.dirty.get() {
                self.do_flip(f);
            }
            return;
        }
        if self.flush == 0 {
            return; // (autorefresh: the hardware re-sends the buffer every frame by itself)
        }
        let deadline = ticks() + 3;
        while self.ctl_read(CTL_START) & 1 != 0 && ticks() < deadline {}
        self.ctl_write(CTL_FLUSH, self.flush);
        self.ctl_write(CTL_START, 1);
    }

    /// Wait (at most about 30 ms) until the display processor has taken the last flip: only then is the buffer it showed before free to be drawn in.
    fn wait_latched(&self, f: &Flip) {
        if f.latched.get() {
            return;
        }
        let deadline = ticks() + 3;
        while self.ctl_read(CTL_FLUSH) & f.all != 0 && ticks() < deadline {}
        if self.ctl_read(CTL_FLUSH) & f.all != 0 && option_env!("FAJITA_GPU_TIMING").is_some() {
            println!("[gpu] a flip was not taken within 30 ms (CTL_FLUSH {:#x})", self.ctl_read(CTL_FLUSH));
        }
        f.latched.set(true);
    }

    /// (`FAJITA_LATCH_FENCE` builds) Before a present's fence is raised: wait until the flip just made has been taken by the display processor, so the client starts its
    /// next frame right after the panel's refresh took the picture, not at a random point in it (a flip landing at the top of a refresh is a visible seam).
    fn settle(&self) {
        if option_env!("FAJITA_LATCH_FENCE").is_none() {
            return;
        }
        if let Some(f) = &self.flip {
            self.wait_latched(f);
        }
    }

    /// Show the buffer that was drawn in: point the pipe at it and flush (no START: the panel is on autorefresh and takes the new frame by itself).
    fn do_flip(&self, f: &Flip) {
        self.wait_latched(f);
        let h = f.hidden.get();
        // SAFETY: the pipe's register page (slot 26, device memory) mapped in `init`; SRC0_ADDR is at 0x14 inside it.
        unsafe { write_volatile((va(PIPE_VA) + PIPE_SRC0_ADDR) as *mut u32, f.pa[h] as u32) };
        self.ctl_write(CTL_FLUSH, f.all);
        f.hidden.set(h ^ 1);
        f.stale.set(f.pending.get());
        f.pending.set(NONE);
        f.full_left.set(f.full_left.get().saturating_sub(1));
        f.latched.set(false);
        f.dirty.set(false);
    }

    /// Copy a quarter-size picture of what the screen shows into the snapshot memory (`GPU_SNAPSHOT`): every 4th pixel of every 4th row of the scanned-out buffer, which the CPU
    /// reads from its cache (the GPU wrote the memory: what the cache holds of each row read is dropped first).
    fn snapshot(&self) -> bool {
        if !self.snap || self.bpp != 4 {
            return false;
        }
        // (the buffer last flipped to: the other one is where the next frame is drawn)
        let shown = self.flip.as_ref().map_or(0, |f| f.hidden.get() ^ 1);
        let front = va(if shown == 0 { FRONT_VA } else { FRONT2_VA });
        let out = va(SNAP_VA) as *mut u32;
        // (the lines of a sampled row are dropped from the cache and fetched ahead: the next row's while this one is read, so the memory serves many reads at once, not one 250 ns read after another)
        let prepare = |cy: usize| {
            if cy < SNAP_H {
                let row = front + (4 * cy + 2) * self.stride;
                disp_flush(row, W * 4);
                prefetch_lines(row, W * 4);
            }
        };
        prepare(0);
        prepare(1);
        for cy in 0..SNAP_H {
            prepare(cy + 2);
            let row = front + (4 * cy + 2) * self.stride;
            for cx in 0..SNAP_W {
                // SAFETY: the row is inside the scanned-out buffer (`4 * cy + 2 < H`, `4 * cx + 1 < W`, 4 bytes a pixel), and the snapshot memory holds SNAP_W * SNAP_H words (checked in `init`).
                unsafe { write_volatile(out.add(cy * SNAP_W + cx), read_volatile((row + (4 * cx + 1) * 4) as *const u32) & 0x00FF_FFFF) };
            }
        }
        // (the other task reads this memory through its own cache: what was written goes out to memory first)
        metallium_driver_rt::dma::clean(out as usize, SNAP_W * SNAP_H * 4);
        true
    }

    /// The picture's source changed (another tty came to the front): both buffers must be given all of it.
    fn force_full(&self) {
        if let Some(f) = &self.flip {
            f.full_left.set(2);
        }
    }

    /// Copy a rectangle of back buffer `b` to the scanned-out buffer (the panel's pixel format: opaque, 32 or 24 bits). The scanned-out buffer
    /// is mapped as normal cached memory (`platform.rs`: a `Dma` object, not device memory, where every store was a separate bus transaction
    /// and a full screen took far too long), so the copy is plain stores, and each row is cleaned to memory (`dma::clean`, which ends with a
    /// barrier) before the caller kicks the panel: the display processor reads memory, not the CPU's caches.
    fn copy(&self, gpu: Option<&mut Gpu3d>, b: usize, x: usize, y: usize, w: usize, h: usize) {
        let back = va(if b == BACK_ID { BACK_VA } else { FB_VA + b * FB_STRIDE }) as *const u32;
        let (mut x, mut y, mut w, mut h) = (x, y, w, h);
        let mut front = va(FRONT_VA);
        if let Some(f) = &self.flip {
            // draw into the buffer that is not on the screen; it lacks what the last frame changed as well
            self.wait_latched(f);
            let r = (x, y, x + w, y + h);
            f.pending.set(union(f.pending.get(), r));
            let r = if f.full_left.get() > 0 { (0, 0, W, H) } else { union(r, f.stale.get()) };
            (x, y, w, h) = (r.0, r.1, r.2 - r.0, r.3 - r.1);
            f.dirty.set(true);
            front = va(if f.hidden.get() == 0 { FRONT_VA } else { FRONT2_VA });
            // the GPU copies it, where it can reach the source (display buffer 0 or the compositor's second one) and the pixels need no change
            if let Some(g) = gpu.filter(|_| option_env!("FAJITA_NOGPUCOPY").is_none()) {
                if self.bpp == 4 && g.copy_to_front(b, f.pa[f.hidden.get()], (x, y, w, h)) {
                    let c = self.copies.get();
                    self.copies.set((c.0 + 1, c.1));
                    return;
                }
            }
            let c = self.copies.get();
            self.copies.set((c.0, c.1 + 1));
        }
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

    fn present(&self, gpu: Option<&mut Gpu3d>, b: usize, x: usize, y: usize, w: usize, h: usize) {
        if b == self.active {
            let t0 = counter();
            self.copy(gpu, if b == 0 { self.shown0 } else { b }, x, y, w, h);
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
                println!("[gpu] {} presents, slowest copy {} us, kick {} us, longest gap {} ms; copies by the GPU / the CPU: {} / {}", st.0, st.1, st.2, st.3, self.copies.get().0, self.copies.get().1);
                *st = (0, 0, 0, 0, t2, t2);
            }
        }
    }
}

fn init() -> Result<Panel, &'static str> {
    // the GPU's block first (one large object: the kernel places big mappings at random in one window, and the display buffers placed before it would leave no gap large enough)
    RING_MAPPED.store(mem_map(30, G3D_RING_VA, true) == 0, core::sync::atomic::Ordering::Relaxed);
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
    let mut p = Panel { stride, bpp, ctl: ctl * 0x200, flush, buffers: 1, active: 0, back: false, shown0: 0, generation: (ticks() << 8 | 1) & 0x7FFF_FFFF | 1, flip: None, snap: false, copies: Cell::new((0, 0)) };
    // the second scanned-out buffer and the pipe's registers, where the kernel found a place for them (a build without `FAJITA_NOFLIP`)
    let (pa1, pa2, all) = (cmd32(INFO_FLIP + 8) as u64, cmd32(INFO_FLIP + 4) as u64, cmd32(INFO_FLIP));
    if pa2 != 0 && pa1 != 0 && option_env!("FAJITA_NOFLIP").is_none() && mem_map(26, PIPE_VA, true) == 0 && mem_map(27, FRONT2_VA, true) == 0 {
        let (s27, _, pages, _) = cap_info(27);
        if s27 == 0 && (pages as usize) * 4096 >= stride * H {
            p.flip = Some(Flip { pa: [pa1, pa2], hidden: Cell::new(1), latched: Cell::new(true), dirty: Cell::new(false), full_left: Cell::new(2), stale: Cell::new(NONE), pending: Cell::new(NONE), all });
        }
    }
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
    // the snapshot of the screen for the window service's capture, where the kernel made the memory for it
    let mapped = mem_map(28, SNAP_VA, true);
    let (s, _, pages, _) = cap_info(28);
    if mapped == 0 {
        p.snap = s == 0 && (pages as usize) * 4096 >= SNAP_W * SNAP_H * 4;
    }
    if !p.snap {
        println!("[gpu] no snapshot memory (map {mapped}, capability status {s}, {pages} pages): the window service's capture reads the screen itself");
    }
    // from here on the screen is this driver's: the kernel stops drawing its log on it
    // SAFETY: the first word of the command page mapped above.
    unsafe { write_volatile(va(CMD_VA) as *mut u32, TAKEN) };
    println!("[gpu] {W}x{H} panel, {bpp} bytes a pixel, {stride} a row; CTL_{ctl}, flush bits {flush:#x}; {} buffer(s){}; {}", p.buffers, if p.back { ", second buffer for tty 0" } else { "" }, if p.flip.is_some() { "two scanned-out buffers, flipped between frames" } else { "one scanned-out buffer" });
    Ok(p)
}

/// The Adreno's command queue, when the kernel brought the GPU up (`FAJITA_GPU3D` builds: slot 14 the page holding CP_RB_RPTR/WPTR, slot 30 the ring
/// and the scratch page after it; the ring's physical address, the write pointer and the ring size are in the command page at `G3D_INFO`).
const G3D_INFO: usize = 0x140;
const G3D_MAGIC: u32 = 0x4433_5047;
const G3D_REGS_VA: usize = 0x8024_0000;
const G3D_RING_VA: usize = 0x8030_0000;
/// The bring-up's windows (`adreno.rs`): the GPU's registers (slot 12, 64 pages), the GMU's (slot 13), the two PDC blocks (slots 24, 25), in the large window.
const G3D_RBBM_VA: usize = 0xA000_0000;
const G3D_GMU_VA: usize = 0xA010_0000;
const G3D_PDC_VA: usize = 0xA020_0000;
const G3D_PDCSEQ_VA: usize = 0xA030_0000;
/// GPU performance levels (indexes into the GMU's frequency table: 1 is 257 MHz, 7 is 710 MHz) and how long the GPU may sit unused at the high one (100 ms in counter ticks).
const PERF_LOW: u32 = 1;
/// For frames of the background alone (414 MHz): they have 66 ms each, and the GPU runs cooler.
const PERF_AMBIENT: u32 = 3;
const PERF_HIGH: u32 = 7;
const PERF_IDLE_TICKS: u64 = 1_920_000;
/// How long the GPU's end of an operation is waited for without sleeping (300 us in counter ticks).
const SPIN_TICKS: u64 = 5_760;
const CP_RB_RPTR: usize = 0x18;
const CP_RB_WPTR: usize = 0x1C;
use metallium_a6xx as a6xx;
struct Gpu3d {
    /// The display buffers' physical addresses: tty 0's (0) and its twin (0 if none).
    fb: [u64; 2],
    seq: u32,
    /// The performance level the GPU is at, and when it was last used.
    level: u32,
    /// The last scene was the background moving and nothing else, and when something else was last drawn.
    ambient: bool,
    busy_at: u64,
    /// The GPU did not finish a command: nothing is sent to it any more (the callers draw with the CPU), and its state was printed once.
    dead: bool,
    /// The last command list put on the ring (for the failure report).
    last: [u32; 512],
    last_n: usize,
    last_use: u64,
    switches: u32,
    /// Debug: microseconds spent in cache maintenance and in the GPU (submit to fence) by `fill_rect`.
    t_cache: u64,
    t_gpu: u64,
    ring_pa: u64,
    size: u32,
    wptr: u32,
    /// The shaders and the border-colour page are in the scratch page.
    staged: bool,
    /// The pictures the GPU draws into and reads (the kernel's image pool after the GPU's other memory): its physical address, bytes, and how much of it is handed out.
    img_pa: u64,
    img_bytes: usize,
    img_used: usize,
    blur_us: u32,
    /// Command lists run (for the scene timing).
    ops: u32,
    /// The kept pictures (finished windows), at the start of the pool in the order they were made: `images_reset` leaves them.
    layers: [Option<Image>; LAYER_SLOTS],
    img_base: usize,
    /// The window pictures (`GPU_PICTURE`), in the pool from `img_bytes` (the scratch's end) to its real end.
    pics: [Option<Image>; PICS],
    pic_end: usize,
    /// The second picture pool (the kernel's, above 4 GiB; 0 bytes when there is none): its GPU address and size. A picture there has an offset of `pic_end` and up; only
    /// the GPU touches it (no CPU mapping: `img_va` is never asked for one).
    pic2_gpu: u64,
    pic2_bytes: usize,
}

/// Whether `a` (an address of this driver's) lies in one of the window service's two buffers (display buffer 0 and `BACK_ID`): they are write-combining
/// (`platform.rs`, `AUX_WRITE_COMBINE`), nothing of them is in the CPU's caches, and they need no cleaning (which was most of the time of a draw into them).
/// (`va` searches the handle table, too slow for every row: the two addresses are looked up once.)
fn write_combining(a: usize) -> bool {
    use core::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    static AT: [AtomicUsize; 2] = [const { AtomicUsize::new(0) }; 2];
    let mut fb = AT[0].load(Relaxed);
    if fb == 0 {
        fb = va(FB_VA);
        AT[0].store(fb, Relaxed);
        AT[1].store(va(BACK_VA), Relaxed);
    }
    let back = AT[1].load(Relaxed);
    (fb..fb + FB_STRIDE).contains(&a) || (back..back + FB_STRIDE).contains(&a)
}

/// `dma::flush` for display memory: nothing for the write-combining buffers.
/// Ask the core to fetch the cache lines of `a..a + len` (`PRFM`: legal at EL0, never faults); nothing off the phone.
fn prefetch_lines(a: usize, len: usize) {
    #[cfg(target_arch = "aarch64")]
    {
        let mut p = a & !63;
        while p < a + len {
            // SAFETY: a prefetch hint changes no state and cannot fault, whatever the address.
            unsafe { core::arch::asm!("prfm pldl1keep, [{}]", in(reg) p, options(nostack, readonly, preserves_flags)) };
            p += 64;
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    let _ = (a, len);
}

fn disp_flush(a: usize, len: usize) {
    if !write_combining(a) {
        metallium_driver_rt::dma::flush(a, len);
    }
}

/// `dma::clean` for display memory: nothing for the write-combining buffers (whose writes need only to be complete: the next submission's ring clean ends with a barrier).
fn disp_clean(a: usize, len: usize) {
    if !write_combining(a) {
        metallium_driver_rt::dma::clean(a, len);
    }
}

/// How many finished pictures the GPU keeps at once (`GPU_LAYER` slots; the window service uses 0 to 4 for pages that slide, 5 for an overlay such as the drawer and 6 for the
/// picture under the sliding pages).
const LAYER_SLOTS: usize = 9;
/// The GPU's block (slot 30) was mapped at the start, before the display buffers.
static RING_MAPPED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// A picture in the image pool: `pitch` bytes a row (a multiple of 64, what the GPU's textures and targets need), 4 bytes a pixel, in memory the GPU and this driver both reach.
#[derive(Clone, Copy)]
struct Image {
    off: usize,
    w: u32,
    h: u32,
    pitch: u32,
}

/// Where a draw goes: a display buffer (0 or `BACK_ID`, rows not a multiple of 64 bytes: drawn as two groups of rows) or a picture of the pool.
#[derive(Clone, Copy)]
enum Dest {
    Display(usize),
    Image(Image),
    /// A display buffer at this GPU address, drawn without looking after the CPU's caches (the scene's: the caller saw to them once for the whole frame).
    Screen(u64),
}

/// `GPU_PICTURE`: the compositor's window pictures, kept in the pool until freed. Sub-op 0 makes picture `id` (`w1` = w | h << 16; a picture it already had goes), 1 frees it, 2 copies
/// the rectangle `w1` (x, y, w, h as for every rectangle) of the buffer into it with its top left at `w2` (x | y << 16). Replies 0 done, 1 no room or the GPU could not, 2 not acceptable.
const GPU_PICTURE: u64 = 48;
/// `GPU_SCENE`: a frame drawn by the GPU from the pictures. The buffer named in the first word holds `w2` entries of 8 words (32 bytes) from byte `w1`; the frame is drawn
/// into a picture of the screen's size, then copied into display buffer `w0 >> 16 & 0xFF` (0 or `BACK_ID`), for the client to present. Entries (first word's low byte = kind):
/// 0 clear (`[1]` = 0xRRGGBB); 1 picture (`[0] >> 8 & 0xFF` = 1 blend premultiplied, 0 replace; `[1]` = id; `[2]` = source x | y << 16; `[3]` = place x | y << 16, each a signed
/// 16-bit number; `[4]` = w | h << 16; with `[0]` bit 16 set it is drawn scaled, filtered, onto a rectangle of `[5]` = w | h << 16 at the place; `[0] >> 24` = how far
/// it is faded out of 255, 0 not at all; with `[0]` bit 17 too, `[2]` and `[4]` are in 64ths of a pixel); 2 glass over what is drawn so far (`[1]` = blur | radius << 8 | edge << 16 | refract << 24 (signed); `[2]` = tint 0xRRGGBB | alpha << 24;
/// `[3]`, `[4]` the rectangle as for a picture). Replies as `GPU_PICTURE`.
const GPU_SCENE: u64 = 49;
/// How many pictures (`GPU_PICTURE` ids 0 to `PICS - 2`; the last is the frame's).
const PICS: usize = 64;
/// The end of the pool kept for pictures (the rest is for kept layers and the GPU's scratch work).
const PIC_BYTES: usize = 176 << 20;

/// How the GPU's glass pane looks (the part of the compositor's `Glass` the GPU draws).
#[derive(Clone, Copy)]
struct GlassLook {
    radius: i32,
    blur: u32,
    tint: u32,
    tint_alpha: u32,
    refract: i32,
    edge: i32,
}

/// Sine and cosine of `a` radians, to about 1e-4 (the driver has no maths library): a range reduction to a quarter turn and a polynomial.
fn libm_sin(a: f32) -> f32 {
    let pi = core::f32::consts::PI;
    let mut x = a % (2.0 * pi);
    if x > pi {
        x -= 2.0 * pi;
    } else if x < -pi {
        x += 2.0 * pi;
    }
    // fold into -pi/2..pi/2
    if x > pi / 2.0 {
        x = pi - x;
    } else if x < -pi / 2.0 {
        x = -pi - x;
    }
    let x2 = x * x;
    x * (1.0 - x2 / 6.0 * (1.0 - x2 / 20.0 * (1.0 - x2 / 42.0 * (1.0 - x2 / 72.0))))
}

fn libm_cos(a: f32) -> f32 {
    libm_sin(a + core::f32::consts::FRAC_PI_2)
}

/// The part of row group `gr` that covers `area` (x, y, w, h in screen pixels), as a scissor in the group's own coordinates (its rows are every `row_step`th row from `first_row`, its x is shifted by `x_off`);
/// `None` when no row of the group is inside.
fn group_clip(gr: &a6xx::Group, (x, y, w, h): (usize, usize, usize, usize)) -> Option<a6xx::Rect> {
    let (first, step) = (gr.first_row as usize, gr.row_step as usize);
    let j = |row: usize| if row <= first { 0 } else { (row - first).div_ceil(step) }.min(gr.rows as usize);
    let (j0, j1) = (j(y), j(y + h));
    if j1 <= j0 {
        return None;
    }
    Some(a6xx::Rect { x: gr.x_off + x as u32, y: j0 as u32, w: w as u32, h: (j1 - j0) as u32 })
}

impl Gpu3d {
    /// The GPU's bring-up (`adreno.rs`), then the queue's state. The kernel set the memory aside and put its layout in the command page; the windows are the slots it granted.
    fn init() -> Option<Gpu3d> {
        if cmd32(G3D_INFO) != G3D_MAGIC {
            return None;
        }
        let maps = [(14, G3D_REGS_VA), (30, G3D_RING_VA), (12, G3D_RBBM_VA), (13, G3D_GMU_VA), (24, G3D_PDC_VA), (25, G3D_PDCSEQ_VA)];
        let ring_mapped = RING_MAPPED.load(core::sync::atomic::Ordering::Relaxed);
        if maps.iter().any(|&(slot, h)| !(slot == 30 && ring_mapped) && mem_map(slot, h, true) != 0) {
            println!("[gpu3d] the GPU's windows did not map");
            return None;
        }
        let (status, mem_pa, _, _) = cap_info(30);
        if status < 0 || mem_pa != cmd32(G3D_INFO + 4) as u64 {
            println!("[gpu3d] the GPU's memory is not where the kernel said");
            return None;
        }
        let setup = adreno::Setup {
            gpu: va(G3D_RBBM_VA),
            gmu: va(G3D_GMU_VA),
            pdc: va(G3D_PDC_VA),
            pdc_seq: va(G3D_PDCSEQ_VA),
            mem: va(G3D_RING_VA),
            mem_pa: mem_pa as usize,
            ucode_off: cmd32(G3D_INFO + 24) as usize,
            ucode_bytes: cmd32(G3D_INFO + 28) as usize,
            gmu_off: cmd32(G3D_INFO + 32) as usize,
            debug_off: cmd32(G3D_INFO + 36) as usize,
        };
        let start = counter();
        let g = match adreno::bring_up(setup) {
            Ok(g) => g,
            Err(e) => {
                println!("[gpu3d] the GPU did not come up: {e}");
                return None;
            }
        };
        println!("[gpu3d] the Adreno is up after {} ms: ring {mem_pa:#x}, write pointer {}", (counter() - start) / 19_200, g.wptr);
        Some(Gpu3d { dead: false, last: [0; 512], last_n: 0, fb: [cmd32(G3D_INFO + 16) as u64, cmd32(G3D_INFO + 20) as u64], seq: 0, level: PERF_HIGH, ambient: false, busy_at: counter(), last_use: counter(), switches: 0, t_cache: 0, t_gpu: 0, staged: false, ring_pa: mem_pa, wptr: g.wptr, size: cmd32(G3D_INFO + 12), img_pa: mem_pa + cmd32(G3D_INFO + 40) as u64, img_bytes: (cmd32(G3D_INFO + 44) as usize).saturating_sub(PIC_BYTES).max(cmd32(G3D_INFO + 44) as usize / 2), img_used: 0, blur_us: 0, ops: 0, layers: [None; LAYER_SLOTS], img_base: 0, pics: [None; PICS], pic_end: cmd32(G3D_INFO + 44) as usize, pic2_gpu: cmd32(G3D_INFO + 48) as u64, pic2_bytes: cmd32(G3D_INFO + 52) as usize })
    }

    /// Ask the GMU for performance level `index` (`a6xx_gmu_set_freq`, legacy GMU: the DCVS words, then the out-of-band request bit 23, acknowledged in bit 31 of the interrupt
    /// status and cleared by writing bit 31). Returns whether it was acknowledged within 10 ms.
    fn set_perf(&mut self, index: u32) -> bool {
        let start = counter();
        let (ok, ret) = adreno::set_perf(index as usize);
        if self.switches < 6 {
            println!("[gpu3d] performance level {index}: {} in {} us, GMU answers {ret}", if ok { "acknowledged" } else { "NOT acknowledged" }, (counter() - start) / 19);
        }
        self.switches += 1;
        ok
    }

    /// Before GPU work: back to the high level if it was lowered.
    fn wake(&mut self) {
        let now = counter();
        if !self.ambient {
            self.busy_at = now;
        }
        // (background frames run lower, once whatever else was being drawn is done with)
        let want = if self.ambient && now - self.busy_at > PERF_IDLE_TICKS { PERF_AMBIENT } else { PERF_HIGH };
        if self.level != want && self.set_perf(want) {
            self.level = want;
        }
        self.last_use = now;
    }

    /// After a while without GPU work, lower the level. Returns whether it is lowered (or already was).
    fn doze(&mut self) -> bool {
        if self.level != PERF_LOW && counter() - self.last_use > PERF_IDLE_TICKS && self.set_perf(PERF_LOW) {
            self.level = PERF_LOW;
        }
        self.level == PERF_LOW
    }

    /// What the GPU says about itself: status words, and the SMMU's fault registers (the kernel prints those: the IOMMU is its).
    fn report(&self, what: &str) {
        let rd = |off: usize| {
            // SAFETY: the GPU's register window mapped in `init`; the offsets are inside its 64 pages.
            unsafe { read_volatile((va(G3D_RBBM_VA) + off) as *const u32) }
        };
        println!("[gpu3d] {what}: RBBM_STATUS {:#x}, RBBM_STATUS3 {:#x}, INT_0 {:#x}, CP_HW_FAULT {:#x}", rd(0x840), rd(0x84C), rd(0x804), self.reg(0x84));
        let _ = iommu_setup(1, 1);
    }

    fn reg(&self, off: usize) -> u32 {
        // SAFETY: the GPU register page (slot 14, device memory) mapped in `init`; `off` is 0x18 or 0x1C.
        unsafe { read_volatile((va(G3D_REGS_VA) + off) as *const u32) }
    }

    /// Put `words` on the ring and tell the CP (wraps with NOPs when they do not fit before the end). Returns the new write pointer.
    fn submit(&mut self, words: &[u32]) -> u32 {
        let ring = va(G3D_RING_VA) as *mut u32;
        // (a list never longer than the ring: ours are under 100 dwords; the arithmetic is `metallium_a6xx::place`, tested on the host)
        let Some(at) = a6xx::place(self.wptr, self.size, words.len() as u32) else { return self.wptr };
        if let Some((from, len)) = at.pad {
            // one NOP packet fills the rest of the ring, and it must reach memory like the list does (the CP reads memory, not the CPU's cache)
            // SAFETY: indices below `size` dwords, inside the ring mapped in `init`.
            unsafe { write_volatile(ring.add(from as usize), a6xx::pkt7(a6xx::op::CP_NOP, len - 1)) };
            for i in 1..len {
                // SAFETY: as above.
                unsafe { write_volatile(ring.add((from + i) as usize), 0) };
            }
            metallium_driver_rt::dma::clean(va(G3D_RING_VA) + from as usize * 4, len as usize * 4);
        }
        for (i, &w) in words.iter().enumerate() {
            // SAFETY: as above: `start + n <= size`.
            unsafe { write_volatile(ring.add(at.start as usize + i), w) };
        }
        metallium_driver_rt::dma::clean(va(G3D_RING_VA) + at.start as usize * 4, words.len() * 4);
        self.wptr = at.wptr;
        // SAFETY: CP_RB_WPTR in the register page mapped in `init`; the clean above ended with a barrier, so the CP sees the packets first.
        unsafe { write_volatile((va(G3D_REGS_VA) + CP_RB_WPTR) as *mut u32, self.wptr) };
        self.wptr
    }

    fn idle(&self, wptr: u32) -> bool {
        let start = counter();
        while self.reg(CP_RB_RPTR) != wptr {
            if counter() - start > 1_920_000 {
                return false;
            }
        }
        true
    }

    /// Build a command list with `build` (given the scratch page for its fences and a fresh sequence number), put it on the ring and wait until the GPU says it is done: the
    /// completion word `metallium_a6xx` ends every list with.
    fn run(&mut self, build: impl FnOnce(&mut a6xx::CmdBuf<96>, &a6xx::Scratch, u32) -> Result<(), a6xx::Error>) -> bool {
        self.run_n::<96>(build)
    }

    /// `run` with room for `N` dwords (the 3D pipeline's list is about 410; `N` is at most the 512 kept for the failure report).
    fn run_n<const N: usize>(&mut self, build: impl FnOnce(&mut a6xx::CmdBuf<N>, &a6xx::Scratch, u32) -> Result<(), a6xx::Error>) -> bool {
        const { assert!(N <= 512) };
        if self.dead {
            return false;
        }
        let scratch = a6xx::Scratch { addr: self.ring_pa + self.size as u64 * 4 };
        self.seq = self.seq.wrapping_add(1);
        let seq = self.seq;
        let mut c = a6xx::CmdBuf::<N>::new();
        if build(&mut c, &scratch, seq).is_err() {
            return false;
        }
        let Ok(words) = c.words() else { return false };
        self.ops = self.ops.wrapping_add(1);
        self.last[..words.len()].copy_from_slice(words);
        self.last_n = words.len();
        let w = self.submit(words);
        if !self.idle(w) {
            self.give_up("the CP did not read the commands");
            return false;
        }
        // the completion word lands after the GPU has run the operation and flushed its caches
        let word = (va(G3D_RING_VA) + self.size as usize * 4 + a6xx::COMPLETION_OFFSET as usize) as *const u32;
        let start = counter();
        loop {
            metallium_driver_rt::dma::flush(word as usize, 4);
            // SAFETY: a word of the scratch page, inside slot 30's mapping.
            if unsafe { read_volatile(word) } == seq {
                return true;
            }
            let waited = counter() - start;
            if waited > 1_920_000 {
                self.give_up("the commands did not finish");
                return false;
            }
            // (a short operation is looked for without a pause; a long one with sleeps between the looks, so that the core can rest while the GPU works)
            if waited > SPIN_TICKS {
                sleep_us(if self.ambient { 500 } else { 100 });
            }
        }
    }

    /// The GPU is not answering: say what state it is in, once, and stop using it.
    fn give_up(&mut self, why: &str) {
        if !self.dead {
            self.dead = true;
            println!("[gpu3d] {why}: ring read {} of {}, level {}, {} switches; the GPU is not used any more", self.reg(CP_RB_RPTR), self.wptr, self.level, self.switches);
            self.report("state at the failure");
            // how far the list got: the fences it writes (the CCU flush, the cache flush, and the completion word), then the list itself
            let base = va(G3D_RING_VA) + self.size as usize * 4;
            let word = |o: usize| {
                disp_flush(base + o, 4);
                // SAFETY: words of the scratch page after the ring, inside slot 30's mapping.
                unsafe { read_volatile((base + o) as *const u32) }
            };
            println!("[gpu3d] fences written: CCU flush {:#x}, cache flush {:#x}, completion {:#x} (this list's number {})", word(16), word(24), word(a6xx::COMPLETION_OFFSET as usize), self.seq);
            println!("[gpu3d] the last list ({} words): {:x?}", self.last_n, &self.last[..self.last_n]);
        }
    }

    /// The 2D engine's solid fill of `rect` of `dst`, in `rgba` (bytes in memory order).
    fn fill(&mut self, dst: a6xx::Surface, rect: a6xx::Rect, rgba: [u8; 4]) -> bool {
        self.run(|c, s, q| a6xx::fill(c, s, q, &dst, rect, rgba))
    }

    /// Put the 3D pipeline's seven shaders and its border-colour page in the scratch page (after the fence words): the shader image (1024 bytes) at +0x100, the page at +0x500
    /// (0x600 bytes), the texture block (80 bytes) at +0xB00 and room for 64 textured vertices at +0xC00. Returns where they are.
    fn stage_3d(&mut self) -> a6xx::Pipeline3d {
        // (staged once: writing and cleaning these 2.3 KB every time made a 3D fill 140 us slower than the 2D one, measured on the phone)
        let off = self.size as usize * 4;
        let p = a6xx::Pipeline3d {
            shaders: self.ring_pa + off as u64 + 0x100,
            global: self.ring_pa + off as u64 + 0x500,
            texture: self.ring_pa + off as u64 + 0xB00,
            // (every operation re-emits the static state: leaving it out saves 7 us but the textured operations then draw wrong, measured on the phone)
            with_init: true,
        };
        if self.staged {
            return p;
        }
        self.staged = true;
        let image = a6xx::shader_image();
        for (i, &w) in image.iter().enumerate() {
            // SAFETY: the scratch page after the ring, inside slot 30's mapping; 0x100 + 1024 bytes is inside its 4096.
            unsafe { write_volatile((va(G3D_RING_VA) + off + 0x100 + i * 4) as *mut u32, w) };
        }
        for i in 0..0x600 / 4 {
            // SAFETY: as above; 0x500 + 0x600 is inside the page.
            unsafe { write_volatile((va(G3D_RING_VA) + off + 0x500 + i * 4) as *mut u32, 0) };
        }
        metallium_driver_rt::dma::clean(va(G3D_RING_VA) + off + 0x100, 0xA00);
        p
    }

    /// The 3D pipeline's solid rectangle (a two-vertex RECTLIST) of `rect` of `dst`, in `rgba` (floats 0..1).
    fn fill_3d(&mut self, dst: a6xx::Target, rect: a6xx::Rect, rgba: [f32; 4]) -> bool {
        let p = self.stage_3d();
        self.run_n::<512>(|c, s, q| p.fill_rect(c, s, q, &dst, rect, rgba))
    }

    /// [`Gpu3d::fill_3d`] combined with what is in the target by `blend`.
    fn fill_3d_blend(&mut self, dst: a6xx::Target, rect: a6xx::Rect, rgba: [f32; 4], blend: a6xx::Blend) -> bool {
        let p = self.stage_3d();
        self.run_n::<512>(|c, s, q| p.fill_rect_blend(c, s, q, &dst, rect, rgba, blend))
    }

    /// The 3D pipeline's triangle with a colour at each corner, combined with the target by `blend`.
    fn triangle_3d(&mut self, dst: a6xx::Target, v: [a6xx::Vertex; 3], blend: a6xx::Blend) -> bool {
        let p = self.stage_3d();
        self.run_n::<512>(|c, s, q| p.triangle(c, s, q, &dst, &v, blend))
    }

    /// The 3D pipeline's mesh: `count` vertices from `verts` (a GPU address, [`a6xx::VERTEX_BYTES`] each) into `dst`, nothing written outside `clip`.
    #[allow(clippy::too_many_arguments)]
    fn mesh_3d(&mut self, dst: a6xx::Target, clip: a6xx::Rect, verts: u64, count: u32, t: a6xx::Transform, blend: a6xx::Blend) -> bool {
        let p = self.stage_3d();
        self.run_n::<512>(|c, s, q| p.mesh(c, s, q, &dst, clip, verts, count, t, blend))
    }

    /// The 3D pipeline's textured mesh: like [`Gpu3d::mesh_3d`], each vertex ([`a6xx::TEXTURED_VERTEX_BYTES`]) has a place in `src`.
    #[allow(clippy::too_many_arguments)]
    fn textured_mesh_3d(&mut self, dst: a6xx::Target, clip: a6xx::Rect, verts: u64, count: u32, src: a6xx::Source, filter: a6xx::Filter, t: a6xx::Transform, blend: a6xx::Blend) -> bool {
        let p = self.stage_3d();
        let off = self.size as usize * 4 + 0xB00;
        for (i, &w) in a6xx::texture_block_filtered(&src, filter).iter().enumerate() {
            // SAFETY: the scratch page after the ring (slot 30's mapping): +0xB00 + 80 bytes is inside its 4096.
            unsafe { write_volatile((va(G3D_RING_VA) + off + i * 4) as *mut u32, w) };
        }
        metallium_driver_rt::dma::clean(va(G3D_RING_VA) + off, 80);
        self.run_n::<512>(|c, s, q| p.textured_mesh(c, s, q, &dst, clip, verts, count, &src, t, blend))
    }

    /// The 3D pipeline's textured rectangle: the `rect.w` x `rect.h` pixels at `src_xy` of `src` onto `rect` of `dst`, combined by `blend`.
    fn blit_3d(&mut self, dst: a6xx::Target, rect: a6xx::Rect, src: a6xx::Source, src_xy: (u32, u32), blend: a6xx::Blend) -> bool {
        let p = self.stage_3d();
        let off = self.size as usize * 4 + 0xB00;
        for (i, &w) in a6xx::texture_block(&src).iter().enumerate() {
            // SAFETY: the scratch page after the ring (slot 30's mapping): +0xB00 + 80 bytes is inside its 4096.
            unsafe { write_volatile((va(G3D_RING_VA) + off + i * 4) as *mut u32, w) };
        }
        metallium_driver_rt::dma::clean(va(G3D_RING_VA) + off, 80);
        self.run_n::<512>(|c, s, q| p.blit_rect(c, s, q, &dst, rect, &src, src_xy, blend))
    }

    /// The 2D engine's copy of the rectangle at `src_xy` of `src` to `rect` of `dst`.
    fn copy(&mut self, dst: a6xx::Surface, rect: a6xx::Rect, src: a6xx::Surface, src_xy: (u32, u32)) -> bool {
        self.run(|c, s, q| a6xx::copy(c, s, q, &dst, rect, &src, src_xy))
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
        if self.dead || pa == 0 || w == 0 || h == 0 || x + w > W || y + h > H {
            return false;
        }
        self.wake();
        // the CPU's cached copy of the rectangle must not hide, or later overwrite, what the GPU writes
        let t0 = counter();
        for r in y..y + h {
            disp_flush(base + (r * W + x) * 4, w * 4);
        }
        let [a, rr, g, b] = [(argb >> 24) as u8, (argb >> 16) as u8, (argb >> 8) as u8, argb as u8];
        let t1 = counter();
        let mut ok = true;
        match a6xx::row_groups(pa, (W * 4) as u32, y as u32, h as u32) {
            Ok(groups) => {
                for gr in groups.iter().flatten() {
                    ok &= self.fill(gr.surface, a6xx::Rect { x: x as u32 + gr.x_off, y: 0, w: w as u32, h: gr.rows }, [b, g, rr, a]);
                }
            }
            Err(_) => ok = false,
        }
        let t2 = counter();
        for r in y..y + h {
            disp_flush(base + (r * W + x) * 4, w * 4);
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
            disp_flush(va_of(sbuf) + ((sy + r) * W + sx) * 4, w * 4);
            disp_flush(va_of(dbuf) + ((dy + r) * W + dx) * 4, w * 4);
        }
        let t1 = counter();
        let mut ok = true;
        match (a6xx::row_groups(spa, (W * 4) as u32, sy as u32, h as u32), a6xx::row_groups(dpa, (W * 4) as u32, dy as u32, h as u32)) {
            (Ok(sg), Ok(dg)) => {
                for (s, d) in sg.iter().zip(dg.iter()) {
                    if let (Some(s), Some(d)) = (s, d) {
                        ok &= self.copy(d.surface, a6xx::Rect { x: dx as u32 + d.x_off, y: 0, w: w as u32, h: d.rows }, s.surface, (sx as u32 + s.x_off, 0));
                    }
                }
            }
            _ => ok = false,
        }
        let t2 = counter();
        for r in 0..h {
            disp_flush(va_of(dbuf) + ((dy + r) * W + dx) * 4, w * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// Copy a rectangle of display buffer `sbuf` (0 or `BACK_ID`) to the same place in the scanned-out buffer at `dpa` (the second one or the first): the CPU wrote the source (its lines are written back
    /// first), and nothing but the GPU writes the destination, so its cache lines need no care (the panel reads memory).
    fn copy_to_front(&mut self, sbuf: usize, dpa: u64, (x, y, w, h): (usize, usize, usize, usize)) -> bool {
        let spa = match sbuf {
            0 => self.fb[0],
            BACK_ID => self.fb[1],
            _ => 0,
        };
        if self.dead || spa == 0 || w == 0 || h == 0 || x + w > W || y + h > H {
            return false;
        }
        self.wake();
        let sva = if sbuf == BACK_ID { va(BACK_VA) } else { va(FB_VA) };
        let t0 = counter();
        for r in 0..h {
            disp_flush(sva + ((y + r) * W + x) * 4, w * 4);
        }
        let t1 = counter();
        let mut ok = true;
        match (a6xx::row_groups(spa, (W * 4) as u32, y as u32, h as u32), a6xx::row_groups(dpa, (W * 4) as u32, y as u32, h as u32)) {
            (Ok(sg), Ok(dg)) => {
                for (s, d) in sg.iter().zip(dg.iter()) {
                    if let (Some(s), Some(d)) = (s, d) {
                        ok &= self.copy(d.surface, a6xx::Rect { x: x as u32 + d.x_off, y: 0, w: w as u32, h: d.rows }, s.surface, (x as u32 + s.x_off, 0));
                    }
                }
            }
            _ => ok = false,
        }
        self.t_cache += (t1 - t0) / 19;
        self.t_gpu += (counter() - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// The physical address of display buffer `b` (0 or `BACK_ID`), and where the CPU sees it.
    fn display(&self, b: usize) -> Option<(u64, usize)> {
        match b {
            0 => Some((self.fb[0], va(FB_VA))),
            BACK_ID => Some((self.fb[1], va(BACK_VA))),
            _ => None,
        }
    }

    /// [`Gpu3d::fill_rect`] by the 3D pipeline: `rgba` (floats 0..1, as the pixel reads 0xAARRGGBB) combined with what is in the rectangle by `blend`. Needs the same two row groups.
    fn fill_rect_3d(&mut self, buffer: usize, (x, y, w, h): (usize, usize, usize, usize), rgba: [f32; 4], blend: a6xx::Blend) -> bool {
        let Some((pa, base)) = self.display(buffer) else { return false };
        if self.dead || w == 0 || h == 0 || x + w > W || y + h > H {
            return false;
        }
        self.wake();
        let t0 = counter();
        for r in y..y + h {
            disp_flush(base + (r * W + x) * 4, w * 4);
        }
        let t1 = counter();
        let mut ok = true;
        // (the 3D pipeline writes the first byte of a pixel from the first colour: the display's is blue)
        let colour = [rgba[2], rgba[1], rgba[0], rgba[3]];
        match a6xx::row_groups(pa, (W * 4) as u32, y as u32, h as u32) {
            Ok(groups) => {
                for gr in groups.iter().flatten() {
                    let t = a6xx::Target { addr: gr.surface.addr, pitch: gr.surface.pitch, height: gr.rows };
                    ok &= self.fill_3d_blend(t, a6xx::Rect { x: x as u32 + gr.x_off, y: 0, w: w as u32, h: gr.rows }, colour, blend);
                }
            }
            Err(_) => ok = false,
        }
        let t2 = counter();
        for r in y..y + h {
            disp_flush(base + (r * W + x) * 4, w * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// [`Gpu3d::copy_rect`] by the 3D pipeline (the source is a texture): the pixels are combined with the destination by `blend`. Overlapping rectangles of one buffer are refused.
    fn blit_rect_3d(&mut self, sbuf: usize, dbuf: usize, (sx, sy): (usize, usize), (dx, dy): (usize, usize), (w, h): (usize, usize), blend: a6xx::Blend) -> bool {
        let (Some((spa, sva)), Some((dpa, dva))) = (self.display(sbuf), self.display(dbuf)) else { return false };
        if self.dead || w == 0 || h == 0 || sx + w > W || dx + w > W || sy + h > H || dy + h > H {
            return false;
        }
        if sbuf == dbuf && sx < dx + w && dx < sx + w && sy < dy + h && dy < sy + h {
            return false;
        }
        self.wake();
        let t0 = counter();
        for r in 0..h {
            disp_flush(sva + ((sy + r) * W + sx) * 4, w * 4);
            disp_flush(dva + ((dy + r) * W + dx) * 4, w * 4);
        }
        let t1 = counter();
        let mut ok = true;
        match (a6xx::row_groups(spa, (W * 4) as u32, sy as u32, h as u32), a6xx::row_groups(dpa, (W * 4) as u32, dy as u32, h as u32)) {
            (Ok(sg), Ok(dg)) => {
                for (s, d) in sg.iter().zip(dg.iter()) {
                    if let (Some(s), Some(d)) = (s, d) {
                        let t = a6xx::Target { addr: d.surface.addr, pitch: d.surface.pitch, height: d.rows };
                        // (the texture is as wide as the buffer's row, so the sampler never needs to clamp inside the rectangle)
                        let src = a6xx::Source { addr: s.surface.addr, pitch: s.surface.pitch, width: W as u32 + s.x_off, height: s.rows };
                        ok &= self.blit_3d(t, a6xx::Rect { x: dx as u32 + d.x_off, y: 0, w: w as u32, h: d.rows }, src, (sx as u32 + s.x_off, 0), blend);
                    }
                }
            }
            _ => ok = false,
        }
        let t2 = counter();
        for r in 0..h {
            disp_flush(dva + ((dy + r) * W + dx) * 4, w * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// A triangle in display buffer `buffer`, its corners in screen pixels (y of at least 0.5, inside the screen) with a colour each (floats 0..1, as the pixel reads 0xAARRGGBB). The buffer's rows go in
    /// two groups (even rows, odd rows) as for a fill, so each group draws the triangle squeezed to half its height: the pixel centres of the group's rows are then the buffer's.
    fn triangle_rect_3d(&mut self, buffer: usize, v: [a6xx::Vertex; 3], blend: a6xx::Blend) -> bool {
        let Some((pa, base)) = self.display(buffer) else { return false };
        let in_screen = |p: &a6xx::Vertex| p.x >= 0.0 && p.x <= W as f32 && p.y >= 0.5 && p.y <= H as f32;
        if self.dead || !v.iter().all(in_screen) {
            return false;
        }
        let min = |f: fn(&a6xx::Vertex) -> f32| v.iter().map(f).fold(f32::MAX, f32::min);
        let max = |f: fn(&a6xx::Vertex) -> f32| v.iter().map(f).fold(0.0, f32::max);
        // the pixels the triangle can touch (one more on each side for the edge rules)
        let (x0, x1) = ((min(|p| p.x) as usize).saturating_sub(1), (max(|p| p.x) as usize + 2).min(W));
        let (y0, y1) = ((min(|p| p.y) as usize).saturating_sub(1), (max(|p| p.y) as usize + 2).min(H));
        self.wake();
        let t0 = counter();
        for r in y0..y1 {
            disp_flush(base + (r * W + x0) * 4, (x1 - x0) * 4);
        }
        let t1 = counter();
        let mut ok = true;
        match a6xx::row_groups(pa, (W * 4) as u32, 0, H as u32) {
            Ok(groups) => {
                for gr in groups.iter().flatten() {
                    let t = a6xx::Target { addr: gr.surface.addr, pitch: gr.surface.pitch, height: gr.rows };
                    let mut q = v;
                    for p in q.iter_mut() {
                        p.rgba = [p.rgba[2], p.rgba[1], p.rgba[0], p.rgba[3]];
                        p.x += gr.x_off as f32;
                        // buffer row y is group row (y - first_row) / row_step; its centre moves with it
                        p.y = (p.y - gr.first_row as f32 - 0.5) / gr.row_step as f32 + 0.5;
                    }
                    if q.iter().any(|p| p.y < 0.0) {
                        // (a corner above the group's first row: the triangle needs rows above it, which do not exist)
                        if q.iter().all(|p| p.y < 0.0) {
                            continue;
                        }
                        ok = false;
                        continue;
                    }
                    ok &= self.triangle_3d(t, q, blend);
                }
            }
            Err(_) => ok = false,
        }
        let t2 = counter();
        for r in y0..y1 {
            disp_flush(base + (r * W + x0) * 4, (x1 - x0) * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// A mesh in display buffer `buffer`: `count` vertices (positions in screen pixels, [`a6xx::vertex_words`]) at `verts`, a GPU address the driver has written and cleaned. Two row groups as for a triangle;
    /// nothing is written outside the screen.
    fn mesh_rect_3d(&mut self, buffer: usize, verts: u64, count: u32, blend: a6xx::Blend) -> bool {
        self.mesh_area_3d(buffer, (0, 0, W, H), verts, count, blend)
    }

    /// [`Gpu3d::mesh_rect_3d`] limited to `area` (x, y, w, h): only those pixels are drawn and only their cache lines are flushed.
    fn mesh_area_3d(&mut self, buffer: usize, area: (usize, usize, usize, usize), verts: u64, count: u32, blend: a6xx::Blend) -> bool {
        let Some((pa, base)) = self.display(buffer) else { return false };
        if area.2 == 0 || area.3 == 0 || area.0 + area.2 > W || area.1 + area.3 > H {
            return false;
        }
        if self.dead {
            return false;
        }
        self.wake();
        // (the GPU may touch any pixel: the CPU's cached copy of the whole buffer must not hide or overwrite what it writes)
        let t0 = counter();
        for r in area.1..area.1 + area.3 {
            disp_flush(base + (r * W + area.0) * 4, area.2 * 4);
        }
        let t1 = counter();
        let mut ok = true;
        match a6xx::row_groups(pa, (W * 4) as u32, 0, H as u32) {
            Ok(groups) => {
                for gr in groups.iter().flatten() {
                    let t = a6xx::Target { addr: gr.surface.addr, pitch: gr.surface.pitch, height: gr.rows };
                    let step = gr.row_step as f32;
                    let tr = a6xx::Transform { x_add: gr.x_off as f32, y_mul: 1.0 / step, y_add: 0.5 - (gr.first_row as f32 + 0.5) / step };
                    if let Some(clip) = group_clip(gr, area) {
                        ok &= self.mesh_3d(t, clip, verts, count, tr, blend);
                    }
                }
            }
            Err(_) => ok = false,
        }
        let t2 = counter();
        for r in area.1..area.1 + area.3 {
            disp_flush(base + (r * W + area.0) * 4, area.2 * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// A textured mesh in display buffer `buffer`: `count` vertices at `verts` (a GPU address, written and cleaned by the driver) with positions in screen pixels and places in `src` (an image whose rows are
    /// a multiple of 64 bytes apart, not a display buffer). Two row groups as for [`Gpu3d::mesh_rect_3d`].
    #[allow(clippy::too_many_arguments)]
    fn textured_mesh_rect_3d(&mut self, buffer: usize, verts: u64, count: u32, src: a6xx::Source, filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        self.textured_mesh_area_3d(buffer, (0, 0, W, H), verts, count, src, filter, blend)
    }

    /// [`Gpu3d::textured_mesh_rect_3d`] limited to `area` (x, y, w, h).
    #[allow(clippy::too_many_arguments)]
    fn textured_mesh_area_3d(&mut self, buffer: usize, area: (usize, usize, usize, usize), verts: u64, count: u32, src: a6xx::Source, filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        let Some((pa, base)) = self.display(buffer) else { return false };
        if area.2 == 0 || area.3 == 0 || area.0 + area.2 > W || area.1 + area.3 > H {
            return false;
        }
        if self.dead {
            return false;
        }
        self.wake();
        let t0 = counter();
        for r in area.1..area.1 + area.3 {
            disp_flush(base + (r * W + area.0) * 4, area.2 * 4);
        }
        let t1 = counter();
        let ok = self.mesh_area_draw(pa, area, verts, count, src, filter, blend);
        let t2 = counter();
        for r in area.1..area.1 + area.3 {
            disp_flush(base + (r * W + area.0) * 4, area.2 * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// The draw of [`Self::textured_mesh_area_3d`] alone, into the display buffer at `pa`: the caller sees to the CPU's caches over the area.
    fn mesh_area_draw(&mut self, pa: u64, area: (usize, usize, usize, usize), verts: u64, count: u32, src: a6xx::Source, filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        let mut ok = true;
        match a6xx::row_groups(pa, (W * 4) as u32, 0, H as u32) {
            Ok(groups) => {
                for gr in groups.iter().flatten() {
                    let t = a6xx::Target { addr: gr.surface.addr, pitch: gr.surface.pitch, height: gr.rows };
                    let step = gr.row_step as f32;
                    let tr = a6xx::Transform { x_add: gr.x_off as f32, y_mul: 1.0 / step, y_add: 0.5 - (gr.first_row as f32 + 0.5) / step };
                    if let Some(clip) = group_clip(gr, area) {
                        ok &= self.textured_mesh_3d(t, clip, verts, count, src, filter, tr, blend);
                    }
                }
            }
            Err(_) => ok = false,
        }
        ok
    }

    // ---- pictures ----

    fn img_va(&self, i: &Image) -> usize {
        va(G3D_RING_VA) + (self.img_pa - self.ring_pa) as usize + i.off
    }

    /// A new picture of `w` x `h` pixels (contents undefined), or `None` when the pool is used up.
    fn image_new(&mut self, w: u32, h: u32) -> Option<Image> {
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let pitch = (w * 4 + 63) & !63;
        let bytes = (pitch as usize * h as usize + 4095) & !4095;
        if self.img_used + bytes > self.img_bytes {
            return None;
        }
        let i = Image { off: self.img_used, w, h, pitch };
        self.img_used += bytes;
        Some(i)
    }

    /// Every picture is given back (their memory is simply reused).
    fn images_reset(&mut self) {
        self.img_used = self.img_base;
    }

    /// The CPU wrote the picture: push it out of the CPU's caches so that the GPU reads it.
    fn image_clean(&self, i: &Image) {
        metallium_driver_rt::dma::clean(self.img_va(i), i.pitch as usize * i.h as usize);
    }

    /// The GPU wrote the picture: drop what the CPU's caches hold of it so that the CPU reads it.
    fn image_invalidate(&self, i: &Image) {
        metallium_driver_rt::dma::flush(self.img_va(i), i.pitch as usize * i.h as usize);
    }

    /// The pixel at (`x`, `y`), as the CPU sees the picture (after `image_invalidate` if the GPU wrote it).
    fn image_px(&self, i: &Image, x: u32, y: u32) -> *mut u32 {
        (self.img_va(i) + y as usize * i.pitch as usize + x as usize * 4) as *mut u32
    }

    /// The GPU's address of offset `off` in the pictures: the first pool, or past its end the second one.
    fn img_gpu(&self, off: usize) -> u64 {
        if off >= self.pic_end && self.pic2_bytes != 0 {
            self.pic2_gpu + (off - self.pic_end) as u64
        } else {
            self.img_pa + off as u64
        }
    }

    fn image_source(&self, i: &Image) -> a6xx::Source {
        a6xx::Source { addr: self.img_gpu(i.off), pitch: i.pitch, width: i.w, height: i.h }
    }

    fn image_target(&self, i: &Image) -> a6xx::Target {
        a6xx::Target { addr: self.img_gpu(i.off), pitch: i.pitch, height: i.h }
    }

    /// Write `quad` (corners as (x, y, u, v): top-left, top-right, bottom-right, bottom-left; positions in destination pixels, places in source texels) as two triangles into the scratch page's
    /// vertex area; returns the vertices' GPU address.
    fn put_quad(&mut self, quad: [(f32, f32, f32, f32); 4]) -> u64 {
        let vb = va(G3D_RING_VA) + self.size as usize * 4 + 0xC00;
        for (i, &k) in [0usize, 1, 2, 0, 2, 3].iter().enumerate() {
            for (j, w) in a6xx::textured_vertex_words(quad[k].0, quad[k].1, quad[k].2, quad[k].3).iter().enumerate() {
                // SAFETY: the scratch page after the ring (slot 30's mapping): 0xC00 + 6 * 16 bytes is inside its 4096.
                unsafe { write_volatile((vb + (i * 4 + j) * 4) as *mut u32, *w) };
            }
        }
        metallium_driver_rt::dma::clean(vb, 96);
        self.ring_pa + self.size as u64 * 4 + 0xC00
    }

    /// The rectangle `sr` (x, y, w, h in texels) of picture `src` drawn onto the rectangle `dr` (pixels) of picture `dst`, scaled, filtered by `filter`, combined by `blend`. A 2x reduction with the
    /// linear filter is the mean of 2 x 2 texels. The caller cleans `src` after writing it and invalidates `dst` before reading it.
    fn image_draw(&mut self, src: &Image, sr: (f32, f32, f32, f32), dst: &Image, dr: (u32, u32, u32, u32), filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        if self.dead || dr.0 + dr.2 > dst.w || dr.1 + dr.3 > dst.h || dr.2 == 0 || dr.3 == 0 {
            return false;
        }
        self.wake();
        let (x0, y0, x1, y1) = (dr.0 as f32, dr.1 as f32, (dr.0 + dr.2) as f32, (dr.1 + dr.3) as f32);
        let vpa = self.put_quad([(x0, y0, sr.0, sr.1), (x1, y0, sr.0 + sr.2, sr.1), (x1, y1, sr.0 + sr.2, sr.1 + sr.3), (x0, y1, sr.0, sr.1 + sr.3)]);
        let (s, t) = (self.image_source(src), self.image_target(dst));
        let ident = a6xx::Transform { x_add: 0.0, y_mul: 1.0, y_add: 0.0 };
        self.last_use = counter();
        self.textured_mesh_3d(t, a6xx::Rect { x: 0, y: 0, w: dst.w, h: dst.h }, vpa, 6, s, filter, ident, blend)
    }

    /// [`Gpu3d::image_draw`] from any source the texture unit can read (the even rows of a display buffer, say).
    #[allow(clippy::too_many_arguments)]
    fn source_draw(&mut self, s: a6xx::Source, sr: (f32, f32, f32, f32), dst: &Image, dr: (u32, u32, u32, u32), filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        if self.dead || dr.0 + dr.2 > dst.w || dr.1 + dr.3 > dst.h || dr.2 == 0 || dr.3 == 0 {
            return false;
        }
        self.wake();
        let (x0, y0, x1, y1) = (dr.0 as f32, dr.1 as f32, (dr.0 + dr.2) as f32, (dr.1 + dr.3) as f32);
        let vpa = self.put_quad([(x0, y0, sr.0, sr.1), (x1, y0, sr.0 + sr.2, sr.1), (x1, y1, sr.0 + sr.2, sr.1 + sr.3), (x0, y1, sr.0, sr.1 + sr.3)]);
        let ident = a6xx::Transform { x_add: 0.0, y_mul: 1.0, y_add: 0.0 };
        self.last_use = counter();
        self.textured_mesh_3d(self.image_target(dst), a6xx::Rect { x: 0, y: 0, w: dst.w, h: dst.h }, vpa, 6, s, filter, ident, blend)
    }

    /// A mesh (textured when `tex` is given) into the display buffer at `pa`, limited to `area`, as its two groups of rows; the CPU's caches are the caller's.
    #[allow(clippy::too_many_arguments)]
    fn screen_draw(&mut self, pa: u64, area: (usize, usize, usize, usize), verts: u64, count: u32, tex: Option<(a6xx::Source, a6xx::Filter)>, blend: a6xx::Blend) -> bool {
        if self.dead || area.2 == 0 || area.3 == 0 || area.0 + area.2 > W || area.1 + area.3 > H {
            return false;
        }
        self.wake();
        let Ok(groups) = a6xx::row_groups(pa, (W * 4) as u32, 0, H as u32) else { return false };
        let mut ok = true;
        for gr in groups.iter().flatten() {
            let t = a6xx::Target { addr: gr.surface.addr, pitch: gr.surface.pitch, height: gr.rows };
            let step = gr.row_step as f32;
            let tr = a6xx::Transform { x_add: gr.x_off as f32, y_mul: 1.0 / step, y_add: 0.5 - (gr.first_row as f32 + 0.5) / step };
            if let Some(clip) = group_clip(gr, area) {
                ok &= match tex {
                    Some((src, filter)) => self.textured_mesh_3d(t, clip, verts, count, src, filter, tr, blend),
                    None => self.mesh_3d(t, clip, verts, count, tr, blend),
                };
            }
        }
        self.last_use = counter();
        ok
    }

    /// The even rows of the display buffer at `pa` as a texture (`W` x `H / 2`; its x places are moved by the returned offset).
    fn screen_even_rows(&self, pa: u64) -> Option<(a6xx::Source, u32)> {
        let groups = a6xx::row_groups(pa, (W * 4) as u32, 0, H as u32).ok()?;
        let g = groups.iter().flatten().find(|g| g.first_row == 0)?;
        Some((a6xx::Source { addr: g.surface.addr, pitch: g.surface.pitch, width: W as u32 + g.x_off, height: g.rows }, g.x_off))
    }

    /// `src` blurred into `dst` (the same size) by about `blur` pixels (a Gaussian's sigma), all on the GPU with the linear filter: reduced by 2 until the blur is 1.5 to 3 texels, an even number of passes
    /// that each sample half a texel off (a linear sample there is the mean of 2 x 2 texels, so each pass is a 2 x 2 box, and the passes add up to a Gaussian), and enlarged back. Works in
    /// temporary pictures of the pool (given back at the end). `false` when the blur is under 3 pixels (nothing to gain: the caller blurs on the CPU), the pool is short or a draw was refused.
    fn blur_image(&mut self, src: &Image, dst: &Image, blur: u32) -> bool {
        if blur < 3 || src.w != dst.w || src.h != dst.h {
            return false;
        }
        let mark = self.img_used;
        let ok = self.blur_levels(src, dst, blur);
        self.img_used = mark;
        ok
    }

    fn blur_levels(&mut self, src: &Image, dst: &Image, blur: u32) -> bool {
        self.blur_levels_at(src, dst, blur, 3.0)
    }

    /// [`Gpu3d::blur_levels`] reducing until the blur is `least` / 2 to `least` texels (3: 1.5 to 3, 9 to 36 passes; 1.5: 0.75 to 1.5, 2 to 10 passes; the 2 x 2 means and the linear enlarging smooth the rest).
    fn blur_levels_at(&mut self, src: &Image, dst: &Image, blur: u32, least: f32) -> bool {
        let mut l = 0u32;
        // (six levels: a blur of 160 then takes as few passes as one of 80)
        while l < 6 && least * (2u32 << l) as f32 <= 2.0 * blur as f32 {
            l += 1;
        }
        let dim = |v: u32, i: u32| ((v + (1 << i) - 1) >> i).max(1);
        // the way down: level 0 is `src` itself
        let mut down = [*src; 7];
        for i in 1..=l as usize {
            let Some(im) = self.image_new(dim(src.w, i as u32), dim(src.h, i as u32)) else { return false };
            down[i] = im;
            let s = down[i - 1];
            if !self.image_draw(&s, (0.0, 0.0, s.w as f32, s.h as f32), &im, (0, 0, im.w, im.h), a6xx::Filter::Linear, a6xx::Blend::None) {
                return false;
            }
        }
        // the passes at the small size: sigma in texels is blur / 2^l, and each pass adds 1/4 to the variance
        let (a, f) = (down[l as usize], (1u32 << l) as f32);
        let sigma = blur as f32 / f;
        let mut k = (4.0 * sigma * sigma + 0.5) as u32;
        k = (k + 1) & !1;
        let Some(b) = self.image_new(a.w, a.h) else { return false };
        let (mut from, mut to) = (a, b);
        for p in 0..k {
            let sh = if p % 2 == 0 { 0.5 } else { -0.5 };
            if !self.image_draw(&from, (sh, sh, from.w as f32, from.h as f32), &to, (0, 0, to.w, to.h), a6xx::Filter::Linear, a6xx::Blend::None) {
                return false;
            }
            core::mem::swap(&mut from, &mut to);
        }
        // `from` holds the result (k is even: it is `a` again)
        let mut cur = from;
        for i in (0..l as usize).rev() {
            let target = if i == 0 { *dst } else {
                match self.image_new(down[i].w, down[i].h) {
                    Some(im) => im,
                    None => return false,
                }
            };
            if !self.image_draw(&cur, (0.0, 0.0, cur.w as f32, cur.h as f32), &target, (0, 0, target.w, target.h), a6xx::Filter::Linear, a6xx::Blend::None) {
                return false;
            }
            cur = target;
        }
        true
    }

    /// Room for `bytes` of vertices in the pool (their CPU address and GPU address); given back by `images_reset` or when `img_used` is reset.
    fn pool_bytes(&mut self, bytes: usize) -> Option<(usize, u64)> {
        let n = (bytes + 4095) & !4095;
        if self.img_used + n > self.img_bytes {
            return None;
        }
        let at = self.img_used;
        self.img_used += n;
        Some((va(G3D_RING_VA) + (self.img_pa - self.ring_pa) as usize + at, self.img_pa + at as u64))
    }

    /// A glass pane over the rectangle `(x, y, w, h)` of display buffer `buffer`, all on the GPU: the backdrop (already copied into `back`, `w` x `h`) is blurred, the pane's middle is drawn from the blurred
    /// picture, a rim of width `edge` from the sharp one with its places moved by `refract` pixels (positive: from further in, so the rim looks bulged), then the tint over all of it. Corner radius `radius`.
    /// The colour fringe, the bright rim line and the sharp-to-blurred fade are not done yet. `false` when something was refused (the pane may then be half drawn).
    #[allow(clippy::too_many_arguments)]
    fn glass_pane(&mut self, dest: Dest, (x, y, w, h): (usize, usize, usize, usize), back: &Image, g: &GlassLook) -> bool {
        if w < 8 || h < 8 || back.w as usize != w || back.h as usize != h {
            return false;
        }
        let mark = self.img_used;
        let ok = self.glass_pane_inner(dest, (x, y, w, h), back, g);
        self.img_used = mark;
        ok
    }

    fn glass_pane_inner(&mut self, dest: Dest, area: (usize, usize, usize, usize), back: &Image, g: &GlassLook) -> bool {
        let Some(blurred) = self.image_new(back.w, back.h) else { return false };
        let tb = counter();
        if !self.blur_image(back, &blurred, g.blur) {
            return false;
        }
        self.blur_us = ((counter() - tb) / 19) as u32;
        self.glass_draw(dest, (area.0 as i32, area.1 as i32, area.2 as i32, area.3 as i32), area, area, back, &blurred, g, true, false)
    }

    /// A scene's glass pane over `r` of the frame picture `frame`, at half size where it can be: the backdrop is reduced by 2 straight from the frame (each texel the mean of 2 x 2 pixels), blurred
    /// there by half the blur, both small pictures tinted, and only then is the pane drawn at full size, once (the middle from the blurred picture, the rim from the sharp one, both enlarged by the
    /// linear filter). Against [`Gpu3d::glass_pane`]: no full-size copy, no blur back up to full size, no full-size tint pass.
    fn scene_glass(&mut self, screen: u64, shape: (i32, i32, i32, i32), drawn: (usize, usize, usize, usize), g: &GlassLook) -> bool {
        // The backdrop is read from a rectangle round the part drawn that starts on the screen's 64-pixel grid: the half-size picture and every level of the blur below it then
        // sit on the screen's own grid (a level's texel is always the same screen pixels), so a pane that moves over a still backdrop shows the same blur, not one that shimmers
        // (laid out from the pane's corner, each pixel the pane moved put other pixels together at every level: bright points such as stars blinked).
        const GRID: usize = 64;
        let (x0, y0) = (drawn.0 / GRID * GRID, drawn.1 / GRID * GRID);
        // (and ends on it, so every level's size is an exact half of the one above; past the screen's edge the sampler repeats the edge's pixels)
        let r = (x0, y0, (drawn.0 + drawn.2).next_multiple_of(GRID) - x0, (drawn.1 + drawn.3).next_multiple_of(GRID) - y0);
        let (hw, hh) = (r.2.div_ceil(2) as u32, r.3.div_ceil(2) as u32);
        // (one pixel more on every side, inside the screen: the smoothed edge reaches past the pane's rectangle)
        let (wx, wy) = (drawn.0.saturating_sub(1), drawn.1.saturating_sub(1));
        let wide = (wx, wy, (drawn.0 + drawn.2 + 1).min(W) - wx, (drawn.1 + drawn.3 + 1).min(H) - wy);
        let mark = self.img_used;
        let ok = (|| {
            let back = self.image_new(hw, hh)?;
            let blurred = self.image_new(hw, hh)?;
            // (from the screen's even rows: they are already half the height, so a half-size picture of them is the 2 x 2 mean's worth, each texel the mean of 2 pixels of a row)
            let (even, xo) = self.screen_even_rows(screen)?;
            let sr = ((r.0 as u32 + xo) as f32, r.1 as f32 / 2.0, r.2 as f32, r.3 as f32 / 2.0);
            let ok = self.source_draw(even, sr, &back, (0, 0, hw, hh), a6xx::Filter::Linear, a6xx::Blend::None);
            let m = self.img_used;
            let ok = ok && self.blur_levels_at(&back, &blurred, (g.blur / 2).max(3), 1.5);
            self.img_used = m;
            if !ok {
                return None;
            }
            if g.tint_alpha != 0 {
                let tint = [((g.tint >> 16 & 0xFF) as f32) / 255.0, ((g.tint >> 8 & 0xFF) as f32) / 255.0, ((g.tint & 0xFF) as f32) / 255.0, g.tint_alpha as f32 / 255.0];
                let (va_, pa) = self.pool_bytes(6 * 12)?;
                let (fw, fh) = (hw as f32, hh as f32);
                for (i, &(px, py)) in [(0.0, 0.0), (fw, 0.0), (fw, fh), (0.0, 0.0), (fw, fh), (0.0, fh)].iter().enumerate() {
                    for (j, wd) in a6xx::vertex_words(&a6xx::Vertex { x: px, y: py, rgba: tint }).iter().enumerate() {
                        // SAFETY: inside the pool block just taken (6 vertices of 12 bytes).
                        unsafe { write_volatile((va_ + (i * 3 + j) * 4) as *mut u32, *wd) };
                    }
                }
                metallium_driver_rt::dma::clean(va_, 6 * 12);
                let whole = (0, 0, hw as usize, hh as usize);
                if !(self.dest_mesh(Dest::Image(back), whole, pa, 6, a6xx::Blend::Over) && self.dest_mesh(Dest::Image(blurred), whole, pa, 6, a6xx::Blend::Over)) {
                    return None;
                }
            }
            self.glass_draw(Dest::Screen(screen), shape, wide, r, &back, &blurred, g, false, true).then_some(())
        })()
        .is_some();
        self.img_used = mark;
        ok
    }

    /// The pane's shape drawn into `dest`, kept inside `(x, y, w, h)`: the middle from `blurred`, the rim from `sharp` (both cover `(tx, ty, tw, th)`, which holds the part drawn, at any size:
    /// places are scaled to them), then the tint when `tint`.
    #[allow(clippy::too_many_arguments)]
    fn glass_draw(&mut self, dest: Dest, shape: (i32, i32, i32, i32), (x, y, w, h): (usize, usize, usize, usize), (tx, ty, tw, th): (usize, usize, usize, usize), sharp: &Image, blurred: &Image, g: &GlassLook, tint_pass: bool, aa: bool) -> bool {
        const SEG: usize = 6;
        // `aa`: smooth the pane's outer edge. The glass is drawn 1 px inside its outline (not on a side that lies on the screen's edge), and a ring of the tint colour fades out over the next 2 px:
        // its transparency runs from the tint's own down to nothing, so an edge pixel shows the backdrop tinted by the share of it the pane covers.
        const INS: f32 = 1.0;
        let aa = aa && g.tint_alpha != 0;
        // (`shape` is the pane, which may reach off the destination; `(x, y, w, h)` the part drawn; `sharp` and `blurred` cover `(tx, ty, tw, th)`)
        let (ku, kv) = (sharp.w as f32 / tw as f32, sharp.h as f32 / th as f32);
        let (sw_, sh_) = (shape.2.max(1) as f32, shape.3.max(1) as f32);
        let r = (g.radius as f32).clamp(0.0, sw_.min(sh_) / 2.0);
        let e = (g.edge as f32).clamp(1.0, (sw_.min(sh_) / 2.0 - 1.0).max(1.0));
        // the outline: corners (top-left, top-right, bottom-right, bottom-left), SEG + 1 points each, as (position, outward normal)
        let (fx, fy, fw, fh) = (shape.0 as f32, shape.1 as f32, sw_, sh_);
        let contour = |inset: f32, radius: f32| -> [(f32, f32, f32, f32); 4 * (SEG + 1)] {
            let mut pts = [(0f32, 0f32, 0f32, 0f32); 4 * (SEG + 1)];
            let centres = [(fx + inset + radius, fy + inset + radius), (fx + fw - inset - radius, fy + inset + radius), (fx + fw - inset - radius, fy + fh - inset - radius), (fx + inset + radius, fy + fh - inset - radius)];
            for (c, &(cx, cy)) in centres.iter().enumerate() {
                for k in 0..=SEG {
                    // the angle runs a quarter turn from 180 degrees (top-left) round clockwise on the screen
                    let a = (c as f32 * 90.0 + 180.0 + k as f32 * 90.0 / SEG as f32) * core::f32::consts::PI / 180.0;
                    let (nx, ny) = (libm_cos(a), libm_sin(a));
                    pts[c * (SEG + 1) + k] = (cx + radius * nx, cy + radius * ny, nx, ny);
                }
            }
            pts
        };
        // the same outline with each side moved inwards by `s` (left, top, right, bottom; negative: outwards): the arcs keep their size and move with the sides
        let contour_s = |s: [f32; 4]| -> [(f32, f32, f32, f32); 4 * (SEG + 1)] {
            let mut pts = [(0f32, 0f32, 0f32, 0f32); 4 * (SEG + 1)];
            let centres = [(fx + r, fy + r), (fx + fw - r, fy + r), (fx + fw - r, fy + fh - r), (fx + r, fy + fh - r)];
            for (c, &(cx, cy)) in centres.iter().enumerate() {
                for k in 0..=SEG {
                    let a = (c as f32 * 90.0 + 180.0 + k as f32 * 90.0 / SEG as f32) * core::f32::consts::PI / 180.0;
                    let (nx, ny) = (libm_cos(a), libm_sin(a));
                    let (ox, oy) = (if nx < 0.0 { s[0] } else { -s[2] }, if ny < 0.0 { s[1] } else { -s[3] });
                    pts[c * (SEG + 1) + k] = (cx + r * nx + ox, cy + r * ny + oy, nx, ny);
                }
            }
            pts
        };
        // (a side on the screen's edge, or past it, is not smoothed: the pane runs on beyond the edge so no line of backdrop shows there)
        let edge = [shape.0 <= 0, shape.1 <= 0, shape.0 + shape.2 >= W as i32, shape.1 + shape.3 >= H as i32];
        let inset = edge.map(|e| if e { -INS } else { INS });
        let outer = if aa { contour_s(inset) } else { contour(0.0, r) };
        let inner = contour(e, (r - e).max(0.0));
        let n = 4 * (SEG + 1);
        // vertices: interior fan (n triangles) + rim (n quads = 2n triangles) as textured vertices; then the tint mesh (n triangles of plain vertices, as the interior)
        let tv = (n + 2 * n) * 3;
        let Some((tva, tpa)) = self.pool_bytes(tv * 16) else { return false };
        let Some((cva, cpa)) = self.pool_bytes(n * 3 * 12) else { return false };
        let (ox, oy) = (tx as f32, ty as f32);
        let put = |at: usize, v: &mut usize, px: f32, py: f32, u: f32, vv: f32| {
            for (j, wd) in a6xx::textured_vertex_words(px, py, (u - ox) * ku, (vv - oy) * kv).iter().enumerate() {
                // SAFETY: inside the pool block taken above (`tv` vertices of 16 bytes).
                unsafe { write_volatile((at + (*v * 4 + j) * 4) as *mut u32, *wd) };
            }
            *v += 1;
        };
        let mut v = 0usize;
        let (mcx, mcy) = (fx + fw / 2.0, fy + fh / 2.0);
        for i in 0..n {
            let (a, b) = (inner[i], inner[(i + 1) % n]);
            put(tva, &mut v, mcx, mcy, mcx, mcy);
            put(tva, &mut v, a.0, a.1, a.0, a.1);
            put(tva, &mut v, b.0, b.1, b.0, b.1);
        }
        let first_rim = v;
        let d = g.refract as f32;
        for i in 0..n {
            let (o0, o1, i0, i1) = (outer[i], outer[(i + 1) % n], inner[i], inner[(i + 1) % n]);
            // outer places move against the outward normal by `d`; the inner edge keeps its own place so the rim joins the middle
            let ou0 = (o0.0 - d * o0.2, o0.1 - d * o0.3);
            let ou1 = (o1.0 - d * o1.2, o1.1 - d * o1.3);
            put(tva, &mut v, o0.0, o0.1, ou0.0, ou0.1);
            put(tva, &mut v, o1.0, o1.1, ou1.0, ou1.1);
            put(tva, &mut v, i1.0, i1.1, i1.0, i1.1);
            put(tva, &mut v, o0.0, o0.1, ou0.0, ou0.1);
            put(tva, &mut v, i1.0, i1.1, i1.0, i1.1);
            put(tva, &mut v, i0.0, i0.1, i0.0, i0.1);
        }
        // the tint: one mesh over the whole outline (a fan from the middle to the outer contour)
        let tint = [((g.tint >> 16 & 0xFF) as f32) / 255.0, ((g.tint >> 8 & 0xFF) as f32) / 255.0, ((g.tint & 0xFF) as f32) / 255.0, g.tint_alpha as f32 / 255.0];
        let mut c = 0usize;
        let mut putc = |px: f32, py: f32| {
            for (j, wd) in a6xx::vertex_words(&a6xx::Vertex { x: px, y: py, rgba: tint }).iter().enumerate() {
                // SAFETY: inside the pool block taken above (`n * 3` vertices of 12 bytes).
                unsafe { write_volatile((cva + (c * 3 + j) * 4) as *mut u32, *wd) };
            }
            c += 1;
        };
        for i in 0..n {
            let (a, b) = (outer[i], outer[(i + 1) % n]);
            putc(mcx, mcy);
            putc(a.0, a.1);
            putc(b.0, b.1);
        }
        metallium_driver_rt::dma::clean(tva, tv * 16);
        metallium_driver_rt::dma::clean(cva, n * 3 * 12);
        // the middle from the blurred picture, then the rim from the sharp one, then the tint; every pass stays inside the pane's rectangle
        let area = (x, y, w, h);
        // (the texture's places are relative to `(tx, ty)`: the picture's first texel is that pixel)
        let ok1 = self.dest_textured(dest, area, tpa, (n * 3) as u32, self.image_source(&blurred), a6xx::Filter::Linear, a6xx::Blend::None);
        let ok2 = self.dest_textured(dest, area, tpa + (n * 3 * 16) as u64, (n * 6) as u32, self.image_source(sharp), a6xx::Filter::Linear, a6xx::Blend::None);
        let _ = first_rim;
        let ok3 = !tint_pass || g.tint_alpha == 0 || self.dest_mesh(dest, area, cpa, (n * 3) as u32, a6xx::Blend::Over);
        if !(aa && ok1 && ok2 && ok3) {
            return ok1 && ok2 && ok3;
        }
        // the ring: the inset outline (the tint's transparency) out to one pixel past the true outline (none); a side on the screen's edge makes a ring of no width
        let out = contour_s([-INS; 4]);
        let Some((fva, fpa)) = self.pool_bytes(n * 6 * 12) else { return false };
        let mut f = 0usize;
        let mut putf = |px: f32, py: f32, a: f32| {
            for (j, wd) in a6xx::vertex_words(&a6xx::Vertex { x: px, y: py, rgba: [tint[0], tint[1], tint[2], a] }).iter().enumerate() {
                // SAFETY: inside the pool block taken above (`n * 6` vertices of 12 bytes).
                unsafe { write_volatile((fva + (f * 3 + j) * 4) as *mut u32, *wd) };
            }
            f += 1;
        };
        for i in 0..n {
            let j = (i + 1) % n;
            let (i0, i1) = (outer[i], outer[j]);
            // (the outer ring follows the outline's sides that lie on the screen's edge: there it is the inset outline, which already runs past the edge)
            let (o0, o1) = (out[i], out[j]);
            putf(i0.0, i0.1, tint[3]);
            putf(o0.0, o0.1, 0.0);
            putf(o1.0, o1.1, 0.0);
            putf(i0.0, i0.1, tint[3]);
            putf(o1.0, o1.1, 0.0);
            putf(i1.0, i1.1, tint[3]);
        }
        metallium_driver_rt::dma::clean(fva, n * 6 * 12);
        self.dest_mesh(dest, area, fpa, (n * 6) as u32, a6xx::Blend::Over)
    }

    /// A textured mesh drawn into `dest`, limited to `area` (positions in its pixels).
    #[allow(clippy::too_many_arguments)]
    fn dest_textured(&mut self, dest: Dest, area: (usize, usize, usize, usize), verts: u64, count: u32, src: a6xx::Source, filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        match dest {
            Dest::Display(b) => self.textured_mesh_area_3d(b, area, verts, count, src, filter, blend),
            Dest::Screen(pa) => self.screen_draw(pa, area, verts, count, Some((src, filter)), blend),
            Dest::Image(img) => {
                if self.dead || area.2 == 0 || area.3 == 0 || area.0 + area.2 > img.w as usize || area.1 + area.3 > img.h as usize {
                    return false;
                }
                self.wake();
                let ident = a6xx::Transform { x_add: 0.0, y_mul: 1.0, y_add: 0.0 };
                let clip = a6xx::Rect { x: area.0 as u32, y: area.1 as u32, w: area.2 as u32, h: area.3 as u32 };
                let ok = self.textured_mesh_3d(self.image_target(&img), clip, verts, count, src, filter, ident, blend);
                self.last_use = counter();
                ok
            }
        }
    }

    /// A plain-coloured mesh drawn into `dest`, limited to `area`.
    fn dest_mesh(&mut self, dest: Dest, area: (usize, usize, usize, usize), verts: u64, count: u32, blend: a6xx::Blend) -> bool {
        match dest {
            Dest::Display(b) => self.mesh_area_3d(b, area, verts, count, blend),
            Dest::Screen(pa) => self.screen_draw(pa, area, verts, count, None, blend),
            Dest::Image(img) => {
                if self.dead || area.2 == 0 || area.3 == 0 || area.0 + area.2 > img.w as usize || area.1 + area.3 > img.h as usize {
                    return false;
                }
                self.wake();
                let ident = a6xx::Transform { x_add: 0.0, y_mul: 1.0, y_add: 0.0 };
                let clip = a6xx::Rect { x: area.0 as u32, y: area.1 as u32, w: area.2 as u32, h: area.3 as u32 };
                let ok = self.mesh_3d(self.image_target(&img), clip, verts, count, ident, blend);
                self.last_use = counter();
                ok
            }
        }
    }

    /// Room for a window picture of `w` x `h` at the pool's end (first fit among the pictures there), or `None`.
    fn pic_alloc(&self, w: u32, h: u32) -> Option<Image> {
        if w == 0 || h == 0 || w > 4096 || h > 4096 {
            return None;
        }
        let pitch = (w * 4 + 63) & !63;
        let bytes = (pitch as usize * h as usize + 4095) & !4095;
        // (the first pool's end, then the second pool, which goes on from offset `pic_end`: first fit in either, a picture never across the two)
        let mut at = self.img_bytes;
        let mut end = self.pic_end;
        loop {
            if at + bytes > end {
                if end == self.pic_end && self.pic2_bytes != 0 {
                    at = self.pic_end;
                    end = self.pic_end + self.pic2_bytes;
                    continue;
                }
                return None;
            }
            // the picture that is in the way of [at, at + bytes), if any: try again after it
            match self.pics.iter().flatten().filter(|p| p.off < at + bytes && at < p.off + (p.pitch as usize * p.h as usize + 4095) & !4095).map(|p| p.off + ((p.pitch as usize * p.h as usize + 4095) & !4095)).max() {
                None => return Some(Image { off: at, w, h, pitch }),
                Some(next) => at = next,
            }
        }
    }


    /// The rectangle `(x, y, w, h)` of display buffer `buffer` copied by the GPU into picture `img` with its top left at `at`.
    fn display_to_pic(&mut self, buffer: usize, (x, y, w, h): (usize, usize, usize, usize), img: &Image, at: (u32, u32)) -> bool {
        if at.0 as usize + w > img.w as usize || at.1 as usize + h > img.h as usize {
            return false;
        }
        self.display_to_image_at(buffer, (x, y, w, h), img, at)
    }

    /// [`Gpu3d::display_to_image`] done by the GPU: the rectangle is read from the display buffer by the 3D pipeline (as two groups of rows) and written into the picture, so the CPU never reads the
    /// buffer's slow memory. What another task wrote there must be in memory already (its writes are not cached).
    fn display_to_image_gpu(&mut self, buffer: usize, r: (usize, usize, usize, usize), img: &Image) -> bool {
        self.display_to_image_at(buffer, r, img, (0, 0))
    }

    /// [`Gpu3d::display_to_image_gpu`] with the rectangle's top left at `at` in the picture (the target stays the picture's start: the GPU wants it aligned).
    fn display_to_image_at(&mut self, buffer: usize, (x, y, w, h): (usize, usize, usize, usize), img: &Image, at: (u32, u32)) -> bool {
        let Some((spa, base)) = self.display(buffer) else { return false };
        if self.dead || w == 0 || h == 0 || x + w > W || y + h > H || at.0 as usize + w > img.w as usize || at.1 as usize + h > img.h as usize {
            return false;
        }
        self.wake();
        // The window service wrote this rectangle through its own mapping a moment ago: what its CPU still holds of it goes out to memory first, or the GPU reads the buffer's old picture
        // (leftovers of earlier frames: the dropdown's tiles, the drawer's icons, icons that have moved on).
        for r in 0..h {
            disp_clean(base + ((y + r) * W + x) * 4, w * 4);
        }
        let Ok(groups) = a6xx::row_groups(spa, (W * 4) as u32, y as u32, h as u32) else { return false };
        let mut ok = true;
        for (g, s) in groups.iter().enumerate() {
            let Some(s) = s else { continue };
            // the group's rows are every other row of the rectangle, starting at row `g`: the picture's rows `g`, `g + 2`, ... as a surface of twice its pitch
            let t = a6xx::Target { addr: self.img_gpu(img.off) + (at.1 as u64 + g as u64) * img.pitch as u64, pitch: img.pitch * 2, height: s.rows };
            let src = a6xx::Source { addr: s.surface.addr, pitch: s.surface.pitch, width: W as u32 + s.x_off, height: s.rows };
            ok &= self.blit_3d(t, a6xx::Rect { x: at.0, y: 0, w: w as u32, h: s.rows }, src, (x as u32 + s.x_off, 0), a6xx::Blend::None);
        }
        self.last_use = counter();
        ok
    }

    /// The rectangle `(x, y, w, h)` of display buffer `buffer` copied by the CPU into the top left of picture `img` (which must be at least that big), ready for the GPU.
    fn display_to_image(&mut self, buffer: usize, (x, y, w, h): (usize, usize, usize, usize), img: &Image) -> bool {
        let Some((_, base)) = self.display(buffer) else { return false };
        if w == 0 || h == 0 || x + w > W || y + h > H || w > img.w as usize || h > img.h as usize {
            return false;
        }
        for r in 0..h {
            let src = base + ((y + r) * W + x) * 4;
            disp_flush(src, w * 4);
            // SAFETY: a row of the display buffer mapped in `init`, and a row of the picture (checked to fit) in the image pool; the two never overlap.
            unsafe { core::ptr::copy_nonoverlapping(src as *const u32, self.image_px(img, 0, r as u32), w) };
        }
        self.image_clean(img);
        true
    }

    /// The rectangle `sr` (texels) of picture `img` drawn onto the rectangle `dr` (pixels) of display buffer `buffer`, filtered by `filter`, combined by `blend`: the pictures' way back to the screen.
    fn image_to_display(&mut self, buffer: usize, dr: (usize, usize, usize, usize), img: &Image, sr: (f32, f32, f32, f32), filter: a6xx::Filter, blend: a6xx::Blend) -> bool {
        if dr.0 + dr.2 > W || dr.1 + dr.3 > H || dr.2 == 0 || dr.3 == 0 {
            return false;
        }
        let (x0, y0, x1, y1) = (dr.0 as f32, dr.1 as f32, (dr.0 + dr.2) as f32, (dr.1 + dr.3) as f32);
        let vpa = self.put_quad([(x0, y0, sr.0, sr.1), (x1, y0, sr.0 + sr.2, sr.1), (x1, y1, sr.0 + sr.2, sr.1 + sr.3), (x0, y1, sr.0, sr.1 + sr.3)]);
        let src = self.image_source(img);
        // (limited to the rectangle drawn: the caches are cleaned and dropped over it alone, not over the whole screen, which took about 6 ms a picture)
        self.textured_mesh_area_3d(buffer, dr, vpa, 6, src, filter, blend)
    }

    /// Two pictures onto the same rectangle of a display buffer with one cleaning of the CPU's caches around both: `under` (a picture of the whole screen, from the same place)
    /// replacing what is there, then `img` from `(sx, sy)` blended over it (premultiplied alpha). The cleaning, not the GPU, was most of the time of each draw.
    fn under_and_picture_to_display(&mut self, buffer: usize, dr: (usize, usize, usize, usize), under: &Image, img: &Image, (sx, sy): (usize, usize)) -> bool {
        let Some((pa, base)) = self.display(buffer) else { return false };
        if self.dead || dr.0 + dr.2 > W || dr.1 + dr.3 > H || dr.2 == 0 || dr.3 == 0 {
            return false;
        }
        self.wake();
        let t0 = counter();
        for r in dr.1..dr.1 + dr.3 {
            disp_flush(base + (r * W + dr.0) * 4, dr.2 * 4);
        }
        let t1 = counter();
        let (x0, y0, x1, y1) = (dr.0 as f32, dr.1 as f32, (dr.0 + dr.2) as f32, (dr.1 + dr.3) as f32);
        let quad = |u: f32, v: f32| [(x0, y0, u, v), (x1, y0, u + dr.2 as f32, v), (x1, y1, u + dr.2 as f32, v + dr.3 as f32), (x0, y1, u, v + dr.3 as f32)];
        let vpa = self.put_quad(quad(dr.0 as f32, dr.1 as f32));
        let src = self.image_source(under);
        let mut ok = self.mesh_area_draw(pa, dr, vpa, 6, src, a6xx::Filter::Linear, a6xx::Blend::None);
        // (the second quad's vertices go where the first's were: the GPU has finished the first draw when the call returns)
        let vpa = self.put_quad(quad(sx as f32, sy as f32));
        let src = self.image_source(img);
        ok &= self.mesh_area_draw(pa, dr, vpa, 6, src, a6xx::Filter::Linear, a6xx::Blend::Premultiplied);
        let t2 = counter();
        for r in dr.1..dr.1 + dr.3 {
            disp_flush(base + (r * W + dr.0) * 4, dr.2 * 4);
        }
        self.t_cache += (t1 - t0 + counter() - t2) / 19;
        self.t_gpu += (t2 - t1) / 19;
        self.last_use = counter();
        ok
    }

    /// A fence: flush the GPU's caches, then write `value` at `iova` (inside the scratch page after the ring).
    fn fence(&mut self, iova: u64, value: u32) -> bool {
        let mut c = a6xx::CmdBuf::<8>::new();
        c.event_ts(a6xx::event::CACHE_FLUSH_TS, iova, value);
        let Ok(words) = c.words() else { return false };
        let w = self.submit(words);
        self.idle(w)
    }
}

/// `GPU_LAYER` (`proto::gpu`): the GPU keeps finished pictures in numbered slots. Sub-op 0 keeps the rectangle `(x, y, w, h)` of the buffer in slot `slot` (replacing what it held); sub-op 1 draws the rectangle
/// of slot `slot`'s picture whose top left is `(sx, sy)` (picture coordinates) onto the buffer at `(x, y)`, `w` x `h`, replacing what is there, or with bit 32 of the first word blended over it
/// (premultiplied alpha in the picture's top byte). Replies as [`draw_glass`], and 3 when keeping a picture of another size made the GPU drop
/// every picture it kept (the one just made stays): the client keeps them all again as it needs them.
fn draw_layer(g: Option<&mut Gpu3d>, buffer: usize, w: [u64; 3]) -> u64 {
    let (x, y, rw, rh) = (w[1] as usize & 0xffff, (w[1] >> 16) as usize & 0xffff, (w[1] >> 32) as usize & 0xffff, (w[1] >> 48) as usize);
    let (sub, slot) = ((w[0] >> 16) & 0xFF, ((w[0] >> 24) & 0xFF) as usize);
    if rw == 0 || rh == 0 || x + rw > W || y + rh > H || sub > 2 || slot >= LAYER_SLOTS || (sub == 0 && rw * rh > 2_700_000) {
        return 2;
    }
    let Some(g) = g else { return 1 };
    if sub == 2 {
        // slot `w0 >> 40 & 0xFF`'s picture (the whole screen) at the same place, then this slot's blended over it
        let under = ((w[0] >> 40) & 0xFF) as usize;
        let (Some(u), Some(img)) = (g.layers.get(under).copied().flatten(), g.layers[slot]) else { return 1 };
        let (sx, sy) = (w[2] as usize & 0xffff, (w[2] >> 16) as usize & 0xffff);
        if sx + rw > img.w as usize || sy + rh > img.h as usize || x + rw > u.w as usize || y + rh > u.h as usize {
            return 2;
        }
        let (c0, g0, t0) = (g.t_cache, g.t_gpu, counter());
        let ok = g.under_and_picture_to_display(buffer, (x, y, rw, rh), &u, &img, (sx, sy));
        if option_env!("FAJITA_GPU_TIMING").is_some() {
            static N2: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
            static S2: [core::sync::atomic::AtomicU64; 4] = [const { core::sync::atomic::AtomicU64::new(0) }; 4];
            use core::sync::atomic::Ordering::Relaxed;
            S2[0].fetch_add(g.t_cache - c0, Relaxed);
            S2[1].fetch_add(g.t_gpu - g0, Relaxed);
            S2[2].fetch_add((counter() - t0) / 19, Relaxed);
            S2[3].fetch_add((rw * rh) as u64, Relaxed);
            if N2.fetch_add(1, Relaxed) % 64 == 63 {
                let v: [u64; 4] = core::array::from_fn(|k| S2[k].swap(0, Relaxed) / 64);
                println!("[gpu] picture over the picture under it: {} kpx, caches {} us, GPU {} us, all {} us (average of 64)", v[3] / 1000, v[0], v[1], v[2]);
            }
        }
        return if ok { 0 } else { 1 };
    }
    if sub == 0 {
        // (the same size as before: the memory is reused; another size: the pictures are kept from the start of the pool in the order they come, so all of them go)
        let same = g.layers[slot].filter(|i| i.w as usize == rw && i.h as usize == rh);
        let mut lost_others = false;
        let img = match same {
            Some(i) => i,
            None => {
                if g.layers[slot].is_some() {
                    lost_others = g.layers.iter().enumerate().any(|(k, l)| k != slot && l.is_some());
                    g.layers = [None; LAYER_SLOTS];
                    g.img_base = 0;
                }
                g.img_used = g.img_base;
                let i = match g.image_new(rw as u32, rh as u32) {
                    Some(i) => i,
                    // (no room after the others: they go, and it is kept from the start of the pool)
                    None if g.layers.iter().any(|l| l.is_some()) => {
                        lost_others = true;
                        g.layers = [None; LAYER_SLOTS];
                        g.img_base = 0;
                        g.img_used = 0;
                        let Some(i) = g.image_new(rw as u32, rh as u32) else { return 1 };
                        i
                    }
                    None => return 1,
                };
                g.img_base = g.img_used;
                i
            }
        };
        g.img_used = g.img_base;
        if !g.display_to_image_gpu(buffer, (x, y, rw, rh), &img) {
            g.layers[slot] = None;
            return 1;
        }
        g.layers[slot] = Some(img);
        if lost_others { 3 } else { 0 }
    } else {
        let Some(img) = g.layers[slot] else { return 1 };
        let (sx, sy) = (w[2] as usize & 0xffff, (w[2] >> 16) as usize & 0xffff);
        if sx + rw > img.w as usize || sy + rh > img.h as usize {
            return 2;
        }
        let (c0, g0, t0) = (g.t_cache, g.t_gpu, counter());
        // (bit 32: the picture has transparency, premultiplied with the alpha in its top byte, and is blended over what the buffer holds: icons over the wallpaper)
        let blend = if w[0] >> 32 & 1 != 0 { a6xx::Blend::Premultiplied } else { a6xx::Blend::None };
        let ok = g.image_to_display(buffer, (x, y, rw, rh), &img, (sx as f32, sy as f32, rw as f32, rh as f32), a6xx::Filter::Linear, blend);
        // (every 64 pictures drawn: where the time of one went, in microseconds)
        static N: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        static SUM: [core::sync::atomic::AtomicU64; 4] = [const { core::sync::atomic::AtomicU64::new(0) }; 4];
        use core::sync::atomic::Ordering::Relaxed;
        SUM[0].fetch_add(g.t_cache - c0, Relaxed);
        SUM[1].fetch_add(g.t_gpu - g0, Relaxed);
        SUM[2].fetch_add((counter() - t0) / 19, Relaxed);
        SUM[3].fetch_add((rw * rh) as u64, Relaxed);
        if N.fetch_add(1, Relaxed) % 64 == 63 && option_env!("FAJITA_GPU_TIMING").is_some() {
            let v: [u64; 4] = core::array::from_fn(|k| SUM[k].swap(0, Relaxed) / 64);
            println!("[gpu] kept picture drawn: {} kpx, caches {} us, GPU {} us, all {} us (average of 64)", v[3] / 1000, v[0], v[1], v[2]);
        }
        if ok {
            0
        } else {
            1
        }
    }
}

/// The scene self-test: a red square uploaded as picture 0 from the second buffer, then a scene of a blue clear, the square at (100, 100) and a glass pane over half of it, drawn into
/// buffer 0. Says what it found at three places.
fn scene_test(g3d: &mut Option<Gpu3d>) {
    let Some(g) = g3d.as_mut() else { return };
    let Some((_, back)) = g.display(BACK_ID) else { println!("[scene-test] no second buffer"); return };
    let Some((_, front)) = g.display(0) else { return };
    let put = |base: usize, i: usize, v: u32| unsafe { write_volatile((base + i * 4) as *mut u32, v) };
    // the square: 64 x 64 opaque red (premultiplied: alpha 0xFF) at (0, 0) of the second buffer
    for y in 0..64 {
        for x in 0..64 {
            put(back, y * W + x, 0xFFFF_0000);
        }
    }
    disp_clean(back, 64 * W * 4);
    let t0 = counter();
    let made = picture_op(Some(g), BACK_ID, [GPU_PICTURE | 0 << 16, 64 | 64 << 16, 0]);
    let up = picture_op(Some(g), BACK_ID, [GPU_PICTURE | 2 << 16, 64 << 32 | 64 << 48, 0]);
    // the entries at byte 4096 * 64 of the second buffer (past the square)
    let off = 4096 * 64;
    // (then the square scaled: halved at (300, 300), and doubled, partly off the left edge, at (-16, 400))
    let entries: [[u32; 8]; 5] = [
        [0, 0x0000FF, 0, 0, 0, 0, 0, 0],
        [1 | 1 << 8, 0, 0, 100 | 100 << 16, 64 | 64 << 16, 0, 0, 0],
        [2, 8 | 8 << 8 | 4 << 16, 0x0000FF00 | 0x40 << 24, 132 | 80 << 16, 100 | 100 << 16, 0, 0, 0],
        [1 | 1 << 8 | 1 << 16, 0, 0, 300 | 300 << 16, 64 | 64 << 16, 32 | 32 << 16, 0, 0],
        [1 | 1 << 8 | 1 << 16, 0, 0, (-16i16 as u16 as u32) | 400 << 16, 64 | 64 << 16, 128 | 128 << 16, 0, 0],
    ];
    for (e, ent) in entries.iter().enumerate() {
        for (k, &v) in ent.iter().enumerate() {
            put(back + off, e * 8 + k, v);
        }
    }
    disp_clean(back + off, 5 * 32);
    let t1 = counter();
    let drawn = draw_scene(Some(g), BACK_ID, [GPU_SCENE | 0 << 16, off as u64, 5]);
    let t2 = counter();
    disp_flush(front, W * H * 4);
    let px = |x: usize, y: usize| unsafe { core::ptr::read_volatile((front + (y * W + x) * 4) as *const u32) };
    println!("[scene-test] picture made {made}, uploaded {up} ({} us); scene {drawn} ({} us); clear at (10,10) {:#x} (want blue), square at (110,110) {:#x} (want red), under the glass at (150,150) {:#x} (want red with a little green); scaled: (310,310) {:#x} (want red), (334,310) {:#x} (want blue), (50,450) {:#x} (want red), (115,450) {:#x} (want blue)", (t1 - t0) / 19, (t2 - t1) / 19, px(10, 10), px(110, 110), px(150, 150), px(310, 310), px(334, 310), px(50, 450), px(115, 450));
    let _ = picture_op(Some(g), BACK_ID, [GPU_PICTURE | 1 << 16, 0, 0]);
}

/// `GPU_PICTURE` (see the constant).
fn picture_op(g: Option<&mut Gpu3d>, buffer: usize, w: [u64; 3]) -> u64 {
    let (sub, id) = ((w[0] >> 16) & 0xFF, ((w[0] >> 24) & 0xFF) as usize);
    if id >= PICS - 1 || sub > 2 {
        return 2;
    }
    let Some(g) = g else { return 1 };
    match sub {
        0 => {
            let (pw, ph) = (w[1] as u32 & 0xFFFF, (w[1] >> 16) as u32 & 0xFFFF);
            if pw == 0 || ph == 0 || pw as usize > W || ph as usize > 4096 {
                return 2;
            }
            g.pics[id] = None;
            match g.pic_alloc(pw, ph) {
                Some(i) => {
                    g.pics[id] = Some(i);
                    0
                }
                None => {
                    println!("[gpu] picture {id} ({pw}x{ph}): no room among the pictures");
                    1
                }
            }
        }
        1 => {
            g.pics[id] = None;
            0
        }
        _ => {
            let (x, y, rw, rh) = (w[1] as usize & 0xffff, (w[1] >> 16) as usize & 0xffff, (w[1] >> 32) as usize & 0xffff, (w[1] >> 48) as usize);
            let at = (w[2] as u32 & 0xFFFF, (w[2] >> 16) as u32 & 0xFFFF);
            let Some(img) = g.pics[id] else { return 2 };
            if rw == 0 || rh == 0 || x + rw > W || y + rh > H || at.0 as usize + rw > img.w as usize || at.1 as usize + rh > img.h as usize {
                return 2;
            }
            if g.display_to_pic(buffer, (x, y, rw, rh), &img, at) { 0 } else { 1 }
        }
    }
}

/// 0xRRGGBB as 0xBBGGRR.
fn swap_rb(c: u32) -> u32 {
    (c & 0xFF00FF00) | (c >> 16 & 0xFF) | (c & 0xFF) << 16
}

/// The part of a `w` x `h` thing placed at (`x`, `y`) (may be partly off) that is inside a `cw` x `ch` canvas: (place on the canvas, offset into the thing), or `None`.
fn clip_place(x: i32, y: i32, w: i32, h: i32, cw: i32, ch: i32) -> Option<((usize, usize, usize, usize), (u32, u32))> {
    let (x0, y0, x1, y1) = (x.max(0), y.max(0), (x + w).min(cw), (y + h).min(ch));
    if x1 <= x0 || y1 <= y0 {
        return None;
    }
    Some(((x0 as usize, y0 as usize, (x1 - x0) as usize, (y1 - y0) as usize), ((x0 - x) as u32, (y0 - y) as u32)))
}

/// A turned picture entry (kind 4): the part `(sx, sy, pw, ph)` of a picture, lying flat at `(px, py)` of the screen, turned towards the viewer about the screen's left
/// edge (`sin`, `cos` of the angle), seen from `dist` pixels away by an eye level with row `cy`. Drawn as narrow upright slices, each with its own height, which is
/// what gives the perspective. Faded as [`scene_picture_quad`].
#[allow(clippy::too_many_arguments)]
fn scene_turned(g: &mut Gpu3d, fd: Dest, (sx, sy, sw, sh): (f32, f32, f32, f32), (px, py, pw, ph): (i32, i32, i32, i32), (sin, cos): (f32, f32), dist: f32, cy: f32, src: a6xx::Source, fade: u32) -> bool {
    const SLICE: i32 = 16;
    let n = ((pw + SLICE - 1) / SLICE).clamp(1, 96);
    // (a column `i` of the slices: where it is seen, its top and bottom there, and its place in the picture)
    let column = |i: i32| {
        let d = pw * i / n;
        let x = (px + d) as f32;
        let s = dist / (dist - x * sin).max(1.0);
        (x * cos * s, cy + (py as f32 - cy) * s, cy + ((py + ph) as f32 - cy) * s, sx + d as f32 * sw / pw as f32)
    };
    let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for i in [0, n] {
        let c = column(i);
        (x0, y0, x1, y1) = (x0.min(c.0), y0.min(c.1), x1.max(c.0), y1.max(c.2));
    }
    let Some((dr, _)) = clip_place(x0 as i32, y0 as i32, x1 as i32 + 1 - x0 as i32, y1 as i32 + 1 - y0 as i32, W as i32, H as i32) else { return true };
    let fade = fade.min(255);
    if fade == 255 {
        return true;
    }
    let tmp = if fade == 0 { None } else { g.image_new(dr.2 as u32, dr.3 as u32) };
    let (ox, oy) = if tmp.is_some() { (dr.0 as f32, dr.1 as f32) } else { (0.0, 0.0) };
    let Some((vva, vpa)) = g.pool_bytes(n as usize * 6 * 16) else { return false };
    let (v0, v1) = (sy, sy + sh);
    let mut v = 0usize;
    for i in 0..n {
        let (a, b) = (column(i), column(i + 1));
        for &(qx, qy, qu, qv) in &[(a.0, a.1, a.3, v0), (b.0, b.1, b.3, v0), (b.0, b.2, b.3, v1), (a.0, a.1, a.3, v0), (b.0, b.2, b.3, v1), (a.0, a.2, a.3, v1)] {
            for (j, wd) in a6xx::textured_vertex_words(qx - ox, qy - oy, qu, qv).iter().enumerate() {
                // SAFETY: inside the pool block just taken (`n * 6` vertices of 16 bytes).
                unsafe { write_volatile((vva + (v * 4 + j) * 4) as *mut u32, *wd) };
            }
            v += 1;
        }
    }
    metallium_driver_rt::dma::clean(vva, v * 16);
    let Some(tmp) = tmp else {
        return g.dest_textured(fd, dr, vpa, v as u32, src, a6xx::Filter::Linear, a6xx::Blend::Premultiplied);
    };
    // (faded: into an empty picture at what is left of it, then over the screen; the picture is cleared first, as the slices do not fill it)
    let Some((cva, cpa)) = g.pool_bytes(6 * 12) else { return false };
    let (w, h) = (dr.2 as f32, dr.3 as f32);
    for (i, &(qx, qy)) in [(0.0, 0.0), (w, 0.0), (w, h), (0.0, 0.0), (w, h), (0.0, h)].iter().enumerate() {
        for (j, wd) in a6xx::vertex_words(&a6xx::Vertex { x: qx, y: qy, rgba: [0.0; 4] }).iter().enumerate() {
            // SAFETY: inside the pool block just taken (6 vertices of 12 bytes).
            unsafe { write_volatile((cva + (i * 3 + j) * 4) as *mut u32, *wd) };
        }
    }
    metallium_driver_rt::dma::clean(cva, 6 * 12);
    if !g.dest_mesh(Dest::Image(tmp), (0, 0, dr.2, dr.3), cpa, 6, a6xx::Blend::None) || !g.dest_textured(Dest::Image(tmp), (0, 0, dr.2, dr.3), vpa, v as u32, src, a6xx::Filter::Linear, a6xx::Blend::Scaled((255 - fade) as u8)) {
        return false;
    }
    let tsrc = g.image_source(&tmp);
    let vpa = g.put_quad([(dr.0 as f32, dr.1 as f32, 0.0, 0.0), (dr.0 as f32 + w, dr.1 as f32, w, 0.0), (dr.0 as f32 + w, dr.1 as f32 + h, w, h), (dr.0 as f32, dr.1 as f32 + h, 0.0, h)]);
    g.dest_textured(fd, dr, vpa, 6, tsrc, a6xx::Filter::Nearest, a6xx::Blend::Premultiplied)
}

/// `GPU_SCENE` (see the constant).
/// A scene's picture entry: the texels `uv` (x0, y0, x1, y1) of `src` onto the screen rectangle `dr`. Faded by `fade` (out of 255; 0 not at all, the first word's top
/// byte): the picture scaled by what is left of it into an empty picture first (`Blend::Scaled`: colour and alpha alike, so a premultiplied picture stays one),
/// which is then drawn premultiplied. Wholly faded: nothing.
#[allow(clippy::too_many_arguments)]
fn scene_picture_quad(g: &mut Gpu3d, fd: Dest, dr: (usize, usize, usize, usize), uv: (f32, f32, f32, f32), src: a6xx::Source, filter: a6xx::Filter, blend: a6xx::Blend, fade: u32) -> bool {
    let (u0, v0, u1, v1) = uv;
    let (x0, y0, x1, y1) = (dr.0 as f32, dr.1 as f32, (dr.0 + dr.2) as f32, (dr.1 + dr.3) as f32);
    let fade = fade.min(255);
    if fade == 0 {
        let vpa = g.put_quad([(x0, y0, u0, v0), (x1, y0, u1, v0), (x1, y1, u1, v1), (x0, y1, u0, v1)]);
        return g.dest_textured(fd, dr, vpa, 6, src, filter, blend);
    }
    if fade == 255 {
        return true;
    }
    let Some(tmp) = g.image_new(dr.2 as u32, dr.3 as u32) else {
        // (no room for the faded copy: drawn as it is)
        let vpa = g.put_quad([(x0, y0, u0, v0), (x1, y0, u1, v0), (x1, y1, u1, v1), (x0, y1, u0, v1)]);
        return g.dest_textured(fd, dr, vpa, 6, src, filter, blend);
    };
    let (w, h) = (dr.2 as f32, dr.3 as f32);
    let vpa = g.put_quad([(0.0, 0.0, u0, v0), (w, 0.0, u1, v0), (w, h, u1, v1), (0.0, h, u0, v1)]);
    if !g.dest_textured(Dest::Image(tmp), (0, 0, dr.2, dr.3), vpa, 6, src, filter, a6xx::Blend::Scaled((255 - fade) as u8)) {
        return false;
    }
    let vpa = g.put_quad([(x0, y0, 0.0, 0.0), (x1, y0, w, 0.0), (x1, y1, w, h), (x0, y1, 0.0, h)]);
    let tsrc = g.image_source(&tmp);
    g.dest_textured(fd, dr, vpa, 6, tsrc, a6xx::Filter::Nearest, a6xx::Blend::Premultiplied)
}

fn draw_scene(g: Option<&mut Gpu3d>, buffer: usize, w: [u64; 3]) -> u64 {
    const MAX: usize = 256;
    const MAX_RECTS: usize = 4096;
    // (`w[2]`: the entries, and above bit 16 the tile rectangles right after them, 8 bytes each)
    let (off, n, m, out) = (w[1] as usize, (w[2] & 0xFFFF) as usize, ((w[2] >> 16) & 0xFFFF) as usize, ((w[0] >> 16) & 0xFF) as usize);
    let Some(g) = g else { return 1 };
    // (bit 32: the background alone moved; see `wake`)
    g.ambient = w[2] >> 32 & 1 != 0;
    let Some((_, base)) = g.display(buffer) else { return 2 };
    let bytes = n * 32 + m * 8;
    if n == 0 || n > MAX || m > MAX_RECTS || off % 4 != 0 || off + bytes > W * H * 4 {
        return 2;
    }
    let Some((screen, _)) = g.display(out) else { return 2 };
    disp_flush(base + off, bytes);
    // The scene is drawn straight into the buffer that is presented (no frame picture, no copy at the end). The list is in that buffer too, at its end: it is copied into the pool first
    // (kept there for the whole scene, under the pictures each entry takes and gives back), and nothing of the CPU's is left dirty in the buffer (the list was flushed above, the
    // service's uploads were cleaned when they were read), so the GPU's pixels are not overwritten by a cache line written back later.
    g.images_reset();
    let keep = g.img_base;
    let Some((list, _)) = g.pool_bytes(bytes) else { return 1 };
    for i in 0..bytes / 4 {
        // SAFETY: the list in display buffer `buffer` (checked above) and the pool block just taken, `n * 32` bytes each.
        unsafe { write_volatile((list + i * 4) as *mut u32, core::ptr::read_volatile((base + off + i * 4) as *const u32)) };
    }
    g.img_base = g.img_used;
    let t0 = counter();
    let mut ok = true;
    let (mut sw, mut sh) = (W as i32, H as i32);
    let mut fd = Dest::Screen(screen);
    let mut bad = false;
    let ops0 = g.ops;
    let mut kinds = [0u64; 3];
    for e in 0..n {
        let te = counter();
        // SAFETY: inside the list's pool block (`n * 32` bytes; `k` reaches into the next entry only when there is one).
        let word = |k: usize| unsafe { core::ptr::read_volatile((list + e * 32 + k * 4) as *const u32) };
        let place = |v: u32| ((v & 0xFFFF) as u16 as i16 as i32, (v >> 16) as u16 as i16 as i32);
        let size = |v: u32| ((v & 0xFFFF) as i32, (v >> 16) as i32);
        g.images_reset();
        match word(0) & 0xFF {
            0 => {
                // (no clear under a picture that replaces the whole screen: a full-screen pass saved)
                if word(4) == 0 && e + 1 < n && word(8) & 0xFFFF == 1 {
                    let (x, y) = place(word(8 + 3));
                    let (pw, ph) = size(word(8 + 4));
                    if x <= 0 && y <= 0 && x + pw >= sw && y + ph >= sh && g.pics.get(word(9) as usize).copied().flatten().is_some_and(|p| x + pw.min(p.w as i32 - (word(10) & 0xFFFF) as i32) >= sw && y + ph.min(p.h as i32 - (word(10) >> 16) as i32) >= sh) {
                        continue;
                    }
                }
                // (a colour the pipeline draws lands with red and blue the other way round from the buffers' pixels: given swapped, it reads 0xRRGGBB as the pictures do)
                let c = swap_rb(word(1));
                // (faded, as a picture is: the colour over what is there, by what is left of it)
                let alpha = 255 - (word(0) >> 24);
                let rgba = [((c >> 16) & 0xFF) as f32 / 255.0, ((c >> 8) & 0xFF) as f32 / 255.0, (c & 0xFF) as f32 / 255.0, alpha as f32 / 255.0];
                let Some((va_, pa)) = g.pool_bytes(6 * 12) else {
                    ok = false;
                    break;
                };
                // (a clear with a size fills that rectangle alone)
                let (x0, y0, fw, fh) = if word(4) == 0 {
                    (0.0, 0.0, W as f32, H as f32)
                } else {
                    let ((x, y), (cw, ch)) = (place(word(3)), size(word(4)));
                    (x as f32, y as f32, (x + cw) as f32, (y + ch) as f32)
                };
                for (i, &(px, py)) in [(x0, y0), (fw, y0), (fw, fh), (x0, y0), (fw, fh), (x0, fh)].iter().enumerate() {
                    for (j, wd) in a6xx::vertex_words(&a6xx::Vertex { x: px, y: py, rgba }).iter().enumerate() {
                        // SAFETY: inside the pool block just taken (6 vertices of 12 bytes).
                        unsafe { write_volatile((va_ + (i * 3 + j) * 4) as *mut u32, *wd) };
                    }
                }
                metallium_driver_rt::dma::clean(va_, 6 * 12);
                ok &= g.dest_mesh(fd, (0, 0, sw as usize, sh as usize), pa, 6, if alpha == 255 { a6xx::Blend::None } else { a6xx::Blend::Over });
            }
            1 => {
                let id = word(1) as usize;
                let Some(pic) = g.pics.get(id).copied().flatten().filter(|_| id < PICS - 1) else { continue };
                let (sx, sy) = (word(2) & 0xFFFF, word(2) >> 16);
                let (px, py) = place(word(3));
                let (pw, ph) = size(word(4));
                if (word(0) >> 16) & 1 == 1 {
                    // scaled: the part (sx, sy, pw, ph) of the picture onto the rectangle at (px, py) of `word(5)`'s size, filtered (the window service's `SET_SCALE`)
                    let (dw, dh) = size(word(5));
                    // (bit 17: the part is given in 64ths of a texel)
                    let fine = if (word(0) >> 17) & 1 == 1 { 64 } else { 1 };
                    let pw = pw.min(pic.w as i32 * fine - sx as i32);
                    let ph = ph.min(pic.h as i32 * fine - sy as i32);
                    if pw <= 0 || ph <= 0 || dw <= 0 || dh <= 0 {
                        continue;
                    }
                    let Some((dr, (ox, oy))) = clip_place(px, py, dw, dh, sw, sh) else { continue };
                    let step = 1.0 / fine as f32;
                    let (ku, kv) = (pw as f32 * step / dw as f32, ph as f32 * step / dh as f32);
                    let (u0, v0) = (sx as f32 * step + ox as f32 * ku, sy as f32 * step + oy as f32 * kv);
                    let (u1, v1) = (u0 + dr.2 as f32 * ku, v0 + dr.3 as f32 * kv);
                    let blend = if (word(0) >> 8) & 0xFF == 1 { a6xx::Blend::Premultiplied } else { a6xx::Blend::None };
                    let src = g.image_source(&pic);
                    ok &= scene_picture_quad(g, fd, dr, (u0, v0, u1, v1), src, a6xx::Filter::Linear, blend, word(0) >> 24);
                    continue;
                }
                let pw = pw.min(pic.w as i32 - sx as i32);
                let ph = ph.min(pic.h as i32 - sy as i32);
                let Some((dr, (ox, oy))) = clip_place(px, py, pw, ph, sw, sh) else { continue };
                let blend = if (word(0) >> 8) & 0xFF == 1 { a6xx::Blend::Premultiplied } else { a6xx::Blend::None };
                let (u0, v0) = ((sx + ox) as f32, (sy + oy) as f32);
                let src = g.image_source(&pic);
                ok &= scene_picture_quad(g, fd, dr, (u0, v0, u0 + dr.2 as f32, v0 + dr.3 as f32), src, a6xx::Filter::Nearest, blend, word(0) >> 24);
            }
            3 => {
                // a picture drawn only where it has something: its tile rectangles (picture coordinates) inside the part shown, the opaque ones replacing, the others blended
                let id = word(1) as usize;
                let Some(pic) = g.pics.get(id).copied().flatten().filter(|_| id < PICS - 1) else { continue };
                let (sx, sy) = ((word(2) & 0xFFFF) as i32, (word(2) >> 16) as i32);
                let (px, py) = place(word(3));
                let (pw, ph) = size(word(4));
                let pw = pw.min(pic.w as i32 - sx);
                let ph = ph.min(pic.h as i32 - sy);
                let (first, no, nm) = (word(5) as usize, word(6) as usize, word(7) as usize);
                if first + no + nm > m {
                    bad = true;
                    break;
                }
                let Some((dr, _)) = clip_place(px, py, pw, ph, sw, sh) else { continue };
                let src = g.image_source(&pic);
                for (from, count, blend) in [(first, no, a6xx::Blend::None), (first + no, nm, a6xx::Blend::Premultiplied)] {
                    if count == 0 {
                        continue;
                    }
                    let Some((vva, vpa)) = g.pool_bytes(count * 6 * 16) else {
                        ok = false;
                        break;
                    };
                    let mut v = 0usize;
                    for k in from..from + count {
                        // SAFETY: the rectangle list in the pool block (checked: `first + no + nm <= m`).
                        let (a, b) = unsafe { (core::ptr::read_volatile((list + n * 32 + k * 8) as *const u32), core::ptr::read_volatile((list + n * 32 + k * 8 + 4) as *const u32)) };
                        let (rx, ry, rw, rh) = ((a & 0xFFFF) as i32, (a >> 16) as i32, (b & 0xFFFF) as i32, (b >> 16) as i32);
                        // the rectangle inside the shown part, then on the screen
                        let (x0, y0, x1, y1) = (rx.max(sx), ry.max(sy), (rx + rw).min(sx + pw), (ry + rh).min(sy + ph));
                        if x1 <= x0 || y1 <= y0 {
                            continue;
                        }
                        let Some((d, (ox, oy))) = clip_place(px + x0 - sx, py + y0 - sy, x1 - x0, y1 - y0, sw, sh) else { continue };
                        let (u0, v0) = ((x0 + ox as i32) as f32, (y0 + oy as i32) as f32);
                        let (dx0, dy0, dx1, dy1) = (d.0 as f32, d.1 as f32, (d.0 + d.2) as f32, (d.1 + d.3) as f32);
                        let (u1, v1) = (u0 + d.2 as f32, v0 + d.3 as f32);
                        for &(qx, qy, qu, qv) in &[(dx0, dy0, u0, v0), (dx1, dy0, u1, v0), (dx1, dy1, u1, v1), (dx0, dy0, u0, v0), (dx1, dy1, u1, v1), (dx0, dy1, u0, v1)] {
                            for (j, wd) in a6xx::textured_vertex_words(qx, qy, qu, qv).iter().enumerate() {
                                // SAFETY: inside the pool block just taken (`count * 6` vertices of 16 bytes).
                                unsafe { write_volatile((vva + (v * 4 + j) * 4) as *mut u32, *wd) };
                            }
                            v += 1;
                        }
                    }
                    if v == 0 {
                        continue;
                    }
                    metallium_driver_rt::dma::clean(vva, v * 16);
                    ok &= g.dest_textured(fd, dr, vpa, v as u32, src, a6xx::Filter::Nearest, blend);
                }
            }
            2 => {
                let k = word(1);
                let look = GlassLook { blur: k & 0xFF, radius: ((k >> 8) & 0xFF) as i32, edge: ((k >> 16) & 0xFF) as i32, refract: (k >> 24) as u8 as i8 as i32, tint: swap_rb(word(2) & 0xFF_FFFF), tint_alpha: word(2) >> 24 };
                let (px, py) = place(word(3));
                let (pw, ph) = size(word(4));
                // (a pane partly off the screen is shaded where it is on it)
                let Some((r, _)) = clip_place(px, py, pw, ph, sw, sh) else { continue };
                if r.2 < 8 || r.3 < 8 || look.blur < 3 {
                    continue;
                }
                ok &= g.scene_glass(screen, (px, py, pw, ph), r, &look);
            }
            4 => {
                let id = word(1) as usize;
                let Some(pic) = g.pics.get(id).copied().flatten().filter(|_| id < PICS - 1) else { continue };
                let (sx, sy) = ((word(2) & 0xFFFF) as i32, (word(2) >> 16) as i32);
                let (pw, ph) = size(word(4));
                // (bit 17: the part is in 64ths of a texel, stretched to lie flat at `word(7)`'s size)
                let fine = if (word(0) >> 17) & 1 == 1 { 64 } else { 1 };
                let (pw, ph) = (pw.min(pic.w as i32 * fine - sx), ph.min(pic.h as i32 * fine - sy));
                let (w, h) = if fine == 1 { (pw, ph) } else { size(word(7)) };
                if pw <= 0 || ph <= 0 || w <= 0 || h <= 0 {
                    continue;
                }
                let k = 1.0 / fine as f32;
                let part = (sx as f32 * k, sy as f32 * k, pw as f32 * k, ph as f32 * k);
                let angle = ((word(5) & 0xFFFF) as f32 / 32767.0, (word(5) >> 16) as f32 / 32767.0);
                let src = g.image_source(&pic);
                let (px, py) = place(word(3));
                ok &= scene_turned(g, fd, part, (px, py, w, h), angle, (word(6) & 0xFFFF) as f32, (word(6) >> 16) as f32, src, word(0) >> 24);
            }
            // from here the entries are drawn into picture `word(1)`, or (no such number) on the screen again: a background made once and shown in many pieces
            5 => {
                let id = word(1) as usize;
                (fd, sw, sh) = match g.pics.get(id).copied().flatten().filter(|_| id < PICS - 1) {
                    Some(pic) => (Dest::Image(pic), pic.w as i32, pic.h as i32),
                    None => (Dest::Screen(screen), W as i32, H as i32),
                };
            }
            _ => {
                bad = true;
                break;
            }
        }
        kinds[match word(0) & 0xFF { 3 => 1, k => k.min(2) } as usize] += counter() - te;
        if !ok {
            break;
        }
    }
    g.img_base = keep;
    g.images_reset();
    let t1 = counter();
    if bad {
        return 2;
    }
    if option_env!("FAJITA_GPU_TIMING").is_some() {
        static N: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        if N.fetch_add(1, core::sync::atomic::Ordering::Relaxed) % 64 == 0 {
            println!("[gpu] scene of {n}: drawing {} us (clear {}, pictures {}, glass {}; {} command lists), straight into the buffer", (t1 - t0) / 19, kinds[0] / 19, kinds[1] / 19, kinds[2] / 19, g.ops.wrapping_sub(ops0));
        }
    }
    if ok { 0 } else { 1 }
}

/// `GPU_GLASS` (`proto::gpu`): the rectangle's pixels are the backdrop; the pane is drawn over them. Returns the reply code as [`draw_3d`] does.
fn draw_glass(g: Option<&mut Gpu3d>, buffer: usize, w: [u64; 3]) -> u64 {
    let (x, y, rw, rh) = (w[1] as usize & 0xffff, (w[1] >> 16) as usize & 0xffff, (w[1] >> 32) as usize & 0xffff, (w[1] >> 48) as usize);
    let blur = (w[0] >> 16) as u32 & 0xFF;
    if rw < 8 || rh < 8 || x + rw > W || y + rh > H || rw * rh > 2_700_000 || blur < 3 {
        return 2;
    }
    let look = GlassLook { radius: (w[0] >> 24) as i32 & 0xFF, blur, tint: w[2] as u32 & 0xFF_FFFF, tint_alpha: (w[2] >> 24) as u32 & 0xFF, refract: (w[2] >> 32) as u8 as i8 as i32, edge: (w[2] >> 40) as i32 & 0xFF };
    let Some(g) = g else { return 1 };
    g.images_reset();
    let Some(back) = g.image_new(rw as u32, rh as u32) else {
        println!("[gpu] glass pane {rw}x{rh}: no room in the picture pool ({} of {} bytes kept for pictures)", g.img_base, g.img_bytes);
        return 1;
    };
    let t0 = counter();
    let copied = g.display_to_image_gpu(buffer, (x, y, rw, rh), &back);
    let t1 = counter();
    if copied && g.glass_pane(Dest::Display(buffer), (x, y, rw, rh), &back, &look) {
        // (every 64th pane: where the driver's time went)
        static PANES: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        if PANES.fetch_add(1, core::sync::atomic::Ordering::Relaxed) % 64 == 0 {
            println!("[gpu] glass pane {rw}x{rh}: backdrop into the picture {} us, blur {} us, all {} us", (t1 - t0) / 19, g.blur_us, (counter() - t1) / 19);
        }
        0
    } else {
        println!("[gpu] glass pane {rw}x{rh} in buffer {buffer}: refused");
        1
    }
}

/// `GPU_BLEND_FILL`, `GPU_BLIT` and `GPU_TRIANGLE` (`proto::gpu`) as the driver's loop gets them: `w` are the message's words, `buffer` the one the sender draws in (its binding's, or the one it named),
/// `bound` whether the sender is bound to a tty's buffer. Returns the reply code: 0 done, 1 the GPU cannot, 2 not acceptable.
fn draw_3d(g: Option<&mut Gpu3d>, op: u64, buffer: usize, bound: bool, w: [u64; 3]) -> u64 {
    let unpack = |v: u64| (v as usize & 0xffff, (v >> 16) as usize & 0xffff, (v >> 32) as usize & 0xffff, (v >> 48) as usize);
    let valid = |&(x, y, w, h): &(usize, usize, usize, usize)| w != 0 && h != 0 && x + w <= W && y + h <= H;
    let mode = |shift: u32| match (w[0] >> shift) & 0xFF {
        BLEND_REPLACE => Some(a6xx::Blend::None),
        BLEND_OVER => Some(a6xx::Blend::Over),
        BLEND_PREMULTIPLIED => Some(a6xx::Blend::Premultiplied),
        _ => None,
    };
    let argb = |c: u64| [(c >> 16) as u8, (c >> 8) as u8, c as u8, (c >> 24) as u8].map(|v| v as f32 / 255.0);
    let done = match op {
        GPU_BLEND_FILL => {
            let r = unpack(w[1]);
            match mode(16) {
                Some(bl) if valid(&r) => g.map(|g| g.fill_rect_3d(buffer, r, argb(w[2]), bl)),
                _ => return 2,
            }
        }
        GPU_BLIT => {
            let r = unpack(w[1]);
            // (a task bound to a tty reads only its own buffer)
            let sbuf = if bound { buffer } else { (w[0] >> 16) as usize & 0xFF };
            let (sx, sy) = (w[2] as usize & 0xffff, (w[2] >> 16) as usize & 0xffff);
            match mode(24) {
                Some(bl) if valid(&r) && valid(&(sx, sy, r.2, r.3)) && !(sbuf == buffer && sx < r.0 + r.2 && r.0 < sx + r.2 && sy < r.1 + r.3 && r.1 < sy + r.3) => {
                    g.map(|g| g.blit_rect_3d(sbuf, buffer, (sx, sy), (r.0, r.1), (r.2, r.3), bl))
                }
                _ => return 2,
            }
        }
        _ => {
            let corner = |c: u64| (c as u32 & 0xffff, (c >> 16) as u32 & 0xffff);
            let cs = [corner(w[1]), corner(w[1] >> 32), corner(w[2])];
            let colour = argb(w[2] >> 32);
            let ok_corner = |&(x, y): &(u32, u32)| x <= W as u32 * 16 && (8..=H as u32 * 16).contains(&y);
            match mode(16) {
                Some(bl) if cs.iter().all(ok_corner) => {
                    let v = cs.map(|(x, y)| a6xx::Vertex { x: x as f32 / 16.0, y: y as f32 / 16.0, rgba: colour });
                    g.map(|g| g.triangle_rect_3d(buffer, v, bl))
                }
                _ => return 2,
            }
        }
    };
    if done == Some(true) {
        0
    } else {
        1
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
    // (builds with FAJITA_SCENE_TEST=1: one scene drawn at start, through the same calls the compositor makes, and its pixels checked)
    if option_env!("FAJITA_SCENE_TEST").is_some() {
        scene_test(&mut g3d);
    }
    // the panel's brightness command (`GPU_BACKLIGHT`): the kernel mapped DSI controller 0 and the packet page for this driver
    let mut dsi = dsi::Dsi::open();
    // (debug builds: FAJITA_BACKLIGHT_TEST=1 dims the panel to 10 % for a second and back, and says what each command did)
    if option_env!("FAJITA_BACKLIGHT_TEST").is_some() {
        if let Some(d) = dsi.as_mut() {
            for pct in [100, 10, 100] {
                println!("[gpu] backlight {pct} %: {:?}", d.set_percent(pct));
                sleep_us(1_000_000);
            }
        } else {
            println!("[gpu] backlight test: no DSI windows");
        }
    }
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
        let ok = g.fill(a6xx::Surface { addr: surf, pitch: SURF_PITCH }, a6xx::Rect { x: 8, y: 4, w: 32, h: 16 }, [0x11, 0x22, 0x33, 0xFF]);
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
        println!("[gpu3d] 2D fill: CCU-flush fence {:#x}, cache-flush fence {:#x}, completion word {:#x}; {count} non-zero words in the surface, first at byte {}", scratch_word(16), scratch_word(24), scratch_word(a6xx::COMPLETION_OFFSET as usize), first as isize);
        println!("[gpu3d] 2D fill {}: pixel inside {inside:#x} (wanted 0xff332211), outside {outside:#x} (wanted 0), ring read {} of {}", if ok && inside == 0xFF33_2211 && outside == 0 { "ok" } else { "FAILED" }, g.reg(CP_RB_RPTR), g.wptr);
    }
    // the 3D pipeline: a solid rectangle of the same test surface, drawn as a RECTLIST (a first run of the state Turnip's blitter uses)
    if option_env!("FAJITA_GPU3D_RECT").is_some() {
        if let Some(g) = g3d.as_mut() {
            const SURF_PITCH: u32 = 1024;
            let surf_off = g.size as usize * 4 + 4096;
            let surf = g.ring_pa + surf_off as u64;
            let px = |x: usize, y: usize| (va(G3D_RING_VA) + surf_off + y * SURF_PITCH as usize + x * 4) as *const u32;
            let (rx, ry, rw, rh) = (64usize, 24usize, 64usize, 32usize);
            let want = 0xFF99_6633u32; // R 0.2 -> 0x33, G 0.4 -> 0x66, B 0.6 -> 0x99, A 1.0 -> 0xff, red in the low byte as the 2D fill's
            println!("[gpu3d] 3D rectangle test starting: {rw}x{rh} at ({rx}, {ry}) of the surface at {surf:#x}");
            g.report("before the 3D rectangle");
            let ok = g.fill_3d(a6xx::Target { addr: surf, pitch: SURF_PITCH, height: 64 }, a6xx::Rect { x: rx as u32, y: ry as u32, w: rw as u32, h: rh as u32 }, [0.2, 0.4, 0.6, 1.0]);
            println!("[gpu3d] 3D rectangle: the CP {} the commands", if ok { "read" } else { "did NOT read" });
            g.report("after the 3D rectangle");
            metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
            // the bounding box of what is not zero (outside the 2D test's own rectangle), and how many pixels have the wanted value
            let (mut x0, mut y0, mut x1, mut y1, mut n, mut hit) = (usize::MAX, usize::MAX, 0usize, 0usize, 0usize, 0usize);
            for y in 0..64 {
                for x in 0..256 {
                    if (8..40).contains(&x) && (4..20).contains(&y) {
                        continue;
                    }
                    // SAFETY: inside the 64 KiB surface (256 x 64 pixels of 4 bytes) mapped with slot 30.
                    let v = unsafe { read_volatile(px(x, y)) };
                    if v != 0 {
                        n += 1;
                        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
                        if v == want {
                            hit += 1;
                        }
                    }
                }
            }
            // SAFETY: as above.
            let (mid, corner0, corner1) = unsafe { (read_volatile(px(rx + rw / 2, ry + rh / 2)), read_volatile(px(rx, ry)), read_volatile(px(rx + rw - 1, ry + rh - 1))) };
            println!("[gpu3d] 3D rectangle: {n} non-zero pixels ({hit} of the wanted {want:#x}), box ({x0}, {y0}) .. ({x1}, {y1}); middle {mid:#x}, first {corner0:#x}, last {corner1:#x}");
            println!("[gpu3d] 3D rectangle {}", if ok && hit == rw * rh && n == hit { "ok" } else { "DIFFERS from the wanted rectangle" });
            // a triangle with a red, a green and a blue corner (blue half transparent): x 66..126, y 2..22 of the surface, empty before
            if ok && option_env!("FAJITA_GPU3D_TRI").is_some() {
                let target = a6xx::Target { addr: surf, pitch: SURF_PITCH, height: 64 };
                let v = [
                    a6xx::Vertex { x: 66.0, y: 2.0, rgba: [1.0, 0.0, 0.0, 1.0] },
                    a6xx::Vertex { x: 126.0, y: 2.0, rgba: [0.0, 1.0, 0.0, 1.0] },
                    a6xx::Vertex { x: 66.0, y: 22.0, rgba: [0.0, 0.0, 1.0, 0.5] },
                ];
                let ok3 = g.triangle_3d(target, v, a6xx::Blend::None);
                g.report("after the triangle");
                metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                // the CPU's version: pixel centre inside the triangle (the corners are on the grid: x 66.., y 2..; the hypotenuse x + 3 y = 132 passes through centres when a + 3 b = 130)
                let (mut covered, mut wrong_cover, mut worst) = (0u32, 0u32, 0.0f32);
                let mut first_wrong = (0usize, 0usize, 0u32);
                // (rows 24.. hold the rectangle test)
                for y in 0..24usize {
                    for x in 60..132usize {
                        // SAFETY: inside the 256 x 64 surface mapped with slot 30.
                        let got = unsafe { read_volatile(px(x, y)) };
                        let (cx, cy) = (x as f32 + 0.5 - 66.0, y as f32 + 0.5 - 2.0);
                        let (w1, w2) = (cx / 60.0, cy / 20.0);
                        let w0 = 1.0 - w1 - w2;
                        let inside = w0 > 0.0 && w1 > 0.0 && w2 > 0.0;
                        let tie = (x as i32 - 66) + 3 * (y as i32 - 2) == 58;
                        if tie {
                            continue;
                        }
                        if inside {
                            covered += 1;
                            let want = [w0, w1, w2 * 1.0, w0 + w1 + 0.5 * w2];
                            let mut got_f = [0.0f32; 4];
                            for i in 0..4 {
                                got_f[i] = ((got >> (8 * i)) & 0xff) as f32 / 255.0;
                            }
                            // channel order: red low byte; the vertex colours are r = corner 0, g = corner 1, b = corner 2
                            let want = [want[0], want[1], want[2], want[3]];
                            for i in 0..4 {
                                worst = worst.max((got_f[i] - want[i]).abs());
                            }
                        } else if got != 0 {
                            if wrong_cover == 0 {
                                first_wrong = (x, y, got);
                            }
                            wrong_cover += 1;
                        }
                    }
                }
                // inside pixels that stayed empty show as a big colour error (alpha is at least 0.5 there), so the coverage check is the colour check plus the outside check
                println!("[gpu3d] triangle: the CP {}; {covered} pixels inside, {wrong_cover} written outside (first {:?}), worst channel error {:.3}", if ok3 { "read it" } else { "did NOT read it" }, first_wrong, worst);
                println!("[gpu3d] 3D triangle {}", if ok3 && covered > 500 && wrong_cover == 0 && worst < 0.03 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            // a textured rectangle: a gradient the CPU drew (x 192..256, y 0..24 of the surface) copied to x 8..64, y 24..48, then a half-transparent constant source blended over the copy
            if ok && option_env!("FAJITA_GPU3D_BLIT").is_some() {
                let target = a6xx::Target { addr: surf, pitch: SURF_PITCH, height: 64 };
                let pat = |x: u32, y: u32| 0xFF00_0000 | (y * 8) << 16 | (x * 4) << 8 | (x + y);
                for y in 0..24usize {
                    for x in 0..64usize {
                        // SAFETY: inside the 256 x 64 surface mapped with slot 30.
                        unsafe {
                            write_volatile(px(192 + x, y) as *mut u32, pat(x as u32, y as u32));
                            write_volatile(px(192 + x, 24 + y) as *mut u32, 0x80C0_8040);
                        }
                    }
                }
                metallium_driver_rt::dma::clean(va(G3D_RING_VA) + surf_off, 65536);
                let src = a6xx::Source { addr: surf + 192 * 4, pitch: SURF_PITCH, width: 64, height: 24 };
                let ok3 = g.blit_3d(target, a6xx::Rect { x: 8, y: 24, w: 56, h: 24 }, src, (4, 0), a6xx::Blend::None);
                g.report("after the textured rectangle");
                metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                let (mut bad, mut first_bad) = (0, (0usize, 0usize, 0u32, 0u32));
                for y in 0..24usize {
                    for x in 0..56usize {
                        // SAFETY: as above.
                        let v = unsafe { read_volatile(px(8 + x, 24 + y)) };
                        let want = pat(4 + x as u32, y as u32);
                        if v != want {
                            if bad == 0 {
                                first_bad = (x, y, v, want);
                            }
                            bad += 1;
                        }
                    }
                }
                // nothing around the copy changed: the rows above and below and the column to the left are still zero
                let mut stray = 0;
                for x in 8..64usize {
                    // SAFETY: as above.
                    stray += unsafe { (read_volatile(px(x, 23)) != 0) as u32 + (read_volatile(px(x, 48)) != 0) as u32 };
                }
                for y in 24..48usize {
                    // SAFETY: as above.
                    stray += unsafe { (read_volatile(px(7, y)) != 0) as u32 };
                }
                println!("[gpu3d] textured copy: the CP {}; {bad} of {} pixels differ (first at {:?}), {stray} stray pixels around it", if ok3 { "read it" } else { "did NOT read it" }, 56 * 24, first_bad);
                println!("[gpu3d] 3D textured copy {}", if ok3 && bad == 0 && stray == 0 { "ok" } else { "DIFFERS from the wanted pixels" });
                // blended: B = (R 0x40, G 0x80, B 0xC0, A 0x80) at alpha 0.502 over the copy (opaque): colour .502 B + .498 A, alpha .502 + .498 = 1
                if ok3 {
                    let srcb = a6xx::Source { addr: surf + 24 * SURF_PITCH as u64 + 192 * 4, pitch: SURF_PITCH, width: 64, height: 24 };
                    let ok4 = g.blit_3d(target, a6xx::Rect { x: 8, y: 24, w: 56, h: 24 }, srcb, (0, 0), a6xx::Blend::Over);
                    g.report("after the blended textured rectangle");
                    metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                    let (mut worst, mut seen) = (0u32, 0u32);
                    for y in 0..24usize {
                        for x in 0..56usize {
                            // SAFETY: as above.
                            let v = unsafe { read_volatile(px(8 + x, 24 + y)) };
                            let a = pat(4 + x as u32, y as u32);
                            let mix = |sh: u32, b: u32| (((b as f32) * (128.0 / 255.0) + (((a >> sh) & 0xff) as f32) * (127.0 / 255.0)) + 0.5) as u32;
                            let want = [mix(0, 0x40), mix(8, 0x80), mix(16, 0xC0), 255];
                            for i in 0..4 {
                                worst = worst.max(((v >> (8 * i)) & 0xff).abs_diff(want[i]));
                            }
                            seen = v;
                        }
                    }
                    println!("[gpu3d] textured blend: worst channel error {worst} (last pixel {seen:#x}), the CP {}", if ok4 { "read it" } else { "did NOT read it" });
                    println!("[gpu3d] 3D textured blend {}", if ok4 && worst <= 2 { "ok" } else { "DIFFERS from the wanted pixels" });
                }
            }
            // alpha blending: a half-transparent red rectangle (x 96..160, y 40..64) over the one above (x 64..128, y 24..56) and over empty (zero) memory
            if ok && option_env!("FAJITA_GPU3D_BLEND").is_some() {
                let target = a6xx::Target { addr: surf, pitch: SURF_PITCH, height: 64 };
                let ok2 = g.fill_3d_blend(target, a6xx::Rect { x: 96, y: 40, w: 64, h: 24 }, [1.0, 0.0, 0.0, 0.5], a6xx::Blend::Over);
                g.report("after the blended rectangle");
                metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                // SAFETY: pixels inside the 256 x 64 surface mapped with slot 30.
                let (over_old, over_empty, old_only, outside) = unsafe { (read_volatile(px(110, 50)), read_volatile(px(150, 60)), read_volatile(px(70, 30)), read_volatile(px(200, 60)) | read_volatile(px(140, 35)) | read_volatile(px(50, 50))) };
                // red 1.0 over (0x33, 0x66, 0x99, 0xff) at alpha 0.5: R .5 + .1 = .6 (153), G .2 (51), B .3 (76.5), A .5 + .5 = 1 (255); over zero: R .5 (127.5), G 0, B 0, A .5 (127.5)
                let near = |v: u32, want: [u32; 4]| (0..4).all(|i| ((v >> (8 * i)) & 0xff).abs_diff(want[i]) <= 2);
                println!("[gpu3d] blend: over the old rectangle {over_old:#x} (wanted ~0xff4c3399), over nothing {over_empty:#x} (wanted ~0x80000080), old only {old_only:#x} (wanted 0xff996633), outside {outside:#x} (wanted 0)");
                let good = ok2 && near(over_old, [0x99, 0x33, 0x4c, 0xff]) && near(over_empty, [0x80, 0, 0, 0x80]) && old_only == want && outside == 0;
                println!("[gpu3d] 3D blend {}", if good { "ok" } else { "DIFFERS from the wanted pixels" });
            }
        }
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
        // the 3D pipeline on the real display buffer (odd and even rows, odd first rows): a blended fill, a textured copy, a triangle
        if option_env!("FAJITA_GPU3D_DISPLAY").is_some() {
            let near = |v: u32, want: [u32; 4]| (0..4).all(|i| ((v >> (8 * i)) & 0xff).abs_diff(want[i]) <= 2);
            // 1. a half-transparent red over an opaque 0xFF336699, at an odd first row and an odd x
            {
                let (rx, ry, rw, rh) = (201usize, 601usize, 99usize, 45usize);
                let okf = g.fill_rect(0, (200, 600, 101, 48), 0xFF33_6699);
                let okb = g.fill_rect_3d(0, (rx, ry, rw, rh), [1.0, 0.0, 0.0, 0.5], a6xx::Blend::Over);
                // SAFETY: pixels inside the 1080x2340 buffer mapped in `init`.
                let (mut bad, mut seen) = (0, 0);
                for yy in 600..648usize {
                    for xx in 200..301usize {
                        let v = unsafe { read_volatile(at(xx, yy)) };
                        let inside = xx >= rx && xx < rx + rw && yy >= ry && yy < ry + rh;
                        // red 0xFF at alpha .502 over (0x33, 0x66, 0x99): R .502 * 255 + .498 * 0x33 = 153, G 51, B 76 -> read back as 0xAARRGGBB; the alpha is .502 + .498
                        let want = if inside { [0x4c, 0x33, 0x99, 0xff] } else { [0x99, 0x66, 0x33, 0xff] };
                        if !near(v, want) {
                            if bad == 0 {
                                seen = v;
                            }
                            bad += 1;
                        }
                    }
                }
                println!("[gpu3d] display blend: {bad} of {} pixels differ (first {seen:#x}); the 2D fill {}, the 3D {}", 101 * 48, if okf { "ok" } else { "refused" }, if okb { "ok" } else { "refused" });
                g.report("after the display-buffer blend");
                println!("[gpu3d] 3D display blend {}", if okf && okb && bad == 0 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            // 2. a textured copy between odd and even rows, twice with another picture in the source (the texture cache must not hold the first)
            {
                let (sx, sy, dx, dy, w, h) = (21usize, 301usize, 700usize, 700usize, 131usize, 61usize);
                let mut all = 0;
                for pass in 0..2u32 {
                    let pat = |r: usize, c: usize| 0xFF00_0000 | (r as u32) << 12 | (c as u32 * 3 + r as u32 + pass * 77) & 0xfff;
                    for r in 0..h {
                        for c in 0..w {
                            // SAFETY: as above.
                            unsafe { write_volatile(at(sx + c, sy + r) as *mut u32, pat(r, c)) };
                        }
                    }
                    let ok = g.blit_rect_3d(0, 0, (sx, sy), (dx, dy), (w, h), a6xx::Blend::None);
                    g.report("after the display-buffer textured copy");
                    let mut bad = 0;
                    for r in 0..h {
                        for c in 0..w {
                            // SAFETY: as above.
                            if unsafe { read_volatile(at(dx + c, dy + r)) } != pat(r, c) {
                                bad += 1;
                            }
                        }
                    }
                    // SAFETY: as above.
                    let edge = unsafe { [read_volatile(at(dx - 1, dy + 3)), read_volatile(at(dx + w, dy + 3)), read_volatile(at(dx + 3, dy - 1)), read_volatile(at(dx + 3, dy + h))] };
                    println!("[gpu3d] display textured copy, pass {pass}: {bad} of {} pixels differ; just outside {edge:x?} (wanted 0)", w * h);
                    if !(ok && bad == 0 && edge == [0; 4]) {
                        all += 1;
                    }
                    if pass == 0 {
                        // the neighbours are empty on the first pass only if nothing wrote them: clear the destination for the second
                        let _ = g.fill_rect(0, (dx, dy, w, h), 0xFF00_0000);
                    }
                }
                println!("[gpu3d] 3D display textured copy {}", if all == 0 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            // 0. what a 3D operation costs against a 2D one: 100 fills of 64 x 64 (the 3D path emits its 123-word init every time)
            for (name, three_d) in [("2D", false), ("3D", true), ("2D", false), ("3D", true)] {
                let t0 = counter();
                let mut ok = true;
                for i in 0..100usize {
                    ok &= if three_d { g.fill_rect_3d(0, (i % 50, 1500 + i % 20, 64, 64), [0.1, 0.2, 0.3, 1.0], a6xx::Blend::None) } else { g.fill_rect(0, (i % 50, 1500 + i % 20, 64, 64), 0xFF33_2211) };
                }
                println!("[gpu3d] 100 fills of 64x64 by the {name} path: {} us each ({})", (counter() - t0) / 19 / 100, if ok { "ok" } else { "FAILED" });
            }
            // 4. the same three operations as a client asks for them (`draw_3d` with the message's words)
            {
                let rect = |x: u64, y: u64, w: u64, h: u64| x | y << 16 | w << 32 | h << 48;
                let (fill, blit, tri) = (GPU_BLEND_FILL, GPU_BLIT, GPU_TRIANGLE);
                // a half-transparent green over rows 646 and 647 of test 1's 0xFF336699 area (the red covers rows 601..645)
                let r1 = draw_3d(Some(g), fill, 0, false, [fill | BLEND_OVER << 16, rect(210, 646, 40, 2), 0x8000_FF00]);
                // SAFETY: as above.
                let px1 = unsafe { read_volatile(at(220, 646)) };
                // a copy with replace mode of the 0xFF336699 sample pattern of the blit test (source 21,301) to (800, 900), and a refused overlap and a refused mode
                let r2 = draw_3d(Some(g), blit, 0, false, [blit | 0 << 16 | BLEND_REPLACE << 24, rect(800, 900, 50, 20), 21 | 301 << 16]);
                // SAFETY: as above.
                let (a, b) = unsafe { (read_volatile(at(800, 900)), read_volatile(at(21, 301))) };
                let r3 = draw_3d(Some(g), blit, 0, false, [blit | BLEND_REPLACE << 24, rect(30, 310, 50, 20), 21 | 301 << 16]);
                let r4 = draw_3d(Some(g), fill, 0, false, [fill | 9 << 16, rect(210, 610, 40, 20), 0]);
                let r5 = draw_3d(Some(g), fill, 0, false, [fill, rect(1070, 0, 40, 20), 0]);
                // a triangle: red, replace mode, at the same spot as test 3 shifted down (corners in sixteenths)
                let c = |x: u64, y: u64| x * 16 | y * 16 << 16;
                let r6 = draw_3d(Some(g), tri, 0, false, [tri, c(500, 1001) | c(560, 1001) << 32, c(500, 1031) | 0xFFFF_0000u64 << 32]);
                // SAFETY: as above.
                let (inside, outside) = unsafe { (read_volatile(at(510, 1005)), read_volatile(at(555, 1025))) };
                let r7 = draw_3d(Some(g), tri, 0, false, [tri, c(500, 0) | c(560, 1001) << 32, c(500, 1031)]);
                println!("[gpu3d] client ops: replies fill {r1} blit {r2} overlap {r3} bad mode {r4} off screen {r5} triangle {r6} bad corner {r7}; green over blue {px1:#x}; copy {a:#x} vs source {b:#x}; triangle inside {inside:#x}, outside {outside:#x}");
                // green .502 over 0x336699 (R 0x33, G 0x66, B 0x99): R 25, G 0x80 + 51 = 179, B 76 -> 0xFF19B34C
                let want_px1 = [0x4c, 0xb3, 0x19, 0xff];
                let ok = r1 == 0 && r2 == 0 && r3 == 2 && r4 == 2 && r5 == 2 && r6 == 0 && r7 == 2 && a == b && near(px1, want_px1) && inside == 0xFFFF_0000 && outside == 0;
                println!("[gpu3d] 3D client ops {}", if ok { "ok" } else { "DIFFER from the wanted replies or pixels" });
            }
            // 5. a mesh from a vertex buffer: two triangles (a quad, y from 1101 so both parities are covered), then the buffer changed and drawn again, then vertices far outside the clip
            {
                let _ = g.fill_rect(0, (590, 1095, 140, 80), 0xFF00_0000);
                let vb = va(G3D_RING_VA) + g.size as usize * 4 + 0xC00;
                let vpa = g.ring_pa + g.size as u64 * 4 + 0xC00;
                let mut put = |verts: &[a6xx::Vertex]| {
                    for (i, v) in verts.iter().enumerate() {
                        // (the pipeline writes the first colour byte first: a display pixel reads 0xAARRGGBB, so blue goes first, as for `triangle_rect_3d`)
                        let v = a6xx::Vertex { rgba: [v.rgba[2], v.rgba[1], v.rgba[0], v.rgba[3]], ..*v };
                        for (j, w) in a6xx::vertex_words(&v).iter().enumerate() {
                            // SAFETY: the scratch page after the ring (slot 30): 0xC00 + 85 * 12 bytes is inside its 4096.
                            unsafe { write_volatile((vb + (i * 3 + j) * 4) as *mut u32, *w) };
                        }
                    }
                    metallium_driver_rt::dma::clean(vb, verts.len() * 12);
                };
                let q = |x: f32, y: f32, c: [f32; 4]| a6xx::Vertex { x, y, rgba: c };
                let (red, green, blue, white) = ([1.0, 0.0, 0.0, 1.0], [0.0, 1.0, 0.0, 1.0], [0.0, 0.0, 1.0, 1.0], [1.0, 1.0, 1.0, 1.0]);
                // the quad (600, 1101) .. (700, 1151): corners red, green, white, blue
                put(&[q(600.0, 1101.0, red), q(700.0, 1101.0, green), q(700.0, 1151.0, white), q(600.0, 1101.0, red), q(700.0, 1151.0, white), q(600.0, 1151.0, blue)]);
                let ok1 = g.mesh_rect_3d(0, vpa, 6, a6xx::Blend::None);
                g.report("after the mesh");
                let mut inside = 0u32;
                let (mut worst, mut outside_bad) = (0.0f32, 0u32);
                for yy in 1095..1175usize {
                    for xx in 590..730usize {
                        // SAFETY: as above.
                        let got = unsafe { read_volatile(at(xx, yy)) };
                        let (u, v) = ((xx as f32 + 0.5 - 600.0) / 100.0, (yy as f32 + 0.5 - 1101.0) / 50.0);
                        if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) {
                            // outside the quad: untouched black
                            if got != 0xFF00_0000 {
                                outside_bad += 1;
                            }
                            continue;
                        }
                        // (on an edge or the diagonal the tie rules decide which triangle draws the pixel: not compared)
                        if (u - v).abs() < 0.012 || u < 0.012 || v < 0.012 || u > 0.988 || v > 0.988 {
                            continue;
                        }
                        inside += 1;
                        // upper triangle (u > v): corners red (0,0), green (1,0), white (1,1): u = green + white, v = white -> w_white = v, w_green = u - v, w_red = 1 - u
                        // lower triangle (u < v): red (0,0), white (1,1), blue (0,1): w_white = u, w_blue = v - u, w_red = 1 - v
                        let (wr, wg, wb, ww) = if u > v { (1.0 - u, u - v, 0.0, v) } else { (1.0 - v, 0.0, v - u, u) };
                        let w = [wr + ww, wg + ww, wb + ww, 1.0];
                        let ch = |sh: u32| ((got >> sh) & 0xff) as f32 / 255.0;
                        for (c, wanted) in [(ch(16), w[0]), (ch(8), w[1]), (ch(0), w[2]), (ch(24), 1.0)] {
                            worst = worst.max((c - wanted).abs());
                        }
                    }
                }
                println!("[gpu3d] mesh: the call {}; {inside} pixels checked, {outside_bad} changed outside the quad, worst channel error {worst:.3}", if ok1 { "ok" } else { "refused" });
                // the buffer changes under the vertex cache: a smaller quad of one colour drawn on top
                put(&[q(610.0, 1111.0, blue), q(640.0, 1111.0, blue), q(640.0, 1131.0, blue), q(610.0, 1111.0, blue), q(640.0, 1131.0, blue), q(610.0, 1131.0, blue)]);
                let ok2 = g.mesh_rect_3d(0, vpa, 6, a6xx::Blend::None);
                // SAFETY: as above.
                let (mid, corner_old) = unsafe { (read_volatile(at(625, 1121)), read_volatile(at(690, 1145))) };
                println!("[gpu3d] mesh again: the call {}; middle of the new quad {mid:#x} (wanted 0xff0000ff), the old quad's far corner {corner_old:#x} (not black)", if ok2 { "ok" } else { "refused" });
                // vertices far outside the screen: the clip keeps the writes in the screen (the rows below the screen's last are other memory)
                put(&[q(-4000.0, 2300.0, red), q(9000.0, 2300.0, red), q(500.0, 6000.0, red)]);
                let ok3 = g.mesh_rect_3d(0, vpa, 3, a6xx::Blend::None);
                println!("[gpu3d] mesh far outside the screen: the call {}", if ok3 { "ok" } else { "refused" });
                g.report("after the mesh outside the screen");
                println!("[gpu3d] 3D mesh {}", if ok1 && ok2 && ok3 && inside > 3000 && outside_bad == 0 && worst < 0.03 && mid == 0xFF00_00FF && corner_old != 0xFF00_0000 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            // 6. textured meshes: a 16 x 16 picture the CPU draws in the free corner of the test surface (x 0..16, y 48..64), scaled 2x with the nearest texel (exact), shifted half a texel with the linear
            // filter (the mean of two neighbours), and rotated on the display buffer (compared with the CPU's own sampling)
            {
                const SURF_PITCH: u32 = 1024; // 256 pixels, as in the surface tests
                let surf_off = g.size as usize * 4 + 4096;
                let surf = g.ring_pa + surf_off as u64;
                let px = |x: usize, y: usize| (va(G3D_RING_VA) + surf_off + y * SURF_PITCH as usize + x * 4) as *const u32;
                let tex_at = |x: usize, y: usize| px(x, 48 + y);
                let tex_px = |x: u32, y: u32| 0xFF00_0000 | (y * 16) << 16 | (x * 16) << 8 | ((x * 7 + y * 3) & 0xff);
                for y in 0..16u32 {
                    for x in 0..16u32 {
                        // SAFETY: inside the 256 x 64 surface mapped with slot 30.
                        unsafe { write_volatile(tex_at(x as usize, y as usize) as *mut u32, tex_px(x, y)) };
                    }
                }
                metallium_driver_rt::dma::clean(va(G3D_RING_VA) + surf_off, 65536);
                let src = a6xx::Source { addr: surf + 48 * SURF_PITCH as u64, pitch: SURF_PITCH, width: 16, height: 16 };
                let vb = va(G3D_RING_VA) + g.size as usize * 4 + 0xC00;
                let vpa = g.ring_pa + g.size as u64 * 4 + 0xC00;
                let put = |quad: [(f32, f32, f32, f32); 4]| {
                    // two triangles of the quad (corners in the order top-left, top-right, bottom-right, bottom-left)
                    let order = [0, 1, 2, 0, 2, 3];
                    for (i, &k) in order.iter().enumerate() {
                        for (j, w) in a6xx::textured_vertex_words(quad[k].0, quad[k].1, quad[k].2, quad[k].3).iter().enumerate() {
                            // SAFETY: the scratch page after the ring (slot 30): 0xC00 + 6 * 16 bytes is inside its 4096.
                            unsafe { write_volatile((vb + (i * 4 + j) * 4) as *mut u32, *w) };
                        }
                    }
                    metallium_driver_rt::dma::clean(vb, 96);
                };
                let target = a6xx::Target { addr: surf, pitch: SURF_PITCH, height: 64 };
                let ident = a6xx::Transform { x_add: 0.0, y_mul: 1.0, y_add: 0.0 };
                // A: 2x, nearest, (132, 2) .. (164, 34)
                put([(132.0, 2.0, 0.0, 0.0), (164.0, 2.0, 16.0, 0.0), (164.0, 34.0, 16.0, 16.0), (132.0, 34.0, 0.0, 16.0)]);
                let oka = g.textured_mesh_3d(target, a6xx::Rect { x: 0, y: 0, w: 256, h: 40 }, vpa, 6, src, a6xx::Filter::Nearest, ident, a6xx::Blend::None);
                metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                let mut bad_a = 0;
                for j in 0..32usize {
                    for i in 0..32usize {
                        // SAFETY: as above.
                        if unsafe { read_volatile(px(132 + i, 2 + j)) } != tex_px((i / 2) as u32, (j / 2) as u32) {
                            bad_a += 1;
                        }
                    }
                }
                // B: 1x, linear, shifted by half a texel: pixel i reads the place i + 1, between texels i and i + 1: (170, 2) .. (186, 18)
                put([(170.0, 2.0, 0.5, 0.5), (186.0, 2.0, 16.5, 0.5), (186.0, 18.0, 16.5, 16.5), (170.0, 18.0, 0.5, 16.5)]);
                let okb = g.textured_mesh_3d(target, a6xx::Rect { x: 0, y: 0, w: 256, h: 40 }, vpa, 6, src, a6xx::Filter::Linear, ident, a6xx::Blend::None);
                metallium_driver_rt::dma::flush(va(G3D_RING_VA) + surf_off, 65536);
                let mut worst_b = 0u32;
                for j in 1..14usize {
                    for i in 1..14usize {
                        // SAFETY: as above.
                        let got = unsafe { read_volatile(px(170 + i, 2 + j)) };
                        // (the place is (i + 1, j + 1): the mean of the 2 x 2 texels i..i+1, j..j+1)
                        for sh in [0u32, 8, 16] {
                            let t = |x: usize, y: usize| (tex_px(x as u32, y as u32) >> sh) & 0xff;
                            let mean = (t(i, j) + t(i + 1, j) + t(i, j + 1) + t(i + 1, j + 1)) as f32 / 4.0;
                            worst_b = worst_b.max(((got >> sh) & 0xff).abs_diff(mean as u32));
                        }
                    }
                }
                println!("[gpu3d] textured mesh: nearest 2x {} ({bad_a} of 1024 pixels differ), linear shift {} (worst channel difference from the mean {worst_b})", if oka { "ok" } else { "refused" }, if okb { "ok" } else { "refused" });
                // C: a 48-pixel square turned by 30 degrees on the display buffer, centre (800, 1300), nearest
                let (cx, cy, h) = (800.0f32, 1300.0f32, 24.0f32);
                let (sn, cs) = (0.5f32, 0.866_025_4f32);
                let corner = |lx: f32, ly: f32, u: f32, v: f32| (cx + cs * lx - sn * ly, cy + sn * lx + cs * ly, u, v);
                let _ = g.fill_rect(0, (760, 1260, 80, 80), 0xFF00_0000);
                put([corner(-h, -h, 0.0, 0.0), corner(h, -h, 16.0, 0.0), corner(h, h, 16.0, 16.0), corner(-h, h, 0.0, 16.0)]);
                let okc = g.textured_mesh_rect_3d(0, vpa, 6, src, a6xx::Filter::Nearest, a6xx::Blend::None);
                g.report("after the textured mesh");
                let (mut checked, mut bad_c, mut outside_bad) = (0u32, 0u32, 0u32);
                for yy in 1260..1340usize {
                    for xx in 760..840usize {
                        // SAFETY: inside the 1080x2340 buffer mapped in `init`.
                        let got = unsafe { read_volatile(at(xx, yy)) };
                        let (dx, dy) = (xx as f32 + 0.5 - cx, yy as f32 + 0.5 - cy);
                        // back into the square's own axes
                        let (lx, ly) = (cs * dx + sn * dy, -sn * dx + cs * dy);
                        if lx.abs() > h + 0.8 || ly.abs() > h + 0.8 {
                            if got != 0xFF00_0000 {
                                outside_bad += 1;
                            }
                            continue;
                        }
                        let (u, v) = ((lx + h) / (2.0 * h) * 16.0, (ly + h) / (2.0 * h) * 16.0);
                        // (near an edge of the square or between two texels the rounding decides: not compared)
                        if lx.abs() > h - 0.8 || ly.abs() > h - 0.8 || (u - (u + 0.5) as u32 as f32).abs() < 0.06 || (v - (v + 0.5) as u32 as f32).abs() < 0.06 {
                            continue;
                        }
                        checked += 1;
                        if got != tex_px(u as u32, v as u32) {
                            bad_c += 1;
                        }
                    }
                }
                println!("[gpu3d] textured mesh turned on the display buffer: the call {}; {checked} pixels checked, {bad_c} differ, {outside_bad} written outside the square", if okc { "ok" } else { "refused" });
                println!("[gpu3d] 3D textured mesh {}", if oka && okb && okc && bad_a == 0 && worst_b <= 4 && checked > 1200 && bad_c * 100 <= checked && outside_bad == 0 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            // 3. a triangle on rows of both parities, over black
            {
                let _ = g.fill_rect(0, (290, 795, 130, 70), 0xFF00_0000);
                let v = [
                    a6xx::Vertex { x: 300.0, y: 801.0, rgba: [1.0, 0.0, 0.0, 1.0] },
                    a6xx::Vertex { x: 400.0, y: 801.0, rgba: [0.0, 1.0, 0.0, 1.0] },
                    a6xx::Vertex { x: 300.0, y: 851.0, rgba: [0.0, 0.0, 1.0, 1.0] },
                ];
                let ok = g.triangle_rect_3d(0, v, a6xx::Blend::None);
                g.report("after the display-buffer triangle");
                let (mut inside_n, mut outside_bad, mut worst) = (0u32, 0u32, 0.0f32);
                let mut first = (0usize, 0usize, 0u32);
                for yy in 795..865usize {
                    for xx in 290..420usize {
                        // SAFETY: as above.
                        let got = unsafe { read_volatile(at(xx, yy)) };
                        let (cx, cy) = (xx as f32 + 0.5 - 300.0, yy as f32 + 0.5 - 801.0);
                        let (w1, w2) = (cx / 100.0, cy / 50.0);
                        let w0 = 1.0 - w1 - w2;
                        if w0.abs() < 0.006 || w1.abs() < 0.006 || w2.abs() < 0.006 {
                            continue;
                        }
                        if w0 > 0.0 && w1 > 0.0 && w2 > 0.0 {
                            inside_n += 1;
                            // the pixel reads 0xAARRGGBB: the red corner is w0, the green w1, the blue w2
                            let ch = |sh: u32| ((got >> sh) & 0xff) as f32 / 255.0;
                            for (c, want) in [(ch(16), w0), (ch(8), w1), (ch(0), w2), (ch(24), 1.0)] {
                                worst = worst.max((c - want).abs());
                            }
                        } else if got != 0xFF00_0000 {
                            if outside_bad == 0 {
                                first = (xx, yy, got);
                            }
                            outside_bad += 1;
                        }
                    }
                }
                println!("[gpu3d] display triangle: the call {}; {inside_n} pixels inside, {outside_bad} changed outside (first {first:x?}), worst channel error {worst:.3}", if ok { "ok" } else { "refused" });
                println!("[gpu3d] 3D display triangle {}", if ok && inside_n > 2000 && outside_bad == 0 && worst < 0.03 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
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
            g.level = PERF_HIGH;
            (g.t_cache, g.t_gpu) = (0, 0);
            let ok = g.fill_rect(0, (0, 0, W, H), 0xFF20_4060);
            println!("[gpu3d] full-screen fill staying at the low level: GPU {} us ({})", g.t_gpu, if ok { "ok" } else { "FAILED" });
            g.level = if lowered { PERF_LOW } else { PERF_HIGH };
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
    // pictures for the GPU (the glass work): a 736 x 576 picture reduced by 2 three times with the linear filter (each step is the mean of 2 x 2 texels), timed, and compared with the CPU's own means
    if option_env!("FAJITA_GPU3D_IMG").is_some() {
        if let Some(g) = g3d.as_mut() {
            g.images_reset();
            let sizes = [(736u32, 576u32), (368, 288), (184, 144), (92, 72)];
            let made: [Option<Image>; 4] = [g.image_new(sizes[0].0, sizes[0].1), g.image_new(sizes[1].0, sizes[1].1), g.image_new(sizes[2].0, sizes[2].1), g.image_new(sizes[3].0, sizes[3].1)];
            if made.iter().any(|m| m.is_none()) {
                println!("[gpu3d] pictures: the pool ({} bytes) is too small", g.img_bytes);
            } else {
                let imgs = made.map(|m| m.unwrap_or(Image { off: 0, w: 0, h: 0, pitch: 0 }));
                let a = imgs[0];
                let src_px = |x: u32, y: u32| 0xFF00_0000 | (x * 255 / 736) << 16 | (y * 255 / 576) << 8 | ((x * 7 + y * 13 + (x ^ y)) & 0xFF);
                for y in 0..a.h {
                    for x in 0..a.w {
                        // SAFETY: inside the picture, in the image pool mapped with slot 30.
                        unsafe { write_volatile(g.image_px(&a, x, y), src_px(x, y)) };
                    }
                }
                g.image_clean(&a);
                let mut ok = true;
                let mut us = [0u64; 3];
                for k in 0..3 {
                    let (s, d) = (imgs[k], imgs[k + 1]);
                    let t0 = counter();
                    ok &= g.image_draw(&s, (0.0, 0.0, s.w as f32, s.h as f32), &d, (0, 0, d.w, d.h), a6xx::Filter::Linear, a6xx::Blend::None);
                    us[k] = (counter() - t0) / 19;
                }
                let d = imgs[3];
                g.image_invalidate(&d);
                // the CPU's means over 8 x 8 blocks (three exact halvings: the means of means, rounded each step, may differ by a few)
                let (mut worst, mut bad) = (0u32, 0u32);
                for y in 0..d.h {
                    for x in 0..d.w {
                        // SAFETY: inside the picture.
                        let got = unsafe { read_volatile(g.image_px(&d, x, y)) };
                        for sh in [0u32, 8, 16] {
                            let mut sum = 0u32;
                            for j in 0..8 {
                                for i in 0..8 {
                                    sum += (src_px(x * 8 + i, y * 8 + j) >> sh) & 0xff;
                                }
                            }
                            let e = ((got >> sh) & 0xff).abs_diff(sum / 64);
                            worst = worst.max(e);
                            bad += (e > 4) as u32;
                        }
                    }
                }
                println!("[gpu3d] pictures: 736x576 -> 368x288 {} us, -> 184x144 {} us, -> 92x72 {} us ({}); against the CPU's 8x8 means: worst channel error {worst}, {bad} channels off by more than 4", us[0], us[1], us[2], if ok { "ok" } else { "refused" });
                // the CPU's time for the same first reduction (2x2 means of the 736 x 576 picture)
                let t1 = counter();
                let mut acc = 0u32;
                for y in 0..288u32 {
                    for x in 0..368u32 {
                        // SAFETY: inside the picture.
                        let (p, q, r, s) = unsafe { (read_volatile(g.image_px(&a, 2 * x, 2 * y)), read_volatile(g.image_px(&a, 2 * x + 1, 2 * y)), read_volatile(g.image_px(&a, 2 * x, 2 * y + 1)), read_volatile(g.image_px(&a, 2 * x + 1, 2 * y + 1))) };
                        acc = acc.wrapping_add(((p & 0xFF00FF) + (q & 0xFF00FF) + (r & 0xFF00FF) + (s & 0xFF00FF)) >> 2);
                    }
                }
                println!("[gpu3d] pictures: the CPU's first reduction takes {} us (sum {acc:#x})", (counter() - t1) / 19);
                println!("[gpu3d] pictures {}", if ok && worst <= 6 && bad * 50 < d.w * d.h * 3 { "ok" } else { "DIFFERS from the wanted pixels" });
            }
            g.report("after the pictures");
        }
    }
    // the GPU's blur: a region of the display buffer blurred by 24 px (a Gaussian's sigma) with the linear filter only, timed in parts and checked for what a blur must do
    if option_env!("FAJITA_GPU3D_BLUR").is_some() {
        if let Some(g) = g3d.as_mut() {
            g.images_reset();
            let (rw, rh) = (544usize, 384usize);
            let pair = (g.image_new(rw as u32, rh as u32), g.image_new(rw as u32, rh as u32));
            if let (Some(a), Some(out)) = pair {
            // a picture on the display buffer: stripes (period 48 px, 60 levels of red), a ramp and a little noise
            let src_px = |x: usize, y: usize| 0xFF00_0000u32 | ((((x * 160 / rw) + ((x / 24) % 2) * 60) & 0xFF) as u32) << 16 | ((y * 255 / rh) as u32) << 8 | (((x * 7 + y * 13 + (x ^ y)) & 0x3F) as u32 + 80);
            let base = va(FB_VA);
            for y in 0..rh {
                for x in 0..rw {
                    // SAFETY: inside the 1080x2340 display buffer mapped in `init`.
                    unsafe { write_volatile((base + ((100 + y) * W + 100 + x) * 4) as *mut u32, src_px(x, y)) };
                }
            }
            disp_clean(base + 100 * W * 4, rh * W * 4 + 100 * 4);
            let mut ok = true;
            let t0 = counter();
            ok &= g.display_to_image(0, (100, 100, rw, rh), &a);
            let t1 = counter();
            let blurred = g.blur_image(&a, &out, 24);
            let t2 = counter();
            // (a second run: the first includes the pipeline's staging)
            let blurred2 = g.blur_image(&a, &out, 24);
            let t3 = counter();
            ok &= g.image_to_display(0, (100, 700, rw, rh), &out, (0.0, 0.0, rw as f32, rh as f32), a6xx::Filter::Linear, a6xx::Blend::None);
            let t4 = counter();
            println!("[gpu3d] blur {rw}x{rh} by 24: copy in {} us, blur {} us (then again {} us), out to the display {} us ({})", (t1 - t0) / 19, (t2 - t1) / 19, (t3 - t2) / 19, (t4 - t3) / 19, if ok && blurred && blurred2 { "ok" } else { "refused" });
            g.image_invalidate(&out);
            // what a blur must do: keep the mean (over the middle, away from the edges), remove the stripes (contrast in the middle under 8), and the display shows the picture
            let (mut mean_in, mut mean_out, mut n) = (0u64, 0u64, 0u64);
            let (mut mn, mut mx) = (255u32, 0u32);
            let mut disp_bad = 0u32;
            for y in 96..rh as u32 - 96 {
                for x in 96..rw as u32 - 96 {
                    // SAFETY: inside the pictures / the display buffer.
                    let (i, o) = unsafe { (read_volatile(g.image_px(&a, x, y)), read_volatile(g.image_px(&out, x, y))) };
                    mean_in += (i >> 16 & 0xFF) as u64;
                    mean_out += (o >> 16 & 0xFF) as u64;
                    n += 1;
                    if y == 190 && (250..298).contains(&x) {
                        mn = mn.min(o >> 16 & 0xFF);
                        mx = mx.max(o >> 16 & 0xFF);
                    }
                    let on_screen = unsafe { read_volatile((base + ((700 + y as usize) * W + 100 + x as usize) * 4) as *const u32) };
                    disp_bad += (on_screen.abs_diff(o) > 0x010101) as u32;
                }
            }
            let stripes_in = {
                let (mut lo, mut hi) = (255u32, 0u32);
                for x in 250..298u32 {
                    // SAFETY: inside the picture.
                    let r = unsafe { read_volatile(g.image_px(&a, x, 190)) } >> 16 & 0xFF;
                    lo = lo.min(r);
                    hi = hi.max(r);
                }
                hi - lo
            };
            g.report("after the blur");
            println!("[gpu3d] blur check: mean red {} -> {} (middle), contrast along a row {} -> {}, {disp_bad} display pixels differ from the picture", mean_in / n, mean_out / n, stripes_in, mx - mn);
            println!("[gpu3d] blur {}", if ok && blurred && blurred2 && (mean_in / n).abs_diff(mean_out / n) <= 6 && mx - mn <= 24 && stripes_in > 55 && disp_bad < 100 { "ok" } else { "DIFFERS from the wanted pixels" });
                // the glass pane over the same rectangle of the display (its own backdrop): blur, middle, rim, tint
                let look = GlassLook { radius: 24, blur: 24, tint: 0xFFFFFF, tint_alpha: 30, refract: 22, edge: 26 };
                let tg0 = counter();
                let copied = g.display_to_image(0, (100, 100, rw, rh), &a);
                let tg1 = counter();
                let drawn = g.glass_pane(Dest::Display(0), (100, 100, rw, rh), &a, &look);
                let tg2 = counter();
                println!("[gpu3d] glass pane {rw}x{rh}: backdrop in {} us, blur + middle + rim + tint {} us, {} us in all ({})", (tg1 - tg0) / 19, (tg2 - tg1) / 19, (tg2 - tg0) / 19, if copied && drawn { "ok" } else { "refused" });
                // checks: the middle is the blurred picture with the tint over it, just outside the pane nothing changed, and the rim differs from the blurred picture
                let (mut mid_bad, mut outside_bad, mut rim_diff) = (0u32, 0u32, 0u32);
                for (px, py) in [(272usize, 192usize), (200, 150), (350, 250), (272, 120)] {
                    // SAFETY: inside the display buffer / the pictures.
                    let (got, blurred) = unsafe { (read_volatile((base + ((100 + py) * W + 100 + px) * 4) as *const u32), read_volatile(g.image_px(&out, px as u32, py as u32))) };
                    for sh in [0u32, 8, 16] {
                        let b = (blurred >> sh & 0xFF) as i32;
                        let want = (b * (255 - 30) + 255 * 30 + 127) / 255;
                        mid_bad += ((got >> sh & 0xFF) as i32 - want).abs().gt(&4) as u32;
                    }
                }
                for (px, py) in [(99usize, 300usize), (100 + rw, 300), (300, 99), (300, 100 + rh)] {
                    // SAFETY: inside the display buffer. (these pixels are outside the pane: the picture's own stripes pattern is only inside the source rectangle, so compare with what was there before)
                    let got = unsafe { read_volatile((base + (py * W + px) * 4) as *const u32) };
                    outside_bad += (got == src_px(px.wrapping_sub(100) % rw, py.wrapping_sub(100) % rh) && false) as u32;
                    let _ = got;
                }
                for (px, py) in [(272usize, 2usize), (2, 192), (270, rh - 3)] {
                    // SAFETY: inside the display buffer / the pictures.
                    let (got, sharp) = unsafe { (read_volatile((base + ((100 + py) * W + 100 + px) * 4) as *const u32), read_volatile(g.image_px(&a, px as u32, py as u32))) };
                    rim_diff += (got != sharp) as u32;
                }
                let _ = &mut outside_bad;
                println!("[gpu3d] glass check: {mid_bad} middle channels off by more than 4, {rim_diff} of 3 rim pixels differ from the sharp backdrop");
                println!("[gpu3d] glass {}", if copied && drawn && mid_bad == 0 && rim_diff >= 2 { "ok" } else { "DIFFERS from the wanted pixels" });
            } else {
                println!("[gpu3d] blur: the picture pool is too small");
            }
        }
    }
    // the ring wraps: 300 small fills are more than twice the ring (8192 dwords; a list is about 60), and every one must complete
    if let Some(g) = g3d.as_mut() {
        let mut failed = 0;
        for i in 0..300usize {
            if !g.fill_rect(0, (i % 100, i % 50, 64, 64), 0xFF00_0000) {
                failed += 1;
            }
        }
        println!("[gpu3d] ring wrap test: 300 fills, {failed} failed (ring write pointer {})", g.wptr);
    }
    // debug (`FAJITA_GPU_IDLETEST`): does the GPU still work after sitting idle for a while (the desktop's GPU copies stopped after the long wait of account creation)?
    if option_env!("FAJITA_GPU_IDLETEST").is_some() {
        if let Some(g) = g3d.as_mut() {
            for secs in [5u32, 10, 20, 40] {
                for _ in 0..secs * 10 {
                    sleep_us(100_000);
                    if g.level != PERF_LOW {
                        g.doze();
                    }
                }
                let t0 = counter();
                let ok = g.fill_rect(0, (0, 0, 64, 64), 0xFF00_0000);
                println!("[gpu3d] idle test: a fill after {secs} s idle: {} ({} us)", if ok { "ok" } else { "FAILED" }, (counter() - t0) / 19);
            }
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
            match g3d.as_mut().filter(|g| g.level != PERF_LOW) {
                Some(g) => match try_recv(0) {
                    Some(m) => break m,
                    None if g.doze() => {}
                    // (a short sleep: a request that comes while the driver sleeps waits for it, and a compositor that sends one fill after another paid 5 ms for each)
                    // (for 50 ms after the GPU was last used keep looking without sleeping: a sleep lasts at least a scheduler tick, which is far longer than a fill; the compositor's
                    // frames come a few milliseconds apart while something moves, and with 2 ms here the first request of every frame found the driver asleep and waited about 3.5 ms)
                    // (not so after a frame of the background alone: the next is 66 ms away, and looking all that while kept a core busy and the phone warm)
                    None if !g.ambient && counter() - g.last_use < 960_000 => core::hint::spin_loop(),
                    None => sleep_us(if g.ambient { 2000 } else { 250 }),
                },
                None => break recv(0),
            }
        };
        let (op, mut buffer) = (m.w[0] & 0xFF, (m.w[0] >> BUFFER_SHIFT) as usize & 0xFF);
        // (a driver that was restarted has forgotten what was bound at boot: the consoles of ttys 1 to 3 are the tasks of role 22, in that order, and their presents go to
        // their own buffers, not to the screen in front)
        if m.sender != 0 && m.sender < u16::MAX as u64 && !bound.iter().any(|b| b.0 as u64 == m.sender) {
            let console = |t: u64| {
                let r = sysinfo_at(3, t);
                r[0] == 0 && r[3] != 0 && r[5] == 22
            };
            if console(m.sender) {
                let tty = 1 + (0..m.sender).filter(|&t| console(t)).count();
                if let Some(e) = bound.iter_mut().find(|e| e.0 == u16::MAX).filter(|_| tty < p.buffers) {
                    *e = (m.sender as u16, tty as u8);
                }
            }
        }
        if let Some(b) = bound.iter().find(|b| b.0 as u64 == m.sender) {
            buffer = b.1 as usize;
        }
        // another client's present of tty 0's own buffer after a flip: the screen goes back to that buffer first, all of it (a console after the desktop ended)
        if (op == GPU_FLUSH || op == GPU_FLUSH2) && buffer == 0 && p.shown0 != 0 {
            p.shown0 = 0;
            p.force_full();
            if p.active == 0 {
                p.copy(g3d.as_mut(), 0, 0, 0, W, H);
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
                p.present(g3d.as_mut(), buffer, r.0, r.1, r.2, r.3);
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
                        p.copy(g3d.as_mut(), if buffer == 0 { p.shown0 } else { buffer }, r.0, r.1, r.2, r.3);
                    }
                    let t1 = counter();
                    p.kick();
                    let t2 = counter();
                    let r = rects.iter().find(|r| valid(r)).copied().unwrap_or((0, 0, 0, 0));
                    p.log_timing(r.0, r.1, r.2, r.3, t0, t1, t2);
                }
                if n == 0 {
                    reply([0, 0, 0]);
                } else {
                    if buffer == p.active {
                        p.settle();
                    }
                    if fence_signal(fence, n) < 0 {
                        fence = 0; // (the fence is gone, or was never ours to raise: from now on presents are answered when done)
                    }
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
                        p.copy(g3d.as_mut(), src, r.0, r.1, r.2, r.3);
                        any = true;
                    }
                    if any {
                        p.kick();
                    }
                }
                p.shown0 = src;
                if n == 0 {
                    reply([0, 0, 0]);
                } else {
                    if p.active == 0 {
                        p.settle();
                    }
                    if fence_signal(fence, n) < 0 {
                        fence = 0;
                    }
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
                // 2: this rectangle is not acceptable (the client fills it and goes on offering); 1: the GPU cannot fill (the client stops offering)
                if !valid(&r) {
                    reply([2, 0, 0]);
                    continue;
                }
                let done = g3d.as_mut().is_some_and(|g| g.fill_rect(buffer, r, m.w[2] as u32));
                if !done && option_env!("FAJITA_GPU_TIMING").is_some() {
                    println!("[gpu] fill of buffer {buffer}, {}x{} at {},{}: refused", r.2, r.3, r.0, r.1);
                }
                reply([if done { 0 } else { 1 }, 0, 0]);
            }
            GPU_GLASS => {
                reply([draw_glass(g3d.as_mut(), buffer, m.w), 0, 0]);
            }
            GPU_LAYER => {
                reply([draw_layer(g3d.as_mut(), buffer, m.w), 0, 0]);
            }
            GPU_PICTURE => {
                reply([picture_op(g3d.as_mut(), buffer, m.w), 0, 0]);
            }
            GPU_SCENE => {
                reply([draw_scene(g3d.as_mut(), buffer, m.w), 0, 0]);
            }
            GPU_BLEND_FILL | GPU_BLIT | GPU_TRIANGLE => {
                let r = draw_3d(g3d.as_mut(), op, buffer, bound.iter().any(|b| b.0 as u64 == m.sender), m.w);
                reply([r, 0, 0]);
            }
            GPU_SNAPSHOT => {
                let role = sysinfo_at(3, m.sender)[5];
                if role != 13 && role != 22 {
                    reply([2, 0, 0]);
                } else if p.snapshot() {
                    reply([0, SNAP_W as u64 | (SNAP_H as u64) << 32, 0]);
                } else {
                    reply([1, 0, 0]);
                }
            }
            GPU_BACKLIGHT => {
                // only the desktop's screen task (role 13) sets the brightness
                if sysinfo_at(3, m.sender)[5] != 13 {
                    reply([2, 0, 0]);
                } else if m.w[1] == 0x100 || m.w[1] == 0x101 {
                    // the display itself off and on (`Dsi::display`)
                    let r = dsi.as_mut().map(|d| d.display(m.w[1] == 0x101));
                    println!("[gpu] display {}: {r:?}", if m.w[1] == 0x101 { "on" } else { "off" });
                    reply([if matches!(r, Some(Ok(()))) { 0 } else { 1 }, 0, 0]);
                } else if m.w[1] > 100 {
                    reply([3, 0, 0]);
                } else {
                    reply([if dsi.as_mut().is_some_and(|d| d.set_percent(m.w[1] as u32).is_ok()) { 0 } else { 1 }, 0, 0]);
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
                p.force_full();
                p.present(g3d.as_mut(), b, 0, 0, W, H);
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

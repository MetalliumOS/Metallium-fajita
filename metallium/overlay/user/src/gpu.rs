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
}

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
    /// is device memory (uncached, every store a bus transaction), so 32-bit pixels go two to a 64-bit store wherever the pair is 8-aligned: a
    /// full screen is then about 1.3 million stores instead of 2.5 (the greeter repaints the whole screen after each key).
    fn copy(&self, b: usize, x: usize, y: usize, w: usize, h: usize) {
        let back = va(FB_VA + b * FB_STRIDE) as *const u32;
        let front = va(FRONT_VA);
        for row in y..y + h {
            let mut col = x;
            while col < x + w {
                // SAFETY: (col, row) is inside the W x H screen (the callers check), so the reads are inside back buffer `b` (W*H words, mapped in
                // `init`) and the writes inside the scanned-out buffer (stride * H bytes, mapped in `init`; device memory, so aligned volatile
                // stores of 4 or 8 bytes, or single bytes).
                unsafe {
                    let at = front + row * self.stride + col * self.bpp;
                    let p = read_volatile(back.add(row * W + col));
                    if self.bpp == 4 && at % 8 == 0 && col + 1 < x + w {
                        let q = read_volatile(back.add(row * W + col + 1));
                        write_volatile(at as *mut u64, (p | 0xFF00_0000) as u64 | ((q | 0xFF00_0000) as u64) << 32);
                        col += 2;
                        continue;
                    }
                    if self.bpp == 4 {
                        write_volatile(at as *mut u32, p | 0xFF00_0000);
                    } else {
                        write_volatile(at as *mut u8, p as u8);
                        write_volatile((at + 1) as *mut u8, (p >> 8) as u8);
                        write_volatile((at + 2) as *mut u8, (p >> 16) as u8);
                    }
                }
                col += 1;
            }
        }
    }

    fn present(&self, b: usize, x: usize, y: usize, w: usize, h: usize) {
        if b == self.active {
            self.copy(b, x, y, w, h);
            self.kick();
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
    let mut p = Panel { stride, bpp, ctl: ctl * 0x200, flush, buffers: 1, active: 0 };
    for b in 1..MAX_BUFFERS {
        if mem_map(7 + b as u64 - 1, FB_VA + b * FB_STRIDE, true) != 0 {
            break;
        }
        p.buffers = b + 1;
    }
    // from here on the screen is this driver's: the kernel stops drawing its log on it
    // SAFETY: the first word of the command page mapped above.
    unsafe { write_volatile(va(CMD_VA) as *mut u32, TAKEN) };
    println!("[gpu] {W}x{H} panel, {bpp} bytes a pixel, {stride} a row; CTL_{ctl}, flush bits {flush:#x}; {} buffer(s)", p.buffers);
    Ok(p)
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
    // which buffer a task is bound to (`GPU_BIND`): its presents go to that buffer whatever they name
    let mut bound = [(u16::MAX, 0u8); 8];
    let unpack = |v: u64| (v as usize & 0xffff, (v >> 16) as usize & 0xffff, (v >> 32) as usize & 0xffff, (v >> 48) as usize);
    let valid = |&(x, y, w, h): &(usize, usize, usize, usize)| w != 0 && h != 0 && x + w <= W && y + h <= H;
    loop {
        let m = recv(0);
        let (op, mut buffer) = (m.w[0] & 0xFF, (m.w[0] >> BUFFER_SHIFT) as usize & 0xFF);
        if let Some(b) = bound.iter().find(|b| b.0 as u64 == m.sender) {
            buffer = b.1 as usize;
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
                if buffer == p.active {
                    for r in rects.iter().filter(|r| valid(r)) {
                        p.copy(buffer, r.0, r.1, r.2, r.3);
                    }
                    p.kick();
                }
                reply([0, 0, 0]);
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
                reply([p.active as u64, p.buffers as u64, 0]);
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

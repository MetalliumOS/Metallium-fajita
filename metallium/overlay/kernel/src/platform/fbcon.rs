// SPDX-License-Identifier: GPL-2.0-only
//! The kernel's log on the phone's screen, until the display driver (role 12) takes the screen over.
//!
//! Text is drawn straight into the splash framebuffer the boot loader left (`mdp.rs` finds it), white on black, with the 5x9 font of
//! Metallium-OS (`font5x9.rs`, copied from `libs/metallium-gfx/src/font.rs` by the build script) at scale 2. The screen does not scroll (reading
//! back device memory to move it would be slow): the cursor wraps to the top and the line ahead is cleared, like a paper roll. After each line
//! the panel is sent a frame (`mdp::kick`, at most every 20 ms).
//!
//! The display driver tells the kernel it owns the screen by writing `TAKEN` into the first word of its command page (`OBJ_GPU_CMD`, whose
//! physical address `probe_devices` records here); from then on only the pstore log (`ramlog.rs`) gets the kernel's lines.
use super::font5x9 as font;
use super::mdp::Screen;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering::Relaxed};

/// Written by the display driver into its command page when it starts drawing (ASCII "MTLD").
pub const TAKEN: u32 = 0x444C_544D;
/// Opaque pixels: the boot loader's pipe blends with the alpha byte (SSPP_SRC_FORMAT 0x237ff has alpha enabled), so alpha 0 is invisible
/// (first runs on the phone: the screen stayed black).
const WHITE: u32 = 0xFFFF_FFFF;
const BLACK: u32 = 0xFF00_0000;
const SCALE: usize = 2;
const CELL_W: usize = font::ADVANCE as usize * SCALE;
const CELL_H: usize = (font::H as usize + 2) * SCALE;
/// A margin around the text (the 6T's corners are rounded and its top has a notch).
const MARGIN_X: usize = 24;
const MARGIN_TOP: usize = 96;

static ON: AtomicBool = AtomicBool::new(false);
static FB_VA: AtomicUsize = AtomicUsize::new(0);
static WIDTH: AtomicUsize = AtomicUsize::new(0);
static HEIGHT: AtomicUsize = AtomicUsize::new(0);
static STRIDE: AtomicUsize = AtomicUsize::new(0);
static BPP: AtomicUsize = AtomicUsize::new(4);
static COL: AtomicUsize = AtomicUsize::new(0);
static ROW: AtomicUsize = AtomicUsize::new(0);
/// The display driver's command page (physical), 0 until the objects are made.
static HANDOVER_PA: AtomicUsize = AtomicUsize::new(0);

/// Start drawing the log on `s` (MMU on: the framebuffer is reached through the low device window). Clears the screen.
pub fn init(s: Screen) {
    FB_VA.store(super::fdt::low_ptr(s.pa as u64), Relaxed);
    WIDTH.store(s.width, Relaxed);
    HEIGHT.store(s.height, Relaxed);
    STRIDE.store(s.stride, Relaxed);
    BPP.store(s.bpp, Relaxed);
    for y in 0..s.height {
        fill_row(y, 0, s.width, BLACK);
    }
    COL.store(0, Relaxed);
    ROW.store(0, Relaxed);
    ON.store(true, Relaxed);
    super::mdp::kick(true);
}

/// Where the display driver will signal that it took the screen.
pub fn set_handover_page(pa: usize) {
    HANDOVER_PA.store(pa, Relaxed);
}

fn handed_over() -> bool {
    // (debug builds: FAJITA_SCREENLOG=1 keeps the log on the screen for the whole run, over whatever the display driver shows; the pstore log
    // does not survive a restart reliably on this phone, so the screen is the way to read a run)
    if option_env!("FAJITA_SCREENLOG").is_some() {
        return false;
    }
    let pa = HANDOVER_PA.load(Relaxed);
    // SAFETY: `pa` is the display driver's command page, a kernel-allocated RAM frame that stays allocated (it is the object `OBJ_GPU_CMD`);
    // the kernel reaches RAM at `frame::phys::va`. A 4-aligned volatile read of its first word.
    pa != 0 && unsafe { read_volatile(crate::frame::phys::va(pa) as *const u32) } == TAKEN
}

fn rows() -> usize {
    (HEIGHT.load(Relaxed).saturating_sub(MARGIN_TOP)) / CELL_H
}

fn cols() -> usize {
    (WIDTH.load(Relaxed).saturating_sub(2 * MARGIN_X)) / CELL_W
}

/// One run of pixels of row `y`, `x0..x1`, set to `v` (`BLACK` or `WHITE`).
fn fill_row(y: usize, x0: usize, x1: usize, v: u32) {
    let (base, stride, bpp) = (FB_VA.load(Relaxed), STRIDE.load(Relaxed), BPP.load(Relaxed));
    let row = base + y * stride;
    for x in x0..x1 {
        // SAFETY: (x, y) is inside the framebuffer mdp.rs found (x < width, y < height, callers check), which the boot loader reserved for the
        // splash screen and the kernel maps as device memory; aligned 32-bit (or single-byte, for 3-byte pixels) volatile writes.
        unsafe {
            if bpp == 4 {
                write_volatile((row + 4 * x) as *mut u32, v);
            } else {
                for c in 0..3 {
                    write_volatile((row + 3 * x + c) as *mut u8, v as u8);
                }
            }
        }
    }
}

fn clear_line(r: usize) {
    let y0 = MARGIN_TOP + r * CELL_H;
    for y in y0..(y0 + CELL_H).min(HEIGHT.load(Relaxed)) {
        fill_row(y, MARGIN_X, MARGIN_X + cols() * CELL_W, BLACK);
    }
}

fn draw(c: u8, col: usize, row: usize) {
    let Some(g) = font::glyph(c).or_else(|| font::glyph(b'?')) else { return };
    let (x0, y0) = (MARGIN_X + col * CELL_W, MARGIN_TOP + row * CELL_H + SCALE);
    for (gy, bits) in g.iter().enumerate() {
        for sy in 0..SCALE {
            let y = y0 + gy * SCALE + sy;
            for gx in 0..font::W as usize {
                let on = bits >> (font::W as usize - 1 - gx) & 1 != 0;
                let x = x0 + gx * SCALE;
                fill_row(y, x, x + SCALE, if on { WHITE } else { BLACK });
            }
        }
    }
}

fn newline() {
    COL.store(0, Relaxed);
    let next = (ROW.load(Relaxed) + 1) % rows().max(1);
    ROW.store(next, Relaxed);
    clear_line(next); // (the paper roll: the line about to be written, and the one after it as a visible gap)
    clear_line((next + 1) % rows().max(1));
    super::mdp::kick(false);
}

/// Draw one byte of the log (called under the console lock, or from a panic).
pub fn putc(b: u8) {
    if !ON.load(Relaxed) || handed_over() {
        return;
    }
    match b {
        b'\n' => newline(),
        b'\r' => {}
        _ => {
            if COL.load(Relaxed) >= cols() {
                newline();
            }
            draw(b, COL.load(Relaxed), ROW.load(Relaxed));
            COL.store(COL.load(Relaxed) + 1, Relaxed);
        }
    }
}

/// Send whatever was drawn to the panel now (the last lines before a stop or a reset).
pub fn flush() {
    if ON.load(Relaxed) && !handed_over() {
        super::mdp::kick(true);
    }
}

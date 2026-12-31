// SPDX-License-Identifier: GPL-2.0-only
//! The kernel's log, kept where the phone's next Linux boot will find it: the "console" zone of the pstore/ramoops area the phone's device tree
//! reserves (`ramoops@0xAC300000`, 4 MiB, no ECC). The 6T has no reachable serial port, so this is how a boot that went wrong can be read
//! afterwards: reboot into LineageOS and `cat /sys/fs/pstore/console-ramoops-0` (scripts/read-log.sh).
//!
//! The zone is a Linux `persistent_ram_buffer`: a 12-byte header (signature "DBGC" = 0x43474244, `start` = next write offset, `size` = bytes
//! used, both little-endian 32-bit) followed by a ring of text. Linux keeps the previous boot's ring as `console-ramoops-0` when the signature is
//! intact and `start <= size <= capacity`, which is what this file maintains after every byte.
//!
//! Where the console zone starts: LineageOS's kernel for this phone (`fs/pstore/ram.c` of LineageOS/android_kernel_oneplus_sdm845) gives the dump
//! records `size - console - ftrace - pmsg - devinfo` = 0x17_F000 bytes, but advances by whole records only (5 of 0x40000), so the console zone
//! starts at 0xAC30_0000 + 5 * 0x4_0000 = 0xAC44_0000 (then ftrace, pmsg and the 4 KiB OnePlus "device info" zone). (Two earlier guesses,
//! 0xAC47_F000 and 0xAC48_0000, lie inside that zone or past it; an earlier version of this file wrote there, and `init` wipes such a header.)
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};

const SIG: u32 = 0x4347_4244; // "DBGC"
const CONSOLE_ZONE: usize = 0xAC44_0000;
/// Where earlier versions put their header (see above): wiped if they hold our text, so nothing stale looks like a zone.
const STALE: [usize; 2] = [0xAC47_F000, 0xAC48_0000];
const ZONE: usize = 0x4_0000;
/// The zone as pages, for the USB driver task's read-only view of the log (`user/src/usbd.rs` has the header's and the ring's sizes too).
pub const ZONE_PA: usize = CONSOLE_ZONE;
pub const ZONE_PAGES: usize = ZONE / 4096;
const HEADER: usize = 12;
const CAPACITY: usize = ZONE - HEADER;

/// The zone's physical address (0 until `init`), the next write offset and the bytes used.
static BASE: AtomicUsize = AtomicUsize::new(0);
static START: AtomicUsize = AtomicUsize::new(0);
static USED: AtomicUsize = AtomicUsize::new(0);
/// Every byte ever written this boot (the USB serial log streams from it, `user/src/usbd.rs`: byte `i` of the stream is at ring offset `i % CAPACITY` while `i + CAPACITY >= total`).
static TOTAL: AtomicU64 = AtomicU64::new(0);

fn ptr(off: usize) -> usize {
    super::fdt::low_ptr((BASE.load(Relaxed) + off) as u64)
}

fn rd32(pa: usize) -> u32 {
    // SAFETY: `pa` is one of the two candidate headers inside the ramoops area, which is ordinary DRAM reserved for this use (not `no-map`),
    // reached through the low device window; aligned 32-bit volatile read.
    unsafe { read_volatile(super::fdt::low_ptr(pa as u64) as *const u32) }
}

/// Whether a header at `c` was written by an earlier version of this file (its text starts with the platform's first line, "[fajita] ").
fn ours(c: usize) -> bool {
    b"[fajita] ".iter().enumerate().all(|(i, &b)| {
        // SAFETY: inside the candidate zone (12-byte header, then text), in the ramoops area, through the low device window; byte read.
        (unsafe { read_volatile(super::fdt::low_ptr((c + HEADER + i) as u64) as *const u8) }) == b
    })
}

/// Find (or start) the console zone. Starts a fresh log, with the end of the previous one repeated first. (MMU on.)
pub fn init() {
    for c in STALE {
        if rd32(c) == SIG && ours(c) {
            // SAFETY: a stale header's signature word inside the ramoops area, through the low device window.
            unsafe { write_volatile(super::fdt::low_ptr(c as u64) as *mut u32, 0) };
        }
    }
    if option_env!("FAJITA_PSTORE_PROBE").is_some() {
        probe_pmsg();
    }
    let kept = keep_previous();
    BASE.store(CONSOLE_ZONE, Relaxed);
    START.store(0, Relaxed);
    USED.store(0, Relaxed);
    TOTAL.store(0, Relaxed);
    header();
    if kept > 0 {
        b"---- the end of the log before this start ----\n".iter().for_each(|&b| putc(b));
        for i in 0..kept {
            // SAFETY: a byte `keep_previous` just wrote, inside the pmsg zone, through the low device window.
            putc(unsafe { read_volatile(super::fdt::low_ptr((KEPT_ZONE + HEADER + i) as u64) as *const u8) });
        }
        b"\n---- end of the log before this start ----\n".iter().for_each(|&b| putc(b));
    }
}

/// Where the end of the previous log waits while the zone is started again: the pmsg zone (after console and ftrace), which nothing else uses.
const KEPT_ZONE: usize = CONSOLE_ZONE + 0x8_0000;
/// How much of it is repeated at the start of the new log.
const KEPT: usize = 0x1_8000;

/// Copy the end of the log the last start left (if its header is sound) aside, so a phone that froze and had to be restarted by hand still tells why; the bytes kept.
fn keep_previous() -> usize {
    let (start, used) = (rd32(CONSOLE_ZONE + 4) as usize, rd32(CONSOLE_ZONE + 8) as usize);
    if rd32(CONSOLE_ZONE) != SIG || start >= CAPACITY || used > CAPACITY || used == 0 {
        return 0;
    }
    let n = used.min(KEPT);
    for i in 0..n {
        let from = (start + CAPACITY - n + i) % CAPACITY;
        // SAFETY: `from < CAPACITY` (inside the console zone's ring) and `i < KEPT` (inside the 2 MiB pmsg zone), both in the reserved ramoops area, through the low device window.
        unsafe {
            let b = read_volatile(super::fdt::low_ptr((CONSOLE_ZONE + HEADER + from) as u64) as *const u8);
            // (memory that lost its contents is not text: said as dots, so the log stays readable)
            let b = if b == b'\n' || (0x20..0x7F).contains(&b) { b } else { b'.' };
            write_volatile(super::fdt::low_ptr((KEPT_ZONE + HEADER + i) as u64) as *mut u8, b);
        }
    }
    n
}

fn header() {
    let (start, used) = (START.load(Relaxed) as u32, USED.load(Relaxed) as u32);
    // SAFETY: the zone's first 12 bytes (`BASE` was set by `init` to a header inside the ramoops area); aligned 32-bit volatile writes. The
    // signature goes last, so a header that is torn by a reset is not mistaken for a valid one.
    unsafe {
        write_volatile(ptr(4) as *mut u32, start);
        write_volatile(ptr(8) as *mut u32, used);
        write_volatile(ptr(0) as *mut u32, SIG);
    }
}

/// Append one byte (called under the console lock, or from a panic).
pub fn putc(b: u8) {
    if BASE.load(Relaxed) == 0 {
        return;
    }
    let start = START.load(Relaxed);
    // SAFETY: `start < CAPACITY`, so the byte is inside the zone's ring; single-byte volatile write to DRAM through the device window.
    unsafe { write_volatile(ptr(HEADER + start) as *mut u8, b) };
    START.store((start + 1) % CAPACITY, Relaxed);
    TOTAL.fetch_add(1, Relaxed);
    if b == b'\n' {
        super::usbdev::kick();
    }
    USED.store((USED.load(Relaxed) + 1).min(CAPACITY), Relaxed);
    header();
}

/// Debug builds (FAJITA_PSTORE_PROBE=1): a fixed line in the pmsg zone (console + 0x8_0000, after the console and ftrace zones), which LineageOS
/// shows as /sys/fs/pstore/pmsg-ramoops-0 after the next restart: it shows whether the zone layout and these writes are right.
fn probe_pmsg() {
    const PMSG: usize = CONSOLE_ZONE + 0x8_0000;
    let text = b"metallium-fajita pstore probe: this line was written by Metallium-OS\n";
    for (i, &b) in text.iter().enumerate() {
        // SAFETY: the pmsg zone's text area (after its 12-byte header), inside the ramoops area, through the low device window.
        unsafe { write_volatile(super::fdt::low_ptr((PMSG + HEADER + i) as u64) as *mut u8, b) };
    }
    // SAFETY: its header: start, size, then the signature.
    unsafe {
        write_volatile(super::fdt::low_ptr((PMSG + 4) as u64) as *mut u32, text.len() as u32);
        write_volatile(super::fdt::low_ptr((PMSG + 8) as u64) as *mut u32, text.len() as u32);
        write_volatile(super::fdt::low_ptr(PMSG as u64) as *mut u32, SIG);
    }
}

/// Bytes written since boot (0 until `init`).
pub fn total() -> u64 {
    TOTAL.load(Relaxed)
}

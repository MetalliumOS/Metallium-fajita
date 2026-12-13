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
const HEADER: usize = 12;
const CAPACITY: usize = ZONE - HEADER;

/// The zone's physical address (0 until `init`), the next write offset and the bytes used.
static BASE: AtomicUsize = AtomicUsize::new(0);
static START: AtomicUsize = AtomicUsize::new(0);
static USED: AtomicUsize = AtomicUsize::new(0);
/// Every byte ever written this boot (the USB serial log streams from it: byte `i` of the stream is at ring offset `i % CAPACITY` while `i + CAPACITY >= total`).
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

/// Find (or start) the console zone. Starts a fresh log: the previous one is what Linux already showed. (MMU on.)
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
    BASE.store(CONSOLE_ZONE, Relaxed);
    START.store(0, Relaxed);
    USED.store(0, Relaxed);
    TOTAL.store(0, Relaxed);
    header();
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

/// Byte `i` of the log stream (the caller keeps `total() - CAPACITY <= i < total()`).
pub fn byte_at(i: u64) -> u8 {
    // SAFETY: the offset is inside the ring (`i % CAPACITY < CAPACITY`) in the zone `init` found; single-byte volatile read of DRAM through the device window.
    unsafe { read_volatile(ptr(HEADER + (i % CAPACITY as u64) as usize) as *const u8) }
}

/// The ring's size in bytes.
pub const RING: u64 = CAPACITY as u64;

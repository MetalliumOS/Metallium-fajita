// SPDX-License-Identifier: GPL-2.0-only
//! The device tree the OnePlus 6T's boot loader (Qualcomm ABL) hands over in x0: the few facts the kernel needs from it, read once with the MMU off.
//!
//! ABL patches the tree appended to the kernel before it jumps: it fills `/memory` with the DRAM banks, and `/chosen` with the initrd's place
//! (`linux,initrd-start` / `-end`), a `kaslr-seed` and the command line. On this phone both the tree and the initrd lie in the first GiB of DRAM
//! (0x8000_0000..0xC000_0000), below the RAM the kernel manages, which the kernel only reaches through the device window `platform::LOW_WINDOW`.
//!
//! Everything here is read byte by byte with volatile loads (valid with the MMU off, where all memory is device memory, and on the device window
//! afterwards, where an unaligned wider load would fault) and kept in statics that start non-zero, so they live in `.data`: the kernel moves itself
//! (`kaslr.rs`) after the first parse, and `.data` travels with the image while `.bss` starts zeroed in the copy.
use core::ptr::read_volatile;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

/// "Not read yet / not present" (non-zero so the statics are placed in `.data`).
const NONE: u64 = u64::MAX;
/// At most this many DRAM banks and reserved ranges are remembered.
pub const MAX_BANKS: usize = 8;
pub const MAX_RESERVED: usize = 24;
/// A tree larger than this is not trusted (the phone's own tree is about 560 KiB).
const DTB_LIMIT: u64 = 2 << 20;

static DTB: AtomicU64 = AtomicU64::new(NONE);
static DTB_SIZE: AtomicU64 = AtomicU64::new(NONE);
static BANKS: [(AtomicU64, AtomicU64); MAX_BANKS] = [const { (AtomicU64::new(NONE), AtomicU64::new(NONE)) }; MAX_BANKS];
static RESERVED: [(AtomicU64, AtomicU64); MAX_RESERVED] = [const { (AtomicU64::new(NONE), AtomicU64::new(NONE)) }; MAX_RESERVED];
static INITRD: (AtomicU64, AtomicU64) = (AtomicU64::new(NONE), AtomicU64::new(NONE));
static KASLR_SEED: AtomicU64 = AtomicU64::new(NONE);

/// Whether the MMU is on (SCTLR_EL1.M): the tree is then reached through the low device window, not at its physical address.
pub fn mmu_on() -> bool {
    #[cfg(target_arch = "aarch64")]
    {
        let sctlr: u64;
        // SAFETY: reads SCTLR_EL1, a system register; no memory is accessed.
        unsafe { core::arch::asm!("mrs {}, sctlr_el1", out(reg) sctlr, options(nomem, nostack)) };
        sctlr & 1 != 0
    }
    #[cfg(not(target_arch = "aarch64"))]
    false // (the host test of this parser: tests/fdt-host)
}

/// The address the CPU uses for physical address `pa` of the first DRAM GiB (the tree, the initrd, the splash screen, the pstore area).
pub fn low_ptr(pa: u64) -> usize {
    if mmu_on() && (super::LOW_WINDOW_PA..super::LOW_WINDOW_PA + (1 << 30)).contains(&(pa as usize)) {
        pa as usize - super::LOW_WINDOW_PA + super::LOW_WINDOW_VA
    } else {
        pa as usize
    }
}

fn byte(pa: u64) -> u8 {
    // SAFETY: callers only pass addresses inside the tree whose header was checked (`parse`): it lies in DRAM, which is either identity-mapped with
    // the MMU off or reached through the device window (`low_ptr`); a single-byte volatile load is valid on device memory.
    unsafe { read_volatile(low_ptr(pa) as *const u8) }
}

fn be32(pa: u64) -> u32 {
    (0..4).fold(0u32, |v, i| v << 8 | byte(pa + i) as u32)
}

/// A big-endian number of `cells` 32-bit cells.
fn cells(pa: u64, cells: u32) -> u64 {
    (0..cells as u64).fold(0u64, |v, i| v << 32 | be32(pa + 4 * i) as u64)
}

/// Whether the zero-terminated string at `pa` is `name` (or `name@...` when `unit` is true).
fn name_is(pa: u64, name: &[u8], unit: bool) -> bool {
    for (i, &c) in name.iter().enumerate() {
        if byte(pa + i as u64) != c {
            return false;
        }
    }
    let end = byte(pa + name.len() as u64);
    end == 0 || (unit && end == b'@')
}

/// Length of the zero-terminated string at `pa` (bounded).
fn strlen(pa: u64, max: u64) -> u64 {
    (0..max).find(|&i| byte(pa + i) == 0).unwrap_or(max)
}

/// Read the tree at `dtb` (a physical address) and remember what the kernel needs. Called by `platform::set_dtb` with the MMU off.
pub fn parse(dtb: usize) {
    let d = dtb as u64;
    // a tree is 8-aligned, in DRAM, and starts with its magic number; anything else is ignored
    if d % 8 != 0 || !(0x8000_0000..0x2_0000_0000).contains(&d) || be32(d) != 0xd00d_feed {
        return;
    }
    let total = be32(d + 4) as u64;
    if !(64..=DTB_LIMIT).contains(&total) {
        return;
    }
    let (off_struct, off_strings, size_struct) = (be32(d + 8) as u64, be32(d + 12) as u64, be32(d + 36) as u64);
    if off_struct >= total || off_strings >= total || off_struct + size_struct > total {
        return;
    }
    DTB.store(d, Relaxed);
    DTB_SIZE.store(total, Relaxed);
    for b in BANKS.iter() {
        b.0.store(NONE, Relaxed);
    }
    for r in RESERVED.iter() {
        r.0.store(NONE, Relaxed);
    }
    let (mut nbank, mut nres) = (0usize, 0usize);
    let (mut initrd_start, mut initrd_end) = (NONE, NONE);
    // the walk: node depth, which interesting node we are in, and the root's cell sizes (2 and 2 on this phone)
    #[derive(Clone, Copy, PartialEq)]
    enum In {
        Other,
        Memory,
        Chosen,
        ReservedParent,
        ReservedChild,
    }
    let mut stack = [In::Other; 8];
    let mut depth = 0usize;
    let (mut addr_cells, mut size_cells) = (2u32, 2u32);
    let mut p = d + off_struct;
    let end = d + off_struct + size_struct;
    while p + 4 <= end {
        let token = be32(p);
        p += 4;
        match token {
            1 => {
                // FDT_BEGIN_NODE: the name, zero-terminated, padded to 4
                let len = strlen(p, 256);
                let kind = match depth {
                    1 if name_is(p, b"memory", true) => In::Memory,
                    1 if name_is(p, b"chosen", false) => In::Chosen,
                    1 if name_is(p, b"reserved-memory", false) => In::ReservedParent,
                    2 if stack[1] == In::ReservedParent => In::ReservedChild,
                    _ => In::Other,
                };
                if depth < stack.len() {
                    stack[depth] = kind;
                }
                depth += 1;
                p += (len + 1 + 3) & !3;
            }
            2 => depth = depth.saturating_sub(1), // FDT_END_NODE
            3 => {
                // FDT_PROP: length, name offset, value padded to 4
                let (len, nameoff) = (be32(p) as u64, be32(p + 4) as u64);
                let (name, val) = (d + off_strings + nameoff, p + 8);
                p += 8 + ((len + 3) & !3);
                let here = if depth >= 1 && depth - 1 < stack.len() { stack[depth - 1] } else { In::Other };
                let entry = 4 * (addr_cells + size_cells) as u64;
                if depth == 1 && name_is(name, b"#address-cells", false) && len == 4 {
                    addr_cells = be32(val).clamp(1, 2);
                } else if depth == 1 && name_is(name, b"#size-cells", false) && len == 4 {
                    size_cells = be32(val).clamp(1, 2);
                } else if here == In::Memory && name_is(name, b"reg", false) {
                    for k in 0..len / entry {
                        let at = val + k * entry;
                        let (base, size) = (cells(at, addr_cells), cells(at + 4 * addr_cells as u64, size_cells));
                        if size != 0 && nbank < MAX_BANKS {
                            BANKS[nbank].0.store(base, Relaxed);
                            BANKS[nbank].1.store(base + size, Relaxed);
                            nbank += 1;
                        }
                    }
                } else if here == In::ReservedChild && name_is(name, b"reg", false) {
                    for k in 0..len / entry {
                        let at = val + k * entry;
                        let (base, size) = (cells(at, addr_cells), cells(at + 4 * addr_cells as u64, size_cells));
                        if size != 0 && nres < MAX_RESERVED {
                            RESERVED[nres].0.store(base, Relaxed);
                            RESERVED[nres].1.store(base + size, Relaxed);
                            nres += 1;
                        }
                    }
                } else if here == In::Chosen && (len == 4 || len == 8) {
                    let v = cells(val, len as u32 / 4);
                    if name_is(name, b"linux,initrd-start", false) {
                        initrd_start = v;
                    } else if name_is(name, b"linux,initrd-end", false) {
                        initrd_end = v;
                    } else if name_is(name, b"kaslr-seed", false) && len == 8 {
                        KASLR_SEED.store(v, Relaxed);
                    }
                }
            }
            4 => {}       // FDT_NOP
            _ => break,   // FDT_END, or something we do not understand
        }
    }
    if initrd_start != NONE && initrd_end != NONE && initrd_end > initrd_start {
        INITRD.0.store(initrd_start, Relaxed);
        INITRD.1.store(initrd_end, Relaxed);
    }
}

/// Where the tree is (physical address) and its size.
pub fn blob() -> Option<(u64, u64)> {
    let d = DTB.load(Relaxed);
    (d != NONE).then(|| (d, DTB_SIZE.load(Relaxed)))
}

/// DRAM bank `i` as (start, end), in the tree's order.
pub fn memory_bank(i: usize) -> Option<(u64, u64)> {
    let b = BANKS.get(i)?;
    let start = b.0.load(Relaxed);
    (start != NONE).then(|| (start, b.1.load(Relaxed)))
}

/// Reserved range `i` (a `/reserved-memory` child with a fixed `reg`) as (start, end).
pub fn reserved(i: usize) -> Option<(u64, u64)> {
    let r = RESERVED.get(i)?;
    let start = r.0.load(Relaxed);
    (start != NONE).then(|| (start, r.1.load(Relaxed)))
}

/// The initrd ABL loaded, as (start, end) physical addresses.
pub fn initrd() -> Option<(u64, u64)> {
    let s = INITRD.0.load(Relaxed);
    (s != NONE).then(|| (s, INITRD.1.load(Relaxed)))
}

/// The 64-bit `kaslr-seed` ABL put in `/chosen` (ABL fills it from the SoC's random number generator), if it gave a non-zero one.
pub fn kaslr_seed() -> Option<u64> {
    let s = KASLR_SEED.load(Relaxed);
    (s != NONE && s != 0).then_some(s)
}

/// Copy `len` bytes from physical address `from` in the first DRAM GiB (through the device window: aligned 8-byte volatile loads, the
/// window is device memory) to `to`, a kernel virtual address of RAM.
pub fn copy_low(from: u64, to: usize, len: usize) {
    let words = len / 8;
    for i in 0..words {
        // SAFETY: `from + 8*i` lies inside the range the caller named in the first DRAM GiB, reached through the device window (`low_ptr`), and
        // `from` is 8-aligned (ABL page-aligns the initrd), so each load is an aligned 8-byte device access.
        let v = unsafe { read_volatile(low_ptr(from + 8 * i as u64) as *const u64) };
        // SAFETY: `to` is the kernel's address of `len` bytes of RAM the caller owns; the store is inside it.
        unsafe { core::ptr::write_volatile((to + 8 * i) as *mut u64, v) };
    }
    for i in words * 8..len {
        // SAFETY: as above, single bytes for the tail.
        unsafe { core::ptr::write_volatile((to + i) as *mut u8, byte(from + i as u64)) };
    }
}

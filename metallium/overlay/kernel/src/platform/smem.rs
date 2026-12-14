// SPDX-License-Identifier: GPL-2.0-only
//! Shared memory (SMEM) survey: the carve-out at 0x8600_0000 (2 MiB, `smem@86000000` in the phone's tree) is where the boot firmware, the modem, the audio DSP
//! and the others publish what they run and how to reach them (the SMP2P entries, the GLINK channels' FIFOs, hardware and version tables). Layout from Linux's
//! `drivers/soc/qcom/smem.c` (`struct smem_header`, `smem_ptable`, `smem_partition_header`, `smem_private_entry`). Nothing is written: with
//! `FAJITA_SMEM_SURVEY=1` the header, the partition table and each partition this processor may read (items by number and size) are printed. (The legacy global heap table of the first words is empty on this firmware: it uses partitions.) The carve-out is
//! reached through the low window (device memory, so reading it cannot disturb the firmware); reads are 32 bits wide and aligned.
use core::ptr::read_volatile;

const SMEM_PA: usize = 0x8600_0000;
const SMEM_SIZE: usize = 0x20_0000;
const GLOBAL_HOST: u16 = 0xFFFE;

fn r(off: usize) -> u32 {
    // SAFETY: SMEM_PA..+SMEM_SIZE lies in the low window (device memory, mapped by `map_devices`); `off` is checked by every caller to be inside it and 4-aligned.
    unsafe { read_volatile((super::LOW_WINDOW_VA + (SMEM_PA - super::LOW_WINDOW_PA) + off) as *const u32) }
}

fn tag(v: u32) -> [char; 4] {
    let b = v.to_le_bytes();
    [b[0], b[1], b[2], b[3]].map(|c| if (0x20..0x7F).contains(&c) { c as char } else { '.' })
}

pub fn survey() {
    crate::kprintln!("[smem] reading {SMEM_PA:#x} (read only)");
    let (init, free, avail) = (r(192), r(196), r(200));
    crate::kprintln!("[smem] initialized {init}, free offset {free:#x}, available {avail:#x}");
    for i in [7usize, 11, 12] {
        crate::kprintln!("[smem] version[{i}] = {:#x}", r(64 + i * 4));
    }
    // the partition table is in the last 4 KiB
    let pt = SMEM_SIZE - 0x1000;
    let magic = r(pt);
    crate::kprintln!("[smem] partition table magic {}{}{}{} version {} entries {}", tag(magic)[0], tag(magic)[1], tag(magic)[2], tag(magic)[3], r(pt + 4), r(pt + 8));
    if magic != u32::from_le_bytes(*b"$TOC") {
        return;
    }
    let entries = (r(pt + 8) as usize).min(20);
    for i in 0..entries {
        let e = pt + 32 + i * 48; // (offset, size, flags, host0, host1, cacheline and 7 reserved words)
        let (offset, size, flags, hosts, cache) = (r(e) as usize, r(e + 4) as usize, r(e + 8), r(e + 12), r(e + 16));
        let (h0, h1) = (hosts as u16, (hosts >> 16) as u16);
        if offset == 0 || size == 0 || offset % 4 != 0 || offset + size > SMEM_SIZE {
            continue;
        }
        crate::kprintln!("[smem] partition {i}: hosts {h0:#x}/{h1:#x}, offset {offset:#x}, size {size:#x}, flags {flags:#x}, cacheline {cache}");
        // Only the partitions this processor (host 0) shares, and the global one, are readable: the table itself (0xffff) and the ones between two other
        // processors are protected, and touching them stops the bus (the first survey ended in the crash dump at the first of those).
        if !(h0 == 0 || h1 == 0 || (h0 == GLOBAL_HOST && h1 == GLOBAL_HOST)) {
            crate::kprintln!("[smem]   not ours: skipped");
            continue;
        }
        let pm = r(offset);
        if pm != u32::from_le_bytes(*b"$PRT") {
            crate::kprintln!("[smem]   bad partition magic {:#x}", pm);
            continue;
        }
        let free_uncached = r(offset + 12) as usize;
        let free_cached = r(offset + 16) as usize;
        crate::kprintln!("[smem]   header hosts {:#x}/{:#x}, size {:#x}, free uncached {free_uncached:#x}, free cached {free_cached:#x}", r(offset + 4) as u16, (r(offset + 4) >> 16) as u16, r(offset + 8));
        items(offset, size, free_uncached);
    }
}

/// The uncached items of the partition at `offset` (`size` bytes, `free_uncached` of them in use): 16-byte header (canary u16 = 0xa5a5, item u16, size u32,
/// padding_data u16, padding_hdr u16, reserved u32), then padding_hdr bytes, then the data. Prints number and size. Only for a partition that is ours to read.
pub fn items(offset: usize, size: usize, free_uncached: usize) {
    let mut p = 32usize; // (the header: magic, host0, host1, size, two free offsets, 3 reserved words)
    let mut count = 0;
    while p + 16 <= free_uncached.min(size) && count < 80 {
        let w0 = r(offset + p);
        let (canary, item) = (w0 as u16, (w0 >> 16) as u16);
        if canary != 0xA5A5 {
            crate::kprintln!("[smem]   bad canary {canary:#x} at {p:#x}");
            break;
        }
        let dsize = r(offset + p + 4) as usize;
        let pads = r(offset + p + 8);
        let (pad_data, pad_hdr) = (pads as u16 as usize, (pads >> 16) as u16 as usize);
        crate::kprintln!("[smem]   item {item}: data {dsize:#x} bytes (padding {pad_data}) at {:#x}", p + 16 + pad_hdr);
        p += 16 + pad_hdr + dsize;
        count += 1;
    }
}

/// How many bytes of the apps' private partition with `host` (0x1AF000 for the audio DSP: see `survey`) are in use for uncached items.
pub fn free_uncached(offset: usize) -> u32 {
    r(offset + 12)
}

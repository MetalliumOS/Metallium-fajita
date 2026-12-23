// SPDX-License-Identifier: GPL-2.0-only
//! The SDM845's GPU (Adreno 630): the two pieces of its driver that must stay in the kernel. The driver itself (power, the GMU, the message queues, the CP and its ring) is the display
//! driver task's (`user/src/gpu/adreno.rs`); this file has
//!
//! * the GPU's SMMU: the translation of the GMU's streams (context bank 3) and of the GPU's own (bank 0) over the memory the kernel set aside for them (a task must not program the IOMMU
//!   that confines it): `IOMMU_SETUP`, device 0 and 1;
//! * the zap shader, the signed image that takes the GPU out of secure mode, loaded through the secure monitor: `COPROC_START` id 2 (the image is the secure side's to check against the
//!   device's fused keys, so it must be the phone's own: `/vendor/firmware/a630_zap.elf`; linux-firmware's is signed for development boards and is refused).
//!
//! Sources: Linux `drivers/gpu/drm/msm/adreno/a6xx_gmu.c` (`a6xx_gmu_memory_alloc`), `drivers/iommu/arm/arm-smmu`, `drivers/soc/qcom/mdt_loader.c` (`qcom_mdt_load`), `adreno_gpu.c`
//! (`adreno_zap_shader_load`). The registers sit behind clocks and power domains the power service switches on (`user/src/powerd.rs`): the task asks it first.
use super::scm::{scm, SCM_BUF, SVC_PIL};
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicUsize, Ordering};

/// The GPU's SMMU (`qcom,kgsl-iommu`).
const SMMU: usize = 0x0504_0000;
const SMMU_STLBIALL: usize = 0x60;
const SMMU_STLBGSYNC: usize = 0x70;
const SMMU_STLBGSTATUS: usize = 0x74;
/// The zap shader: a signed Qualcomm ELF (empty unless built with `FAJITA_GPU3D=1`, see `scripts/build-metallium.sh`).

/// The memory set aside for the GPU, one block, in pages from its start: the CP's ringbuffer, the scratch page after it, a drawing surface, room for the CP's microcode, the GMU's
/// message table and log, and the GMU's debug region. The task gets the whole of it as one object and finds the parts from the words in its command page.
pub const RING_PAGES: usize = 8;
pub const RING_BYTES: usize = RING_PAGES * 4096;
pub const SURFACE_PAGES: usize = 16;
pub const UCODE_PAGES: usize = 10;
pub const HFI_PAGES: usize = 4;
pub const LOG_PAGES: usize = 1;
pub const DEBUG_PAGES: usize = 7;
/// Pictures the display driver makes for the GPU to draw into and read (blur and glass work on them, and the compositor's window pictures): 256 MiB after everything else (a pane of 2.5 million pixels, the screen under the status bar, needs about 27, and a kept layer picture of that size another 10), in rows of a multiple of 64 bytes.
pub const IMAGE_PAGES: usize = 65536;
pub const SCRATCH_AT: usize = RING_PAGES;
pub const SURFACE_AT: usize = SCRATCH_AT + 1;
pub const UCODE_AT: usize = SURFACE_AT + SURFACE_PAGES;
pub const GMU_AT: usize = UCODE_AT + UCODE_PAGES;
pub const DEBUG_AT: usize = GMU_AT + HFI_PAGES + LOG_PAGES;
pub const IMAGE_AT: usize = DEBUG_AT + DEBUG_PAGES;
pub const TOTAL_PAGES: usize = IMAGE_AT + IMAGE_PAGES;
/// A second pool for the window pictures, apart from the first: taken above 4 GiB (where there is plenty), and seen by the GPU at `PIC2_IOVA` (below where the RAM starts, so no
/// address the GPU's bank maps one to one). Only the GPU touches it (the window pictures are made and read by it), so the display driver has no mapping of it.
pub const PIC2_PAGES: usize = 65536;
pub const PIC2_IOVA: usize = 0x1000_0000;
static PIC2: AtomicUsize = AtomicUsize::new(0);

/// The second picture pool (see `PIC2_PAGES`): its physical address, or `None` when no run of that size was free. Called after `prepare`.
pub fn prepare_pictures() -> Option<usize> {
    use crate::mem;
    // (2 MiB more, so that it starts on a 2 MiB block: the GPU's page table maps whole blocks, and a block shared with other memory would let the GPU reach that too)
    let n = PIC2_PAGES + 512;
    let run = mem::alloc_contig_above(n, mem::OWNER_KERNEL, 1 << 32).or_else(|| mem::alloc_contig(n, mem::OWNER_KERNEL))?;
    let pa = (run + 0x1F_FFFF) & !0x1F_FFFF;
    // (zeroed through the CPU's caches by the allocator: written out now, or a line evicted later would land on what the GPU drew)
    crate::cache::clean(pa, PIC2_PAGES * 4096);
    PIC2.store(pa, Ordering::Relaxed);
    Some(pa)
}

/// The GPU's address for physical address `a`: the second picture pool's at `PIC2_IOVA`, everything else one to one.
fn gpu_iova(a: usize) -> usize {
    let p2 = PIC2.load(Ordering::Relaxed);
    if p2 != 0 && a >= p2 && a < p2 + PIC2_PAGES * 4096 {
        PIC2_IOVA + ((a & !0x1F_FFFF) - (p2 & !0x1F_FFFF)) + (a & 0x1F_FFFF)
    } else {
        a
    }
}

static MEM: AtomicUsize = AtomicUsize::new(0);
/// Memory the GPU may also reach (the display's buffers): (physical address, length), mapped one to one in its context bank.
static EXTRA: [AtomicUsize; 8] = [const { AtomicUsize::new(0) }; 8];

/// Set the memory aside (all of it below 4 GiB, which is what the GMU addresses) and remember the display's buffers the GPU may draw into. Returns its physical address.
pub fn prepare(extra: &[(usize, usize)]) -> Option<usize> {
    use crate::{frame::phys, mem};
    let pa = mem::alloc_contig(TOTAL_PAGES, mem::OWNER_KERNEL)?;
    if (pa + TOTAL_PAGES * 4096) as u64 > 1 << 32 {
        return None;
    }
    phys::zero(pa, TOTAL_PAGES * 4096);
    crate::cache::clean(pa, TOTAL_PAGES * 4096);
    for (i, &(at, len)) in extra.iter().take(4).enumerate() {
        EXTRA[2 * i].store(at, Ordering::Relaxed);
        EXTRA[2 * i + 1].store(len, Ordering::Relaxed);
    }
    MEM.store(pa, Ordering::Relaxed);
    Some(pa)
}

fn r(pa: usize) -> u32 {
    // SAFETY: a register of the GPU's SMMU (0x0504_0000..), in the device block `map_devices` maps; the task switched the clocks and the CX domain it sits behind on first (`IOMMU_SETUP`
    // is asked for only after the power service answered). Aligned volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write: the global registers of the stream mapping and the context bank's own, named below.
    unsafe { write_volatile(pa as *mut u32, v) }
}

fn micros_wait(mut done: impl FnMut() -> bool, us: u64) -> bool {
    let start = super::counter();
    loop {
        if done() {
            return true;
        }
        if super::counter().wrapping_sub(start) > us * 19 {
            return false;
        }
    }
}

/// This SMMU does not take "bypass" (a bypass S2CR reads back as fault), so a master's streams get a stage-1 context bank (translation, 4 KiB granule,
/// 32-bit input) whose page table identity-maps the 2 MiB blocks holding the memory handed to it (`a6xx_gmu_memory_alloc` + the arm-smmu setup).
/// `streams` are (stream-match group, stream id) pairs; all of `memory` must lie in one GiB.
/// Where the GMU sees its memory (its message table, log and debug region): the 2 MiB block of the memory that holds the table, and the blocks after it, start at
/// this address in the GMU's context bank, wherever the memory really is. The GMU's M3 cannot use addresses from 0xE0000000 up (its own system region): with the
/// memory there and seen as it is, the HFI start failed every time (2026-12-22: 31 boots, all with the memory at 0xE0000000 or above failed, all below started).
/// Linux too puts the GMU's memory at fixed low addresses (0x60000000).
pub const GMU_IOVA: usize = 0x6000_0000;

/// The first 2 MiB block of the GMU's memory: `GMU_IOVA` is this block's address in the GMU's view.
pub fn gmu_block(pa: usize) -> usize {
    (pa + GMU_AT * 4096) & !0x1F_FFFF
}

fn smmu_bank(cb_index: usize, streams: &[(usize, u32)], memory: &[usize], iova_of: impl Fn(usize) -> usize) -> Result<(), &'static str> {
    use crate::{frame::phys, mem};
    let idr1 = r(SMMU + 0x24);
    let ncb = (idr1 & 0xFF) as usize;
    let page = if idr1 >> 31 != 0 { 0x10000 } else { 0x1000 };
    let numpage = 1usize << ((idr1 >> 28 & 7) + 1);
    let cb = SMMU + numpage * page + cb_index * page;
    crate::kprintln!("[gpu] SMMU IDR1 {idr1:#x}: {ncb} context banks, page {page:#x}, {numpage} global pages: context bank {cb_index} at {cb:#x}");
    if cb_index >= ncb {
        return Err("no such SMMU context bank");
    }
    // the page table: level 1 (4 entries), and a level 2 table (the 2 MiB blocks) for each GiB the memory touches
    let tables = mem::alloc_contig(5, mem::OWNER_KERNEL).ok_or("no memory for the page table")?;
    phys::zero(tables, 5 * 4096);
    let l1 = tables;
    for &addr in memory {
        // (the address the device uses for it: the same for the GPU's bank, `GMU_IOVA` and up for the GMU's)
        let va = iova_of(addr);
        // (the GPU addresses 4 GiB; the memory itself may be anywhere the 40-bit output reaches, as the second picture pool is)
        if addr >> 40 != 0 || va >> 32 != 0 {
            return Err("the memory is above 4 GiB");
        }
        let l2 = tables + 4096 * (1 + (va >> 30 & 3));
        phys::write_u64(l1 + 8 * (va >> 30 & 3), l2 as u64 | 3); // table descriptor
        // block descriptor: valid block, attribute 0, unprivileged access allowed (the masters are not privileged), inner shareable, access flag
        phys::write_u64(l2 + 8 * (va >> 21 & 511), (addr & !0x1F_FFFF) as u64 | 1 | 1 << 6 | 3 << 8 | 1 << 10);
    }
    crate::cache::clean(tables, 5 * 4096);
    // the context bank's configuration, then the stream mapping
    w(SMMU + 0x1000 + 4 * cb_index, 1 << 16); // CBAR: stage 1 translation, stage 2 bypass
    w(SMMU + 0x1800 + 4 * cb_index, 1); // CBA2R: AArch64
    w(cb + 0x30, 32 | 3 << 12 | 1 << 23); // TCR: T0SZ 32, inner shareable, non-cacheable walks, 4 KiB granule, TTBR1 off
    w(cb + 0x10, 2 | 1 << 4 | 7 << 15); // TCR2: 40-bit output, 64-bit, sign-extension bit "upstream" (else bit 31 of 0xC...... picks the disabled TTBR1)
    w(cb + 0x20, l1 as u32);
    w(cb + 0x24, (l1 >> 32) as u32);
    w(cb + 0x38, 0x44); // MAIR0: attribute 0 normal, non-cacheable
    w(cb + 0x34, 0);
    w(cb + 0x618, 0); // TLBIALL
    w(cb + 0x7F0, 0);
    w(cb, 1 << 6 | 1 << 5 | 1 << 2 | 1 << 1 | 1); // SCTLR: fault reporting, access flag, TRE, MMU on
    for &(grp, sid) in streams {
        w(SMMU + 0x800 + 4 * grp, 1 << 31 | sid); // SMR: valid, id, mask 0
        w(SMMU + 0xC00 + 4 * grp, cb_index as u32); // S2CR: translation through the context bank
    }
    w(SMMU + SMMU_STLBIALL, 0);
    w(SMMU + SMMU_STLBGSYNC, 0);
    let synced = micros_wait(|| r(SMMU + SMMU_STLBGSTATUS) & 1 == 0, 1000);
    crate::kprintln!("[gpu] SMMU: context bank {cb_index} SCTLR {:#x} TTBR0 {:#x} TCR {:#x} (sync {})", r(cb), r(cb + 0x20), r(cb + 0x30), if synced { "done" } else { "timed out" });
    Ok(())
}


/// `IOMMU_SETUP(device, op)`: device 0 is the GMU's context bank 3 (streams 4 and 5) over its message table and debug region, device 1 the GPU's bank 0 (stream 0) over the ring, the
/// microcode, the scratch and surface pages and the display's buffers. Op 0 sets it up, op 1 prints the fault state of both banks.
pub fn iommu_setup(device: u64, op: u64) -> i64 {
    use crate::syscall::{E_INVAL, E_NOSYS};
    let pa = MEM.load(Ordering::Relaxed);
    if pa == 0 {
        return E_NOSYS;
    }
    if op == 1 {
        let (idr1, idr0) = (r(SMMU + 0x24), r(SMMU + 0x20));
        let page = if idr1 >> 31 != 0 { 0x10000 } else { 0x1000 };
        let first = SMMU + (1usize << ((idr1 >> 28 & 7) + 1)) * page;
        crate::kprintln!("[gpu] SMMU: sCR0 {:#x} IDR0 {idr0:#x} GFSR {:#x} GFSYNR0 {:#x}", r(SMMU), r(SMMU + 0x48), r(SMMU + 0x50));
        for cb in [0usize, 3] {
            let c = first + cb * page;
            let (fsr, fsynr0) = (r(c + 0x58), r(c + 0x68));
            crate::kprintln!("[gpu] SMMU context bank {cb}: SCTLR {:#x} FSR {fsr:#x} FAR {:#x} FSYNR0 {fsynr0:#x}", r(c), r(c + 0x60));
            if fsr & 0xFF != 0 || fsr >> 30 != 0 {
                // (the fault in words, and which stream made it: GR1's CBFRSYNRA, by bank; for bank 3 stream 4 is the GMU's M3, 5 its DMA)
                let kind = [(1, "translation"), (2, "access flag"), (3, "permission"), (4, "external"), (5, "TLB match conflict"), (6, "TLB lock"), (7, "address size"), (8, "unsupported upstream")]
                    .iter()
                    .filter(|(b, _)| fsr >> b & 1 != 0)
                    .map(|(_, n)| *n)
                    .next()
                    .unwrap_or("other");
                let level = fsynr0 & 3;
                crate::kprintln!(
                    "[gpu] SMMU context bank {cb} fault: {kind} fault at {:#x}, a {} by the {} side, privileged {}, {}, at table level {level}; FSYNR1 {:#x}, stream {:#x}{}",
                    (r(c + 0x64) as u64) << 32 | r(c + 0x60) as u64,
                    if fsynr0 >> 4 & 1 != 0 { "write" } else { "read" },
                    if fsynr0 >> 6 & 1 != 0 { "instruction" } else { "data" },
                    fsynr0 >> 5 & 1 != 0,
                    if fsr >> 30 & 1 != 0 { "stalled" } else { "not stalled" },
                    r(c + 0x6C),
                    r(SMMU + page + 0x400 + 4 * cb) & 0xFFFF,
                    if fsr >> 31 != 0 { ", more than one fault" } else { "" }
                );
            }
        }
        return 0;
    }
    if op != 0 {
        return E_INVAL;
    }
    let res = match device {
        0 => {
            // (the GMU's memory, first and last page of each part: a part may cross a 2 MiB block), seen from `GMU_IOVA` up
            let base = gmu_block(pa);
            let (gmu_end, dbg_end) = (pa + DEBUG_AT * 4096 - 1, pa + (DEBUG_AT + DEBUG_PAGES) * 4096 - 1);
            crate::kprintln!("[gpu] SMMU: the GMU sees its memory {:#x}..{:#x} at {:#x}..", pa + GMU_AT * 4096, dbg_end + 1, GMU_IOVA + (pa + GMU_AT * 4096 - base));
            smmu_bank(3, &[(3, 4), (4, 5)], &[pa + GMU_AT * 4096, gmu_end, pa + DEBUG_AT * 4096, dbg_end], |a| GMU_IOVA + ((a & !0x1F_FFFF) - base))
        }
        1 => {
            // blocks: the ring and everything after it (to the end), then the display's buffers 2 MiB at a time and their last byte
            let mut blocks = [0usize; 512];
            let mut n = 0;
            blocks[n] = pa + UCODE_AT * 4096;
            n += 1;
            // (every 2 MiB block of the memory: the images make it more than one)
            let mut a = pa;
            // (all of it: a block list too short left the end of a larger pool out, and the GPU stopped on the first picture there)
            while a < pa + TOTAL_PAGES * 4096 && n < 200 {
                blocks[n] = a;
                n += 1;
                a += 2 << 20;
            }
            blocks[n] = pa + TOTAL_PAGES * 4096 - 1;
            n += 1;
            // (the second picture pool, every 2 MiB block and its last byte, at `PIC2_IOVA`)
            let p2 = PIC2.load(Ordering::Relaxed);
            if p2 != 0 {
                let mut a = p2;
                while a < p2 + PIC2_PAGES * 4096 && n < 400 {
                    blocks[n] = a;
                    n += 1;
                    a += 2 << 20;
                }
                blocks[n] = p2 + PIC2_PAGES * 4096 - 1;
                n += 1;
            }
            for i in 0..4 {
                let (at, len) = (EXTRA[2 * i].load(Ordering::Relaxed), EXTRA[2 * i + 1].load(Ordering::Relaxed));
                let mut a = at;
                while len != 0 && a < at + len && n < blocks.len() {
                    blocks[n] = a;
                    n += 1;
                    a += 2 << 20;
                }
                if len != 0 && n < blocks.len() {
                    blocks[n] = at + len - 1;
                    n += 1;
                }
            }
            smmu_bank(0, &[(0, 0)], &blocks[..n], gpu_iova)
        }
        _ => return E_NOSYS,
    };
    match res {
        Ok(()) => 0,
        Err(e) => {
            crate::kprintln!("[gpu] IOMMU setup for device {device}: {e}");
            crate::syscall::E_DEAD
        }
    }
}

// ---- the zap shader --------------------------------------------------------------------------------------------------------------------------

/// `COPROC_START` id 2: load the zap shader and have the secure monitor release it; the GPU may leave secure mode after it.
pub fn coproc_zap() -> i64 {
    match zap_shader() {
        Ok(()) => 0,
        Err(e) => {
            crate::kprintln!("[gpu] zap shader: {e}");
            crate::syscall::E_DEAD
        }
    }
}

const PAS_ID_GPU: u64 = 13;
/// The phone's GPU region (`/reserved-memory/gpu_region@0x8c415000`, 8 KiB, no-map): where the zap shader's code is loaded.
const ZAP_REGION: u64 = 0x8C41_5000;

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Load the zap shader the way `qcom_mdt_load` and `adreno_zap_shader_load` do: the metadata (ELF header, program headers, hash segment) to the secure
/// side, memory setup for the region, the code segment into the region, then authenticate and release it. After it the GPU may leave secure mode.
fn zap_shader() -> Result<(), &'static str> {
    super::fw_with(super::FW_ZAP, zap_load).unwrap_or(Err("no zap shader in this build"))
}

fn zap_load(fw: &[u8]) -> Result<(), &'static str> {
    use super::fdt::low_ptr;
    if fw.len() < 52 + 32 || &fw[..4] != b"\x7fELF" {
        return Err("no zap shader in this build");
    }
    let (phoff, phentsize, phnum) = (le32(fw, 0x1C) as usize, u16::from_le_bytes([fw[0x2A], fw[0x2B]]) as usize, u16::from_le_bytes([fw[0x2C], fw[0x2D]]) as usize);
    let ph = |i: usize| -> [u32; 8] {
        let mut v = [0u32; 8];
        for (k, x) in v.iter_mut().enumerate() {
            *x = le32(fw, phoff + i * phentsize + 4 * k); // type, offset, vaddr, paddr, filesz, memsz, flags, align
        }
        v
    };
    let (mut hash, mut code, mut min_addr, mut max_addr) = (None, None, u32::MAX, 0u32);
    for i in 0..phnum {
        let p = ph(i);
        if p[0] != 1 || p[6] & 0x0700_0000 == 0x0200_0000 {
            if p[6] & 0x0700_0000 == 0x0200_0000 {
                hash = Some(p); // the hash segment (QCOM_MDT_TYPE_HASH)
            }
            continue;
        }
        code = Some(p);
        min_addr = min_addr.min(p[3] & !0xFFF);
        max_addr = max_addr.max((p[3] + p[5] + 0xFFF) & !0xFFF);
    }
    let (hash, code) = (hash.ok_or("no hash segment in the zap shader")?, code.ok_or("no code segment in the zap shader")?);
    let head = ph(0)[4] as usize; // the first segment's file size: the ELF header and the program headers
    let meta_len = head + hash[4] as usize;
    if code[4] > code[5] || code[3] < min_addr || (code[3] - min_addr + code[5]) as u64 > 0x2000 || code[1] as usize + code[4] as usize > fw.len() || hash[1] as usize + hash[4] as usize > fw.len() {
        return Err("a malformed zap shader image");
    }
    crate::kprintln!("[gpu] zap shader: {} bytes; metadata {meta_len:#x} bytes, code {:#x} bytes at {:#x}, region size {:#x}", fw.len(), code[4], code[3], max_addr - min_addr);
    // the metadata into the unmanaged DRAM, byte by byte through the device window
    let buf = low_ptr(SCM_BUF) as *mut u8;
    for (i, &b) in fw[..head].iter().chain(&fw[hash[1] as usize..hash[1] as usize + hash[4] as usize]).enumerate() {
        // SAFETY: SCM_BUF..+meta_len lies in DRAM nothing else uses (checked against the memory map), mapped through the device window.
        unsafe { core::ptr::write_volatile(buf.add(i), b) };
    }
    let (e, res) = scm(SVC_PIL, 0x01, 0x82, [PAS_ID_GPU, SCM_BUF, 0, 0]); // PAS_INIT_IMAGE: ARGS(2, VAL, RW)
    crate::kprintln!("[gpu] SCM PAS_INIT_IMAGE: error {e:#x}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the zap shader's metadata");
    }
    let (e, res) = scm(SVC_PIL, 0x02, 0x3, [PAS_ID_GPU, ZAP_REGION, (max_addr - min_addr) as u64, 0]); // PAS_MEM_SETUP
    crate::kprintln!("[gpu] SCM PAS_MEM_SETUP: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the zap shader's memory");
    }
    let dst = low_ptr(ZAP_REGION + (code[3] - min_addr) as u64) as *mut u8;
    for (i, &b) in fw[code[1] as usize..code[1] as usize + code[4] as usize].iter().enumerate() {
        // SAFETY: inside the 8 KiB GPU region (size checked above), mapped through the device window.
        unsafe { core::ptr::write_volatile(dst.add(i), b) };
    }
    let (e, res) = scm(SVC_PIL, 0x05, 0x1, [PAS_ID_GPU, 0, 0, 0]); // PAS_AUTH_AND_RESET
    crate::kprintln!("[gpu] SCM PAS_AUTH_AND_RESET: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor did not authenticate the zap shader");
    }
    crate::kprintln!("[gpu] zap shader authenticated and released");
    Ok(())
}

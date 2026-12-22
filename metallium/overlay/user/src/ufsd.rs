// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's UFS flash driver. Two users: the survey task (role 27, `FAJITA_UFS_SURVEY=1`, reads only) and the block driver (`blk.rs`, `FAJITA_UFS=1`), which keeps the data partition
//! of the Metallium disk in the last 1 GiB of the phone's `userdata` partition (`open_region`): the only range that is ever written (every write command is checked against it in `scsi`).
//! The survey task, as first written: the phone's UFS flash (JESD220 host controller at 0x01D8_4000, UFS 2.1).
//! The boot loader loaded this image from UFS and leaves the controller running with the link up, so the task adopts it instead of resetting it: it checks the clock controller's status
//! words for the block first (a read of a gated block hangs the bus), prints the controller's registers, points the controller at a transfer request list of its own in the
//! DMA window and reads. This step reads only: SCSI INQUIRY, READ CAPACITY(10) and READ(10) of each logical unit's partition table. No command that writes is built anywhere in
//! this file; a writing step must come with a partition range check (PORT-PLAN.md: "write protection for every other partition").
use crate::*;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

/// Where the DMA window really is in this task (a driver task's windows are "handles": `va` says where the kernel put them).
static DMA_REAL: AtomicUsize = AtomicUsize::new(0);

const GCC_VA: usize = 0xA800_0000;
const HC_VA: usize = 0xA801_0000;
const PHY_VA: usize = 0xA805_0000;
const DMA_VA: usize = 0xA806_0000;
const DMA_PA: u64 = 0x9900_0000;

// layout of the DMA window: the transfer request list (32 slots of 32 bytes, 1 KiB aligned), the task management list, slot 0's command descriptor (command frame, response frame,
// the PRDT: 512 + 512 + 16 entries), the data buffer
const UTRL: usize = 0x0000;
const UTMRL: usize = 0x1000;
const UCD: usize = 0x2000;
const UCD_RSP: usize = UCD + 0x200;
const UCD_PRDT: usize = UCD + 0x400;
const DATA: usize = 0x4000;
const DATA_MAX: usize = 0x1_1000; // 17 blocks: 64 KiB of a request that starts inside a block

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: `base` is a window this task mapped (slots 1..4); `off` is inside its pages.
    unsafe { read_volatile(va(base + off) as *const u32) }
}
fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`.
    unsafe { write_volatile(va(base + off) as *mut u32, v) }
}
fn dma_w8(off: usize, v: u8) {
    // SAFETY: inside the mapped DMA window.
    unsafe { write_volatile((DMA_REAL.load(Ordering::Relaxed) + off) as *mut u8, v) }
}
fn dma_r8(off: usize) -> u8 {
    // SAFETY: inside the mapped DMA window.
    unsafe { read_volatile((DMA_REAL.load(Ordering::Relaxed) + off) as *const u8) }
}
/// `n` bytes between the DMA window at `off` and memory at `mem` (to the window when `write`), eight bytes at a time where the window's side is aligned.
///
/// # Safety
/// `mem` must be valid for `n` bytes and the window must contain `off..off + n`.
unsafe fn dma_copy(write: bool, off: usize, mem: *mut u8, n: usize) {
    // SAFETY: the function's own contract.
    unsafe {
        let win = (DMA_REAL.load(Ordering::Relaxed) + off) as *mut u8;
        let mut i = 0;
        while i < n && (win as usize + i) % 8 != 0 {
            if write {
                write_volatile(win.add(i), *mem.add(i));
            } else {
                *mem.add(i) = read_volatile(win.add(i));
            }
            i += 1;
        }
        while i + 8 <= n {
            if write {
                write_volatile(win.add(i) as *mut u64, core::ptr::read_unaligned(mem.add(i) as *const u64));
            } else {
                core::ptr::write_unaligned(mem.add(i) as *mut u64, read_volatile(win.add(i) as *const u64));
            }
            i += 8;
        }
        while i < n {
            if write {
                write_volatile(win.add(i), *mem.add(i));
            } else {
                *mem.add(i) = read_volatile(win.add(i));
            }
            i += 1;
        }

    }
}
fn dma_w32(off: usize, v: u32) {
    // SAFETY: inside the mapped DMA window.
    unsafe { write_volatile((DMA_REAL.load(Ordering::Relaxed) + off) as *mut u32, v) }
}
fn dma_r32(off: usize) -> u32 {
    // SAFETY: inside the mapped DMA window.
    unsafe { read_volatile((DMA_REAL.load(Ordering::Relaxed) + off) as *const u32) }
}
fn ticks_us() -> u64 {
    svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
}

/// The only blocks that may be written: up to 5 ranges (logical unit, first block, last block), empty (last < first) until `open_region` / `mark_boot_successful` set them. Range 0 is the
/// Metallium region in `userdata`; 1..=4 the blocks of the boot slot flags' partition tables (LUN 4: both headers and both entry arrays), allowed only while a flag write is under way.
static GUARD: [[AtomicU64; 3]; 5] = [const { [AtomicU64::new(0), AtomicU64::new(1), AtomicU64::new(0)] }; 5];
fn allow(i: usize, lun: u64, lo: u64, hi: u64) {
    GUARD[i][0].store(lun, Ordering::Relaxed);
    GUARD[i][1].store(lo, Ordering::Relaxed);
    GUARD[i][2].store(hi, Ordering::Relaxed);
}
fn allowed(lun: u8, lba: u64, n: u64) -> bool {
    n != 0 && GUARD.iter().any(|g| g[0].load(Ordering::Relaxed) == lun as u64 && lba >= g[1].load(Ordering::Relaxed) && lba + n - 1 <= g[2].load(Ordering::Relaxed))
}

#[derive(Debug)]
enum Fail {
    Refused,
    Timeout,
    Ocs(u32),
    Scsi(u8, u8),
}

/// One SCSI command to logical unit `lun` through the controller's slot 0: the command frame (UPIU) with the 16-byte `cdb`, the data (at most `DATA_MAX` bytes) read into the data buffer
/// when `len` is not 0 (a read fills exactly `len` bytes).
fn scsi(lun: u8, cdb: &[u8], len: usize) -> Result<(), Fail> {
    scsi_dir(lun, cdb, len, false)
}

/// As `scsi`; with `write` the `len` bytes in the data buffer go to the device. The one place a command reaches the controller, so the one place that decides what may be written:
/// only WRITE(10) to logical unit 0, inside the range `open_region` set, with the data length the command names.
fn scsi_dir(lun: u8, cdb: &[u8], len: usize, write: bool) -> Result<(), Fail> {
    assert!(len <= DATA_MAX && cdb.len() <= 16);
    match cdb[0] {
        0x12 | 0x25 | 0x28 if !write => {}
        0x2A if write && len != 0 && len % 4096 == 0 && cdb.len() >= 10 => {
            let lba = u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]) as u64;
            let n = u16::from_be_bytes([cdb[7], cdb[8]]) as u64;
            if n * 4096 != len as u64 || !allowed(lun, lba, n) {
                return Err(Fail::Refused);
            }
        }
        _ => return Err(Fail::Refused),
    }
    // the command frame: type 1 (command), flags (read), lun, tag, command set 0 (SCSI), total length of the expected data, the CDB
    for i in 0..32 {
        dma_w8(UCD + i, 0);
    }
    dma_w8(UCD, 0x01);
    dma_w8(UCD + 1, if write { 0x20 } else if len != 0 { 0x40 } else { 0 });
    dma_w8(UCD + 2, lun);
    dma_w8(UCD + 3, 1);
    for (i, b) in (len as u32).to_be_bytes().iter().enumerate() {
        dma_w8(UCD + 12 + i, *b);
    }
    for (i, b) in cdb.iter().enumerate() {
        dma_w8(UCD + 16 + i, *b);
    }
    for i in 0..32 {
        dma_w8(UCD_RSP + i, 0xEE);
    }
    // the PRDT: one entry for the data buffer
    if len != 0 {
        let pa = DMA_PA + DATA as u64;
        dma_w32(UCD_PRDT, pa as u32);
        dma_w32(UCD_PRDT + 4, (pa >> 32) as u32);
        dma_w32(UCD_PRDT + 8, 0);
        dma_w32(UCD_PRDT + 12, len as u32 - 1);
    }
    // the request descriptor of slot 0: UFS storage command (type 1), device-to-host when it reads, overall status "invalid" until the controller writes it
    dma_w32(UTRL, 0x1000_0000 | if write { 0x0200_0000 } else if len != 0 { 0x0400_0000 } else { 0 });
    dma_w32(UTRL + 4, 0);
    dma_w32(UTRL + 8, 0x0F);
    dma_w32(UTRL + 12, 0);
    let ucd = DMA_PA + UCD as u64;
    dma_w32(UTRL + 16, ucd as u32);
    dma_w32(UTRL + 20, (ucd >> 32) as u32);
    dma_w32(UTRL + 24, (0x200u32 >> 2) | ((0x200u32 >> 2) << 16)); // response length 128 dwords, offset 128 dwords
    dma_w32(UTRL + 28, (if len != 0 { 1 } else { 0 }) | (((0x400u32) >> 2) << 16)); // PRDT entries, offset 256 dwords
    wr(HC_VA, 0x58, 1); // the doorbell of slot 0
    let t0 = ticks_us();
    while rd(HC_VA, 0x58) & 1 != 0 {
        if ticks_us() - t0 > 2_000_000 {
            return Err(Fail::Timeout);
        }
    }
    let ocs = dma_r32(UTRL + 8) & 0xFF;
    if ocs != 0 {
        return Err(Fail::Ocs(ocs));
    }
    // the response frame: byte 6 the UFS response (0 target success), byte 7 the SCSI status (0 good, 2 check condition)
    let (resp, status) = (dma_r8(UCD_RSP + 6), dma_r8(UCD_RSP + 7));
    if resp != 0 || status != 0 {
        return Err(Fail::Scsi(resp, status));
    }
    Ok(())
}

fn data8(off: usize) -> u8 {
    dma_r8(DATA + off)
}
fn be32(off: usize) -> u32 {
    u32::from_be_bytes([data8(off), data8(off + 1), data8(off + 2), data8(off + 3)])
}
fn le32(off: usize) -> u32 {
    u32::from_le_bytes([data8(off), data8(off + 1), data8(off + 2), data8(off + 3)])
}
fn le64(off: usize) -> u64 {
    le32(off) as u64 | (le32(off + 4) as u64) << 32
}

fn read_blocks(lun: u8, lba: u32, count: u16, bs: usize) -> Result<(), Fail> {
    let mut cdb = [0u8; 10];
    cdb[0] = 0x28; // READ(10)
    cdb[2..6].copy_from_slice(&lba.to_be_bytes());
    cdb[7..9].copy_from_slice(&count.to_be_bytes());
    scsi(lun, &cdb, count as usize * bs)
}

fn survey_lun(lun: u8) {
    if let Err(e) = scsi(lun, &[0x12, 0, 0, 0, 36, 0], 36) {
        println!("[ufsd] LUN {lun}: INQUIRY {e:?}");
        return;
    }
    let text = |from: usize, n: usize| -> alloc::string::String { (from..from + n).map(|i| data8(i) as char).collect() };
    println!("[ufsd] LUN {lun}: {} {} rev {}", text(8, 8).trim(), text(16, 16).trim(), text(32, 4).trim());
    if let Err(e) = scsi(lun, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], 8) {
        println!("[ufsd] LUN {lun}: READ CAPACITY {e:?}");
        return;
    }
    let (last, bs) = (be32(0), be32(4) as usize);
    println!("[ufsd] LUN {lun}: {} blocks of {bs} bytes ({} MiB)", last as u64 + 1, (last as u64 + 1) * bs as u64 / (1 << 20));
    if bs == 0 || bs > 4096 || DATA_MAX / bs < 1 {
        return;
    }
    // the partition table: the header in block 1 (as for 4 KiB sectors; with 512-byte ones too), the entries from the block it names
    if let Err(e) = read_blocks(lun, 1, 1, bs) {
        println!("[ufsd] LUN {lun}: read of block 1 {e:?}");
        return;
    }
    if (0..8).map(|i| data8(i)).collect::<alloc::vec::Vec<u8>>() != b"EFI PART" {
        println!("[ufsd] LUN {lun}: no GPT header in block 1");
        return;
    }
    let (entries_lba, n, size) = (le64(72), le32(80) as usize, le32(84) as usize);
    println!("[ufsd] LUN {lun}: GPT with {n} entries of {size} bytes at block {entries_lba}");
    if size == 0 || size > 512 || n == 0 || n > 256 {
        return;
    }
    let blocks = ((n * size) + bs - 1) / bs;
    if blocks * bs > DATA_MAX {
        println!("[ufsd] LUN {lun}: partition table larger than the buffer");
        return;
    }
    if let Err(e) = read_blocks(lun, entries_lba as u32, blocks as u16, bs) {
        println!("[ufsd] LUN {lun}: read of the entries {e:?}");
        return;
    }
    for i in 0..n {
        let at = i * size;
        if (0..16).all(|k| data8(at + k) == 0) {
            continue;
        }
        let (first, lastb) = (le64(at + 32), le64(at + 40));
        let name: alloc::string::String = (0..36).map(|k| data8(at + 56 + 2 * k) as u16 | (data8(at + 57 + 2 * k) as u16) << 8).take_while(|&c| c != 0).map(|c| char::from_u32(c as u32).unwrap_or('?')).collect();
        println!("[ufsd] LUN {lun}: partition {} {name}: blocks {first}..={lastb}", i + 1);
    }
}

/// Map the controller's four windows (capability slots `slot..slot + 4`) and take over the running controller; false (and a line saying why) when it is not as the boot loader leaves it.
fn adopt(slot: u64) -> bool {
    if mem_map(slot, GCC_VA, true) != 0 || mem_map(slot + 1, HC_VA, true) != 0 || mem_map(slot + 2, PHY_VA, true) != 0 || mem_map(slot + 3, DMA_VA, true) != 0 {
        println!("[ufsd] mapping failed");
        return false;
    }
    DMA_REAL.store(va(DMA_VA), Ordering::Relaxed);
    // GCC_UFS_PHY_GDSCR 0x77004 (bit 31: the power domain is on), then the clock branches' CBCRs (bit 31: the clock is off).
    let gdsc = rd(GCC_VA, 0x004);
    let mut all_on = gdsc >> 31 != 0;
    for off in [0x010, 0x014, 0x038] {
        all_on &= rd(GCC_VA, off) >> 31 == 0;
    }
    if !all_on {
        println!("[ufsd] the controller's power domain or bus clocks are off (GDSCR {gdsc:#x}): not touching its registers");
        return false;
    }
    let (hcs, hce) = (rd(HC_VA, 0x30), rd(HC_VA, 0x34));
    println!("[ufsd] controller: VER {:#x}, CAP {:#x}, HCS {hcs:#x}, HCE {hce:#x}, UTRLBA {:#x} (the boot loader's list), UTRLRSR {}", rd(HC_VA, 0x08), rd(HC_VA, 0x00), rd(HC_VA, 0x50), rd(HC_VA, 0x60));
    // adopt the running controller: it needs to be enabled, with a device present and the request list ready, and no command in flight
    if hce & 1 == 0 || hcs & 0b11 != 0b11 || rd(HC_VA, 0x58) != 0 {
        println!("[ufsd] the controller is not in the state the boot loader leaves it (needs HCE 1, device present, list ready, doorbell empty)");
        return false;
    }
    // our own list: stop the list's run bit, point the controller at the DMA window, start it again
    wr(HC_VA, 0x60, 0);
    wr(HC_VA, 0x50, DMA_PA as u32 + UTRL as u32);
    wr(HC_VA, 0x54, (DMA_PA >> 32) as u32);
    wr(HC_VA, 0x70, DMA_PA as u32 + UTMRL as u32);
    wr(HC_VA, 0x74, (DMA_PA >> 32) as u32);
    for i in 0..0x400 {
        dma_w8(UTRL + i, 0);
    }
    wr(HC_VA, 0x20, rd(HC_VA, 0x20)); // acknowledge what the boot loader left pending
    wr(HC_VA, 0x60, 1);
    println!("[ufsd] request list moved to {:#x}, run bit {}", rd(HC_VA, 0x50), rd(HC_VA, 0x60));
    true
}

pub fn ufsd() -> ! {
    println!("[ufsd] starting (survey, read only)");
    if adopt(1) {
        for lun in 0..8u8 {
            survey_lun(lun);
        }
        println!("[ufsd] survey done");
    }
    loop {
        sleep(60_000);
    }
}

// ---- the Metallium region: all of `userdata` (LUN 0) ----

/// The smallest `userdata` the region will take over (1 GiB of 4 KiB blocks). The region is ALL of `userdata`: this phone runs no other system, and a cap of 1 GiB left a phone with 128 GB showing 1 GB.
const MIN_REGION_BLOCKS: u64 = 262_144;
const MAGIC: &[u8; 16] = b"METALLIUM-UFS-01";

static BASE: AtomicU64 = AtomicU64::new(0); // first data block (after the header block)
static NBLK: AtomicU64 = AtomicU64::new(0);

/// The block of logical unit 0 where partition `name` ends, and its first: from the partition table's entries.
fn find_partition(name: &str) -> Option<(u64, u64)> {
    find_partition_on(0, name)
}

/// The modem's radio partitions (logical unit, name), which its remote-filesystem server (modemd's rmtfs) serves to the modem: `/boot/modem_fs1`, `_fs2`, `_fsg`, `_fsc` and OnePlus'
/// `/oem/nvbk/dynamic` and `/static`. They are only ever read here (the user's rule, 2026-12-18: what the modem writes stays in RAM); no write range is ever allowed for them.
pub const RADIO_PARTS: [(u8, &str); 6] = [(5, "modemst1"), (5, "modemst2"), (5, "fsg"), (5, "fsc"), (0, "oem_dycnvbk"), (0, "oem_stanvbk")];

/// Radio partition `i`: its first block and its size in bytes (4 KiB blocks, checked on its logical unit).
pub fn radio_partition(i: usize) -> Option<(u64, usize)> {
    let (lun, name) = *RADIO_PARTS.get(i)?;
    scsi(lun, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], 8).ok()?;
    let (last_lba, bs) = (be32(0) as u64, be32(4));
    let (first, last) = find_partition_on(lun, name)?;
    if bs != 4096 || last < first || last > last_lba || last > u32::MAX as u64 || (last - first + 1) > 4096 {
        println!("[ufsd] radio partition {name}: not as expected (block size {bs}, blocks {first}..={last})");
        return None;
    }
    Some((first, ((last - first + 1) * 4096) as usize))
}

/// Read `n` (at most 16) 4 KiB blocks of radio partition `i` (first block `first` of the partition table, `nblk` blocks long) from its block `at` into `dst`. Reads only.
pub fn read_radio_blocks(i: usize, first: u64, nblk: u64, at: u64, n: usize, dst: *mut u8) -> bool {
    let Some(&(lun, _)) = RADIO_PARTS.get(i) else { return false };
    if n == 0 || n > 16 || at.checked_add(n as u64).is_none_or(|e| e > nblk) {
        return false;
    }
    let lba = first + at;
    if lba + n as u64 > u32::MAX as u64 || !with_retry(|| read_blocks(lun, lba as u32, n as u16, 4096)) {
        return false;
    }
    for k in 0..n * 4096 {
        // SAFETY: the caller's buffer holds `n` blocks.
        unsafe { *dst.add(k) = dma_r8(DATA + k) };
    }
    true
}

/// The first and last block of partition `name` on logical unit `lun`, from its partition table's entries.
fn find_partition_on(lun: u8, name: &str) -> Option<(u64, u64)> {
    read_blocks(lun, 1, 1, 4096).ok()?;
    if (0..8).map(|i| data8(i)).collect::<alloc::vec::Vec<u8>>() != b"EFI PART" {
        return None;
    }
    let (entries_lba, n, size) = (le64(72), le32(80) as usize, le32(84) as usize);
    if size == 0 || size > 512 || n == 0 || n > 256 || (n * size + 4095) / 4096 * 4096 > DATA_MAX {
        return None;
    }
    read_blocks(lun, entries_lba as u32, ((n * size + 4095) / 4096) as u16, 4096).ok()?;
    for i in 0..n {
        let at = i * size;
        let got: alloc::string::String = (0..36).map(|k| data8(at + 56 + 2 * k) as u16 | (data8(at + 57 + 2 * k) as u16) << 8).take_while(|&c| c != 0).map(|c| char::from_u32(c as u32).unwrap_or('?')).collect();
        if got == name {
            return Some((le64(at + 32), le64(at + 40)));
        }
    }
    None
}

/// Take over the controller (capability slots `slot..slot + 4`) and find the Metallium region at the end of `userdata`; the number of 512-byte sectors it offers, or None when anything
/// is not as expected (then nothing is ever written). A region that does not carry the Metallium header is made first: the header block is written and the first 64 KiB after it are
/// zeroed, so the store above finds a blank volume (this is what happens to the tail of whatever the partition held before, once).
pub fn open_region(slot: u64) -> Option<u64> {
    if !adopt(slot) {
        return None;
    }
    // block size 4096 and the capacity, from the device
    scsi(0, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0], 8).ok()?;
    let (last_lba, bs) = (be32(0) as u64, be32(4));
    let (first, last) = find_partition("userdata")?;
    if bs != 4096 || last > last_lba || last < first || (last - first + 1) < MIN_REGION_BLOCKS {
        println!("[ufsd] userdata is not what the region needs (block size {bs}, blocks {first}..={last}): nothing will be written");
        return None;
    }
    let region_blocks = last - first + 1;
    let lo = first;
    if lo > u32::MAX as u64 || last > u32::MAX as u64 {
        return None;
    }
    allow(0, 0, lo, last);
    read_blocks(0, lo as u32, 1, 4096).ok()?;
    // `FAJITA_UFS_WIPE=1` (a debugging build, for ONE boot: it wipes on every boot): the region counts as not made, so the store above (accounts, files) starts blank
    let stored = (0..8).fold(0u64, |a, i| a | (data8(16 + i) as u64) << (8 * i));
    let mine = (0..16).all(|i| data8(i) == MAGIC[i]) && stored == region_blocks && option_env!("FAJITA_UFS_WIPE").is_none();
    if !mine {
        println!("[ufsd] the end of userdata (blocks {lo}..={last}) is not a Metallium region yet: making it");
        for i in 0..4096 {
            dma_w8(DATA + i, 0);
        }
        for i in 0..4096 * 16 {
            dma_w8(DATA + i, 0);
        }
        // zeros first (the first 16 blocks after the header), then the header, so a crash in between leaves no header
        if scsi_dir(0, &write10(lo + 1, 16), 4096 * 16, true).is_err() {
            return None;
        }
        for (i, b) in MAGIC.iter().enumerate() {
            dma_w8(DATA + i, *b);
        }
        for (i, b) in region_blocks.to_le_bytes().iter().enumerate() {
            dma_w8(DATA + 16 + i, *b);
        }
        if scsi_dir(0, &write10(lo, 1), 4096, true).is_err() {
            return None;
        }
    }
    BASE.store(lo + 1, Ordering::Relaxed);
    NBLK.store(region_blocks - 1, Ordering::Relaxed);
    println!("[ufsd] Metallium region: blocks {lo}..={last} of userdata ({} MiB), {}", region_blocks * 4 / 1024, if mine { "found" } else { "made" });
    mark_boot_successful();
    Some((region_blocks - 1) * 8)
}

fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { (c >> 1) ^ 0xEDB8_8320 } else { c >> 1 };
        }
    }
    !c
}

/// `bytes` (whole blocks) from block `lba` of `lun` into a vector.
fn read_vec(lun: u8, lba: u64, nblk: usize) -> Option<alloc::vec::Vec<u8>> {
    if nblk == 0 || nblk * 4096 > DATA_MAX || !with_retry(|| read_blocks(lun, lba as u32, nblk as u16, 4096)) {
        return None;
    }
    Some((0..nblk * 4096).map(data8).collect())
}

fn write_vec(lun: u8, lba: u64, bytes: &[u8]) -> bool {
    for (i, b) in bytes.iter().enumerate() {
        dma_w8(DATA + i, *b);
    }
    with_retry(|| scsi_dir(lun, &write10(lba, (bytes.len() / 4096) as u16), bytes.len(), true))
}

fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
}
fn u64_at(b: &[u8], o: usize) -> u64 {
    u32_at(b, o) as u64 | (u32_at(b, o + 4) as u64) << 32
}

/// One side of a GUID partition table on LUN 4: its header block and its array of entries.
struct Gpt {
    hdr_lba: u64,
    hdr: alloc::vec::Vec<u8>,
    ent_lba: u64,
    ent: alloc::vec::Vec<u8>,
    n: usize,
    size: usize,
}

fn load_gpt(hdr_lba: u64) -> Option<Gpt> {
    let hdr = read_vec(4, hdr_lba, 1)?;
    if &hdr[0..8] != b"EFI PART" || u32_at(&hdr, 12) != 92 {
        return None;
    }
    let mut h = hdr[..92].to_vec();
    h[16..20].fill(0);
    if crc32(&h) != u32_at(&hdr, 16) {
        return None;
    }
    let (ent_lba, n, size) = (u64_at(&hdr, 72), u32_at(&hdr, 80) as usize, u32_at(&hdr, 84) as usize);
    if size != 128 || n == 0 || n > 128 {
        return None;
    }
    let blocks = (n * size + 4095) / 4096;
    let mut ent = read_vec(4, ent_lba, blocks)?;
    ent.truncate(n * size);
    if crc32(&ent) != u32_at(&hdr, 88) {
        return None;
    }
    Some(Gpt { hdr_lba, hdr, ent_lba, ent, n, size })
}

impl Gpt {
    fn find(&self, name: &str) -> Option<usize> {
        (0..self.n).find(|&i| {
            let at = i * self.size;
            let got: alloc::string::String = (0..36).map(|k| self.ent[at + 56 + 2 * k] as u16 | (self.ent[at + 57 + 2 * k] as u16) << 8).take_while(|&c| c != 0).map(|c| char::from_u32(c as u32).unwrap_or('?')).collect();
            got == name
        })
    }
    /// The slot flags: byte 6 of the 8-byte attributes (bits 48..63): priority 0..1, active 2, retries 3..5, successful 6, unbootable 7.
    fn flags(&self, i: usize) -> u8 {
        self.ent[i * self.size + 48 + 6]
    }
    /// Fix the checksums after a change to `ent` and put the whole table (entries, then header) on the flash.
    fn store(&mut self) -> bool {
        let crc = crc32(&self.ent);
        self.hdr[88..92].copy_from_slice(&crc.to_le_bytes());
        self.hdr[16..20].fill(0);
        let hc = crc32(&self.hdr[..92]);
        self.hdr[16..20].copy_from_slice(&hc.to_le_bytes());
        let mut e = self.ent.clone();
        e.resize((self.n * self.size + 4095) / 4096 * 4096, 0);
        // (the padding after the entries was whatever it was: keep it)
        let Some(old) = read_vec(4, self.ent_lba, e.len() / 4096) else { return false };
        e[self.n * self.size..].copy_from_slice(&old[self.n * self.size..]);
        write_vec(4, self.ent_lba, &e) && write_vec(4, self.hdr_lba, &self.hdr)
    }
}

/// Mark the running boot slot (A: the one the flash script writes) as having booted successfully: the "successful" bit in its partition entry's attributes, in both copies of the partition
/// table of LUN 4, checksums included; without it the boot loader counts down the slot's tries and ends in fastboot after about seven starts. Only when the slot is the active one, both
/// tables are valid and agree, and the bit is not set yet. With `FAJITA_UFS_MARK` unset only reports. The only writes outside the Metallium region, and only to those four ranges.
fn mark_boot_successful() {
    let Some(mut p) = load_gpt(1) else { return println!("[ufsd] slot flags: the primary partition table of LUN 4 is not valid: leaving it") };
    let Some(mut b) = load_gpt(u64_at(&p.hdr, 32)) else { return println!("[ufsd] slot flags: the backup partition table of LUN 4 is not valid: leaving it") };
    let (Some(a), Some(bb)) = (p.find("boot_a"), p.find("boot_b")) else { return println!("[ufsd] slot flags: no boot_a / boot_b") };
    println!("[ufsd] slot flags: boot_a {:#04x}, boot_b {:#04x} (active 0x04, successful 0x40, unbootable 0x80, retries 0x38, priority 0x03); backup table: boot_a {:#04x}", p.flags(a), p.flags(bb), b.find("boot_a").map_or(0xFF, |i| b.flags(i)));
    if p.ent != b.ent || p.ent_lba == b.ent_lba || u64_at(&b.hdr, 32) != 1 || u64_at(&b.hdr, 24) != p.hdr_lba.max(u64_at(&p.hdr, 32)) {
        return println!("[ufsd] slot flags: the two tables differ: leaving them");
    }
    let f = p.flags(a);
    if f & 0x04 == 0 || f & 0x80 != 0 {
        return println!("[ufsd] slot flags: boot_a is not the active, bootable slot: leaving it");
    }
    if f & 0x40 != 0 {
        return println!("[ufsd] slot flags: boot_a is already marked successful");
    }
    if option_env!("FAJITA_UFS_MARK").is_none() {
        return println!("[ufsd] slot flags: would set boot_a's successful bit (FAJITA_UFS_MARK is not set: not writing)");
    }
    // the four ranges, for the writes below only
    let eb = ((p.n * p.size + 4095) / 4096) as u64;
    allow(1, 4, b.ent_lba, b.ent_lba + eb - 1);
    allow(2, 4, b.hdr_lba, b.hdr_lba);
    allow(3, 4, p.ent_lba, p.ent_lba + eb - 1);
    allow(4, 4, p.hdr_lba, p.hdr_lba);
    for t in [&mut p, &mut b] {
        t.ent[a * t.size + 48 + 6] |= 0x40;
    }
    // the backup first: if this is interrupted, the primary still has the old, valid table
    let ok = b.store() && p.store();
    for i in 1..5 {
        allow(i, 0, 1, 0);
    }
    let again = load_gpt(1).zip(load_gpt(u64_at(&p.hdr, 32)));
    match again {
        Some((p2, b2)) if ok && p2.find("boot_a").map_or(false, |i| p2.flags(i) & 0x40 != 0) && b2.find("boot_a").map_or(false, |i| b2.flags(i) & 0x40 != 0) => {
            println!("[ufsd] slot flags: boot_a marked successful (read back from both tables, checksums good)")
        }
        _ => println!("[ufsd] slot flags: the write FAILED or did not read back (ok {ok}): the tables need a look"),
    }
}

/// "Restart into the boot loader" without the buttons: mark both boot slots as used up (unbootable, no tries left, not successful), the state the boot loader itself leaves them in after
/// a slot failed to start every time; with no slot to start it enters fastboot on its own. `fastboot set_active a` (scripts/boot-ram.sh does it) makes slot A bootable again. Same checks and
/// the same four ranges as `mark_boot_successful`; only with `FAJITA_UFS_MARK` set. True when both slots read back as unbootable from both tables.
pub fn slots_to_fastboot() -> bool {
    let Some(mut p) = load_gpt(1) else { println!("[ufsd] boot loader request: the primary partition table of LUN 4 is not valid: leaving it"); return false };
    let Some(mut b) = load_gpt(u64_at(&p.hdr, 32)) else { println!("[ufsd] boot loader request: the backup partition table of LUN 4 is not valid: leaving it"); return false };
    let (Some(a), Some(bb)) = (p.find("boot_a"), p.find("boot_b")) else { println!("[ufsd] boot loader request: no boot_a / boot_b"); return false };
    if p.ent != b.ent || p.ent_lba == b.ent_lba || u64_at(&b.hdr, 32) != 1 || u64_at(&b.hdr, 24) != p.hdr_lba.max(u64_at(&p.hdr, 32)) {
        println!("[ufsd] boot loader request: the two tables differ: leaving them");
        return false;
    }
    if option_env!("FAJITA_UFS_MARK").is_none() {
        println!("[ufsd] boot loader request: would mark boot_a and boot_b unbootable (FAJITA_UFS_MARK is not set: not writing)");
        return false;
    }
    println!("[ufsd] boot loader request: boot_a {:#04x}, boot_b {:#04x} -> unbootable", p.flags(a), p.flags(bb));
    let eb = ((p.n * p.size + 4095) / 4096) as u64;
    allow(1, 4, b.ent_lba, b.ent_lba + eb - 1);
    allow(2, 4, b.hdr_lba, b.hdr_lba);
    allow(3, 4, p.ent_lba, p.ent_lba + eb - 1);
    allow(4, 4, p.hdr_lba, p.hdr_lba);
    for t in [&mut p, &mut b] {
        for i in [a, bb] {
            let f = &mut t.ent[i * t.size + 48 + 6];
            *f = (*f & !0x78) | 0x80; // successful and the retry count cleared, unbootable set (priority and active as they were)
        }
    }
    let ok = b.store() && p.store();
    for i in 1..5 {
        allow(i, 0, 1, 0);
    }
    let good = |t: &Gpt| [("boot_a"), ("boot_b")].iter().all(|n| t.find(n).map_or(false, |i| t.flags(i) & 0x80 != 0 && t.flags(i) & 0x78 == 0));
    match load_gpt(1).zip(load_gpt(u64_at(&p.hdr, 32))) {
        Some((p2, b2)) if ok && good(&p2) && good(&b2) => {
            println!("[ufsd] boot loader request: both slots unbootable (read back from both tables): the next start ends in fastboot");
            true
        }
        _ => {
            println!("[ufsd] boot loader request: the write FAILED or did not read back (ok {ok}): the tables need a look");
            false
        }
    }
}

/// WRITE(10) with FUA (the data is on the flash when the command is done, so a flush has nothing left to do).
fn write10(lba: u64, count: u16) -> [u8; 10] {
    let mut cdb = [0u8; 10];
    cdb[0] = 0x2A;
    cdb[1] = 0x08;
    cdb[2..6].copy_from_slice(&(lba as u32).to_be_bytes());
    cdb[7..9].copy_from_slice(&count.to_be_bytes());
    cdb
}

fn with_retry(mut f: impl FnMut() -> Result<(), Fail>) -> bool {
    for _ in 0..3 {
        match f() {
            Ok(()) => return true,
            Err(Fail::Refused) | Err(Fail::Timeout) => return false,
            Err(e) => println!("[ufsd] retry after {e:?}"),
        }
    }
    false
}

/// `len` bytes at byte `off` of the region's data (in 512-byte units' worth of bytes) to or from `mine` (at least `len` bytes); partial blocks at the ends of a write are read first.
pub fn transfer(write: bool, off: u64, mine: *mut u8, len: usize) -> bool {
    let (base, nblk) = (BASE.load(Ordering::Relaxed), NBLK.load(Ordering::Relaxed));
    if base == 0 || len == 0 || off.checked_add(len as u64).map_or(true, |e| e > nblk * 4096) {
        return false;
    }
    let (mut off, mut done) = (off, 0usize);
    while done < len {
        let (blk, inb) = (off / 4096, (off % 4096) as usize);
        let span = (len - done).min(16 * 4096 - inb);
        let n = (inb + span + 4095) / 4096;
        let lba = base + blk;
        let partial = write && (inb != 0 || (inb + span) % 4096 != 0);
        if !write || partial {
            if !with_retry(|| read_blocks(0, lba as u32, n as u16, 4096)) {
                return false;
            }
        }
        // (eight bytes at a time: a volatile access of one byte each cost about 100 ns on this uncached window, 3 MB/s for the whole disk)
        // SAFETY: `mine` has `len` bytes (the caller's buffer) and `done + span <= len`; the DMA window holds `DATA + inb + span` bytes.
        unsafe { dma_copy(write, DATA + inb, mine.add(done), span) };
        if write && !with_retry(|| scsi_dir(0, &write10(lba, n as u16), n * 4096, true)) {
            return false;
        }
        off += span as u64;
        done += span;
    }
    true
}

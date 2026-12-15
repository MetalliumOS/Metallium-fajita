// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's storage task (role 27, `FAJITA_UFS=1`): the phone's UFS flash (JESD220 host controller at 0x01D8_4000, UFS 2.1).
//! The boot loader loaded this image from UFS and leaves the controller running with the link up, so the task adopts it instead of resetting it: it checks the clock controller's status
//! words for the block first (a read of a gated block hangs the bus), prints the controller's registers, points the controller at a transfer request list of its own in the
//! DMA window and reads. This step reads only: SCSI INQUIRY, READ CAPACITY(10) and READ(10) of each logical unit's partition table. No command that writes is built anywhere in
//! this file; a writing step must come with a partition range check (PORT-PLAN.md: "write protection for every other partition").
use crate::*;
use core::ptr::{read_volatile, write_volatile};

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
const DATA_MAX: usize = 0x1_0000;

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: `base` is a window this task mapped (slots 1..4); `off` is inside its pages.
    unsafe { read_volatile((base + off) as *const u32) }
}
fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}
fn dma_w8(off: usize, v: u8) {
    // SAFETY: inside the mapped DMA window.
    unsafe { write_volatile((DMA_VA + off) as *mut u8, v) }
}
fn dma_r8(off: usize) -> u8 {
    // SAFETY: inside the mapped DMA window.
    unsafe { read_volatile((DMA_VA + off) as *const u8) }
}
fn dma_w32(off: usize, v: u32) {
    wr(DMA_VA, off, v)
}
fn dma_r32(off: usize) -> u32 {
    rd(DMA_VA, off)
}
fn ticks_us() -> u64 {
    svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
}

#[derive(Debug)]
enum Fail {
    Timeout,
    Ocs(u32),
    Scsi(u8, u8),
}

/// One SCSI command to logical unit `lun` through the controller's slot 0: the command frame (UPIU) with the 16-byte `cdb`, the data (at most `DATA_MAX` bytes) read into the data buffer
/// when `len` is not 0 (a read fills exactly `len` bytes).
fn scsi(lun: u8, cdb: &[u8], len: usize) -> Result<(), Fail> {
    debug_assert!(len <= DATA_MAX && cdb.len() <= 16);
    // the command frame: type 1 (command), flags (read), lun, tag, command set 0 (SCSI), total length of the expected data, the CDB
    for i in 0..32 {
        dma_w8(UCD + i, 0);
    }
    dma_w8(UCD, 0x01);
    dma_w8(UCD + 1, if len != 0 { 0x40 } else { 0 });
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
    dma_w32(UTRL, 0x1000_0000 | if len != 0 { 0x0400_0000 } else { 0 });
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

pub fn ufsd() -> ! {
    println!("[ufsd] starting (read only)");
    if mem_map(1, GCC_VA, true) != 0 || mem_map(2, HC_VA, true) != 0 || mem_map(3, PHY_VA, true) != 0 || mem_map(4, DMA_VA, true) != 0 {
        println!("[ufsd] mapping failed");
        exit(1)
    }
    // GCC_UFS_PHY_GDSCR 0x77004 (bit 31: the power domain is on), then the clock branches' CBCRs (bit 31: the clock is off).
    let gdsc = rd(GCC_VA, 0x004);
    let mut all_on = gdsc >> 31 != 0;
    for off in [0x010, 0x014, 0x038] {
        all_on &= rd(GCC_VA, off) >> 31 == 0;
    }
    if !all_on {
        println!("[ufsd] the controller's power domain or bus clocks are off (GDSCR {gdsc:#x}): not touching its registers");
        loop {
            sleep(60_000);
        }
    }
    let (hcs, hce) = (rd(HC_VA, 0x30), rd(HC_VA, 0x34));
    println!("[ufsd] controller: VER {:#x}, CAP {:#x}, HCS {hcs:#x}, HCE {hce:#x}, UTRLBA {:#x} (the boot loader's list), UTRLRSR {}", rd(HC_VA, 0x08), rd(HC_VA, 0x00), rd(HC_VA, 0x50), rd(HC_VA, 0x60));
    // adopt the running controller: it needs to be enabled, with a device present and the request list ready, and no command in flight
    if hce & 1 == 0 || hcs & 0b11 != 0b11 || rd(HC_VA, 0x58) != 0 {
        println!("[ufsd] the controller is not in the state the boot loader leaves it (needs HCE 1, device present, list ready, doorbell empty): stopping here");
        loop {
            sleep(60_000);
        }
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
    for lun in 0..8u8 {
        survey_lun(lun);
    }
    println!("[ufsd] survey done");
    loop {
        sleep(60_000);
    }
}

// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's block device (role 4): a RAM disk. The kernel copied the boot image's initrd (a Metallium-OS disk image) into RAM and hands
//! it over in slot 1; requests are copies between it and the caller's own buffer (slots 3..5), through the request rings (`dring`, as the general
//! tree's driver) or the older one-request calls. Nothing is persistent: the phone's UFS storage holds Android and its data, and this port does not
//! touch it (see PORT-PLAN.md). A ring request is done when it is taken (the copy is the whole job), so a flush has nothing to wait for.
use crate::dring::{status, Next, Push, Server};
use crate::*;

const BUF_VA: usize = 0x8022_0000; // the three clients' buffers (rofs, lfs, client), `BUF_STRIDE` apart
/// Pages between one client's buffer and the next: 16 of data and the page of its request rings (`kernel/src/obj.rs`, `BLK_BUF_PAGES`).
const BUF_STRIDE: usize = 17 * 0x1000;

fn buf_for(sender: u64) -> Option<usize> {
    match sender {
        5 => Some(0), // rofs-server
        6 => Some(1), // lfs-server
        0 => Some(2), // test client
        _ => None,
    }
}

/// From the modem task (role 25) only, board requests for its remote-filesystem server (modemd's rmtfs), reads only:
/// - `[BLK_RADIO_WINDOW, 0, slot]`: a 64 KiB window shared with the caller (read-only for it) is put in its capability slot `slot`; reply `[status, bytes, 0]`.
/// - `[BLK_RADIO_READ, i, block << 8 | n]`: `n` (1..=16) 4 KiB blocks of radio partition `i` (`ufsd::RADIO_PARTS`) from its block `block` into the window; reply
///   `[status, bytes, partition bytes]` (with `n` 0 only the partition's size is answered).
/// Status: 0 done, 1 not allowed, 2 no flash or the partition is not readable, 3 a bad request, 4 the grant was refused, 5 no memory.
const BLK_RADIO_WINDOW: u64 = 0xF0A6_0002;
const BLK_RADIO_READ: u64 = 0xF0A6_0003;
const ROLE_MODEM: u64 = 25;
const RADIO_VA: usize = 0xB000_0000; // the window as this driver maps it
const RADIO_WINDOW_PAGES: u64 = 16;
const SYS_CAP_GRANT: u64 = 5;
const SYS_SHM_CREATE: u64 = 37;

/// From the kernel only (its messages carry `KERNEL_SENDER`; a task's carry its own number): mark both boot slots unbootable, so the next start ends in fastboot.
const BLK_BOOTLOADER: u64 = 0xB007_0001;
const KERNEL_SENDER: u64 = 0xFFFF;

pub fn blk_driver() -> ! {
    println!("[blk] driver starting (RAM disk)");
    const RAMDISK_VA: usize = 0xBC00_0000; // large shared-memory window: the disk is several MiB
    if mem_map(1, RAMDISK_VA, true) != 0 {
        println!("[blk] cannot map the RAM disk");
        exit(1)
    }
    let (s1, _, pages, _) = cap_info(1);
    if s1 != 0 {
        println!("[blk] cap_info failed");
        exit(1)
    }
    for i in 0..3 {
        if mem_map(3 + i as u64, BUF_VA + i * BUF_STRIDE, true) != 0 {
            println!("[blk] buffer mapping failed");
            exit(1)
        }
    }
    let ram_sectors = pages * 8;
    // `FAJITA_UFS=1`: the data partition (from `lfs_base` on) lives on the phone's flash (`ufsd::open_region`); the system partition stays on the RAM disk. If the flash cannot be used the whole
    // disk stays in RAM, as without the flag.
    // (the system partition is as big as its image: where the data partition starts is in the disk's first sector, `tools/mkdisk.py`)
    // SAFETY: the RAM disk is mapped and at least a sector long when `ram_sectors` is not 0.
    let written = if ram_sectors > 0 { u64::from_le(unsafe { core::ptr::read_unaligned((va(RAMDISK_VA) + 48) as *const u64) }) } else { 0 };
    let lfs_base: u64 = if (17408..1 << 32).contains(&written) { written } else { 17408 };
    let flash_open = if option_env!("FAJITA_UFS").is_some() && ram_sectors > lfs_base { crate::ufsd::open_region(8) } else { None };
    // `FAJITA_RAM_DATA=1` (tests of a first boot): the flash is open (the boot loader request, the radio partitions) but the data partition is the RAM disk's, blank:
    // the phone's own is neither read nor written
    let flash_sectors = flash_open.filter(|_| option_env!("FAJITA_RAM_DATA").is_none());
    if flash_open.is_some() && flash_sectors.is_none() {
        println!("[blk] FAJITA_RAM_DATA: the flash is open, but the data partition is the RAM disk's (the phone's is not touched)");
    }
    let sectors = match flash_sectors {
        Some(n) => lfs_base + n,
        None => ram_sectors,
    };
    let disk = va(RAMDISK_VA) as *mut u8;
    if flash_sectors.is_some() {
        println!("[blk] system on the RAM disk, data partition on the flash: {sectors} sectors ({} KiB), persistent", sectors / 2);
    } else {
        println!("[blk] RAM disk ready: {sectors} sectors ({} KiB), not persistent", sectors / 2);
    }

    let mut srv: [Option<Server>; 3] = [None, None, None];
    // the radio partitions (first block, blocks) once looked up, and the window shared with the modem task
    let mut radio: [Option<(u64, u64)>; 6] = [None; 6];
    let mut window: Option<u64> = None;
    let instance = fresh_instance();
    // the copy of one request (always succeeds: RAM)
    let io = |write: bool, sector: u64, nsec: u64, mine: *mut u8| -> bool {
        if flash_sectors.is_some() {
            if sector >= lfs_base {
                return crate::ufsd::transfer(write, (sector - lfs_base) * 512, mine, nsec as usize * 512);
            }
            if sector + nsec > lfs_base {
                return false; // (a request across the line between the two)
            }
        }
        // SAFETY: the callers checked `sector + nsec <= sectors`, so the bytes lie inside the RAM disk; `mine` is inside the client's own buffer.
        let (dev, n) = (unsafe { disk.add(sector as usize * 512) }, nsec as usize * 512);
        unsafe {
            if write {
                core::ptr::copy_nonoverlapping(mine, dev, n)
            } else {
                core::ptr::copy_nonoverlapping(dev, mine, n)
            }
        }
        true
    };
    loop {
        // the requests in the clients' rings: each is answered at once (a client whose completion ring is full is left until it takes some)
        let mut worked = true;
        while worked {
            worked = false;
            for c in 0..3 {
                let Some(s) = srv[c].as_mut() else { continue };
                match s.cq.space() {
                    None => {
                        // the client's consumer index is corrupt (it rewrote its ring): drop it, or the loop would wait for it for ever; it attaches again
                        srv[c] = None;
                        continue;
                    }
                    Some(0) => continue,
                    Some(_) => {}
                }
                match s.take() {
                    Next::Empty => {}
                    Next::Corrupt => {
                        println!("[blk] client {c}'s ring is corrupt: reading it again from what it published");
                        srv[c] = unsafe { Server::open(ring_page(c), proto::blk::RING_CLASS, c as u16) }.ok();
                    }
                    Next::Request(t) => {
                        let e = t.entry;
                        let write = e.op == proto::blk::OP_WRITE;
                        let flush = e.op == proto::blk::OP_FLUSH;
                        let st = if e.op != proto::blk::OP_READ && !write && !flush {
                            status::BAD_OP
                        } else if e.buf != 0 {
                            status::BAD_BUF
                        } else if flush {
                            if e.arg != 0 || e.offset != 0 || e.len != 0 { status::BAD_RANGE } else { status::OK } //
                        } else if e.len == 0 || e.len % 512 != 0 || e.span(proto::blk::DATA_BYTES).is_none() || e.arg.saturating_add(e.len as u64 / 512) > sectors {
                            status::BAD_RANGE
                        } else if io(write, e.arg, e.len as u64 / 512, (va(BUF_VA + c * BUF_STRIDE) + e.offset as usize) as *mut u8) {
                            status::OK
                        } else {
                            status::IO
                        };
                        let done = e.done(st, if st == status::OK { e.len } else { 0 });
                        match s.cq.push(&done) {
                            Push::Done { wake } => {
                                if wake {
                                    wake_word(s.cq.index_addr(), 1);
                                }
                            }
                            _ => srv[c] = None, // (space was checked: a corrupt ring; the client attaches again)
                        }
                        worked = true;
                    }
                }
            }
        }
        // before sleeping: tell every ring so, and look once more
        let mut ok = true;
        for s in srv.iter_mut().flatten() {
            ok &= s.sq.prepare_wait();
        }
        if !ok {
            continue;
        }
        let m = recv(0);
        match m.w[0] {
            BLK_KICK => {
                // a plain message: the sender's ring has requests, or is new
                if let Some(c) = buf_for(m.sender) {
                    if srv[c].is_none() {
                        srv[c] = unsafe { Server::open(ring_page(c), proto::blk::RING_CLASS, c as u16) }.ok();
                    }
                }
                if m.is_call {
                    reply([0, 0, 0]);
                }
            }
            BLK_ATTACH if m.w[1] != proto::blk::VERSION as u64 => {
                reply([proto::blk::ATTACH_VERSION, 0, proto::blk::VERSION as u64]);
            }
            BLK_ATTACH => match buf_for(m.sender) {
                Some(c) => {
                    if srv[c].is_none() {
                        srv[c] = unsafe { Server::open(ring_page(c), proto::blk::RING_CLASS, c as u16) }.ok();
                    }
                    reply([0, instance, proto::blk::VERSION as u64]);
                }
                None => {
                    reply([1, 0, 0]);
                }
            },
            BLK_READ | BLK_WRITE => {
                let (sector, nsec) = (m.w[1], m.w[2]);
                if nsec == 0 || nsec > 8 || sector.saturating_add(nsec) > sectors {
                    reply([1, 0, 0]);
                    continue;
                }
                let Some(c) = buf_for(m.sender) else {
                    reply([1, 0, 0]);
                    continue;
                };
                if io(m.w[0] == BLK_WRITE, sector, nsec, va(BUF_VA + c * BUF_STRIDE) as *mut u8) {
                    reply([0, nsec * 512, 0]);
                } else {
                    reply([1, 0, 0]); // (a failed flash transfer)
                }
            }
            BLK_BOOTLOADER if m.sender == KERNEL_SENDER => {
                if flash_open.is_some() {
                    crate::ufsd::slots_to_fastboot();
                } else {
                    println!("[blk] boot loader request: this run has no flash storage open: nothing to mark");
                }
            }
            BLK_INFO => {
                reply([sectors, 0, 0]);
            }
            BLK_RADIO_WINDOW | BLK_RADIO_READ => {
                if sysinfo_at(3, m.sender)[5] != ROLE_MODEM {
                    reply([1, 0, 0]);
                    continue;
                }
                if flash_open.is_none() {
                    reply([2, 0, 0]);
                    continue;
                }
                if window.is_none() {
                    let shm = svc(SYS_SHM_CREATE, RADIO_WINDOW_PAGES, 0, 0, 0, 0)[0] as i64;
                    let mapped = if shm < 0 { -1 } else { mem_map(shm as u64, RADIO_VA, true) as i64 };
                    if shm < 0 || mapped != 0 {
                        println!("[blk] radio window: shared memory {shm}, map {mapped}");
                        reply([5, 0, 0]);
                        continue;
                    }
                    window = Some(shm as u64);
                }
                let shm = window.unwrap_or(0);
                if m.w[0] == BLK_RADIO_WINDOW {
                    let slot = m.w[2];
                    if slot >= 32 || slot == 15 {
                        reply([3, 0, 0]);
                    } else if svc(SYS_CAP_GRANT, shm, m.sender, R_MAP, slot + 1, 0)[0] as i64 >= 0 {
                        reply([0, RADIO_WINDOW_PAGES * 4096, 0]);
                    } else {
                        reply([4, 0, 0]);
                    }
                    continue;
                }
                let (i, block, n) = (m.w[1] as usize, m.w[2] >> 8, (m.w[2] & 0xFF) as usize);
                if i >= radio.len() || n > 16 {
                    reply([3, 0, 0]);
                    continue;
                }
                if radio[i].is_none() {
                    radio[i] = crate::ufsd::radio_partition(i).map(|(first, len)| (first, len as u64 / 4096));
                    if let Some((first, nblk)) = radio[i] {
                        println!("[blk] radio partition {}: blocks {first}+{nblk}, served read-only to the modem", crate::ufsd::RADIO_PARTS[i].1);
                    }
                }
                let Some((first, nblk)) = radio[i] else {
                    reply([2, 0, 0]);
                    continue;
                };
                if n == 0 {
                    reply([0, 0, nblk * 4096]);
                } else if crate::ufsd::read_radio_blocks(i, first, nblk, block, n, va(RADIO_VA) as *mut u8) {
                    reply([0, n as u64 * 4096, nblk * 4096]);
                } else {
                    reply([2, 0, nblk * 4096]);
                }
            }
            _ => {
                reply([1, 0, 0]); // (no fault-injection tools on this driver)
            }
        }
    }
}

/// A client's request-ring page: the last page of its buffer object.
fn ring_page(c: usize) -> *mut u8 {
    (va(BUF_VA + c * BUF_STRIDE) + 16 * 0x1000) as *mut u8
}

/// A number that differs between one start of the driver and the next: what `BLK_ATTACH` tells a client, so that it can tell a restart from a slow device.
fn fresh_instance() -> u64 {
    let c: u64;
    // SAFETY: the EL0-readable virtual counter; only the output register is written.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c) };
    (ticks() << 40) ^ c ^ 1
}

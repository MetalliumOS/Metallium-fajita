// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's block device (role 4): a RAM disk. The kernel copied the boot image's initrd (a Metallium-OS disk image) into RAM and hands
//! it over in slot 1; requests are copies between it and the caller's own buffer (slots 3..5). Nothing is persistent: the phone's UFS storage
//! holds Android and its data, and this port does not touch it (see PORT-PLAN.md).
use metallium_driver_rt::*;

const RAMDISK_VA: usize = 0xBC00_0000; // (large shared-memory window: the disk is several MiB)
const BUF_VA: usize = 0x8022_0000; // 3 consecutive pages: rofs, lfs, client

fn buf_for(sender: u64) -> Option<usize> {
    match sender {
        5 => Some(0), // rofs-server
        6 => Some(1), // lfs-server
        0 => Some(2), // test client
        _ => None,
    }
}

pub fn blk_driver() -> ! {
    println!("[blk] driver starting (RAM disk)");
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
        if mem_map(3 + i as u64, BUF_VA + i * 0x1000, true) != 0 {
            println!("[blk] buffer mapping failed");
            exit(1)
        }
    }
    let sectors = pages * 8;
    let disk = va(RAMDISK_VA) as *mut u8;
    println!("[blk] RAM disk ready: {sectors} sectors ({} KiB), not persistent", sectors / 2);
    loop {
        let m = recv(0);
        match m.w[0] {
            BLK_READ | BLK_WRITE => {
                let (sector, nsec) = (m.w[1], m.w[2]);
                if nsec == 0 || nsec > 8 || sector.saturating_add(nsec) > sectors {
                    reply([1, 0, 0]);
                    continue;
                }
                // each client may only use its own buffer; the sender id is set by the kernel
                let Some(buf) = buf_for(m.sender) else {
                    reply([1, 0, 0]);
                    continue;
                };
                let n = nsec as usize * 512;
                // SAFETY: `sector + nsec <= sectors` (checked), so `n` bytes from `sector * 512` lie inside the RAM disk (`pages` pages mapped at
                // RAMDISK_VA); `mine` is the caller's 4096-byte buffer mapped at BUF_VA + buf * 4096, and n <= 8 * 512 = 4096. The two never overlap.
                unsafe {
                    let (dev, mine) = (disk.add(sector as usize * 512), va(BUF_VA + buf * 0x1000) as *mut u8);
                    if m.w[0] == BLK_WRITE {
                        core::ptr::copy_nonoverlapping(mine, dev, n);
                    } else {
                        core::ptr::copy_nonoverlapping(dev, mine, n);
                    }
                }
                reply([0, nsec * 512, 0]);
            }
            BLK_INFO => {
                reply([sectors, 0, 0]);
            }
            // (no fault-injection tools on this driver)
            _ => {
                reply([1, 0, 0]);
            }
        }
    }
}

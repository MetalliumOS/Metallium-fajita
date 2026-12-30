// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's firmware store (role 26): the signed images this phone's devices load (the modem's boot image and metadata, later the GPU's and the audio DSP's microcode) are not part
//! of the kernel and not of the tasks that load them. The boot image carries them as an archive after the RAM disk; the kernel splits it off into its own object (`platform.rs`,
//! `ram_disk`) and gives the store, and only the store, a read-only capability on it. A client asks for an image by number and gets a read-only copy of just that image.
//!
//! The store never looks inside an image: whether it is genuine is for the secure monitor and the modem's boot ROM to say (a tampered image fails there), so there is nothing to parse and
//! nothing to trust. What it does check is who may ask for which image (`allowed`, by the client's role, as the power service does).
//!
//! Protocol: `call(EP_FWD, [OP_OPEN, id, slot])`: a read-only copy of image `id` is put in the caller's capability slot `slot` (which must be free, below 32, and not 15: that is every task's console); the reply is
//! `[status, length, 0]`: 0 done, 1 not that task's image, 2 no such image, 3 a bad request, 4 the grant was refused (the slot is in use), 5 the store has no memory for it.
//! The caller maps the capability and reads `length` bytes. An image is copied out of the archive once, the first time somebody asks; the copy lives as long as the store does.
//!
//! The archive (written by `scripts/mkfwarchive.py`, little endian): "MFW2", the number of images, then per image its id, its offset from the start of the archive, its stored length and
//! its real length (u32 each); the images follow, each 8-byte aligned. An image stored shorter than its real length is a Zstandard frame, which the store unpacks while it copies the image
//! out (the clients always get the real image).
use crate::*;

pub const OP_OPEN: u64 = 1;
/// The images' numbers.
pub const FW_MBA: u64 = 1;
pub const FW_MODEM_META: u64 = 2;
pub const FW_MODEM_HEAD: u64 = 3;
// 4 and 5 are the audio DSP's firmware and the GPU's zap shader (still in the kernel image)
pub const FW_GMU: u64 = 6;
pub const FW_SQE: u64 = 7;
pub const FW_TFA: u64 = 8;
// 9 is the IPA's firmware (read by the kernel); 10 and 11 are left out: a client maps image `id` at 0xB000_0000 + id * 16 MiB, and modemd's GSI and IPA DMA windows are there
/// The modem's WLAN domain image (`wlanmdsp.mbn`), which modemd hands to the modem over TFTP.
pub const FW_WLAN_DSP: u64 = 12;
/// The WLAN chip's board data (`bdwlan.bin`), which modemd hands to the WLAN firmware.
pub const FW_WLAN_BDF: u64 = 13;
const MAX_ID: usize = 13;

const SVC_EP: u64 = 0;
const SLOT_ARCHIVE: u64 = 1;
/// (below the copies: with the modem image in it the archive is over 40 MiB, and a mapping that ran into [`COPY_VA`]'s slots left no room for the first images' copies)
const ARCHIVE_VA: usize = 0xA800_0000;
const COPY_VA: usize = 0xB100_0000; // + id * 0x100_0000: the copies the clients get, as mapped by the store (big handles, 16 MiB apart)
const ROLE_MODEM: u64 = 25;
const ROLE_GPU: u64 = 12;
const ROLE_AUDIO: u64 = 20;
const SYS_CAP_GRANT: u64 = 5;
const SYS_SHM_CREATE: u64 = 37;

/// Who may have which image.
fn allowed(role: u64, id: u64) -> bool {
    match role {
        ROLE_MODEM => matches!(id, FW_MBA | FW_MODEM_META | FW_MODEM_HEAD | FW_WLAN_DSP | FW_WLAN_BDF),
        ROLE_GPU => matches!(id, FW_GMU | FW_SQE),
        ROLE_AUDIO => id == FW_TFA,
        _ => false,
    }
}

fn le32(b: &[u8], at: usize) -> Option<usize> {
    Some(u32::from_le_bytes(b.get(at..at + 4)?.try_into().ok()?) as usize)
}

/// Image `id` of an archive: where it is stored, its stored length and its real length, when the table lists it and the stored image lies inside the archive.
fn find(archive: &[u8], id: u64) -> Option<(usize, usize, usize)> {
    if archive.get(..4)? != b"MFW2" {
        return None;
    }
    for i in 0..le32(archive, 4)?.min(64) {
        let e = 8 + 16 * i;
        let (eid, off, stored, raw) = (le32(archive, e)?, le32(archive, e + 4)?, le32(archive, e + 8)?, le32(archive, e + 12)?);
        if eid as u64 == id {
            return (off.checked_add(stored)? <= archive.len() && stored <= raw).then_some((off, stored, raw));
        }
    }
    None
}

/// The decoder's scratch for Huffman-coded literals: as large as the packer's block (`scripts/mkfwarchive.py`, `BLOCK`). Only the store's one task uses it, one image at a time.
static mut SCRATCH: [u8; 32768] = [0; 32768];

pub fn fwd() -> ! {
    println!("[fwd] starting");
    // a store that cannot read its archive still answers (every request: no such image), so that no client waits for ever on a call
    let mut archive: &[u8] = &[];
    if mem_map(SLOT_ARCHIVE, ARCHIVE_VA, false) != 0 {
        println!("[fwd] cannot map the firmware archive");
    } else {
        let (st, _, pages, _) = cap_info(SLOT_ARCHIVE);
        if st != 0 {
            println!("[fwd] cap_info failed ({st})");
        } else {
            // SAFETY: the archive object's `pages` pages, mapped read-only at this handle just above, are not written by anybody while the store runs.
            archive = unsafe { core::slice::from_raw_parts(va(ARCHIVE_VA) as *const u8, pages as usize * 4096) };
        }
    }
    println!("[fwd] archive: {} KiB, {} images listed", archive.len() / 1024, le32(archive, 4).unwrap_or(0));
    // the copies made so far, by image number: the creator's capability slot and the length
    let mut copies: [Option<(u64, usize)>; MAX_ID + 1] = [None; MAX_ID + 1];
    loop {
        let m = recv(SVC_EP);
        if !m.is_call {
            continue;
        }
        let (id, slot) = (m.w[1], m.w[2]);
        let role = sysinfo_at(3, m.sender)[5];
        if m.w[0] != OP_OPEN || id == 0 || id as usize > MAX_ID || slot >= 32 || slot == 15 {
            reply([3, 0, 0]);
            continue;
        }
        if !allowed(role, id) {
            println!("[fwd] role {role} may not have image {id}");
            reply([1, 0, 0]);
            continue;
        }
        let Some((off, stored, len)) = find(archive, id) else {
            reply([2, 0, 0]);
            continue;
        };
        if copies[id as usize].is_none() {
            let pages = len.div_ceil(4096).max(1);
            let shm = svc(SYS_SHM_CREATE, pages as u64, 0, 0, 0, 0)[0] as i64;
            let handle = COPY_VA + id as usize * 0x100_0000;
            if shm < 0 || mem_map(shm as u64, handle, true) != 0 {
                println!("[fwd] no memory for image {id} ({len} bytes)");
                reply([5, 0, 0]);
                continue;
            }
            // SAFETY: the copy's mapping has `pages` pages, which holds `len` bytes; nobody else maps it yet (the grant comes below).
            let dst = unsafe { core::slice::from_raw_parts_mut(va(handle) as *mut u8, len) };
            let src = &archive[off..off + stored];
            if stored == len {
                dst.copy_from_slice(src);
            } else {
                // SAFETY: this task is single-threaded and the store handles one request at a time, so nothing else touches SCRATCH.
                let scratch = unsafe { &mut *core::ptr::addr_of_mut!(SCRATCH) };
                if metallium_zstd::lite::decompress_with(src, dst, scratch) != Ok(len) {
                    println!("[fwd] image {id}: the stored frame does not unpack to {len} bytes");
                    reply([2, 0, 0]);
                    continue;
                }
            }
            copies[id as usize] = Some((shm as u64, len));
            println!("[fwd] image {id}: {len} bytes copied out of the archive{}", if stored == len { "" } else { " (unpacked)" });
        }
        let (shm, len) = copies[id as usize].unwrap_or((0, 0));
        // a copy without the write right: the client can only map it read-only
        let r = svc(SYS_CAP_GRANT, shm, m.sender, R_MAP, slot + 1, 0)[0] as i64;
        if r < 0 {
            println!("[fwd] image {id} to task {}: the grant was refused ({r})", m.sender);
            reply([4, 0, 0]);
        } else {
            reply([0, len as u64, 0]);
        }
    }
}

/// The client's side. The images this task has, by number: a pointer and a length each (0, 0 until it has asked).
static HAVE: [core::sync::atomic::AtomicUsize; 2 * (MAX_ID + 1)] = [const { core::sync::atomic::AtomicUsize::new(0) }; 2 * (MAX_ID + 1)];

/// The image `id` this task fetched with `open` (empty before, or when the store had none).
pub fn image(id: u64) -> &'static [u8] {
    use core::sync::atomic::Ordering::Relaxed;
    let i = (id as usize).min(MAX_ID);
    let (p, l) = (HAVE[2 * i].load(Relaxed), HAVE[2 * i + 1].load(Relaxed));
    // SAFETY: stored by `open` from a read-only mapping that stays for the task's life, or left 0, 0.
    if l == 0 { &[] } else { unsafe { core::slice::from_raw_parts(p as *const u8, l) } }
}

/// Ask the store (the endpoint capability in slot `ep`) for image `id`, have it put in the free capability slot `slot`, and map it (at a handle of the big window that follows from `id`).
/// An empty slice when the store has none or refuses. The mapping stays for the task's life (the device may restart and need the image again), and asking again returns the same slice.
pub fn open(ep: u64, id: u64, slot: u64) -> &'static [u8] {
    use core::sync::atomic::Ordering::Relaxed;
    if !image(id).is_empty() {
        return image(id);
    }
    // `slot` first; a slot that is in use (the task's own shared-memory objects take the lowest free ones, and its static grants sit between) is answered with status 4: then
    // the free slots from the top of the table (31, 30, ...) one after the other, never 15 (the console) nor the store's endpoint
    let mut slot = slot;
    let mut next = 31u64;
    let (mut st, mut r) = call(ep, [OP_OPEN, id, slot]);
    while st == 0 && r[0] == 4 && next >= 16 {
        if next != 15 && next != ep {
            slot = next;
            (st, r) = call(ep, [OP_OPEN, id, slot]);
        }
        next -= 1;
    }
    if st != 0 || r[0] != 0 {
        println!("[fwd] image {id}: the store answered {st}, {}", r[0]);
        return &[];
    }
    let handle = 0xB000_0000 + id as usize * 0x100_0000;
    if mem_map(slot, handle, false) != 0 {
        println!("[fwd] image {id}: cannot map it");
        return &[];
    }
    let i = id as usize;
    HAVE[2 * i].store(va(handle), Relaxed);
    HAVE[2 * i + 1].store(r[1] as usize, Relaxed);
    image(id)
}

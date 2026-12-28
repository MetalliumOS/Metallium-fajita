// SPDX-License-Identifier: GPL-2.0-only
//! The audio service's windows on the DSP's world: the three objects the kernel mapped (the shared-memory partition with the DSP, the mailbox page and the shared
//! memory's hardware mutex page) as the `Env` of `metallium-qcom`, which holds the protocols (shared memory, SMP2P, GLINK, APR), plus the copies into shared memory
//! the sample buffers need.
use crate::*;
use core::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use metallium_qcom::SDM845_ADSP;

static SMEM_VA: AtomicUsize = AtomicUsize::new(0);
static MAILBOX_VA: AtomicUsize = AtomicUsize::new(0);
static MUTEX_VA: AtomicUsize = AtomicUsize::new(0);
const SMEM_PART_LEN: u64 = 0x30000;

struct Windows;
static WINDOWS: Windows = Windows;

/// Tell the stack where the kernel's objects are mapped and install it.
pub fn map(smem: usize, mailbox: usize, mutex: usize) {
    SMEM_VA.store(smem, Relaxed);
    MAILBOX_VA.store(mailbox, Relaxed);
    MUTEX_VA.store(mutex, Relaxed);
    metallium_qcom::install(&WINDOWS, &SDM845_ADSP);
}

/// The address in this task of the physical address `pa` (inside one of the three mapped objects; anything else is a bug and stops the service).
fn low_ptr(pa: u64) -> usize {
    let (part, mbox, mutex) = (SDM845_ADSP.smem_part_pa, SDM845_ADSP.mailbox_pa & !0xFFF, SDM845_ADSP.mutex_pa & !0xFFF);
    if (part..part + SMEM_PART_LEN).contains(&pa) {
        SMEM_VA.load(Relaxed) + (pa - part) as usize
    } else if (mbox..mbox + 0x1000).contains(&pa) {
        MAILBOX_VA.load(Relaxed) + (pa & 0xFFF) as usize
    } else if (mutex..mutex + 0x1000).contains(&pa) {
        MUTEX_VA.load(Relaxed) + (pa & 0xFFF) as usize
    } else {
        println!("[audio] address {pa:#x} is outside the service's windows");
        exit(2)
    }
}

impl metallium_qcom::Env for Windows {
    fn read32(&self, pa: u64) -> u32 {
        // SAFETY: `low_ptr` checked that `pa` lies in a mapped window (device memory); aligned word access.
        unsafe { core::ptr::read_volatile(low_ptr(pa) as *const u32) }
    }
    fn write32(&self, pa: u64, v: u32) {
        // SAFETY: as `read32`.
        unsafe { core::ptr::write_volatile(low_ptr(pa) as *mut u32, v) }
    }
    fn read8(&self, pa: u64) -> u8 {
        // SAFETY: as `read32`, one byte.
        unsafe { core::ptr::read_volatile(low_ptr(pa) as *const u8) }
    }
    fn write8(&self, pa: u64, v: u8) {
        // SAFETY: as `read32`, one byte.
        unsafe { core::ptr::write_volatile(low_ptr(pa) as *mut u8, v) }
    }
    fn micros(&self) -> u64 {
        svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
    }
    fn sleep_us(&self, us: u64) {
        sleep_us(us)
    }
    fn log(&self, args: core::fmt::Arguments) {
        println!("{args}");
    }
}

/// Copy `src` to the physical address `pa` (device memory: eight bytes at a time where aligned, else bytewise).
pub fn write_bytes(pa: u64, src: &[u8]) {
    let dst = low_ptr(pa);
    let mut i = 0;
    if dst % 8 == 0 {
        while i + 8 <= src.len() {
            let v = u64::from_le_bytes([src[i], src[i + 1], src[i + 2], src[i + 3], src[i + 4], src[i + 5], src[i + 6], src[i + 7]]);
            // SAFETY: `low_ptr` checked that `pa` lies in a mapped window; the range is the caller's buffer inside the partition; aligned.
            unsafe { core::ptr::write_volatile((dst + i) as *mut u64, v) };
            i += 8;
        }
    }
    while i < src.len() {
        // SAFETY: as above, one byte.
        unsafe { core::ptr::write_volatile((dst + i) as *mut u8, src[i]) };
        i += 1;
    }
}

pub fn zero(pa: u64, len: u64) {
    let dst = low_ptr(pa);
    let len = len as usize;
    let mut i = 0;
    if dst % 8 == 0 {
        while i + 8 <= len {
            // SAFETY: as `write_bytes`.
            unsafe { core::ptr::write_volatile((dst + i) as *mut u64, 0) };
            i += 8;
        }
    }
    while i < len {
        // SAFETY: as `write_bytes`.
        unsafe { core::ptr::write_volatile((dst + i) as *mut u8, 0) };
        i += 1;
    }
}

/// Copy `dst.len()` bytes from the physical address `pa` (device memory: four bytes at a time where aligned, else bytewise).
pub fn read_bytes(pa: u64, dst: &mut [u8]) {
    let src = low_ptr(pa);
    let mut i = 0;
    if src % 4 == 0 {
        while i + 4 <= dst.len() {
            // SAFETY: `low_ptr` checked that `pa` lies in a mapped window; the range is the caller's buffer inside the partition; aligned.
            let v = unsafe { core::ptr::read_volatile((src + i) as *const u32) };
            dst[i..i + 4].copy_from_slice(&v.to_le_bytes());
            i += 4;
        }
    }
    while i < dst.len() {
        // SAFETY: as above, one byte.
        dst[i] = unsafe { core::ptr::read_volatile((src + i) as *const u8) };
        i += 1;
    }
}

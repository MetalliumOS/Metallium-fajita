// SPDX-License-Identifier: GPL-2.0-only
//! What the kernel keeps of the USB-C port as a USB device. The driver is a confined user task (`user/src/usbd.rs`, role 30); only what a task must not or cannot do is
//! here: the controller's power and clocks, its PHY (whose reset sits in the clock controller), **the SMMU told to let stream 0x740 through** (ABL's entries do not cover
//! it: an uncovered stream's DMA ends in Qualcomm's crash-dump mode), the memory the task gets, and the page with the "USB control" and "file access" switches.
//!
//! The task reads the kernel log from the pstore ring itself (mapped read-only); the kernel says in the switches' page how far it is written and raises the controller's
//! interrupt line from software when there is something new, so the task sleeps on one thing.
use super::{ramlog, usb};
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{fence, AtomicUsize, Ordering::Relaxed, Ordering::SeqCst};

/// The switches' page (physical; 0 until `start`). Its words (the task's `user/src/usbd.rs` has the same): log bytes written since boot (two words), "USB control", "file
/// access", the log stream waits for something to send, an interrupt for it is already asked for, how often "USB control" has gone off.
pub static CTL_AT: AtomicUsize = AtomicUsize::new(0);
const C_TOTAL: usize = 0;
const C_ALLOWED: usize = 2;
const C_FILES: usize = 3;
const C_TX_IDLE: usize = 4;
const C_KICKED: usize = 5;
const C_FORGET: usize = 6;
/// The controller's DMA page (physical), for the task.
pub static DMA_AT: AtomicUsize = AtomicUsize::new(0);

fn word(i: usize) -> Option<*mut u32> {
    let pa = CTL_AT.load(Relaxed);
    (pa != 0).then(|| (crate::frame::phys::va(pa) as *mut u32).wrapping_add(i))
}

fn get(i: usize) -> u32 {
    // SAFETY: a word of the switches' page, kernel owned memory in the direct map; the task writes some of it, so volatile.
    word(i).map_or(0, |p| unsafe { read_volatile(p) })
}

fn set(i: usize, v: u32) {
    if let Some(p) = word(i) {
        // SAFETY: as `get`.
        unsafe { write_volatile(p, v) };
    }
}

fn delay_us(us: u64) {
    let now = || {
        let (c, f): (u64, u64);
        // SAFETY: reads of the generic timer's counter and frequency registers, always accessible at EL1; no memory is touched.
        unsafe {
            core::arch::asm!("isb; mrs {}, cntpct_el0", out(reg) c, options(nomem, nostack));
            core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack));
        }
        c * 1_000_000 / f.max(1)
    };
    let end = now() + us;
    while now() < end {}
}

/// Raise the controller's interrupt line from software.
fn pend() {
    let id = usb::IRQ_ID as usize;
    let d = super::gicv3::GICD.load(Relaxed);
    // SAFETY: GICD_ISPENDR for the controller's SPI, in the distributor the platform mapped at `GICD`; setting a pending bit is what a software kick is.
    unsafe { write_volatile((d + 0x200 + 4 * (id / 32)) as *mut u32, 1 << (id % 32)) };
}

/// A line of log was written: say how far it is, and wake the task if its log stream is waiting for something to send.
pub fn kick() {
    let Some(p) = word(C_TOTAL) else { return };
    // SAFETY: the first two words of the switches' page, 8-byte aligned; the barrier first, so the ring's bytes (written through a device mapping) are there before the count says so.
    unsafe {
        core::arch::asm!("dsb sy", options(nostack));
        write_volatile(p as *mut u64, ramlog::total());
    }
    fence(SeqCst);
    if get(C_TX_IDLE) != 0 && get(C_KICKED) == 0 {
        set(C_KICKED, 1);
        pend();
    }
}

/// The file-transfer service filled or emptied a buffer: wake the task.
pub fn mtp_kick() {
    if CTL_AT.load(Relaxed) != 0 {
        pend();
    }
}

/// `arg` 0 off, 1 on, 2 asks; answers 0 or 1. 4 and 5: file access off and on (the window service's, which has the switch and knows whether the phone is locked).
pub fn control(arg: u64) -> i64 {
    if CTL_AT.load(Relaxed) == 0 {
        return crate::syscall::E_NOSYS;
    }
    if arg == 4 || arg == 5 {
        if get(C_FILES) != (arg == 5) as u32 {
            set(C_FILES, (arg == 5) as u32);
            fence(SeqCst);
            pend();
        }
        return 0;
    }
    if arg < 2 && get(C_ALLOWED) != arg as u32 {
        if arg == 0 {
            set(C_FORGET, get(C_FORGET).wrapping_add(1));
        }
        set(C_ALLOWED, arg as u32);
        crate::kprintln!("[usbdev] USB control {}", if arg == 1 { "on" } else { "off" });
        pend();
    }
    get(C_ALLOWED) as i64
}

/// The header page of the staging buffer (`load`): words [magic, state (0 receiving, 1 done), length low, length high, CRC-32, loads done since boot (counted when one is done)].
const LOAD_MAGIC: u32 = 0x4441_4F4C; // "LOAD"

const fn crc_table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}
static CRC: [u32; 256] = crc_table();

/// Mark the staging buffer at `pa` as holding `len` bytes after its header page, as a finished `load` does (the modem image the boot image carries).
pub fn publish_loaded(pa: usize, len: usize) {
    // SAFETY: the caller filled `len` bytes after the header page of its buffer; the kernel's direct map.
    let data = unsafe { core::slice::from_raw_parts(crate::frame::phys::va(pa + 4096) as *const u8, len) };
    let crc = !data.iter().fold(!0u32, |c, &b| CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8));
    crate::cache::clean(pa + 4096, len);
    let h = crate::frame::phys::va(pa) as *mut u32;
    // SAFETY: the header page of the same buffer (kernel owned, aligned); volatile 32-bit writes, the state word last.
    unsafe {
        write_volatile(h.add(0), LOAD_MAGIC);
        write_volatile(h.add(2), len as u32);
        write_volatile(h.add(3), 0);
        write_volatile(h.add(4), crc);
        write_volatile(h.add(5), read_volatile(h.add(5)).wrapping_add(1));
        write_volatile(h.add(1), 1);
    }
    crate::cache::clean(pa, 64);
}

// ---- the SMMU --------------------------------------------------------------------------------------------------------------------------------
// The apps SMMU (0x1500_0000, an Arm SMMU v2 / MMU-500) turns a stream-to-bypass entry into a fault (first run on the phone: a bypass S2CR reads back as "fault"). Linux
// meets the same firmware (`qcom_smmu_cfg_probe` in `arm-smmu-qcom.c`) and emulates bypass: the stream is sent to a translating context bank (the last one) whose
// translation is switched off, so what the device addresses reaches memory unchanged. The same is done here for the controller's stream (0x740).
// (A first version gave the controller a page table of its own; its walks faulted for a reason not found, and the emulated bypass is what Linux does.)
const SMMU: usize = 0x1500_0000;
const SID: u32 = 0x740;

/// The context bank `n` register block.
fn cb(n: usize, off: usize, pages: usize) -> usize {
    SMMU + pages * 0x1000 + n * 0x1000 + off
}

static BANK: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(3);

/// Let the controller's stream reach memory unchanged.
fn smmu_bypass() -> Result<(), &'static str> {
    let idr1 = usb::r(SMMU + 0x24);
    let n = (usb::r(SMMU + 0x20) & 0xFF) as usize;
    let ncb = (idr1 & 0xFF) as usize;
    let pages = 1usize << (((idr1 >> 28) & 7) + 1); // pages in the global address space: the context banks follow
    crate::kprintln!("[usbdev] SMMU: sCR0 {:#x}, {n} stream entries, {ncb} context banks, global space {pages} pages", usb::r(SMMU));
    let entry = (0..n).find(|&i| usb::r(SMMU + 0x800 + 4 * i) & 1 << 31 == 0).ok_or("no free SMMU stream-match entry")?;
    let bank = ncb - 1;
    usb::w(cb(bank, 0, pages), 0); // SCTLR: translation off
    usb::w(SMMU + 0x1000 + 4 * bank, 1 << 16); // CBAR: stage 1, stage 2 bypassed
    usb::w(cb(bank, 0x58, pages), 0xFFFF_FFFF); // FSR: clear what an earlier boot left
    usb::w(SMMU + 0x48, 0xFFFF_FFFF); // GFSR: the same
    BANK.store(bank, core::sync::atomic::Ordering::Relaxed);
    usb::w(SMMU + 0x800 + 4 * entry, 1 << 31 | SID);
    usb::w(SMMU + 0xC00 + 4 * entry, bank as u32); // S2CR: translate (type 0) through that bank
    let (smr, s2cr, sctlr, cbar) = (usb::r(SMMU + 0x800 + 4 * entry), usb::r(SMMU + 0xC00 + 4 * entry), usb::r(cb(bank, 0, pages)), usb::r(SMMU + 0x1000 + 4 * bank));
    crate::kprintln!("[usbdev] SMMU: stream {SID:#x} -> entry {entry} (SMR {smr:#x}, S2CR {s2cr:#x}) -> context bank {bank} (SCTLR {sctlr:#x}, CBAR {cbar:#x}): bypass by emulation");
    if smr & 0x8000_7FFF == 1 << 31 | SID && s2cr & 0x3_00FF == bank as u32 && sctlr & 1 == 0 {
        Ok(())
    } else {
        Err("the SMMU did not take the entry (written, read back differently)")
    }
}

// ---- the USB 2 PHY (Qualcomm QUSB2, v2) ------------------------------------------------------------------------------------------------------------
// ABL powers the PHY down before it starts a boot image, so the controller has no UTMI clock and its commands never finish. The start-up is `qusb2_phy_init` of the
// Linux driver (`drivers/phy/qualcomm/phy-qcom-qusb2.c`) for `qcom,sdm845-qusb2-phy`: reset the PHY, set its power-down bits, write the init table, power it up and
// check that its PLL locks. (Not done: the supply regulators, which are left as ABL has them; the per-chip fuse trim of TUNE1/TUNE2 and the board's tuning
// overrides: the table's defaults are used.)
const QUSB2: usize = 0x088E_2000;
const QUSB2_BCR: usize = usb::GCC + 0x12000;

fn pb(off: usize) -> u8 {
    // SAFETY: a register of the QUSB2 PHY, inside the device block `map_devices` maps; byte-wide volatile read (the PHY's registers are bytes).
    unsafe { read_volatile((QUSB2 + off) as *const u8) }
}

fn pw(off: usize, v: u8) {
    // SAFETY: as `pb`, for a write.
    unsafe { write_volatile((QUSB2 + off) as *mut u8, v) }
}

fn qusb2_init() -> Result<(), &'static str> {
    crate::kprintln!("[usbdev] PHY before: POWERDOWN {:#x}, PLL_STATUS {:#x}", pb(0x210), pb(0x1A0));
    // reset it for 100 us
    usb::w(QUSB2_BCR, 1);
    delay_us(150);
    usb::w(QUSB2_BCR, 0);
    delay_us(50);
    // disable it (PWR_CTRL1 VREF_SUPPLY_TRIM | CLAMP_N_EN | POWER_DOWN), then the init table
    pw(0x210, pb(0x210) | 1 << 5 | 1 << 1 | 1);
    const TABLE: [(usize, u8); 16] = [
        (0x004, 0x03), // PLL_ANALOG_CONTROLS_TWO
        (0x18C, 0x7C), // PLL_CLOCK_INVERTERS
        (0x02C, 0x80), // PLL_CMODE
        (0x184, 0x0A), // PLL_LOCK_DELAY
        (0x0B4, 0x19), // PLL_DIGITAL_TIMERS_TWO
        (0x194, 0x40), // PLL_BIAS_CONTROL_1
        (0x198, 0x20), // PLL_BIAS_CONTROL_2
        (0x214, 0x21), // PWR_CTRL2
        (0x220, 0x00), // IMP_CTRL1
        (0x224, 0x58), // IMP_CTRL2
        (0x240, 0x30), // PORT_TUNE1
        (0x244, 0x29), // PORT_TUNE2
        (0x248, 0xCA), // PORT_TUNE3
        (0x24C, 0x04), // PORT_TUNE4
        (0x250, 0x03), // PORT_TUNE5
        (0x23C, 0x00), // CHG_CTRL2
    ];
    for (off, v) in TABLE {
        pw(off, v);
    }
    // power it up and give the PLL time to lock
    pw(0x210, pb(0x210) & !1);
    delay_us(150);
    delay_us(110);
    let st = pb(0x1A0);
    crate::kprintln!("[usbdev] PHY after: POWERDOWN {:#x}, PLL_STATUS {st:#x}", pb(0x210));
    if st & 1 == 0 {
        return Err("the USB PHY's PLL did not lock");
    }
    Ok(())
}

/// A zeroed page for the port, written back and dropped from the cache (the task's mapping of the DMA page is uncached).
fn page() -> Result<usize, &'static str> {
    let pa = crate::mem::alloc_contig(1, crate::mem::OWNER_KERNEL).ok_or("no memory for the port's pages")?;
    // SAFETY: the page just allocated (4096 bytes, kernel owned), in the direct map.
    unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, 4096) };
    crate::cache::clean(pa, 4096);
    Ok(pa)
}

/// Make the port ready for its driver: power, clocks, the controller halted (so the computer sees nothing until the task starts it), the PHY, the SMMU entry and the
/// task's pages. `Err` says which step failed.
pub fn start() -> Result<(), &'static str> {
    let id = usb::power_on()?;
    crate::kprintln!("[usbdev] DWC3 {id:#x}: powered");
    qusb2_init()?;
    let dctl = usb::DWC3 + usb::DCTL;
    if usb::r(dctl) & usb::DCTL_RUN_STOP != 0 {
        usb::w(dctl, usb::r(dctl) & !usb::DCTL_RUN_STOP);
        if !usb::wait(|| usb::r(usb::DWC3 + usb::DSTS) & usb::DSTS_DEVCTRLHLT != 0) {
            return Err("the controller did not halt");
        }
    }
    smmu_bypass()?;
    DMA_AT.store(page()?, Relaxed);
    CTL_AT.store(page()?, Relaxed);
    crate::gic::configure_spi(usb::IRQ_ID);
    Ok(())
}

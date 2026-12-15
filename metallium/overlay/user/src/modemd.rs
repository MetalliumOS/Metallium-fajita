// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's modem subsystem task (role 25): the application processor boots the modem (the Hexagon "MSS" with its boot loader image, MBA) because the wifi chip's
//! firmware service lives on it. This first step does what Linux's `qcom_q6v5_mss.c` (`sdm845_mss`) does before it loads anything: ask the power service for the clocks and rails, then
//! release the modem from reset (`q6v5_reset_deassert`, the `has_alt_reset` path). With an MBA image in the build (FAJITA_MBA=<file>) it then does `q6v5_mba_load`: the image copied
//! into the MBA region, the region handed to the modem (`MEM_ASSIGN`: the kernel checks the range against the capability and makes the secure-monitor call), its address in the mailbox, the Q6's boot sequence (`q6v5proc_reset`,
//! the SDM845 branch: sleep clock, boot core start, boot command), and the modem's boot ROM's answer: PBL status 1 when the ROM itself ran, MBA status 1 or 2 when it accepted the
//! MBA's signature and the MBA unlocked its memory protection. Then everything is taken back down: the bus ports halted (`q6v5proc_halt_axi_port`), the reset asserted, the memory
//! returned (`MEM_ASSIGN` again), the power off.
//! Registers (the phone's tree, `qcom,mss@4080000`): Q6 core 0x4080000; the mailbox (RMB) 0x4180000 (+0x04 PBL status, +0x0C MBA status, +0x40 MSS status, +0x44 alt reset); the modem
//! restart word of the always-on block 0xC2B0000 (bit 0, `AOSS_CC_MSS_RESTART`); the PDC's modem sync reset 0xB2E0100 (bit 0, `PDC_MODEM_SYNC_RESET`).
use crate::powerd::*;
use crate::*;
use core::ptr::{read_volatile, write_volatile};

const SLOT_POWERD: u64 = 0;
const SLOT_Q6: u64 = 1;
const SLOT_RMB: u64 = 2;
const SLOT_AOSS: u64 = 3;
const SLOT_PDC: u64 = 4;
/// The secure side's environment ids (`QCOM_SCM_VMID_*`) and permissions (`QCOM_SCM_PERM_*`): the apps, and the modem's boot memory.
const VMID_HLOS: u64 = 0x3;
const VMID_MSS_MSA: u64 = 0xF;
const PERM_RW: u64 = 0x6;
const PERM_RWX: u64 = 0x7;
const MBA_BYTES: u64 = 0x20_0000;
const META_BYTES: u64 = 0x4000;
const SLOT_REGION: u64 = 8;
const REGION_VA: usize = 0xA100_0000; // 120 MiB: a big handle
const REGION_PA: u32 = 0x8E00_0000;
/// The staging buffer the kernel's USB `load` command fills (FAJITA_MODEM_LOAD builds): a header page, then the segments' file bytes back to back, in the metadata's order.
const SLOT_STAGE: u64 = 10;
const STAGE_VA: usize = 0xA900_0000;
/// The shared memory (read-only): the partition table at its end, and in the partitions the items the modem publishes.
const SLOT_SMEM: u64 = 11;
const SMEM_VA: usize = 0xAD00_0000;
const SMEM_BYTES: usize = 0x20_0000;
/// The apps' mailbox page (the modem's interrupt is bit 14 of the word at +0xC: `mboxes = <&apss_shared 14>` of `smp2p-mpss`) and the shared memory's hardware lock page.
const SLOT_MBOX: u64 = 16;
const SLOT_MUTEX: u64 = 17;
/// The modem's remote-filesystem memory (FAJITA_MODEM_RMTFS), as Linux's rmtfs driver gives it to the modem's side: shared, the apps and the modem both read-write.
const SLOT_RMTFS: u64 = 18;
/// The always-on processor's message RAM (QMP) at VA `QMP_VA`; its doorbell is bit 0 of the mailbox word (`aoss_qmp`: `mboxes = <&apss_shared 0>`).
const SLOT_QMP: u64 = 19;
const QMP_VA: usize = 0x8028_0000;
const RMTFS_BYTES: u64 = 0x20_2000;
/// Where the shared remote-filesystem memory is mapped for the payload test (`FAJITA_MODEM_PAYLOAD`: the marker the modem writes).
const RMTFS_VA: usize = 0xAD00_0000;
const MBOX_VA: usize = 0x8026_0000;
const MUTEX_VA: usize = 0x8027_0000;
const RMB_CODE_START: usize = 0x14;
const RMB_CODE_LENGTH: usize = 0x18;
const CMD_LOAD_READY: u32 = 2;
/// The images come from the firmware store (role 26), not from this task's own image: the endpoint in slot 9, each image in a slot of its own (12..14; slot 15 is the console) and at a handle of its own, kept
/// mapped (a modem restart needs them again). Empty when the build had none (FAJITA_MBA, FAJITA_MODEM_META, FAJITA_MODEM_HEAD).
const SLOT_FWD: u64 = 9;
fn mba() -> &'static [u8] { fwd::image(fwd::FW_MBA) }
fn meta() -> &'static [u8] { fwd::image(fwd::FW_MODEM_META) }
fn head() -> &'static [u8] { fwd::image(fwd::FW_MODEM_HEAD) }
fn fetch_images() {
    for (n, id) in [fwd::FW_MBA, fwd::FW_MODEM_META, fwd::FW_MODEM_HEAD].into_iter().enumerate() {
        fwd::open(SLOT_FWD, id, 12 + n as u64);
    }
    println!("[modemd] images from the firmware store: MBA {} bytes, metadata {}, image head {}", mba().len(), meta().len(), head().len());
}
const SLOT_HALT: u64 = 5;
const SLOT_MBA: u64 = 6;
const SLOT_META: u64 = 7;
const META_VA: usize = 0x8025_0000; // 16 KiB
const META_PA: u32 = 0x9801_0000;
const RMB_COMMAND: usize = 0x08;
const RMB_META: usize = 0x10;
const CMD_META_DATA_READY: u32 = 1;
const HALT_VA: usize = 0x8024_0000; // 3 pages: a big handle is not needed (64 KiB a handle)
const MBA_VA: usize = 0xA000_0000; // 2 MiB: a big handle
const MBA_PA: u32 = 0x9660_0000;
/// Q6 core registers (`QDSP6v65`): the sleep clock, boot core start, boot command.
const QDSP6SS_SLEEP: usize = 0x3C;
const QDSP6SS_BOOT_CORE_START: usize = 0x400;
const QDSP6SS_BOOT_CMD: usize = 0x404;
/// The three bus ports' halt blocks inside the halt window: Q6 (0x1F63000), NoC (0x1F64000), modem (0x1F65000); request +0, acknowledge +4, idle +8.
const HALT_Q6: usize = 0x0000;
const HALT_NC: usize = 0x1000;
const HALT_MODEM: usize = 0x2000;
const Q6_VA: usize = 0x8020_0000;
const RMB_VA: usize = 0x8021_0000;
const AOSS_VA: usize = 0x8022_0000;
const PDC_VA: usize = 0x8023_0000;
const PDC_SYNC_OFF: usize = 0x100;
/// The modem's bit in the PDC's sync-reset register (`PDC_MODEM_SYNC_RESET` = 9 in reset-qcom-pdc.c; `qcom,mss_pdc_offset = <9>` in the phone's own tree). Bit 0 is the APPS sync reset.
const PDC_MODEM_SYNC: u32 = 1 << 9;
const RMB_MBA_IMAGE: usize = 0x00;
const RMB_PBL_STATUS: usize = 0x04;
const RMB_MBA_STATUS: usize = 0x0C;
const RMB_MSS_STATUS: usize = 0x40;
const RMB_ALT_RESET: usize = 0x44;

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: a register inside a window mapped in `modemd` (device memory), aligned, below the window's size.
    unsafe { read_volatile((base + off) as *const u32) }
}

fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`: the reset words of the reset sequence and the mailbox's image address.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

struct Windows {
    q6: usize,
    rmb: usize,
    aoss: usize,
    pdc: usize,
    halt: usize,
    mba: usize,
    meta: usize,
    region: usize,
}

impl Windows {
    /// A reset control's "reset": assert (set the bit), a microsecond, deassert.
    fn pulse(base: usize, off: usize) {
        // as Linux's reset-qcom-aoss.c: the set, then six 32 kHz sleep cycles (usleep_range(200, 300)), the clear, and the same wait again
        wr(base, off, rd(base, off) | 1);
        sleep_us(300);
        wr(base, off, rd(base, off) & !1);
        sleep_us(300);
    }

    /// `q6v5_reset_deassert` for a machine with the alternate reset: the PDC sync reset held, the alternate reset set, the modem restart pulsed, the alternate reset cleared, the PDC released.
    fn reset_deassert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | PDC_MODEM_SYNC);
        wr(self.rmb, RMB_ALT_RESET, 1);
        Self::pulse(self.aoss, 0);
        wr(self.rmb, RMB_ALT_RESET, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !PDC_MODEM_SYNC);
    }

    /// `q6v5_reset_assert`: the same without the alternate reset word.
    fn reset_assert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | PDC_MODEM_SYNC);
        Self::pulse(self.aoss, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !PDC_MODEM_SYNC);
    }

    /// `q6v5proc_halt_axi_port`: ask the port to stop and wait for it (up to 100 ms), unless it is idle already; the request is cleared afterwards (the port stays halted until reset).
    fn halt_port(&self, off: usize) -> bool {
        if rd(self.halt, off + 8) & 1 != 0 {
            return true;
        }
        wr(self.halt, off, 1);
        let t = ticks_us();
        let mut ok = false;
        while ticks_us() - t < 100_000 {
            if rd(self.halt, off + 4) & 1 != 0 {
                ok = true;
                break;
            }
        }
        let idle = rd(self.halt, off + 8) & 1 != 0;
        wr(self.halt, off, 0);
        ok && idle
    }

    /// Copy the MBA image into its region (device memory: no cache to clean).
    fn copy_mba(&self) {
        for (i, c) in mba().chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            wr(self.mba, 4 * i, u32::from_le_bytes(w));
        }
    }

    /// `q6v5proc_reset`, the SDM845 branch: the Q6's sleep clock on (and running within 200 us), then boot core start and the boot command; the boot state machine's
    /// done bit (RMB +0x40 bit 0, 10 ms), then the boot ROM's status (RMB +0x04: 1 = success, up to a second).
    fn boot_q6(&self) -> Result<u32, &'static str> {
        wr(self.q6, QDSP6SS_SLEEP, rd(self.q6, QDSP6SS_SLEEP) | 1);
        if !wait_us(200, || rd(self.q6, QDSP6SS_SLEEP) & 1 << 31 == 0) {
            return Err("the Q6 sleep clock did not start");
        }
        wr(self.q6, QDSP6SS_BOOT_CORE_START, 1);
        wr(self.q6, QDSP6SS_BOOT_CMD, 1);
        if !wait_us(10_000, || rd(self.rmb, RMB_MSS_STATUS) & 1 != 0) {
            return Err("the boot state machine did not finish");
        }
        let mut pbl = 0;
        wait_us(1_000_000, || {
            pbl = rd(self.rmb, RMB_PBL_STATUS);
            pbl != 0
        });
        Ok(pbl)
    }

    fn mailbox(&self, what: &str) {
        println!("[modemd] {what}: image {:#x}, PBL {:#x}, MBA {:#x}, MSS {:#x}", rd(self.rmb, RMB_MBA_IMAGE), rd(self.rmb, RMB_PBL_STATUS), rd(self.rmb, RMB_MBA_STATUS), rd(self.rmb, RMB_MSS_STATUS));
    }
}

fn modem_crash_diag(region: usize) {
    const ERR_OFF: usize = 0x4C81C; // err_fatal_core record: modem VA 0xC004C81C
    let (w0, w1, w2, w3) = (rd(region, ERR_OFF), rd(region, ERR_OFF + 4), rd(region, ERR_OFF + 8), rd(region, ERR_OFF + 12));
    println!("[modemd] crash diag (0x4C81C): {w0:#010x} {w1:#010x} {w2:#010x} {w3:#010x}");
    for (label, mv) in [("fname", w0), ("cause", w1)] {
        if (0xC000_0000..0xC800_0000).contains(&mv) {
            let off = mv as usize - 0xC000_0000usize;
            if off + 64 <= REGION_BYTES as usize {
                let mut buf = [0u8; 64];
                let mut n = 0;
                for i in 0..64usize {
                    let b = rd8(region, off + i);
                    if b == 0 { break; }
                    buf[n] = b; n += 1;
                }
                println!("[modemd] crash {label}: \"{}\"", core::str::from_utf8(&buf[..n]).unwrap_or("?"));
            }
        }
    }
    println!("[modemd] crash diag: err_x={w2:#010x} line={w3}");
}

/// One boot of the modem's boot image and everything taken down again (the steps of `q6v5_mba_load` and `q6v5_mba_reclaim`), logged. `cycle` counts the repeats of a debug build
/// (FAJITA_MODEM_REPEAT=<n>: the same boot and teardown n times in one boot, to catch a rare hang without rebooting the phone).
/// The MBA's own text log (`q6v5_dump_mba_logs` of the mainline driver reads the first 0x4000 bytes of the MBA's region): every run of printable characters in it, one line each.
fn mba_log(w: &Windows) {
    let mut run = [0u8; 100];
    let (mut n, mut lines) = (0usize, 0);
    for i in 0..0x4000usize {
        let b = rd8(w.mba, i);
        if (0x20..0x7F).contains(&b) {
            if n < run.len() {
                run[n] = b;
                n += 1;
            }
        } else {
            if n >= 6 && lines < 60 {
                println!("[modemd] MBA log: {}", core::str::from_utf8(&run[..n]).unwrap_or("?"));
                lines += 1;
            }
            n = 0;
        }
    }
    println!("[modemd] MBA log: {lines} text runs in the first 0x4000 bytes");
}

fn modem_cycle(w: &Windows) {
    if option_env!("FAJITA_MODEM_QMP").is_some() {
        qmp_load_state(true);
    }
    match ask(SLOT_POWERD, OP_MODEM_POWER, 1) {
        Ok(_) => println!("[modemd] clocks and rails on"),
        Err(e) => {
            println!("[modemd] the power service refused or failed: {e}");
            loop {
                sleep(60_000);
            }
        }
    }
    println!("[modemd] reset: deassert");
    w.reset_deassert();
    w.mailbox("after the reset release");
    // the kernel's range check, tried on purpose (nothing is handed over): past the end of the object, unaligned, and an id the board does not know
    let bad = [give(SLOT_META, 0, META_BYTES + 0x1000, VMID_HLOS, VMID_MSS_MSA, PERM_RW), give(SLOT_META, 0x800, 0x1000, VMID_HLOS, VMID_MSS_MSA, PERM_RW), give(SLOT_META, 0, META_BYTES, VMID_HLOS, 0x2, PERM_RW)];
    println!("[modemd] MEM_ASSIGN refusals (past the end, unaligned, unknown id; want -5, -5, -1): {bad:?}");
    if mba().is_empty() {
        println!("[modemd] no MBA image in this build (FAJITA_MBA): nothing to load");
    } else {
        mba_test(&w);
    }
    // down again: the ports halted before the reset (a core reset mid-transfer can hang the bus), the reset, then the memory back to the apps
    let ports = [w.halt_port(HALT_Q6), w.halt_port(HALT_MODEM), w.halt_port(HALT_NC)];
    println!("[modemd] bus ports halted: Q6 {}, modem {}, NoC {}", ports[0], ports[1], ports[2]);
    // (the ports' request, acknowledge and idle words after the halt, to see what the modem port is waiting for)
    println!("[modemd] halt words (req/ack/idle): Q6 {}/{}/{}, modem {}/{}/{}, NoC {}/{}/{}", rd(w.halt, HALT_Q6) & 1, rd(w.halt, HALT_Q6 + 4) & 1, rd(w.halt, HALT_Q6 + 8) & 1, rd(w.halt, HALT_MODEM) & 1, rd(w.halt, HALT_MODEM + 4) & 1, rd(w.halt, HALT_MODEM + 8) & 1, rd(w.halt, HALT_NC) & 1, rd(w.halt, HALT_NC + 4) & 1, rd(w.halt, HALT_NC + 8) & 1);
    w.reset_assert();
    w.mailbox("after holding it in reset again");
    if REGION_AWAY.swap(false, core::sync::atomic::Ordering::Relaxed) {
        let back = give(SLOT_REGION, 0, REGION_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX);
        println!("[modemd] the modem's memory back to the apps: {back}");
        if back == 0 && FATAL_SEEN.load(core::sync::atomic::Ordering::Relaxed) {
            modem_crash_diag(va(REGION_VA));
        }
    }
    if !mba().is_empty() {
        let back = give(SLOT_MBA, 0, MBA_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX);
        println!("[modemd] MBA memory back to the apps: {back}");
        if back == 0 && option_env!("FAJITA_MODEM_MBALOG").is_some() {
            mba_log(w);
        }
    }
    println!("[modemd] power off: {:?}", ask(SLOT_POWERD, OP_MODEM_POWER, 0));
    if option_env!("FAJITA_MODEM_QMP").is_some() {
        qmp_load_state(false);
    }
}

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

/// The image is in the modem's memory (`deliver` copied and checked it); and the memory is with the modem's side (`full_load` handed it over).
static DELIVERED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static REGION_AWAY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
static FATAL_SEEN: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
const REGION_BYTES: u64 = 0x780_0000;

/// The data offset of `item` in the shared-memory partition at `part` (`smem.c`'s uncached list: 16-byte headers from +32 with 0xA5A5 and the item number, up to the free offset at +12).
fn smem_find(base: usize, part: usize, item: usize) -> Option<usize> {
    let free = rd(base, part + 12) as usize;
    let mut p = 32usize;
    while p + 16 <= free && part + p + 16 <= SMEM_BYTES {
        let w0 = rd(base, part + p);
        if w0 as u16 != 0xA5A5 {
            return None;
        }
        let (size, pads) = (rd(base, part + p + 4) as usize, rd(base, part + p + 8));
        if (w0 >> 16) as usize == item {
            return Some(part + p + 16 + (pads >> 16) as usize);
        }
        p += 16 + (pads >> 16) as usize + size;
    }
    None
}

/// The shared memory's window, mapped on first use.
fn smem_base() -> Option<usize> {
    static MAPPED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
    if !MAPPED.load(core::sync::atomic::Ordering::Relaxed) {
        let m = mem_map(SLOT_SMEM, SMEM_VA, true);
        if m != 0 {
            println!("[modemd] smem: not mapped (status {m})");
            return None;
        }
        MAPPED.store(true, core::sync::atomic::Ordering::Relaxed);
    }
    Some(va(SMEM_VA))
}

/// Is the modem's SMP2P item (435) in any partition shared with the modem already? (A leftover of an earlier boot would make `smem_watch` believe the modem is alive.)
fn smem_item_present() -> Option<(usize, u32)> {
    let base = smem_base()?;
    let toc = SMEM_BYTES - 0x1000;
    for i in 0..(rd(base, toc + 8) as usize).min(12) {
        let e = toc + 32 + 48 * i;
        let (off, size, hosts) = (rd(base, e) as usize, rd(base, e + 4) as usize, rd(base, e + 12));
        if off != 0 && off + size <= SMEM_BYTES && (hosts & 0xFFFF == 0 && hosts >> 16 == 1) {
            if let Some(item) = smem_find(base, off, 435) {
                return Some((item, rd(base, item)));
            }
        }
    }
    None
}

/// The mailbox, lock and QMP pages, mapped once.
fn aux_map() -> bool {
    static DONE: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
    if !DONE.load(core::sync::atomic::Ordering::Relaxed) {
        let (m1, m2, m3) = (mem_map(SLOT_MBOX, MBOX_VA, true), mem_map(SLOT_MUTEX, MUTEX_VA, true), mem_map(SLOT_QMP, QMP_VA, true));
        if m1 != 0 || m2 != 0 || m3 != 0 {
            println!("[modemd] mailbox, lock or QMP page not mapped ({m1}, {m2}, {m3})");
            return false;
        }
        DONE.store(true, core::sync::atomic::Ordering::Relaxed);
    }
    true
}

fn qmp_kick() {
    wr(va(MBOX_VA), 0xC, 1 << 0);
}

/// `qmp_open` of Linux's `qcom_aoss.c` (polling instead of the interrupt): the link up, our channel up, the always-on processor's channel acknowledged.
fn qmp_open() -> bool {
    const UP: u32 = 0xFFFF;
    let q = va(QMP_VA);
    if rd(q, 0) != 0x4d41_494c || rd(q, 4) != 1 || rd(q, 0x34) == 0 {
        println!("[modemd] qmp: magic {:#x}, version {}, mailbox size {:#x}: not a QMP link", rd(q, 0), rd(q, 4), rd(q, 0x34));
        return false;
    }
    wr(q, 0x10, rd(q, 0xC));
    wr(q, 0x24, UP);
    qmp_kick();
    if !wait_us(1_000_000, || rd(q, 0x28) == UP) {
        println!("[modemd] qmp: the always-on processor did not acknowledge the link");
        return false;
    }
    wr(q, 0x2C, UP);
    qmp_kick();
    if !wait_us(1_000_000, || rd(q, 0x14) == UP) {
        println!("[modemd] qmp: the always-on processor did not open its channel");
        return false;
    }
    wr(q, 0x18, UP);
    qmp_kick();
    if !wait_us(1_000_000, || rd(q, 0x30) == UP) {
        println!("[modemd] qmp: the always-on processor did not acknowledge our channel");
        return false;
    }
    true
}

/// `qmp_send`: the message in a zero-padded 64-byte buffer after a length word of 64, then wait until the always-on processor has cleared the length.
fn qmp_send(msg: &[u8]) -> bool {
    let q = va(QMP_VA);
    let offset = rd(q, 0x38) as usize;
    let mut buf = [0u8; 64];
    buf[..msg.len()].copy_from_slice(msg);
    for (i, c) in buf.chunks(4).enumerate() {
        wr(q, offset + 4 + 4 * i, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    wr(q, offset, 64);
    let _ = rd(q, offset);
    qmp_kick();
    if wait_us(1_000_000, || rd(q, offset) == 0) {
        true
    } else {
        wr(q, offset, 0);
        false
    }
}

/// `qcom_q6v5_prepare`'s first message to the always-on processor (and `unprepare`'s opposite one).
fn qmp_load_state(on: bool) {
    if !aux_map() || !qmp_open() {
        return;
    }
    let ok = qmp_send(if on { b"{class: image, res: load_state, name: modem, val: on}" } else { b"{class: image, res: load_state, name: modem, val: off}" });
    println!("[modemd] qmp: load state of the modem image {}: {}", if on { "on" } else { "off" }, if ok { "acknowledged" } else { "NOT acknowledged" });
}

/// The apps' half of the SMP2P handshake, as `smp2p.c` and the audio code do it: our outgoing item (428), 16 entries, none valid, version 1 with the SSR-ack feature, in the
/// partition shared with the modem (allocated under the shared memory's hardware lock), then a kick of the modem's interrupt.
/// Linux's GLINK driver at probe (long before the modem boots): the descriptor (item 478, 32 bytes) and our transmit FIFO (item 479, 0x4000 bytes) in the partition shared with the modem,
/// allocated under the shared memory's hardware lock and zeroed. The modem then finds them and allocates only its own FIFO (item 480).
fn glink_prealloc() {
    let Some(base) = smem_base() else { return };
    if !aux_map() {
        return;
    }
    let (mutex, toc) = (va(MUTEX_VA), SMEM_BYTES - 0x1000);
    let part = 0xB9000usize;
    if rd(base, toc + 8) < 11 {
        return;
    }
    let mut locked = false;
    for _ in 0..1_000_000 {
        wr(mutex, 0, 1);
        if rd(mutex, 0) == 1 {
            locked = true;
            break;
        }
    }
    if !locked {
        println!("[modemd] glink: could not take the shared memory's lock");
        return;
    }
    for (id, size) in [(478u32, 32usize), (479, 0x4000)] {
        if smem_find(base, part, id as usize).is_some() {
            println!("[modemd] glink: item {id} exists already");
            continue;
        }
        let (free, cached) = (rd(base, part + 12) as usize, rd(base, part + 16) as usize);
        if free + 16 + size > cached {
            println!("[modemd] glink: the partition is full");
            break;
        }
        wr(base, part + free, 0xA5A5 | id << 16);
        wr(base, part + free + 4, size as u32);
        wr(base, part + free + 8, 0);
        wr(base, part + free + 12, 0);
        for i in 0..size / 4 {
            wr(base, part + free + 16 + 4 * i, 0);
        }
        wr(base, part + 12, (free + 16 + size) as u32);
        println!("[modemd] glink: item {id} ({size:#x} bytes) allocated at {:#x} before the modem starts", part + free + 16);
    }
    wr(mutex, 0, 0);
}

static SMP2P_EARLY: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// `early`: as Linux's smp2p driver does at probe, long before the modem boots: the item is allocated and the header written with the two outgoing entries the device tree gives it,
/// `master-kernel` (the stop bit) and `ipa`, both 0 and valid, and the modem is not kicked. After that a later call only kicks the modem and leaves the item as it is.
fn smp2p_handshake(early: bool) -> bool {
    let Some(base) = smem_base() else { return false };
    if !aux_map() {
        println!("[modemd] smp2p: the mailbox or lock page is not mapped");
        return false;
    }
    let (mbox, mutex) = (va(MBOX_VA), va(MUTEX_VA));
    let toc = SMEM_BYTES - 0x1000;
    let mut part = None;
    for i in 0..(rd(base, toc + 8) as usize).min(12) {
        let e = toc + 32 + 48 * i;
        let (off, size, hosts) = (rd(base, e) as usize, rd(base, e + 4) as usize, rd(base, e + 12));
        if off != 0 && off + size <= SMEM_BYTES && hosts & 0xFFFF == 0 && hosts >> 16 == 1 {
            part = Some(off);
        }
    }
    let Some(part) = part else {
        println!("[modemd] smp2p: no partition shared with the modem");
        return false;
    };
    let mut locked = false;
    for _ in 0..1_000_000 {
        wr(mutex, 0, 1);
        if rd(mutex, 0) == 1 {
            locked = true;
            break;
        }
    }
    if !locked {
        println!("[modemd] smp2p: could not take the shared memory's lock");
        return false;
    }
    let out = match smem_find(base, part, 428) {
        Some(o) => o,
        None => {
            let (free, cached) = (rd(base, part + 12) as usize, rd(base, part + 16) as usize);
            let size = 20 + 16 * 20;
            if free + 16 + size > cached {
                wr(mutex, 0, 0);
                println!("[modemd] smp2p: the partition is full");
                return false;
            }
            wr(base, part + free, 0xA5A5 | 428 << 16);
            wr(base, part + free + 4, size as u32);
            wr(base, part + free + 8, 0);
            wr(base, part + free + 12, 0);
            wr(base, part + 12, (free + 16 + size) as u32); // after the header: the modem may read the list without the lock
            part + free + 16
        }
    };
    wr(mutex, 0, 0);
    if !early && SMP2P_EARLY.load(core::sync::atomic::Ordering::Relaxed) {
        wr(mbox, 0xC, 1 << 14);
        println!("[modemd] smp2p: our item 428 was published before the modem started; the modem's interrupt kicked (bit 14)");
        return true;
    }
    // the header: magic, version (1) with the features, pids (ours 0, the modem's 1), 16 entries total and none valid (or the two entries); the version last
    for i in 0..(340 / 4) {
        wr(base, out + 4 * i, 0);
    }
    wr(base, out, 0x504D_5324);
    wr(base, out + 8, 1 << 16);
    if early && option_env!("FAJITA_MODEM_SSR").is_none() {
        for (i, name) in [&b"master-kernel"[..], &b"ipa"[..]].into_iter().enumerate() {
            let mut n = [0u8; 16];
            n[..name.len()].copy_from_slice(name);
            for k in 0..4 {
                wr(base, out + 20 + 20 * i + 4 * k, u32::from_le_bytes([n[4 * k], n[4 * k + 1], n[4 * k + 2], n[4 * k + 3]]));
            }
        }
        wr(base, out + 12, 16 | 2 << 16);
        wr(base, out + 4, 1 | 1 << 8);
        SMP2P_EARLY.store(true, core::sync::atomic::Ordering::Relaxed);
        println!("[modemd] smp2p: our item 428 published at {out:#x} before the modem starts, with the entries master-kernel and ipa");
        return true;
    }
    if early {
        wr(base, out + 12, 16);
        wr(base, out + 4, 1 | 1 << 8);
        SMP2P_EARLY.store(true, core::sync::atomic::Ordering::Relaxed);
        println!("[modemd] smp2p: our item 428 published at {out:#x} before the modem starts, no entries yet (as Linux's driver at probe)");
        return true;
    }
    wr(base, out + 12, 16);
    wr(base, out + 4, 1 | 1 << 8);
    wr(mbox, 0xC, 1 << 14);
    println!("[modemd] smp2p: our item 428 published at {out:#x}, the modem's interrupt kicked (bit 14)");
    true
}

/// The windows this task has on the modem's world (the shared memory, the mailbox page, the lock page) as the `Env` of `metallium-qcom`.
struct QcomEnv;
static QCOM_ENV: QcomEnv = QcomEnv;

fn qcom_ptr(pa: u64) -> usize {
    if (0x8600_0000..0x8600_0000 + SMEM_BYTES as u64).contains(&pa) {
        va(SMEM_VA) + (pa - 0x8600_0000) as usize
    } else if pa & !0xFFF == 0x1799_0000 {
        va(MBOX_VA) + (pa & 0xFFF) as usize
    } else if pa & !0xFFF == 0x01F4_3000 {
        va(MUTEX_VA) + (pa & 0xFFF) as usize
    } else {
        println!("[modemd] address {pa:#x} is outside this task's windows");
        exit(2)
    }
}

impl metallium_qcom::Env for QcomEnv {
    fn read32(&self, pa: u64) -> u32 {
        // SAFETY: `qcom_ptr` checked that `pa` lies in a mapped window (device memory); aligned word access.
        unsafe { read_volatile(qcom_ptr(pa) as *const u32) }
    }
    fn write32(&self, pa: u64, v: u32) {
        // SAFETY: as `read32`.
        unsafe { write_volatile(qcom_ptr(pa) as *mut u32, v) }
    }
    fn read8(&self, pa: u64) -> u8 {
        // SAFETY: as `read32`, one byte.
        unsafe { read_volatile(qcom_ptr(pa) as *const u8) }
    }
    fn write8(&self, pa: u64, v: u8) {
        // SAFETY: as `read32`, one byte.
        unsafe { write_volatile(qcom_ptr(pa) as *mut u8, v) }
    }
    fn micros(&self) -> u64 {
        ticks_us()
    }
    fn sleep_us(&self, us: u64) {
        sleep_us(us)
    }
    fn log(&self, args: core::fmt::Arguments) {
        println!("{}", args);
    }
}

fn qcom_write32(pa: u64, v: u32) {
    // SAFETY: inside a mapped window, see `qcom_ptr`.
    unsafe { write_volatile(qcom_ptr(pa) as *mut u32, v) }
}

fn qcom_read32(pa: u64) -> u32 {
    // SAFETY: inside a mapped window, see `qcom_ptr`.
    unsafe { read_volatile(qcom_ptr(pa) as *const u32) }
}

/// The modem's crash reason, as Linux reads it on a fatal error (`qcom_q6v5_...`: `qcom_smem_get(QCOM_SMEM_HOST_ANY, 421, ..)`): the global heap's item 421, a text. The global
/// heap starts the shared memory: `struct smem_header` (proc_comm 64 bytes, versions 128, then initialized, free_offset, available, reserved) and its item table of 16-byte entries
/// (allocated, offset, size, aux_base) from +208.
fn crash_reason() {
    let Some(base) = smem_base() else { return };
    // the partitions first: item 421 in any of them, and every item of the partitions the modem is a host of
    let toc = SMEM_BYTES - 0x1000;
    for i in 0..(rd(base, toc + 8) as usize).min(20) {
        let t = toc + 32 + 48 * i;
        let (off, size, hosts) = (rd(base, t) as usize, rd(base, t + 4) as usize, rd(base, t + 12));
        if i >= 12 {
            println!("[modemd] crash reason: partition {i}: offset {off:#x}, size {size:#x}, hosts {:#x} and {:#x}", hosts & 0xFFFF, hosts >> 16);
        }
        // (only partitions the apps are a host of: the others, between two other processors, are not readable from here and a read stops the machine)
        if off == 0 || off + size > SMEM_BYTES || size < 64 || !(hosts & 0xFFFF == 0 || hosts >> 16 == 0 || (hosts & 0xFFFF == 0xFFFE && hosts >> 16 == 0xFFFE)) {
            continue;
        }
        let involves_modem = hosts & 0xFFFF == 1 || hosts >> 16 == 1;
        if involves_modem || hosts & 0xFFFF == 0xFFFE {
            // the cached half: items allocated downwards from `offset_free_cached` to the partition's end (Linux's lookup goes on there when the uncached half has no such item)
            let (free, cached) = (rd(base, off + 12) as usize, rd(base, off + 16) as usize);
            println!("[modemd] crash reason: partition {i}: uncached free {free:#x}, cached starts {cached:#x} (of {size:#x})");
            let mut words = [0u32; 12];
            for k in 0..12 {
                if off + cached + 4 * k + 4 <= off + size {
                    words[k] = rd(base, off + cached + 4 * k);
                }
            }
            println!("[modemd] crash reason: partition {i} cached words {:x?}", words);
            if hosts & 0xFFFF == 0xFFFE {
                // the global partition's uncached items
                let mut p = 32usize;
                let mut ids = [0u16; 40];
                let mut ni = 0;
                while p + 16 <= free && off + p + 16 <= SMEM_BYTES && ni < 40 {
                    let w0 = rd(base, off + p);
                    if w0 as u16 != 0xA5A5 {
                        break;
                    }
                    let (sz, pads) = (rd(base, off + p + 4) as usize, rd(base, off + p + 8));
                    ids[ni] = (w0 >> 16) as u16;
                    ni += 1;
                    p += 16 + (pads >> 16) as usize + sz;
                }
                println!("[modemd] crash reason: global partition holds items {:?}", &ids[..ni]);
            }
        }
        if let Some(at) = smem_find(base, off, 421) {
            let mut text = [0u8; 120];
            let mut n = 0;
            for k in 0..120 {
                let b = rd8(base, at + k);
                if b == 0 {
                    break;
                }
                text[n] = if (0x20..0x7F).contains(&b) { b } else { b'.' };
                n += 1;
            }
            println!("[modemd] crash reason: item 421 in partition {i} ({:#x} and {:#x}): \"{}\"", hosts & 0xFFFF, hosts >> 16, core::str::from_utf8(&text[..n]).unwrap_or("?"));
        }
        if involves_modem {
            let free = rd(base, off + 12) as usize;
            let mut p = 32usize;
            let mut items = [0u16; 24];
            let mut ni = 0;
            while p + 16 <= free && off + p + 16 <= SMEM_BYTES && ni < 24 {
                let w0 = rd(base, off + p);
                if w0 as u16 != 0xA5A5 {
                    break;
                }
                let (size, pads) = (rd(base, off + p + 4) as usize, rd(base, off + p + 8));
                items[ni] = (w0 >> 16) as u16;
                ni += 1;
                p += 16 + (pads >> 16) as usize + size;
            }
            println!("[modemd] crash reason: partition {i} (hosts {:#x} and {:#x}) holds items {:?}", hosts & 0xFFFF, hosts >> 16, &items[..ni]);
        }
    }
    println!("[modemd] crash reason: header words 64.. {:#x} {:#x} {:#x} {:#x}; item table entries 421..: {:#x} {:#x} {:#x} {:#x}", rd(base, 192), rd(base, 196), rd(base, 200), rd(base, 204), rd(base, 208 + 16 * 421), rd(base, 208 + 16 * 421 + 4), rd(base, 208 + 16 * 421 + 8), rd(base, 208 + 16 * 421 + 12));
    let e = 208 + 16 * 421;
    let (allocated, off, size) = (rd(base, e), rd(base, e + 4) as usize, rd(base, e + 8) as usize);
    if allocated == 0 || off == 0 || off + size > SMEM_BYTES || size == 0 {
        println!("[modemd] crash reason: item 421 is not allocated (allocated {allocated:#x}, offset {off:#x}, size {size:#x})");
        return;
    }
    let mut text = [0u8; 200];
    let mut n = 0;
    for i in 0..size.min(200) {
        let b = rd8(base, off + i);
        if b == 0 {
            break;
        }
        text[n] = if (0x20..0x7F).contains(&b) { b } else { b'.' };
        n += 1;
    }
    println!("[modemd] crash reason (item 421, {size} bytes): \"{}\"", core::str::from_utf8(&text[..n]).unwrap_or("?"));
}

/// Every word of the modem mailbox page (the registers the boot ROM and the MBA use to talk to the apps). The Q6's own registers are not read here: after the modem's fatal error a read of them stops the machine.
fn rmb_dump(w: &Windows) {
    println!("[modemd] mailbox page: PBL {:#x}, MBA image {:#x}, MBA status {:#x}, MSS status {:#x}", rd(w.rmb, RMB_PBL_STATUS), rd(w.rmb, RMB_MBA_IMAGE), rd(w.rmb, RMB_MBA_STATUS), rd(w.rmb, RMB_MSS_STATUS));
    for row in 0..8 {
        let o = row * 16;
        println!("[modemd] mailbox +{o:#04x}: {:#010x} {:#010x} {:#010x} {:#010x}", rd(w.rmb, o), rd(w.rmb, o + 4), rd(w.rmb, o + 8), rd(w.rmb, o + 12));
    }
}

/// GLINK with the modem: wait for its descriptor and FIFO, send VERSION, answer what it sends and list the channels it opens.
fn glink_probe(w: &Windows) {
    metallium_qcom::install(&QCOM_ENV, &metallium_qcom::SDM845_MODEM);
    println!("[modemd] glink: waiting for the modem's link (up to 15 s), then listening for 10 s");
    // what the modem has put in the partition shared with it: every item's number and size, and the GLINK descriptor's words
    if let Some(base) = smem_base() {
        let toc = SMEM_BYTES - 0x1000;
        for i in 0..(rd(base, toc + 8) as usize).min(12) {
            let e = toc + 32 + 48 * i;
            let (off, hosts) = (rd(base, e) as usize, rd(base, e + 12));
            if hosts & 0xFFFF == 0 && hosts >> 16 == 1 {
                let free = rd(base, off + 12) as usize;
                println!("[modemd] glink: partition at {off:#x}, free offset {free:#x}");
                let mut p = 32usize;
                while p + 16 <= free {
                    let w0 = rd(base, off + p);
                    if w0 as u16 != 0xA5A5 {
                        println!("[modemd] glink: bad item header {w0:#x} at {p:#x}");
                        break;
                    }
                    let (size, pads) = (rd(base, off + p + 4) as usize, rd(base, off + p + 8));
                    println!("[modemd] glink:   item {} size {size:#x} at {:#x}", w0 >> 16, off + p + 16 + (pads >> 16) as usize);
                    p += 16 + (pads >> 16) as usize + size;
                }
            }
        }
    }
    match metallium_qcom::open_link(15_000, 0) {
        Ok(mut s) => {
            // 30 s: pump the link, print every change in the modem's SMP2P entries, and resend the GLINK kick at 5 s and the SMP2P kick at 10 s
            let base = smem_base().unwrap_or(0);
            let item = smem_find(base, 0xB9000, 435);
            let mut last = [u32::MAX; 16];
            let t0 = ticks_us();
            let (mut kicked5, mut kicked10) = (false, false);
            while ticks_us() - t0 < 30_000_000 {
                s.run_until(200, |_| false);
                if let Some(item) = item {
                    let valid = (rd(base, item + 12) >> 16) as usize;
                    for i in 0..valid.min(16) {
                        let v = rd(base, item + 20 + 20 * i + 16);
                        if last[i] != v {
                            last[i] = v;
                            println!("[modemd] glink: at {} ms the modem's SMP2P entry {i} is {v:#x}", (ticks_us() - t0) / 1000);
                            if i == 1 && v & 1 != 0 {
                                crash_reason();
                                rmb_dump(w);
                            }
                        }
                    }
                }
                if !kicked5 && ticks_us() - t0 > 5_000_000 {
                    kicked5 = true;
                    qcom_write32(0x1799_000C, 1 << 12);
                    println!("[modemd] glink: kicked bit 12 again");
                }
                if !kicked10 && ticks_us() - t0 > 10_000_000 {
                    kicked10 = true;
                    qcom_write32(0x1799_000C, 1 << 14);
                    println!("[modemd] glink: kicked bit 14");
                }
            }
            println!("[modemd] glink: the link is up; our channel ids {:?}, theirs mirrored {:?}", s.next_lcid, &s.lcid_of[..8]);
            if let (Some(d), Some(r)) = (metallium_qcom::find_item(478), metallium_qcom::find_item(480)) {
                let (rdw, tx) = (|a: u64| qcom_read32(a), metallium_qcom::find_item(479).unwrap_or(0));
                println!("[modemd] glink: descriptor {:#x} {:#x} {:#x} {:#x} | the modem's FIFO starts {:#x} {:#x} {:#x} {:#x} | ours {:#x} {:#x}", rdw(d), rdw(d + 4), rdw(d + 8), rdw(d + 12), rdw(r), rdw(r + 4), rdw(r + 8), rdw(r + 12), rdw(tx), rdw(tx + 4));
            }
        }
        Err(e) => println!("[modemd] glink: {e}"),
    }
}

/// Look for the modem's own signs of life: its SMP2P item (the modem's outgoing table, item 435 on this phone: `qcom,smem = <435>, <428>` of `smp2p-mpss`) appearing in the
/// shared memory, and what it says (entries `slave-kernel`: bit 0 fatal, bit 1 ready, bit 2 handover, bit 3 stop-ack, bit 7 shutdown-ack: `mss_pil` of sdm845.dtsi). Reads only; nothing is written to the modem's side.
/// What Linux's SMP2P driver does when the modem's interrupt arrives (msm_smp2p.c): once the modem's item has a version, the negotiation is complete and the outgoing entries are
/// created in the order `ipa`, `master-kernel`, `rdbg`, `smp2p`, each followed by an interrupt; and the restart handshake: whenever the modem's `restart_done` flag (header flags bit 0)
/// differs from our `restart_ack` (bit 1), toggle ours and interrupt. `made` counts the entries created.
fn smp2p_service(base: usize, modem_item: usize, made: &mut usize) {
    let Some(out) = smem_find(base, 0xB9000, 428) else { return };
    let mbox = va(MBOX_VA);
    if *made < 4 && rd(base, modem_item + 4) & 0xFF != 0 {
        let name: &[u8] = [&b"ipa"[..], b"master-kernel", b"rdbg", b"smp2p"][*made];
        let mut n = [0u8; 16];
        n[..name.len()].copy_from_slice(name);
        let e = out + 20 + 20 * *made;
        for k in 0..4 {
            wr(base, e + 4 * k, u32::from_le_bytes([n[4 * k], n[4 * k + 1], n[4 * k + 2], n[4 * k + 3]]));
        }
        wr(base, e + 16, 0);
        *made += 1;
        wr(base, out + 12, 16 | (*made as u32) << 16);
        wr(mbox, 0xC, 1 << 14);
        println!("[modemd] smp2p: entry {} \"{}\" created after {} us", *made - 1, core::str::from_utf8(name).unwrap_or("?"), ticks_us() % 1_000_000_000);
    }
    let (fin, fout) = (rd(base, modem_item + 16), rd(base, out + 16));
    if fin & 1 != (fout >> 1) & 1 {
        wr(base, out + 16, fout ^ 2);
        wr(mbox, 0xC, 1 << 14);
        println!("[modemd] smp2p: the modem's restart flag is {} and ours was {}: acknowledged (flags now {:#x})", fin & 1, (fout >> 1) & 1, fout ^ 2);
    }
}

/// The partition shared with the modem: every item in it (id, size) and the GLINK descriptor's words.
fn partition_dump(base: usize) {
    let part = 0xB9000usize;
    let (free, cached) = (rd(base, part + 12) as usize, rd(base, part + 16) as usize);
    println!("[modemd] partition {part:#x}: free offset {free:#x}, cached {cached:#x}");
    let mut at = 32usize;
    let mut n = 0;
    while at + 16 <= free && n < 24 {
        let h = rd(base, part + at);
        let (sz, pad) = (rd(base, part + at + 4) as usize, rd(base, part + at + 8) as usize);
        println!("[modemd]   item {} at {:#x}: size {:#x}, padding {:#x}", h >> 16, at + 16, sz, pad & 0xFFFF);
        if h & 0xFFFF != 0xA5A5 {
            println!("[modemd]   (bad item header {h:#x})");
            break;
        }
        at += 16 + sz + (pad & 0xFFFF);
        n += 1;
    }
    if let Some(d) = smem_find(base, part, 478) {
        println!("[modemd] descriptor 478: {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}", rd(base, d), rd(base, d + 4), rd(base, d + 8), rd(base, d + 12), rd(base, d + 16), rd(base, d + 20), rd(base, d + 24), rd(base, d + 28));
    }
    if let Some(f) = smem_find(base, part, 480) {
        println!("[modemd] the modem's FIFO 480 starts {:#x} {:#x} {:#x} {:#x}", rd(base, f), rd(base, f + 4), rd(base, f + 8), rd(base, f + 12));
    }
}

fn smem_watch(w: &Windows, seconds: u64) -> bool {
    let Some(base) = smem_base() else { return false };
    let toc = SMEM_BYTES - 0x1000;
    let (magic, n) = (rd(base, toc), rd(base, toc + 8) as usize);
    println!("[modemd] smem: partition table magic {magic:#x} ({}), {n} entries", if magic == 0x434F_5424 { "$TOC" } else { "NOT $TOC" });
    let mut parts = [(0usize, 0usize, 0u32); 12];
    let mut np = 0;
    for i in 0..n.min(12) {
        let e = toc + 32 + 48 * i;
        let (off, size, hosts) = (rd(base, e) as usize, rd(base, e + 4) as usize, rd(base, e + 12));
        println!("[modemd] smem: partition {i}: offset {off:#x}, size {size:#x}, hosts {} and {}", hosts & 0xFFFF, hosts >> 16);
        if off != 0 && off + size <= SMEM_BYTES {
            parts[np] = (off, size, hosts);
            np += 1;
        }
    }
    let t0 = ticks_us();
    let mut last = [0u32; 17];
    let mut announced = false;
    let mut ready = false;
    let ssr = option_env!("FAJITA_MODEM_SSR").is_some();
    let (mut made, mut extra, mut lastflags) = (0usize, 0u32, 0xFFFF_FFFFu32);
    let mut kicks = 0u32;
    'outer: while ticks_us() - t0 < seconds * 1_000_000 {
        for &(off, _, hosts) in &parts[..np] {
            // the modem's table is in the partition shared by the apps (host 0) and the modem (host 1)
            if !(hosts & 0xFFFF == 0 && hosts >> 16 == 1 || hosts & 0xFFFF == 1 && hosts >> 16 == 0) {
                continue;
            }
            let Some(item) = smem_find(base, off, 435) else { continue };
            if !announced {
                announced = true;
                println!("[modemd] smem: the modem published item 435 at {item:#x} after {} ms; magic {:#x}, version/features {:#x}, pids {:#x}, entries {:#x}", (ticks_us() - t0) / 1000, rd(base, item), rd(base, item + 4), rd(base, item + 8), rd(base, item + 12));
            }
            if ssr {
                if option_env!("FAJITA_MODEM_GLINKPRE").is_some() && made >= 4 && kicks < 40 {
                    // the apps' GLINK edge is up (items 478/479 exist): signal it to the modem, as Linux's driver does when it registers the edge
                    wr(va(MBOX_VA), 0xC, 1 << 12);
                    kicks += 1;
                    if kicks == 1 {
                        println!("[modemd] glink: the modem's GLINK interrupt kicked (bit 12) at {} ms", (ticks_us() - t0) / 1000);
                    }
                }
                smp2p_service(base, item, &mut made);
                let f = rd(base, item + 16);
                if f != lastflags {
                    lastflags = f;
                    println!("[modemd] smem: the modem's header flags are {f:#x} (at {} ms)", (ticks_us() - t0) / 1000);
                }
            }
            let valid = (rd(base, item + 12) >> 16) as usize;
            for i in 0..valid.min(16) {
                let e = item + 20 + 20 * i;
                let v = rd(base, e + 16);
                if last[i] != v || last[16] == 0 {
                    let mut name = [b'.'; 16];
                    for k in 0..4 {
                        name[4 * k..4 * k + 4].copy_from_slice(&rd(base, e + 4 * k).to_le_bytes());
                    }
                    let len = name.iter().position(|&b| b == 0).unwrap_or(16);
                    println!("[modemd] smem: modem entry {i} \"{}\" = {v:#x} (at {} ms)", core::str::from_utf8(&name[..len]).unwrap_or("?"), (ticks_us() - t0) / 1000);
                    last[i] = v;
                    if len == 12 && &name[..12] == b"slave-kernel" {
                        if v & 2 != 0 { ready = true; }
                        if v & 1 != 0 { // fatal bit set by the modem's ERR_FATAL path
                            println!("[modemd] smem: FATAL bit set in slave-kernel at {} ms (v={v:#010x})", (ticks_us() - t0) / 1000);
                            FATAL_SEEN.store(true, core::sync::atomic::Ordering::Relaxed);
                            break 'outer;
                        }
                    }
                }
            }
            last[16] = 1;
        }
        if ready {
            if !ssr {
                break;
            }
            extra += 1;
            if extra > 15_000 {
                break;
            }
        }
        sleep_us(if ssr { 1_000 } else { 100_000 });
    }
    w.mailbox("after watching the shared memory");
    if option_env!("FAJITA_MODEM_GLINKPRE").is_some() {
        partition_dump(base);
    }
    println!("[modemd] smem: {} ({} s watched)", if ready { "the modem reports READY" } else if announced { "the modem published its table but is not ready" } else { "the modem published nothing" }, (ticks_us() - t0) / 1_000_000);
    ready
}

/// `q6v5_mpss_load`'s announcements for the whole image: the region to the modem's side, the start address, "load ready", then the running total of the segments' memory sizes after
/// each segment, and the MBA's verdict (status 4 = every segment authenticated, the modem started). The memory stays with the modem's side until the reset.
fn full_load(w: &Windows) {
    match smem_item_present() {
        Some((at, magic)) => println!("[modemd] smem before the load: the modem's item 435 is ALREADY there at {at:#x} (magic {magic:#x}): a leftover of an earlier boot"),
        None => println!("[modemd] smem before the load: the modem's item 435 is not there yet"),
    }
    // (the payload test shares the memory with the modem's side, as Linux does while it loads: the apps must be able to write the page the MBA left unlocked)
    let r = if option_env!("FAJITA_MODEM_PAYLOAD").is_some() {
        mem_assign(SLOT_REGION, 0, REGION_BYTES, &[VMID_HLOS], &[(VMID_HLOS, PERM_RW), (VMID_MSS_MSA, PERM_RW)])
    } else {
        give(SLOT_REGION, 0, REGION_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW)
    };
    println!("[modemd] full load: the modem's memory to the modem side: {r}");
    if r != 0 {
        return;
    }
    REGION_AWAY.store(true, core::sync::atomic::Ordering::Relaxed);
    // FAJITA_MODEM_PAYLOAD=<hex bytes>: the modem's entry point is replaced after the MBA has hashed it (docs: finding.md, experiment 15): the first 0x800 bytes of segment 0 are announced
    // alone, the page they are in stays unlocked, the payload goes over its first bytes, and the rest is announced. The payload writes 0xCAFE0001 to the boot mailbox's status word
    // (MSS_RMB + 0xC, physical 0x0418000C), which this reads: the MBA leaves 4 there.
    let payload = option_env!("FAJITA_MODEM_PAYLOAD").map(hex_bytes);
    wr(w.rmb, RMB_CODE_START, REGION_PA);
    wr(w.rmb, RMB_COMMAND, CMD_LOAD_READY);
    let (t0, mut total) = (ticks_us(), 0u32);
    for (i, (pa, filesz, memsz)) in segments().enumerate() {
        if let (0, Some(p)) = (i, payload.as_ref()) {
            // the first half page is hashed as soon as it is announced
            wr(w.rmb, RMB_CODE_LENGTH, 0x800);
            sleep_us(20_000);
            for (k, ch) in p.chunks(4).enumerate() {
                let mut word = [0u8; 4];
                word[..ch.len()].copy_from_slice(ch);
                wr(w.region, 4 * k, u32::from_le_bytes(word));
            }
            println!("[modemd] payload test: {} bytes written over the entry point after the hash; first word now {:#010x}", p.len(), rd(w.region, 0));
            sleep_us(20_000);
        }
        total += memsz;
        wr(w.rmb, RMB_CODE_LENGTH, total);
        let t = ticks_us();
        let mut st = rd(w.rmb, RMB_MBA_STATUS);
        while ticks_us() - t < 20_000 && (st as i32) >= 0 {
            st = rd(w.rmb, RMB_MBA_STATUS);
        }
        println!("[modemd] full load: segment {i} at {pa:#x} ({filesz:#x} of {memsz:#x} bytes, total {total:#x}): MBA status {st:#x}{}", if (st as i32) < 0 { " REFUSED" } else { "" });
        if (st as i32) < 0 {
            return;
        }
    }
    let mut st = 0;
    let done = wait_us(30_000_000, || {
        st = rd(w.rmb, RMB_MBA_STATUS);
        st == 4 || (st as i32) < 0
    });
    println!(
        "[modemd] full load: all announced after {} ms; MBA status {st:#x}: {}",
        (ticks_us() - t0) / 1000,
        if st == 4 { "every segment authenticated, the modem is started" } else if !done { "no verdict in 30 s" } else { "REFUSED" }
    );
    if let (4, true) = (st, payload.is_some()) {
        let seen = wait_us(5_000_000, || rd(w.rmb, RMB_MBA_STATUS) != 4);
        let now = rd(w.rmb, RMB_MBA_STATUS);
        println!("[modemd] payload test: the status word is {now:#010x} {} ms after the start: {}", (ticks_us() - t0) / 1000, if now == 0xCAFE_0001 { "THE PAYLOAD RAN IN THE MODEM" } else if seen { "something else wrote it" } else { "nothing wrote it" });
    }
    if st == 4 {
        let shaken = option_env!("FAJITA_MODEM_SMP2P").is_some() && smp2p_handshake(false);
        let ready = smem_watch(w, 60);
        if shaken && ready {
            glink_probe(w);
        }
    }
}

/// The bytes of a string of hex digits (an odd digit count drops the last).
fn hex_bytes(s: &str) -> alloc::vec::Vec<u8> {
    let d = |c: u8| (c as char).to_digit(16).unwrap_or(0) as u8;
    s.as_bytes().chunks_exact(2).map(|p| d(p[0]) << 4 | d(p[1])).collect()
}

fn crc_update(c: u32, b: u8) -> u32 {
    CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8)
}

/// The modem image over USB: wait for the kernel's `load` to finish (the host sent the segments' bytes), check the staged copy against the kernel's CRC-32, copy each segment to its
/// address in the modem's memory, read it back, and compare the CRC-32 of the two copies segment by segment.
fn deliver() {
    if mem_map(SLOT_STAGE, STAGE_VA, false) != 0 {
        println!("[modemd] load: no staging buffer in this machine");
        return;
    }
    let hdr = va(STAGE_VA) as *const u32;
    // SAFETY: the first page of the mapped staging buffer; aligned 32-bit volatile reads.
    let word = |i: usize| unsafe { read_volatile(hdr.add(i)) };
    println!("[modemd] load: waiting for the host (scripts/usb-load.py)");
    let mut waited = 0u64;
    while !(word(0) == 0x4441_4F4C && word(1) == 1) {
        sleep_us(500_000);
        waited += 1;
        if waited % 40 == 0 {
            println!("[modemd] load: still waiting ({} s)", waited / 2);
        }
    }
    let (len, want) = (word(2) as u64 | (word(3) as u64) << 32, word(4));
    // SAFETY: the data after the header page, `len` bytes (the kernel checked the length against the buffer); read-only mapping.
    let data = unsafe { core::slice::from_raw_parts((va(STAGE_VA) + 4096) as *const u8, len as usize) };
    let t0 = ticks_us();
    let mut c = !0u32;
    for &b in data {
        c = crc_update(c, b);
    }
    println!("[modemd] load: {len} bytes staged, CRC-32 of the staged copy {:08x}, the kernel's {want:08x}: {}", !c, if !c == want { "same" } else { "DIFFERENT" });
    let total: u64 = segments().map(|(_, f, _)| f as u64).sum();
    if total != len {
        println!("[modemd] load: the metadata's segments hold {total} bytes, the host sent {len}: not copying");
        return;
    }
    let (mut at, mut bad, mut n) = (0usize, 0, 0);
    for (pa, filesz, _) in segments() {
        if filesz == 0 {
            continue;
        }
        let (src, dst) = (&data[at..at + filesz as usize], va(REGION_VA) + (pa - REGION_PA) as usize);
        let mut staged = !0u32;
        for (i, ch) in src.chunks(4).enumerate() {
            let mut w = [0u8; 4];
            w[..ch.len()].copy_from_slice(ch);
            for &b in ch {
                staged = crc_update(staged, b);
            }
            if ch.len() == 4 {
                wr(dst, 4 * i, u32::from_le_bytes(w));
            } else {
                for (k, &b) in ch.iter().enumerate() {
                    // SAFETY: a byte inside the segment's range of the modem region (device memory), as the 32-bit stores above.
                    unsafe { write_volatile((dst + 4 * i + k) as *mut u8, b) };
                }
            }
        }
        let mut back = !0u32;
        for i in (0..filesz as usize).step_by(4) {
            let w = rd(dst, i).to_le_bytes();
            for &b in &w[..(filesz as usize - i).min(4)] {
                back = crc_update(back, b);
            }
        }
        let same = staged == back;
        if !same {
            bad += 1;
        }
        n += 1;
        println!("[modemd] load: segment at {pa:#x}, {filesz} bytes, CRC-32 {:08x} in the memory, {:08x} staged: {}", !back, !staged, if same { "same" } else { "DIFFERENT" });
        at += filesz as usize;
    }
    println!("[modemd] load: {n} segments copied to the modem's memory, {bad} differ; checked in {} ms", (ticks_us() - t0) / 1000);
    DELIVERED.store(bad == 0 && n > 0, core::sync::atomic::Ordering::Relaxed);
}

pub fn modemd() -> ! {
    println!("[modemd] starting");
    fetch_images();
    let maps = [(SLOT_Q6, Q6_VA), (SLOT_RMB, RMB_VA), (SLOT_AOSS, AOSS_VA), (SLOT_PDC, PDC_VA), (SLOT_HALT, HALT_VA), (SLOT_MBA, MBA_VA), (SLOT_META, META_VA), (SLOT_REGION, REGION_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[modemd] mapping failed");
        exit(1)
    }
    let w = Windows { q6: va(Q6_VA), rmb: va(RMB_VA), aoss: va(AOSS_VA), pdc: va(PDC_VA), halt: va(HALT_VA), mba: va(MBA_VA), meta: va(META_VA), region: va(REGION_VA) };
    if option_env!("FAJITA_MODEM_LOAD").is_some() {
        deliver();
    }
    println!("[modemd] flags: early {:?} glinkpre {:?} ipa {:?} rmtfs {:?}", option_env!("FAJITA_MODEM_EARLY"), option_env!("FAJITA_MODEM_GLINKPRE"), option_env!("FAJITA_IPA_START"), option_env!("FAJITA_MODEM_RMTFS"));
    if option_env!("FAJITA_MODEM_EARLY").is_some() {
        smp2p_handshake(true);
    }
    if option_env!("FAJITA_MODEM_GLINKPRE").is_some() {
        glink_prealloc();
    }
    if option_env!("FAJITA_IPA_START").is_some() {
        // Lineage has the IPA's own firmware loaded and running before it boots the modem (the notifier tells the IPA driver "before power up" first)
        let mode = option_env!("FAJITA_IPA_START").unwrap_or("1");
        if mode != "fw" {
            println!("[modemd] IPA clock: {:?}", ask(SLOT_POWERD, OP_IPA_CLOCK, 1));
            sleep_us(500_000);
        }
        if mode != "clock" {
            println!("[modemd] IPA firmware start ...");
            sleep_us(500_000);
            println!("[modemd] IPA firmware start: {}", coproc_start(3));
            sleep_us(500_000);
        }
    }
    if option_env!("FAJITA_MODEM_RMTFS").is_some() {
        let r = mem_assign(SLOT_RMTFS, 0, RMTFS_BYTES, &[VMID_HLOS], &[(VMID_HLOS, PERM_RW), (VMID_MSS_MSA, PERM_RW)]);
        println!("[modemd] the modem's remote-filesystem memory shared with the modem: {r}");
    }
    let repeat: u32 = option_env!("FAJITA_MODEM_REPEAT").and_then(|v| v.parse().ok()).unwrap_or(1);
    for cycle in 1..=repeat {
        if repeat > 1 {
            println!("[modemd] ==== cycle {cycle} of {repeat}");
        }
        modem_cycle(&w);
    }
    // (a heartbeat for ten seconds: shows the machine is still running after the test)
    for i in 1..=10 {
        sleep_us(1_000_000);
        println!("[modemd] alive {i} s after the test");
    }
    loop {
        sleep(60_000);
    }
}

fn ticks_us() -> u64 {
    svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
}

fn wait_us(limit: u64, mut done: impl FnMut() -> bool) -> bool {
    let t = ticks_us();
    loop {
        if done() {
            return true;
        }
        if ticks_us() - t > limit {
            return false;
        }
    }
}

/// The MBA step of `q6v5_mba_load`, with everything logged.
fn mba_test(w: &Windows) {
    println!("[modemd] MBA image: {} bytes; copying to {MBA_PA:#x}", mba().len());
    w.copy_mba();
    let r = give(SLOT_MBA, 0, MBA_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW);
    println!("[modemd] MBA memory to the modem: {r}");
    if r != 0 {
        return;
    }
    wr(w.rmb, RMB_MBA_IMAGE, MBA_PA);
    match w.boot_q6() {
        Err(e) => println!("[modemd] boot: {e}"),
        Ok(pbl) => {
            println!("[modemd] the modem's boot ROM: PBL status {pbl:#x} ({})", if pbl == 1 { "ran" } else { "FAILED" });
            let mut mba = 0;
            wait_us(5_000_000, || {
                mba = rd(w.rmb, RMB_MBA_STATUS);
                mba != 0
            });
            let verdict = match mba as i32 {
                1 => "MBA accepted and running (memory protection unlocked)",
                2 => "MBA accepted and running (memory protection unlocked, scribbled)",
                0 => "no answer in 5 s",
                x if x < 0 => "the MBA reports an error",
                _ => "an unexpected value",
            };
            println!("[modemd] MBA status {mba:#x}: {verdict}");
            if (mba == 1 || mba == 2) && !meta().is_empty() {
                meta_test(w);
            }
        }
    }
    w.mailbox("after the MBA step");
}

/// `q6v5_mpss_init_image`: the modem image's metadata copied into the unmanaged DRAM, handed to the modem, its address in the mailbox, the "metadata ready" command, and the MBA's
/// answer: status 3 when the metadata's signature chain and its hash segment check out, a negative status when not. Then the memory is taken back.
fn meta_test(w: &Windows) {
    println!("[modemd] modem metadata: {} bytes", meta().len());
    for (i, c) in meta().chunks(4).enumerate() {
        let mut b = [0u8; 4];
        b[..c.len()].copy_from_slice(c);
        wr(w.meta, 4 * i, u32::from_le_bytes(b));
    }
    // (7: the metadata stays shared with the apps while the MBA reads it, and the apps read it every 100 us, each read logged first: does the MBA lock it, and when)
    let shared = experiment() == 7;
    let r = if shared { mem_assign(SLOT_META, 0, META_BYTES, &[VMID_HLOS], &[(VMID_HLOS, PERM_RW), (VMID_MSS_MSA, PERM_RW)]) } else { give(SLOT_META, 0, META_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW) };
    println!("[modemd] metadata memory {}: {r}", if shared { "shared with the modem" } else { "to the modem" });
    if r != 0 {
        return;
    }
    wr(w.rmb, RMB_META, META_PA);
    wr(w.rmb, RMB_COMMAND, CMD_META_DATA_READY);
    if shared {
        let t = ticks_us();
        let mut next = 0;
        while ticks_us() - t < 60_000 {
            let now = ticks_us() - t;
            if now >= next {
                println!("[modemd] metadata race: {now} us after the command, reading");
                let v = rd8(w.meta, 0x40);
                println!("[modemd] metadata race: read went through ({v:#x}), MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
                next = now + if now < 3000 { 100 } else { 5000 };
            }
        }
    }
    let mut st = 0;
    wait_us(1_000_000, || {
        st = rd(w.rmb, RMB_MBA_STATUS);
        st > 2 || (st as i32) < 0
    });
    let verdict = match st as i32 {
        3 => "the MBA authenticated the modem image's metadata",
        4 => "authentication already complete",
        x if x < 0 => "the MBA REFUSED the metadata",
        _ => "no verdict in 1 s",
    };
    println!("[modemd] MBA status {st:#x} after the metadata: {verdict}");
    let back = if shared { mem_assign(SLOT_META, 0, META_BYTES, &[VMID_HLOS, VMID_MSS_MSA], &[(VMID_HLOS, PERM_RWX)]) } else { give(SLOT_META, 0, META_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX) };
    println!("[modemd] metadata memory back to the apps: {back}");
    if shared {
        println!("[modemd] metadata after it came back: byte 0x40 reads {:#x}", rd8(w.meta, 0x40));
    }
    if st == 3 && !head().is_empty() {
        seg_test(w);
    } else if st == 3 && DELIVERED.load(core::sync::atomic::Ordering::Relaxed) {
        full_load(w);
    }
}

/// Which experiment this build runs (FAJITA_MODEM_EXP, 1 if not given).
fn experiment() -> u32 {
    option_env!("FAJITA_MODEM_EXP").and_then(|s| s.parse().ok()).unwrap_or(1)
}

/// One owner to one owner.
fn give(slot: u64, offset: u64, len: u64, from: u64, to: u64, perm: u64) -> i64 {
    mem_assign(slot, offset, len, &[from], &[(to, perm)])
}

/// The loadable segments the metadata lists (physical address, file size, memory size), in order: `PT_LOAD` entries that are not the hash segment or the header placeholder.
fn segments() -> impl Iterator<Item = (u32, u32, u32)> {
    let u32at = |o: usize| u32::from_le_bytes([meta()[o], meta()[o + 1], meta()[o + 2], meta()[o + 3]]);
    let phoff = u32at(0x1C) as usize;
    let phnum = u16::from_le_bytes([meta()[0x2C], meta()[0x2D]]) as usize;
    (0..phnum).filter_map(move |i| {
        let p = phoff + 32 * i;
        let (ty, pa, filesz, memsz, flags) = (u32at(p), u32at(p + 12), u32at(p + 16), u32at(p + 20), u32at(p + 24));
        let kind = (flags >> 24) & 7;
        (ty == 1 && kind != 2 && kind != 7 && memsz != 0).then_some((pa, filesz, memsz))
    })
}

fn rd8(base: usize, off: usize) -> u8 {
    (rd(base, off & !3) >> (8 * (off & 3))) as u8
}

fn flip(base: usize, off: usize) {
    let w = rd(base, off & !3);
    wr(base, off & !3, w ^ (0xFF << (8 * (off & 3))));
}

/// How the MBA checks the segments (`q6v5_mpss_load`'s protocol: the start address and "load ready" once, then the running total of the segments' memory sizes), tried on the
/// segments at the start of the image (FAJITA_MODEM_HEAD), by FAJITA_MODEM_EXP:
///   1  the genuine bytes, memory handed to the modem alone: the status after each segment (the control);
///   2  one byte of the first segment changed before it is announced: when does the MBA notice;
///   3  the memory shared between the apps and the modem (as Linux has it while loading): the first segment is changed AFTER the MBA has been told about it, then the rest is
///      announced, the last one with a byte changed BEFORE (which the MBA must notice if it is still checking).
/// The image is not complete here, so the MBA's final verdict (status 4) is never reached; everything is taken back afterwards.
fn seg_test(w: &Windows) {
    let exp = experiment();
    let span = (head().len() as u64 + 0xFFF) & !0xFFF;
    let n = segments().take_while(|&(pa, filesz, _)| (pa - REGION_PA) as usize + filesz as usize <= head().len()).count();
    println!("[modemd] segment test {exp}: {} bytes of the image, {n} segments", head().len());
    for (i, c) in head().chunks(4).enumerate() {
        let mut b = [0u8; 4];
        b[..c.len()].copy_from_slice(c);
        wr(w.region, 4 * i, u32::from_le_bytes(b));
    }
    let first = segments().next().map_or(0, |(pa, _, _)| (pa - REGION_PA) as usize) + 0x100;
    if exp == 2 {
        flip(w.region, first);
        println!("[modemd] first segment: byte {first:#x} changed before the hand-over");
    }
    // (8: the bytes between the first segment's file size and its memory size, which no hash covers, are filled with 0xAA before the hand-over: does the MBA mind)
    if exp == 8 {
        let (pa, filesz, memsz) = segments().next().unwrap_or((REGION_PA, 0, 0));
        let base = (pa - REGION_PA) as usize;
        for o in (base + filesz as usize)..(base + memsz as usize) {
            let wd = rd(w.region, o & !3);
            wr(w.region, o & !3, (wd & !(0xFF << (8 * (o & 3)))) | 0xAA << (8 * (o & 3)));
        }
        println!("[modemd] first segment: {} unhashed tail bytes set to 0xAA", memsz - filesz);
    }
    // (9: the start address given to the MBA is SHIFT above the image's real one. A copy of the first two segments lies at the shifted place, and the real place of those segments, where
    //  the modem's entry point is, holds 0xAA bytes. The first three segments are announced at once, so the end of the announced range lies above the shifted start.
    //  10: the same with one byte of the shifted copy wrong, to show which bytes the MBA hashes.)
    const SHIFT: usize = 0x5000;
    let shifted = exp == 9 || exp == 10;
    if shifted {
        let mut it = segments();
        let (s0, s1) = (it.next().unwrap_or((REGION_PA, 0, 0)), it.next().unwrap_or((REGION_PA, 0, 0)));
        // where the MBA's running position will be for each: the shifted start, then that plus the first segment's memory size
        let place = [(s0, SHIFT), (s1, SHIFT + s0.2 as usize)];
        for ((pa, filesz, _), at) in place {
            let from = (pa - REGION_PA) as usize;
            for i in (0..filesz as usize).step_by(4) {
                let mut b = [0u8; 4];
                let end = (from + i + 4).min(from + filesz as usize);
                b[..end - (from + i)].copy_from_slice(&head()[from + i..end]);
                wr(w.region, at + i, u32::from_le_bytes(b));
            }
        }
        for o in (0..SHIFT).step_by(4) {
            wr(w.region, o, 0xAAAA_AAAA);
        }
        if exp == 10 {
            flip(w.region, SHIFT + 0x100);
        }
        println!("[modemd] shifted start: copies of the first two segments at +{SHIFT:#x}, 0xAA over the real ones (the entry point){}", if exp == 10 { ", one byte of the copy wrong" } else { "" });
    }
    let shared = (3..=6).contains(&exp) || (11..=16).contains(&exp);
    let r = if shared { mem_assign(SLOT_REGION, 0, span, &[VMID_HLOS], &[(VMID_HLOS, PERM_RW), (VMID_MSS_MSA, PERM_RW)]) } else { give(SLOT_REGION, 0, span, VMID_HLOS, VMID_MSS_MSA, PERM_RW) };
    println!("[modemd] image memory {}: {r}", if shared { "shared with the modem" } else { "to the modem" });
    if r != 0 {
        return;
    }
    // (4: which access stops the machine. Each is announced in the log first, so the last line tells.)
    let probe = |what: &str, off: usize, write: bool| {
        println!("[modemd] probe: about to {} {what} at {off:#x}", if write { "WRITE" } else { "read" });
        if write {
            flip(w.region, off);
            flip(w.region, off);
        }
        println!("[modemd] probe: {} {what} went through ({:#x})", if write { "write to" } else { "read of" }, rd8(w.region, off));
    };
    let later = segments().nth(n - 1).map_or(0, |(pa, _, _)| (pa - REGION_PA) as usize) + 0x40;
    let second = segments().nth(1).map_or(0, |(pa, _, _)| (pa - REGION_PA) as usize) + 0x40;
    if exp == 4 {
        probe("the last segment, nothing announced yet", later, false);
        probe("the last segment, nothing announced yet", later, true);
    }
    wr(w.rmb, RMB_CODE_START, REGION_PA + if shifted { SHIFT as u32 } else { 0 });
    wr(w.rmb, RMB_COMMAND, CMD_LOAD_READY);
    if exp == 4 {
        probe("the last segment, after 'load ready'", later, true);
    }
    // (11: an announcement that ends in the middle of a page: 0x800 bytes of the first segment. Which bytes of that page does the lock cover: the part not announced (0xC00),
    //  the part announced and hashed (0x400)? Each read is logged first.)
    if exp == 11 {
        wr(w.rmb, RMB_CODE_LENGTH, 0x800);
        sleep_us(20_000);
        println!("[modemd] partial page: 0x800 bytes announced, MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
        probe("the same page, NOT announced part", 0xC00, false);
        probe("the same page, announced and hashed part", 0x400, false);
        probe("the same page, announced and hashed part", 0x400, true);
        println!("[modemd] partial page: all three went through; MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
    }
    // (12: after the same half-page announcement, a byte in the announced half (0x400) is changed and LEFT changed, then the rest is announced. If the MBA still accepts the
    //  segment, it hashed that byte before the change and never looked again: the memory then differs from the signed image.
    //  13: the control: the changed byte is in the half not announced yet (0xC00), which the MBA must still notice.)
    if exp == 12 || exp == 13 {
        let at = if exp == 12 { 0x400 } else { 0xC00 };
        wr(w.rmb, RMB_CODE_LENGTH, 0x800);
        sleep_us(20_000);
        let before = rd8(w.region, at);
        flip(w.region, at);
        println!("[modemd] partial page: 0x800 bytes announced (status {:#x}), then byte {at:#x} changed {before:#x} -> {:#x} and left so", rd(w.rmb, RMB_MBA_STATUS), rd8(w.region, at));
    }
    // (14: the mirror of 12. The byte at 0x400 is WRONG while the first 0x800 bytes are announced, and is put right again afterwards, so the memory equals the signed image
    //  when the segment is completed. If the MBA hashes each byte once, when it is announced, it must REFUSE the segment; if it looked again at the end it would accept.)
    if exp == 14 {
        let good = rd8(w.region, 0x400);
        flip(w.region, 0x400);
        let wrong = rd8(w.region, 0x400);
        wr(w.rmb, RMB_CODE_LENGTH, 0x800);
        sleep_us(20_000);
        flip(w.region, 0x400);
        println!("[modemd] mirror: byte 0x400 was {wrong:#x} (wrong) while 0x800 bytes were announced (status {:#x}), now {:#x} again (genuine is {good:#x})", rd(w.rmb, RMB_MBA_STATUS), rd8(w.region, 0x400));
    }
    // (15: how much of a page is open. 0xFFF bytes announced (all of the first page but its last byte): the entry point's first byte (0x0) and byte 0xFFE are changed and left so.
    //  Then 0x1800 bytes announced (the first page complete, half of the second): byte 0x1400 changed and left so. Then the rest.)
    if exp == 15 {
        wr(w.rmb, RMB_CODE_LENGTH, 0xFFF);
        sleep_us(20_000);
        let st = rd(w.rmb, RMB_MBA_STATUS);
        let before = [rd8(w.region, 0), rd8(w.region, 0xFFE)];
        flip(w.region, 0);
        flip(w.region, 0xFFE);
        println!("[modemd] 0xFFF bytes announced (status {st:#x}), then byte 0x0 changed {:#x} -> {:#x} and byte 0xffe changed {:#x} -> {:#x}, left so", before[0], rd8(w.region, 0), before[1], rd8(w.region, 0xFFE));
        wr(w.rmb, RMB_CODE_LENGTH, 0x1800);
        sleep_us(20_000);
        let st = rd(w.rmb, RMB_MBA_STATUS);
        let before = rd8(w.region, 0x1400);
        flip(w.region, 0x1400);
        println!("[modemd] 0x1800 bytes announced (status {st:#x}), then byte 0x1400 changed {before:#x} -> {:#x}, left so", rd8(w.region, 0x1400));
    }
    // (16: where the lock ends. 0x1800 bytes announced: reads of the second page (its announced half 0x1400, its first word 0x1000), then of the first page's last word (0xFFC).
    //  The MBA's code rounds the end of the locked range down to 4 KiB, so the first two should go through and the third should stop the phone. Each read is logged first.)
    if exp == 16 {
        wr(w.rmb, RMB_CODE_LENGTH, 0x1800);
        sleep_us(20_000);
        println!("[modemd] 0x1800 bytes announced, MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
        probe("the second page, announced and hashed part", 0x1400, false);
        probe("the second page, its first word", 0x1000, false);
        probe("the FIRST page, its last word (announced in full)", 0xFFC, false);
        println!("[modemd] all three went through; MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
    }
    let mut total = 0u32;
    for (i, (pa, filesz, memsz)) in segments().take(n).enumerate() {
        let off = (pa - REGION_PA) as usize;
        if exp == 3 && i == n - 1 {
            flip(w.region, off + 0x40);
            println!("[modemd] segment {i}: byte {:#x} changed BEFORE it is announced", off + 0x40);
        }
        // (5: how long the MBA takes over a big segment: its LAST byte is wrong, so the refusal comes when the hash is done.
        //  6: when the lock falls: the segment's first bytes are read every 100 us from the announcement on, each read logged first; the last line before the stop tells.)
        if exp == 5 && i == 3 {
            flip(w.region, off + filesz as usize - 1);
            println!("[modemd] segment {i}: its last byte changed before it is announced");
        }
        total += memsz;
        if shifted && i < 2 {
            continue; // (the first three go in one announcement)
        }
        wr(w.rmb, RMB_CODE_LENGTH, total);
        let t = ticks_us();
        if exp == 6 && i == 3 {
            let mut next = 0;
            while ticks_us() - t < 30_000 {
                let now = ticks_us() - t;
                if now >= next {
                    println!("[modemd] race: {now} us after the announcement, reading {:#x}", off + 0x40);
                    let v = rd8(w.region, off + 0x40);
                    println!("[modemd] race: read went through ({v:#x}), MBA status {:#x}", rd(w.rmb, RMB_MBA_STATUS));
                    next = now + 100;
                }
            }
        }
        let mut st = rd(w.rmb, RMB_MBA_STATUS);
        let mut after = 0;
        while ticks_us() - t < 300_000 {
            st = rd(w.rmb, RMB_MBA_STATUS);
            if (st as i32) < 0 {
                after = ticks_us() - t;
                break;
            }
        }
        println!("[modemd] segment {i} at {pa:#x} ({filesz:#x} bytes, total {total:#x}): MBA status {st:#x}{}", if (st as i32) < 0 { " REFUSED" } else { "" });
        if (st as i32) < 0 {
            println!("[modemd] refused {after} us after the announcement");
            break;
        }
        if exp == 4 && i == 0 {
            probe("the last segment (not announced), first segment announced", later, true);
            probe("the second segment (not announced)", second, true);
            probe("the FIRST segment (announced and checked)", first, false);
            probe("the FIRST segment (announced and checked)", first, true);
        }
        if exp == 3 && i == 0 {
            let before = rd8(w.region, first);
            flip(w.region, first);
            println!("[modemd] segment 0: byte {first:#x} changed AFTER the MBA was told ({before:#x} -> {:#x})", rd8(w.region, first));
        }
    }
    let r = if shared { mem_assign(SLOT_REGION, 0, span, &[VMID_HLOS, VMID_MSS_MSA], &[(VMID_HLOS, PERM_RWX)]) } else { give(SLOT_REGION, 0, span, VMID_MSS_MSA, VMID_HLOS, PERM_RWX) };
    println!("[modemd] image memory back to the apps: {r}");
}


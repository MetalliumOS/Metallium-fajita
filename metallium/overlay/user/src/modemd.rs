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
/// The handle the shared remote-filesystem memory is mapped under (its own: `mem_map` with a handle already in use rebinds it, and under `SMEM_VA` every later
/// `va(SMEM_VA + ..)`, GLINK's FIFOs included, read the rmtfs memory instead: the modem went silent after the first file read, 2026-12-18).
const RMTFS_VA: usize = 0xAE00_0000;
/// This task's handles in the big window (handle, bytes): `va()` resolves an address against the nearest handle below it, so no two ranges may overlap (checked
/// when the program is built).
/// The packet-processing block's registers + its own memory (FAJITA_IPA_START builds; kernel objects OBJ_IPA_REGS / OBJ_IPA_GSI).
const SLOT_IPA: u64 = 20;
const SLOT_GSI: u64 = 21;
const IPA_VA: usize = 0xB900_0000;
const GSI_VA: usize = 0xBA00_0000;
/// The IPA's DMA memory (FAJITA_IPA_SETUP builds; kernel object OBJ_IPA_DMA, 64 pages, mapped write-combining): see `ipa_setup`.
const SLOT_IPA_DMA: u64 = 22;
/// The WLAN firmware's memory (FAJITA_WLAN builds; platform.rs `OBJ_WLAN_MSA`): never mapped here, only handed to the modem's side.
const SLOT_WLAN_MSA: u64 = 23;
const WLAN_MSA_PA: u64 = 0x8DF0_0000;
const WLAN_MSA_BYTES: u64 = 0x10_0000;
const VMID_WLAN: u64 = 0x18;
const VMID_WLAN_CE: u64 = 0x19;
const IPA_DMA_VA: usize = 0xBB00_0000;
const IPA_DMA_BYTES: usize = 0x4_0000;
/// The WLAN chip's copy engines (FAJITA_WLAN builds; platform.rs `OBJ_WLAN_CE`, `_SHADOW`, `_DMA`): registers, shadow write indexes, rings and buffers. (0xBC.. and 0xBD.. are
/// the firmware store's images 12 and 13; each window takes a 16 MiB handle of its own: 0xB6.. and 0xB7.. are the store's images 6 and 7, which this task never asks for.)
const SLOT_WLAN_CE: u64 = 24;
const SLOT_WLAN_SHADOW: u64 = 25;
const SLOT_WLAN_DMA: u64 = 26;
const WLAN_CE_VA: usize = 0xAF00_0000;
const WLAN_SHADOW_VA: usize = 0xB600_0000;
const WLAN_DMA_VA: usize = 0xB700_0000;
/// The Wi-Fi pages shared with the Settings app (kernel FAJITA_WLAN; `metallium_wifi::page`): status (written here) and commands (read here).
/// Both in one slot, status page first (the table is nearly full: the firmware store's images take the free slots from the top).
const SLOT_WIFI: u64 = 30;
const WIFI_VA: usize = 0x8029_0000;
const WLAN_DMA_BYTES: usize = 0x10_0000;
const WINDOWS: [(usize, usize); 12] = [
    (WLAN_CE_VA, metallium_qcom::ce::WINDOW_BYTES),
    (WLAN_SHADOW_VA, 0x1000),
    (WLAN_DMA_VA, WLAN_DMA_BYTES),
    (MBA_VA, MBA_BYTES as usize),
    (REGION_VA, REGION_BYTES as usize),
    (STAGE_VA, 0x3C0_1000), // (the kernel's `STAGE_PAGES` with FAJITA_MODEM_LOAD)
    (SMEM_VA, SMEM_BYTES),
    (RMTFS_VA, RMTFS_BYTES as usize),
    (RADIO_VA, 0x1_0000),
    (IPA_VA, 0x9000),
    (GSI_VA, 0x2_C000),
    (IPA_DMA_VA, IPA_DMA_BYTES),
];
const _: () = {
    let mut i = 0;
    while i < WINDOWS.len() {
        let mut j = i + 1;
        while j < WINDOWS.len() {
            let ((a, la), (b, lb)) = (WINDOWS[i], WINDOWS[j]);
            assert!(a + la <= b || b + lb <= a, "two of modemd's mapping windows overlap");
            j += 1;
        }
        i += 1;
    }
};
const RMTFS_PA: u64 = 0xF5B0_0000;
const RMTFS_GUARD: u64 = 0x1000;
/// The block driver (FAJITA_UFS builds): the radio partitions, read through a 64 KiB window (blk.rs `BLK_RADIO_WINDOW`, `BLK_RADIO_READ`; reads only).
const SLOT_BLK: u64 = 12;
const BLK_RADIO_WINDOW: u64 = 0xF0A6_0002;
const BLK_RADIO_READ: u64 = 0xF0A6_0003;
const RADIO_VA: usize = 0xB800_0000;
/// The most the modem's writes may hold in RAM (they are never written to the flash: the user's rule).
const OVERLAY_MAX: usize = 12 << 20;
/// The modem's file paths, in the order of the block driver's radio partitions (`ufsd::RADIO_PARTS`: modemst1, modemst2, fsg, fsc, oem_dycnvbk, oem_stanvbk).
const RADIO_PATHS: [&str; 6] = ["/boot/modem_fs1", "/boot/modem_fs2", "/boot/modem_fsg", "/boot/modem_fsc", "/oem/nvbk/dynamic", "/oem/nvbk/static"];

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
            // the item's size is rounded up to 8 bytes with the difference in padding_data, as every SMEM allocator does (Linux `qcom_smem_alloc_private`: ALIGN(size, 8)):
            // an unrounded 340 left every later item in the partition, the modem's GLINK descriptor and FIFO among them, off 8-byte alignment
            let want = 20 + 16 * 20;
            let size = (want + 7) & !7;
            if free + 16 + size > cached {
                wr(mutex, 0, 0);
                println!("[modemd] smp2p: the partition is full");
                return false;
            }
            wr(base, part + free, 0xA5A5 | 428 << 16);
            wr(base, part + free + 4, size as u32);
            wr(base, part + free + 8, (size - want) as u32); // padding_data (low half), padding_hdr 0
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
    match metallium_qcom::open_link(15_000, 0, "IPCRTR") {
        Ok(mut s) => {
            let base = smem_base().unwrap_or(0);
            let item = smem_find(base, 0xB9000, 435);
            let slave = || item.map_or(0, |it| rd(base, it + 20 + 20 + 16));
            // the channels the modem opens, up to the IPCRTR channel with its intents
            s.run_until(3_000, |s| s.data.open);
            println!("[modemd] glink: channels mirrored {:?}; IPCRTR {:?}, open {}; slave-kernel {:#x}", &s.lcid_of[..8], s.data.ids, s.data.open, slave());
            if s.data.open {
                qrtr_probe(&mut s, &slave);
            }
            // keep the link served for a while: anything the modem says now is logged, and a fatal bit shows (from READY: a fatal seen during the probe is reported here)
            let t0 = ticks_us();
            let mut last = 0x2;
            while ticks_us() - t0 < 10_000_000 {
                s.run_until(200, |_| false);
                let v = slave();
                if v != last {
                    last = v;
                    println!("[modemd] glink: at {} ms (clock {} ms) slave-kernel is {v:#x}", (ticks_us() - t0) / 1000, ticks_us() / 1000);
                    if v & 1 != 0 {
                        crash_reason();
                        rmb_dump(w);
                        break;
                    }
                }
            }
            println!("[modemd] glink: done; slave-kernel {:#x}, data messages dropped {}", slave(), s.data.dropped);
            if option_env!("FAJITA_IPA_SETUP").is_some() {
                ipa_watch("10 s later");
            }
        }
        Err(e) => println!("[modemd] glink: {e}"),
    }
}

/// The modem's files: the radio partitions read through the block driver's window, with what the modem writes kept in RAM on top (by 512-byte sector), never written to the flash.
struct RadioStore {
    window: *const u8,
    sizes: [usize; 6],
    overlay: alloc::collections::BTreeMap<(u8, u32), alloc::boxed::Box<[u8; 512]>>,
    overlay_bytes: usize,
    reads: u32,
}

impl RadioStore {
    /// The window and the partitions' sizes; None when the block driver offers no radio partitions (no flash in this build).
    fn open() -> Option<RadioStore> {
        let mut slot = 31u64;
        loop {
            let (st, r) = call(SLOT_BLK, [BLK_RADIO_WINDOW, 0, slot]);
            if st == 0 && r[0] == 0 {
                break;
            }
            if st != 0 || r[0] != 4 || slot <= 20 {
                println!("[modemd] rmtfs: no window from the block driver ({st}, {})", r[0]);
                return None;
            }
            slot -= 1; // that slot is in use
        }
        if mem_map(slot, RADIO_VA, false) != 0 {
            println!("[modemd] rmtfs: cannot map the window");
            return None;
        }
        let mut sizes = [0usize; 6];
        for (i, size) in sizes.iter_mut().enumerate() {
            let (st, r) = call(SLOT_BLK, [BLK_RADIO_READ, i as u64, 0]);
            if st == 0 && r[0] == 0 {
                *size = r[2] as usize;
            }
            println!("[modemd] rmtfs: {}: {} KiB", RADIO_PATHS[i], *size / 1024);
        }
        Some(RadioStore { window: va(RADIO_VA) as *const u8, sizes, overlay: alloc::collections::BTreeMap::new(), overlay_bytes: 0, reads: 0 })
    }
}

impl metallium_qcom::rmtfs::Backing for RadioStore {
    fn shared(&mut self) -> Option<*mut u8> {
        // mapped only when the modem first moves data (its first and last page are never touched)
        if option_env!("FAJITA_MODEM_RMTFS").is_none() || mem_map(SLOT_RMTFS, RMTFS_VA, true) != 0 {
            println!("[modemd] rmtfs: cannot map the shared region");
            return None;
        }
        println!("[modemd] rmtfs: the shared region mapped");
        Some((va(RMTFS_VA) + RMTFS_GUARD as usize) as *mut u8)
    }

    fn len(&self, file: usize) -> usize {
        self.sizes.get(file).copied().unwrap_or(0)
    }

    fn read(&mut self, file: usize, offset: usize, dst: &mut [u8]) -> bool {
        if offset.checked_add(dst.len()).is_none_or(|e| e > self.len(file)) {
            return false;
        }
        let mut done = 0;
        while done < dst.len() {
            let pos = offset + done;
            let (blk, inb) = (pos / 4096, pos % 4096);
            let span = (dst.len() - done).min(16 * 4096 - inb);
            let n = (inb + span).div_ceil(4096);
            let (st, r) = call(SLOT_BLK, [BLK_RADIO_READ, file as u64, (blk as u64) << 8 | n as u64]);
            if st != 0 || r[0] != 0 {
                println!("[modemd] rmtfs: {} block {blk}+{n}: the block driver answered {st}, {}", RADIO_PATHS[file], r[0]);
                return false;
            }
            self.reads += 1;
            // SAFETY: the window maps 64 KiB, read-only; `inb + span <= 16 * 4096`.
            let w = unsafe { core::slice::from_raw_parts(self.window.add(inb), span) };
            if self.reads <= 4 {
                println!("[modemd] rmtfs: at {} ms read {} byte {pos}+{span}: {:02x?}", ticks_us() / 1000, RADIO_PATHS[file], &w[..span.min(32)]);
            }
            dst[done..done + span].copy_from_slice(w);
            done += span;
        }
        // what the modem wrote earlier in this run, on top
        let (first, last) = ((offset / 512) as u32, ((offset + dst.len()) / 512) as u32);
        for (&(_, sec), data) in self.overlay.range((file as u8, first)..(file as u8, last)) {
            let at = sec as usize * 512 - offset;
            dst[at..at + 512].copy_from_slice(&data[..]);
        }
        true
    }

    fn write(&mut self, file: usize, offset: usize, src: &[u8]) -> bool {
        if offset % 512 != 0 || src.len() % 512 != 0 || offset.checked_add(src.len()).is_none_or(|e| e > self.len(file)) {
            return false;
        }
        for (k, piece) in src.chunks(512).enumerate() {
            let key = (file as u8, (offset / 512 + k) as u32);
            if !self.overlay.contains_key(&key) {
                if self.overlay_bytes + 512 > OVERLAY_MAX {
                    println!("[modemd] rmtfs: the modem's writes passed {} MiB in RAM: refused", OVERLAY_MAX >> 20);
                    return false;
                }
                self.overlay_bytes += 512;
            }
            let mut b = alloc::boxed::Box::new([0u8; 512]);
            b.copy_from_slice(piece);
            self.overlay.insert(key, b);
        }
        true
    }
}

/// Two read-only DMS requests (firmware revision, operating mode) to see QMI work end to end.
/// The IPA's and the GSI's register windows (mapped once).
fn ipa_windows() -> Option<(usize, usize)> {
    static MAPPED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
    if !MAPPED.load(core::sync::atomic::Ordering::Relaxed) {
        let (a, b) = (mem_map(SLOT_IPA, IPA_VA, true), mem_map(SLOT_GSI, GSI_VA, true));
        if a != 0 || b != 0 {
            println!("[modemd] ipa: registers not mapped ({a}, {b})");
            return None;
        }
        MAPPED.store(true, core::sync::atomic::Ordering::Relaxed);
    }
    Some((va(IPA_VA), va(GSI_VA)))
}

/// The IPA's register-only set-up for v3.5.1 (FAJITA_IPA_HW), as Linux's `ipa_hardware_config` and `ipa_resource_config` do it before the firmware and the modem start
/// (values from Linux `data/ipa_data-v3.5.1.c`, offsets from `reg/ipa_reg-v3.5.1.c`):
/// - BCR (0x1D0): the backward-compatibility bits CMDQ_L_LACK_ONE_ENTRY, TX_NOT_USING_BRESP, SUSPEND_L2_IRQ, HOLB_DROP_L2_IRQ, DUAL_TX (bits 0, 1, 3, 4, 5);
/// - COUNTER_CFG (0x1F0): the aggregation timer's granularity, 500 us of the 32 kHz clock (16 ticks, written as 15, bits 8:4);
/// - IDLE_INDICATION_CFG (0x220): enter-idle debounce 256, no constant non-idle;
/// - the resource groups' limits (SRC_RSRC_GRP_01/23 at 0x400 + 0x20 t, DST_RSRC_GRP_01/23 at 0x500 + 0x20 t: X min 5:0, X max 13:8, Y min 21:16, Y max 29:24).
/// QSB_MAX_WRITES/READS already read Linux's values (0x48, 0xC8) and are left alone. Every write is read back.
fn ipa_hw_config() {
    let Some((ipa, _)) = ipa_windows() else { return };
    let set = |off: usize, v: u32, what: &str| {
        let before = rd(ipa, off);
        wr(ipa, off, v);
        println!("[modemd] ipa hw: {what} ({off:#x}): {before:#x} -> {v:#x}, reads {:#x}", rd(ipa, off));
    };
    set(0x1D0, 1 << 0 | 1 << 1 | 1 << 3 | 1 << 4 | 1 << 5, "BCR");
    set(0x1F0, 15 << 4, "COUNTER_CFG");
    set(0x220, 256, "IDLE_INDICATION_CFG");
    // (min, max) per group: source groups LWA_DL, UL_DL, MHI_DMA, UC_RX_Q; destination groups LWA_DL, UL_DL_DPL, unused 2
    const SRC: [[(u32, u32); 4]; 5] = [
        [(1, 63), (1, 63), (0, 0), (1, 63)],   // packet contexts
        [(10, 10), (10, 10), (0, 0), (8, 8)],  // descriptor lists
        [(12, 12), (14, 14), (0, 0), (8, 8)],  // descriptor buffers
        [(0, 63), (0, 63), (0, 63), (0, 63)],  // HPS DMARs
        [(14, 14), (20, 20), (0, 0), (14, 14)], // ack entries
    ];
    const DST: [[(u32, u32); 4]; 2] = [
        [(4, 4), (4, 4), (3, 3), (0, 0)],  // data sectors
        [(2, 63), (1, 63), (1, 2), (0, 0)], // DPS DMARs
    ];
    let pair = |x: (u32, u32), y: (u32, u32)| x.0 | x.1 << 8 | y.0 << 16 | y.1 << 24;
    for (t, g) in SRC.iter().enumerate() {
        set(0x400 + 0x20 * t, pair(g[0], g[1]), "source groups 0/1");
        set(0x404 + 0x20 * t, pair(g[2], g[3]), "source groups 2/3");
    }
    for (t, g) in DST.iter().enumerate() {
        set(0x500 + 0x20 * t, pair(g[0], g[1]), "destination groups 0/1");
        set(0x504 + 0x20 * t, pair(g[2], g[3]), "destination groups 2/3");
    }
    // the canary words before the regions of the IPA's memory (Linux `ipa_mem_config`: 0xdeadbeef, `canary_count` of them just below each region's offset)
    const CANARIES: [(usize, usize); 13] = [
        (0x288, 2), (0x308, 2), (0x388, 2), (0x408, 2), (0x488, 2), (0x508, 2), (0x588, 2), (0x608, 2), // filter and route tables
        (0x688, 2), (0x7D0, 2), (0x1C00, 1), (0x9D0, 0), (0xBD8, 0), // modem header, modem processing context, microcontroller event ring
    ];
    for (off, n) in CANARIES {
        for k in 1..=n {
            wr(ipa, IPA_SRAM + off - 4 * k, 0xDEAD_BEEF);
        }
    }
    println!("[modemd] ipa hw: canaries written; word before the v4 route table reads {:#x}", rd(ipa, IPA_SRAM + 0x508 - 4));
}

/// The IPA's own memory (8 KiB, `ipa-shared` at 0x01E4_7000) inside the register window; SHARED_MEM_SIZE gave its base inside it as 0.
const IPA_SRAM: usize = 0x7000;

// ---- GSI and IPA set-up (FAJITA_IPA_SETUP): Linux `ipa_setup` for the AP's command and LAN-receive endpoints, polled (no interrupt) ----
// Sources: Linux drivers/net/ipa gsi.c, gsi_trans.c, reg/gsi_reg-v3.5.1.c, ipa_cmd.c, ipa_mem.c, ipa_table.c, ipa_endpoint.c, data/ipa_data-v3.5.1.c.

/// Layout of the DMA memory (offsets): one ring or table per page; each ring holds `GSI_RING_N` 16-byte elements, aligned to its size.
const D_CMD_RING: usize = 0x0000;
const D_CMD_EVT: usize = 0x1000;
const D_RX_RING: usize = 0x2000;
const D_RX_EVT: usize = 0x3000;
const D_PAYLOAD: usize = 0x4000; // immediate-command payloads, 32 bytes each
const D_TABLE: usize = 0x5000; // the zero rule, the filter bitmap, then the table entries
const D_ZERO: usize = 0x6000; // 8 KiB of zeros
const D_RXBUF: usize = 0x8000; // receive buffers
const RX_BUF: usize = 0x2000;
const RX_BUFS: usize = 12;
const D_MTX_RING: usize = 0x2_0000; // AP -> modem (QMAP) TX ring
const D_MTX_EVT: usize = 0x2_1000;
const D_MRX_RING: usize = 0x2_2000; // modem -> AP (QMAP) RX ring
const D_MRX_EVT: usize = 0x2_3000;
const D_MRXBUF: usize = 0x2_8000; // its receive buffers, RX_BUFS of RX_BUF (0x2_4000..0x2_8000 is kept for transmit buffers)
const GSI_RING_N: u32 = 256;
/// v3.5.1's channels: AP command TX (channel 4, endpoint 5, event ring 0) and AP LAN RX (channel 5, endpoint 9, event ring 1; the exception endpoint).
const CH_CMD: u32 = 4;
const EP_CMD: usize = 5;
const EV_CMD: u32 = 0;
const CH_LAN: u32 = 5;
const EP_LAN: usize = 9;
const EV_LAN: u32 = 1;
/// The modem data path: AP_MODEM_TX (channel 3, endpoint 2, event ring 2; TLV FIFO 16) and AP_MODEM_RX (channel 6, endpoint 10, event ring 3; TLV 8).
const CH_MTX: u32 = 3;
const EP_MTX: usize = 2;
const EV_MTX: u32 = 2;
const CH_MRX: u32 = 6;
const EP_MRX: usize = 10;
const EV_MRX: u32 = 3;
/// Endpoints that filter (Linux `filter_support`: AP_MODEM_TX 2, MODEM_LAN_TX 3, MODEM_AP_TX 6); the table's bitmap holds it shifted left by one before v5.0.
const IPA_FILTERED: u64 = 1 << 2 | 1 << 3 | 1 << 6;

struct Gsi {
    gsi: usize,
    dma: usize,
    pa: u64,
    cmd_index: u32,
    cmd_evt: u32,
    payload: usize,
}

impl Gsi {
    fn g(&self, off: usize) -> u32 {
        rd(self.gsi, off)
    }
    fn gw(&self, off: usize, v: u32) {
        wr(self.gsi, off, v)
    }
    fn d32(&self, off: usize, v: u32) {
        wr(self.dma, off, v)
    }
    fn d64(&self, off: usize, v: u64) {
        wr(self.dma, off, v as u32);
        wr(self.dma, off + 4, (v >> 32) as u32);
    }
    fn ch_state(&self, ch: u32) -> u32 {
        self.g(0x1C000 + 0x80 * ch as usize) >> 20 & 0xF
    }
    fn ev_state(&self, ev: u32) -> u32 {
        self.g(0x1D000 + 0x80 * ev as usize) >> 20 & 0xF
    }
    /// Poll `done` for up to 50 ms (Linux's GSI_CMD_TIMEOUT), every 100 us.
    fn wait(&self, mut done: impl FnMut(&Self) -> bool) -> bool {
        let t0 = ticks_us();
        loop {
            if done(self) {
                return true;
            }
            if ticks_us() - t0 > 50_000 {
                return false;
            }
            sleep_us(100);
        }
    }
    /// Event ring: ALLOCATE, then program it (Linux `gsi_evt_ring_alloc_command` + `gsi_evt_ring_program`).
    fn evt_ring_setup(&self, ev: u32, ring: usize) -> Result<(), &'static str> {
        if self.ev_state(ev) != 0 {
            return Err("event ring not free before ALLOCATE");
        }
        self.gw(0x1F0A4, !0); // CNTXT_SRC_EV_CH_IRQ_CLR
        self.gw(0x1F010, ev); // EV_CH_CMD: EV_CHID, opcode 0 (ALLOCATE)
        if !self.wait(|g| g.ev_state(ev) == 1) {
            return Err("event ring ALLOCATE timed out");
        }
        let at = self.pa + ring as u64;
        let e = 0x1D000 + 0x80 * ev as usize;
        self.gw(e, 2 | 1 << 16 | 16 << 24); // GPI type, interrupt type IRQ (not MSI), EE 0, element size 16
        self.gw(e + 0x4, GSI_RING_N * 16); // R_LENGTH
        self.gw(e + 0x8, at as u32);
        self.gw(e + 0xC, (at >> 32) as u32);
        self.gw(e + 0x20, 32 | 1 << 16); // CNTXT_8: moderation 1 ms (32 ticks), MODC 1
        for o in [0x24, 0x28, 0x2C, 0x30, 0x34] {
            self.gw(e + o, 0); // no MSI, no read-pointer updates
        }
        self.evt_doorbell(ev, ring, 0);
        Ok(())
    }
    /// Tell the hardware the last event processed: the one before `index` (Linux `gsi_evt_ring_doorbell`).
    fn evt_doorbell(&self, ev: u32, ring: usize, index: u32) {
        let at = self.pa as u32 + ring as u32 + (index.wrapping_sub(1) % GSI_RING_N) * 16;
        self.gw(0x1E100 + 8 * ev as usize, at);
    }
    /// Channel: ALLOCATE, then program it (Linux `gsi_channel_alloc_command` + `gsi_channel_program(channel, true)`); `tlv` is its TLV FIFO size.
    fn channel_setup(&self, ch: u32, ev: u32, ring: usize, toward_ipa: bool, command: bool, tlv: u32) -> Result<(), &'static str> {
        if self.ch_state(ch) != 0 {
            return Err("channel not free before ALLOCATE");
        }
        self.gw(0x1F0A0, !0); // CNTXT_SRC_CH_IRQ_CLR
        self.gw(0x1F008, ch); // CH_CMD: CH_CHID, opcode 0 (ALLOCATE)
        if !self.wait(|g| g.ch_state(ch) == 1) {
            return Err("channel ALLOCATE timed out");
        }
        let at = self.pa + ring as u64;
        let c = 0x1C000 + 0x80 * ch as usize;
        self.gw(c, 2 | (toward_ipa as u32) << 3 | ev << 14 | 16 << 24); // GPI, direction, event ring index, element size 16
        self.gw(c + 0x4, GSI_RING_N * 16); // R_LENGTH
        self.gw(c + 0x8, at as u32);
        self.gw(c + 0xC, (at >> 32) as u32);
        // QOS: the command channel gets the lowest round-robin weight (the field's max), and before v4.0 the doorbell engine
        self.gw(c + 0x5C, if command { 0xF } else { 0 } | 1 << 9);
        // GPI scratch: max_outstanding_tre = tlv * 16 (bytes 10-11), outstanding_threshold = 2 elements (bytes 14-15)
        self.gw(c + 0x60, 0);
        self.gw(c + 0x64, 0);
        self.gw(c + 0x68, (tlv * 16) << 16);
        let w = self.g(c + 0x6C);
        self.gw(c + 0x6C, 32 << 16 | (w & 0xFFFF));
        Ok(())
    }
    fn channel_start(&self, ch: u32) -> Result<(), &'static str> {
        self.gw(0x1F0A0, !0);
        self.gw(0x1F008, ch | 1 << 24); // START
        if !self.wait(|g| g.ch_state(ch) == 2) {
            return Err("channel START timed out");
        }
        Ok(())
    }
    /// A payload slot: its offset in the DMA memory (the slots are reused round-robin; a transaction finishes before the next is built).
    fn payload(&mut self) -> usize {
        let at = D_PAYLOAD + (self.payload % 128) * 32;
        self.payload += 1;
        for k in (0..32).step_by(4) {
            self.d32(at + k, 0);
        }
        at
    }
    /// Queue immediate commands (opcode, payload offset) as one transaction on the command channel, ring the doorbell and wait for its
    /// completion event (Linux `__gsi_trans_commit` + `gsi_trans_commit_wait`): TREs of type IMMD_CMD (3), chained, the last with IEOT and BEI.
    fn commands(&mut self, cmds: &[(u16, usize)]) -> Result<(), &'static str> {
        for (i, &(op, at)) in cmds.iter().enumerate() {
            let tre = D_CMD_RING + ((self.cmd_index + i as u32) % GSI_RING_N) as usize * 16;
            let last = i + 1 == cmds.len();
            self.d64(tre, self.pa + at as u64);
            self.d32(tre + 8, op as u32); // len_opcode (16 bits) + reserved
            self.d32(tre + 12, 3 << 16 | if last { 1 << 9 | 1 << 10 } else { 1 });
        }
        self.cmd_index += cmds.len() as u32;
        dsb_st();
        let last_tre = self.pa as u32 + D_CMD_RING as u32 + ((self.cmd_index - 1) % GSI_RING_N) * 16;
        // completion: the event ring's read pointer (EV_CH_E_CNTXT_4: where the hardware writes its next event) moves on
        let rp = 0x1D010 + 0x80 * EV_CMD as usize;
        let rp0 = self.g(rp);
        self.gw(0x1E000 + 8 * CH_CMD as usize, self.pa as u32 + D_CMD_RING as u32 + (self.cmd_index % GSI_RING_N) * 16);
        let done = self.wait(|g| g.g(rp) != rp0);
        let base = self.pa as u32 + D_CMD_EVT as u32;
        println!("[modemd] gsi: event read pointer {rp0:#x} -> {:#x} (ring at {base:#x}); channel state {}, error log {:#x}", self.g(rp), self.ch_state(CH_CMD), self.g(0x1F200));
        if !done {
            return Err("command transaction: no completion event");
        }
        let next = if rp0 >= base && rp0 < base + GSI_RING_N * 16 { (rp0 - base) / 16 } else { self.cmd_evt };
        let e = D_CMD_EVT + (next % GSI_RING_N) as usize * 16;
        let (ptr, w2, w3) = (rd(self.dma, e), rd(self.dma, e + 8), rd(self.dma, e + 12));
        self.cmd_evt = next + 1;
        self.evt_doorbell(EV_CMD, D_CMD_EVT, self.cmd_evt);
        println!("[modemd] gsi: {} command(s) done: event for TRE {ptr:#x} (last {last_tre:#x}), code {}, type {:#x}, channel {}", cmds.len(), w2 >> 24, w3 >> 16 & 0xFF, w3 >> 24);
        if ptr != last_tre {
            return Err("completion event names another TRE");
        }
        Ok(())
    }
}

/// Make the ring and payload writes (write-combining memory) visible before the doorbell write that sends the hardware to read them.
fn dsb_st() {
    // SAFETY: a barrier only: no operands, no memory or register effects beyond ordering.
    unsafe { core::arch::asm!("dsb st", options(nostack, preserves_flags)) };
}

/// The GSI state again, after `ipa_setup` (its mapping stays).
fn gsi_open() -> Option<Gsi> {
    let (ipa, gsi) = ipa_windows()?;
    let _ = ipa;
    let (st, pa, _, _) = cap_info(SLOT_IPA_DMA);
    if st < 0 {
        return None;
    }
    Some(Gsi { gsi, dma: va(IPA_DMA_VA), pa, cmd_index: 0, cmd_evt: 0, payload: 0 })
}

/// Start the modem data path (Linux `ipa_modem_start`: enable AP_MODEM_TX and AP_MODEM_RX once the modem is up): both channels started, the RX ring given
/// its buffers.
fn ipa_modem_start() -> Result<(), &'static str> {
    let g = gsi_open().ok_or("no GSI state")?;
    if g.ch_state(CH_MTX) == 2 && g.ch_state(CH_MRX) == 2 {
        return Ok(()); // (already started, by the data call)
    }
    if g.ch_state(CH_MTX) != 1 || g.ch_state(CH_MRX) != 1 {
        return Err("modem channels not allocated");
    }
    g.channel_start(CH_MTX)?;
    g.channel_start(CH_MRX)?;
    for k in 0..RX_BUFS {
        let tre = D_MRX_RING + k * 16;
        g.d64(tre, g.pa + (D_MRXBUF + k * RX_BUF) as u64);
        g.d32(tre + 8, RX_BUF as u32);
        g.d32(tre + 12, 2 << 16 | 1 << 9);
    }
    dsb_st();
    g.gw(0x1E000 + 8 * CH_MRX as usize, g.pa as u32 + D_MRX_RING as u32 + RX_BUFS as u32 * 16);
    Ok(())
}

/// What the four rings have seen: each event ring's read pointer as an entry count, each channel's state; the GSI error log and the IPA's interrupt status.
fn ipa_watch(when: &str) {
    let Some(g) = gsi_open() else { return };
    let Some((ipa, _)) = ipa_windows() else { return };
    let events = |ev: u32, ring: usize| (g.g(0x1D010 + 0x80 * ev as usize).wrapping_sub(g.pa as u32 + ring as u32)) / 16;
    println!(
        "[modemd] ipa {when}: events cmd {} lan {} modem-tx {} modem-rx {}; channels {} {} {} {}; GSI error log {:#x}; IPA IRQ {:#x}",
        events(EV_CMD, D_CMD_EVT), events(EV_LAN, D_RX_EVT), events(EV_MTX, D_MTX_EVT), events(EV_MRX, D_MRX_EVT),
        g.ch_state(CH_CMD), g.ch_state(CH_LAN), g.ch_state(CH_MTX), g.ch_state(CH_MRX), g.g(0x1F200), rd(ipa, 0x3008)
    );
}

/// IPA endpoint registers (stride 0x70).
fn ep(off: usize, n: usize) -> usize {
    off + 0x70 * n
}

/// Linux `ipa_setup` (after the IPA's firmware runs, before the modem's INIT_DRIVER): GSI set-up, the AP command TX and LAN RX endpoints, the IPA's memory
/// (header region, processing contexts, the modem's region) and its filter and route tables through immediate commands, then the LAN RX channel with its
/// receive buffers and the default route to it. Read back through the IPA's own memory: the v4 route table must hold the zero rule's address 15 times.
fn ipa_setup() -> Result<(), &'static str> {
    let (ipa, gsi) = ipa_windows().ok_or("registers not mapped")?;
    let (st, pa, pages, _) = cap_info(SLOT_IPA_DMA);
    if st < 0 || (pages as usize) * 4096 < IPA_DMA_BYTES {
        return Err("no DMA memory (kernel FAJITA_IPA_SETUP)");
    }
    if mem_map(SLOT_IPA_DMA, IPA_DMA_VA, true) != 0 {
        return Err("DMA memory not mapped");
    }
    let mut g = Gsi { gsi, dma: va(IPA_DMA_VA), pa, cmd_index: 0, cmd_evt: 0, payload: 0 };
    println!("[modemd] gsi: DMA memory {} KiB at {pa:#x}", pages * 4);
    // gsi_setup
    if g.g(0x1F000) & 1 == 0 {
        return Err("GSI not enabled");
    }
    g.gw(0x1F180, 1); // CNTXT_INTSET: IRQ, not MSI
    for off in [0x1F088, 0x1F098, 0x1F09C, 0x1F108, 0x1F0B8, 0xC020, 0xC024, 0x1F120] {
        g.gw(off, 0); // every interrupt masked (polled)
    }
    let p2 = g.g(0x1F040);
    println!("[modemd] gsi: {} channels, {} event rings per EE; error log {:#x}", p2 >> 3 & 0x1F, p2 >> 8 & 0x1F, g.g(0x1F200));
    g.gw(0x1F200, 0);
    // FLAVOR_0: which endpoints exist
    let f = rd(ipa, 0x210);
    println!("[modemd] ipa: FLAVOR_0 {f:#x}: {} TX endpoints, {} RX from {}", f >> 8 & 0x1F, f >> 16 & 0x1F, f >> 24 & 0xF);
    // gsi_channel_setup for the two AP channels
    g.evt_ring_setup(EV_CMD, D_CMD_EVT)?;
    g.channel_setup(CH_CMD, EV_CMD, D_CMD_RING, true, true, 20)?;
    g.evt_ring_setup(EV_LAN, D_RX_EVT)?;
    g.channel_setup(CH_LAN, EV_LAN, D_RX_RING, false, false, 8)?;
    g.evt_ring_setup(EV_MTX, D_MTX_EVT)?;
    g.channel_setup(CH_MTX, EV_MTX, D_MTX_RING, true, false, 16)?;
    g.evt_ring_setup(EV_MRX, D_MRX_EVT)?;
    g.channel_setup(CH_MRX, EV_MRX, D_MRX_RING, false, false, 8)?;
    println!("[modemd] gsi: channels {CH_CMD} {CH_LAN} {CH_MTX} {CH_MRX} allocated (states {} {} {} {}), event rings {} {} {} {}", g.ch_state(CH_CMD), g.ch_state(CH_LAN), g.ch_state(CH_MTX), g.ch_state(CH_MRX), g.ev_state(EV_CMD), g.ev_state(EV_LAN), g.ev_state(EV_MTX), g.ev_state(EV_MRX));
    // ipa_endpoint_program: command TX (endpoint 5): no delay, DMA mode to the LAN endpoint, source group UL_DL, sequencer DMA
    let ctrl = rd(ipa, ep(0x800, EP_CMD));
    wr(ipa, ep(0x800, EP_CMD), ctrl & !(1 << 1));
    for (off, v) in [(0x808, 0), (0x80C, 0), (0x810, 0), (0x814, 0), (0x820, 3 | (EP_LAN as u32) << 4), (0x824, 0), (0x834, 0), (0x838, 1), (0x83C, 0), (0x840, 0)] {
        wr(ipa, ep(off, EP_CMD), v);
    }
    // LAN RX (endpoint 9): not suspended, pad to 4 bytes, aggregation generic (6 KiB, 500 us), no HOL blocking, destination group UL_DL_DPL, status on
    let ctrl = rd(ipa, ep(0x800, EP_LAN));
    wr(ipa, ep(0x800, EP_LAN), ctrl & !1);
    for (off, v) in [(0x808, 0), (0x810, 0), (0x814, 2 << 10), (0x818, 0), (0x824, 1 | 4 << 2 | 6 << 5 | 1 << 10), (0x82C, 0), (0x838, 1), (0x840, 1)] {
        wr(ipa, ep(off, EP_LAN), v);
    }
    // AP_MODEM_TX (endpoint 2): no delay; checksum offload UL with its header 1 word in; QMAP header 8 bytes (MAP header + UL checksum header), metadata at 0,
    // big endian; basic mode, no aggregation; source group UL_DL; sequencer 2-pass skipping the last microcontroller step, replication DMA parser; status to the
    // modem's endpoint 12
    let ctrl = rd(ipa, ep(0x800, EP_MTX));
    wr(ipa, ep(0x800, EP_MTX), ctrl & !(1 << 1));
    for (off, v) in [(0x808, 1 << 1 | 1 << 3), (0x80C, 0), (0x810, 8 | 1 << 6), (0x814, 1), (0x820, 0), (0x824, 0), (0x834, 0), (0x838, 1), (0x83C, 0x04 | 0x08 << 8), (0x840, 1 | 12 << 1)] {
        wr(ipa, ep(off, EP_MTX), v);
    }
    // AP_MODEM_RX (endpoint 10): not suspended; checksum offload DL; QMAP header 4 bytes with the mux id (offset 1) as metadata and the length at offset 2, big
    // endian, length includes padding; metadata mask 0xFF (big endian); aggregation generic (6 KiB, 500 us, closed at end of frame); no HOL blocking;
    // destination group UL_DL_DPL; no status
    let ctrl = rd(ipa, ep(0x800, EP_MRX));
    wr(ipa, ep(0x800, EP_MRX), ctrl & !1);
    for (off, v) in [(0x808, 2 << 1), (0x810, 4 | 1 << 6 | 1 << 7 | 1 << 19 | 2 << 20), (0x814, 1 | 1 << 1 | 1 << 3), (0x818, 0xFF00_0000), (0x824, 1 | 4 << 2 | 6 << 5 | 1 << 10 | 1 << 21), (0x82C, 0), (0x838, 1), (0x840, 0)] {
        wr(ipa, ep(off, EP_MRX), v);
    }
    // enable the command endpoint: start its channel
    g.channel_start(CH_CMD)?;
    // ipa_mem_setup: header region from zeros, zero the processing contexts and the modem's region; then where the processing contexts are
    let zero = pa + D_ZERO as u64;
    let hdr = g.payload();
    g.d64(hdr, zero);
    g.d32(hdr + 8, 0x140 | 0x688 << 12);
    let dma_zero = |g: &mut Gsi, off: u32, size: u32| {
        let at = g.payload();
        g.d32(at, size << 16); // clear_after_read 0, size
        g.d32(at + 4, off); // local_addr, flags 0 (toward the IPA)
        g.d64(at + 8, zero);
        (0x13u16, at)
    };
    let c2 = dma_zero(&mut g, 0x7D0, 0x200);
    let c3 = dma_zero(&mut g, 0x9D0, 0x200);
    let c4 = dma_zero(&mut g, 0xBD8, 0x1024);
    g.commands(&[(0x9, hdr), c2, c3, c4])?;
    wr(ipa, 0x1E8, 0x7D0);
    // ipa_table_setup: the table memory (zero rule, bitmap, 15 entries pointing at the zero rule), then route and filter init for v4 and v6
    let table = pa + D_TABLE as u64;
    g.d64(D_TABLE, 0);
    g.d64(D_TABLE + 8, IPA_FILTERED << 1);
    for k in 0..15 {
        g.d64(D_TABLE + 16 + 8 * k, table);
    }
    let init = |g: &mut Gsi, op: u16, addr: u64, size: u64, off: u64, hash_off: u64| {
        let at = g.payload();
        g.d64(at, addr);
        g.d64(at + 8, size | hash_off << 12 | size << 28 | off << 40);
        g.d64(at + 16, addr);
        (op, at)
    };
    let route = table + 16;
    let filter = table + 8;
    let fsize = 8 * (1 + IPA_FILTERED.count_ones() as u64);
    let mut cmds = alloc::vec::Vec::new();
    cmds.push(init(&mut g, 0x7, route, 0x78, 0x508, 0x488));
    cmds.push(init(&mut g, 0x8, route, 0x78, 0x608, 0x588));
    for (op, off, hash_off) in [(0x3u16, 0x308u32, 0x288u32), (0x4, 0x408, 0x388)] {
        cmds.push(init(&mut g, op, filter, fsize, off as u64, hash_off as u64));
        for at in [off, hash_off] {
            cmds.push(dma_zero(&mut g, at + fsize as u32, 0x78 - fsize as u32));
        }
    }
    g.commands(&cmds)?;
    // the IPA's copy of the v4 route table, read back from its memory: every entry must be the zero rule's address
    let entries: alloc::vec::Vec<u64> = (0..15).map(|k| rd(ipa, IPA_SRAM + 0x508 + 8 * k) as u64 | (rd(ipa, IPA_SRAM + 0x50C + 8 * k) as u64) << 32).collect();
    let good = entries.iter().all(|&e| e == table);
    println!("[modemd] ipa: v4 route table in the IPA's memory: {} (first {:#x}, zero rule at {table:#x}); filter bitmap word {:#x}", if good { "matches" } else { "DIFFERS" }, entries[0], rd(ipa, IPA_SRAM + 0x308));
    // LAN RX: start its channel, post the receive buffers (one TRE each: XFER, IEOT), then route by default to it
    g.channel_start(CH_LAN)?;
    for k in 0..RX_BUFS {
        let tre = D_RX_RING + k * 16;
        g.d64(tre, pa + (D_RXBUF + k * RX_BUF) as u64);
        g.d32(tre + 8, RX_BUF as u32);
        g.d32(tre + 12, 2 << 16 | 1 << 9);
    }
    dsb_st();
    g.gw(0x1E000 + 8 * CH_LAN as usize, pa as u32 + D_RX_RING as u32 + RX_BUFS as u32 * 16);
    wr(ipa, 0x48, (EP_LAN as u32) << 1 | 1 << 6 | (EP_LAN as u32) << 17 | 1 << 24);
    println!("[modemd] ipa: set up: channels {} {} (2 = started), ROUTE {:#x}, GSI error log {:#x}, IPA IRQ status {:#x}", g.ch_state(CH_CMD), g.ch_state(CH_LAN), rd(ipa, 0x48), g.g(0x1F200), rd(ipa, 0x3008));
    if good { Ok(()) } else { Err("route table not as written") }
}

/// The packet-processing block's registers, read only (the IPA clock is on: FAJITA_IPA_START). IPA: COMP_CFG 0x3C, SHARED_MEM_SIZE 0x54 (base and size of its own memory, in
/// 8-byte units: INIT_DRIVER assumes base 0), QSB_MAX_WRITES/READS 0x74/0x78, BCR 0x1D0 (Linux `reg/ipa_reg-v3.1.c`), and 0x30/0x34 (the hardware version words of Qualcomm's
/// downstream driver). GSI, the apps' execution environment (EE 0) only: STATUS 0x1F000 (bit 0: its firmware runs), 0x1F040 (HW_PARAM_2 in the downstream driver: channels and
/// event rings per EE), ERROR_LOG 0x1F200, and the first channels' context word 0 (0x1C000 + 0x80 n: state in bits 23:20, 0 = not allocated).
fn ipa_regs_probe(when: &str) {
    let Some((ipa, gsi)) = ipa_windows() else { return };
    let smem = rd(ipa, 0x54);
    println!("[modemd] ipa: {when}: version words {:#x} {:#x}; COMP_CFG {:#x}; SHARED_MEM_SIZE {smem:#x} (base {:#x}, {} bytes); QSB writes {:#x} reads {:#x}; BCR {:#x}",
        rd(ipa, 0x30), rd(ipa, 0x34), rd(ipa, 0x3C), 8 * (smem >> 16), 8 * (smem & 0xFFFF), rd(ipa, 0x74), rd(ipa, 0x78), rd(ipa, 0x1D0));
    let mut ch = [0u32; 8];
    for (n, c) in ch.iter_mut().enumerate() {
        *c = rd(gsi, 0x1_C000 + 0x80 * n);
    }
    println!("[modemd] gsi: {when}: STATUS {:#x}; HW_PARAM_2? {:#x}; ERROR_LOG {:#x}; EE 0 channel words {:x?}", rd(gsi, 0x1_F000), rd(gsi, 0x1_F040), rd(gsi, 0x1_F200), ch);
}

/// INIT_DRIVER to the modem's IPA server `m` (the modem loads the microcontroller on the first boot; after a restart of this task it is told to skip that, it runs still); on success our server learns that the modem's IPA driver is ready.
fn ipa_init_driver(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node, m: metallium_qcom::qrtr::Server, at_ms: u64) {
    use metallium_qcom::{ipa_qmi, qmi::Message};
    let (mut req, mut rsp) = ([0u8; 256], [0u8; 256]);
    let txn = node.next_txn();
    let Some(n) = ipa_qmi::init_driver_request(&mut req, txn, restarted()) else { return };
    println!("[modemd] ipa: at {at_ms} ms the modem's IPA server is at {}:{:#x}: INIT_DRIVER ({n} bytes)", m.node, m.port);
    // (Linux waits up to a minute for the answer)
    match node.call(s, m, &req[..n], &mut rsp, 60_000) {
        Ok(l) => {
            let Some(r) = Message::parse(&rsp[..l]) else {
                println!("[modemd] ipa: INIT_DRIVER: an answer that does not parse");
                return;
            };
            let a = ipa_qmi::init_driver_answer(&r);
            println!("[modemd] ipa: INIT_DRIVER answered {:?}: {a:?}", r.result());
            if r.result().is_ok() {
                node.note(ipa_qmi::PORT, ipa_qmi::NOTE_MODEM_READY, m.node, m.port);
            }
        }
        Err(e) => println!("[modemd] ipa: INIT_DRIVER: {e}"),
    }
}

/// Print the modem's SMP2P entries (item 435) that appeared or changed since the last call (`seen`: the values, entry by entry; an `ipa` entry would be its
/// clock query to us).
fn modem_entries_changed(seen: &mut [u32; 16], at_ms: u64) {
    let Some(base) = smem_base() else { return };
    let Some(item) = smem_find(base, 0xB9000, 435) else { return };
    let valid = ((rd(base, item + 12) >> 16) as usize).min(16);
    for e in 0..valid {
        let at = item + 20 + 20 * e;
        let v = rd(base, at + 16) | 0x8000_0000; // (the top bit marks "seen": no entry value uses it)
        if seen[e] != v {
            seen[e] = v;
            let mut name = [0u8; 16];
            for k in 0..16 {
                name[k] = rd8(base, at + k);
            }
            let len = name.iter().position(|&b| b == 0).unwrap_or(16);
            println!("[modemd] smp2p: at {at_ms} ms the modem's entry {e} \"{}\" = {:#x}", core::str::from_utf8(&name[..len]).unwrap_or("?"), v & 0x7FFF_FFFF);
        }
    }
}

/// GET_OPERATING_MODE once more.
/// The IPA data path's QMI set-up, in ModemManager's order for the `ipa` driver: DPM OPEN_PORT (the hardware data port: EMBEDDED interface 1, the modem's RX
/// endpoint = our AP->modem TX endpoint 2, its TX endpoint = our modem->AP RX endpoint 10), WDA GET_DATA_FORMAT (again with the endpoint info if the modem
/// says an argument is missing), then SET_DATA_FORMAT: raw IP, QMAPv4 both ways (the v3.5.1 IPA does MAPv4 checksum offload), plain QMAP if that is refused.
/// Neither turns the radio on.
fn ipa_data_format(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) -> bool {
    use metallium_qcom::{dpm, qmi::Message, wda};
    let (mut req, mut rsp) = ([0u8; 128], [0u8; 512]);
    let ep = (wda::ENDPOINT_EMBEDDED, wda::IPA_INTERFACE);
    match node.lookup(dpm::SERVICE) {
        Some(d) => {
            let txn = node.next_txn();
            let port = dpm::HwPort { endpoint_type: ep.0, interface: ep.1, rx_endpoint: EP_MTX as u32, tx_endpoint: EP_MRX as u32 };
            if let Some(n) = dpm::open_port(&mut req, txn, port) {
                match node.call(s, d, &req[..n], &mut rsp, 5_000) {
                    Ok(l) => println!("[modemd] dpm: OPEN_PORT {port:?}: {:?}", Message::parse(&rsp[..l]).map(|m| m.result())),
                    Err(e) => println!("[modemd] dpm: OPEN_PORT: {e}"),
                }
            }
        }
        None => println!("[modemd] dpm: no DPM server"),
    }
    let Some(w) = node.lookup(wda::SERVICE) else {
        println!("[modemd] wda: no WDA server");
        return false;
    };
    let mut use_ep: Option<(u32, u32)> = None;
    for attempt in 0..2 {
        let txn = node.next_txn();
        let Some(n) = wda::get_data_format(&mut req, txn, use_ep) else { return false };
        match node.call(s, w, &req[..n], &mut rsp, 5_000) {
            Ok(l) => {
                let Some(m) = Message::parse(&rsp[..l]) else { return false };
                match m.result() {
                    Ok(()) => {
                        println!("[modemd] wda: format now (endpoint info {}): {:?}", use_ep.is_some(), wda::format(&m));
                        break;
                    }
                    // ModemManager retries with the endpoint info on "missing argument"; over QRTR this modem says "invalid argument" (0x30, 2026-12-18)
                    Err(e @ (wda::ERR_MISSING_ARGUMENT | wda::ERR_INVALID_ARGUMENT)) if attempt == 0 => {
                        println!("[modemd] wda: GET_DATA_FORMAT without the endpoint info: QMI error {e:#x}; again with it");
                        use_ep = Some(ep);
                    }
                    Err(e) => {
                        println!("[modemd] wda: GET_DATA_FORMAT: QMI error {e:#x}");
                        break;
                    }
                }
            }
            Err(e) => {
                println!("[modemd] wda: GET_DATA_FORMAT: {e}");
                return false;
            }
        }
    }
    // (without the endpoint info SET answered "invalid operation", 0x46: it is always sent now)
    for agg in [wda::AGG_QMAPV4, wda::AGG_QMAP] {
        let txn = node.next_txn();
        let Some(n) = wda::set_data_format(&mut req, txn, wda::LINK_RAW_IP, agg, Some(ep)) else { return false };
        match node.call(s, w, &req[..n], &mut rsp, 5_000) {
            Ok(l) => {
                let Some(m) = Message::parse(&rsp[..l]) else { return false };
                match m.result() {
                    Ok(()) => {
                        let f = wda::format(&m);
                        println!("[modemd] wda: SET_DATA_FORMAT raw IP + {} accepted: {f:?} (uplink {}, downlink {})", wda::agg_name(agg), f.ul_agg.map_or("?", wda::agg_name), f.dl_agg.map_or("?", wda::agg_name));
                        return true;
                    }
                    Err(e) => println!("[modemd] wda: SET_DATA_FORMAT raw IP + {}: QMI error {e:#x}", wda::agg_name(agg)),
                }
            }
            Err(e) => {
                println!("[modemd] wda: SET_DATA_FORMAT: {e}");
                return false;
            }
        }
    }
    false
}

/// The WLAN firmware service is up: bring the WCN3990 up to "firmware ready" as ath10k does (`ath10k_qmi_event_server_arrive`, `_msa_ready`, `_bdf_dnld_send_sync`): its supplies and
/// clock on (ath10k powers the chip at probe, before any of this), IND_REGISTER, HOST_CAP (8-bit form), MSA_INFO with the 1 MiB carve-out, 20 ms, the regions the firmware names
/// handed to the modem, the WLAN firmware and (when not secure) its copy engines, MSA_READY, CAP, the board data in 6 KiB pieces, CAL_REPORT with nothing, then up to 10 s for the
/// FW_READY indication. The copy engines' configuration and mission mode (WLAN_CFG, WLAN_MODE: they need the host's rings) are the next step.
fn wlfw_probe(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) {
    use metallium_qcom::{qmi::Message, wlfw};
    let mut req = alloc::vec![0u8; 6400];
    match powerd::ask(SLOT_POWERD, OP_WLAN_POWER, 1) {
        Ok(_) => println!("[modemd] wlan: the WCN3990's supplies and clock are on"),
        Err(e) => {
            println!("[modemd] wlan: power refused ({e}): stopping here");
            return;
        }
    }
    // one request, its answer parsed: (result, the answer's bytes)
    let mut ask = |s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node, req: &[u8], what: &str| -> Option<alloc::vec::Vec<u8>> {
        match qmi_ask(s, node, wlfw::SERVICE, req, 10_000) {
            Ok(r) => {
                let res = Message::parse(&r).map(|m| m.result());
                println!("[modemd] wlfw: {what}: {res:?}");
                Some(r)
            }
            Err(e) => {
                println!("[modemd] wlfw: {what}: {e}");
                None
            }
        }
    };
    let txn = node.next_txn();
    let n = wlfw::ind_register(&mut req, txn).unwrap_or(0);
    let Some(r) = ask(s, node, &req[..n], "IND_REGISTER") else { return };
    let status = Message::parse(&r).and_then(|m| wlfw::fw_status(&m));
    println!("[modemd] wlfw: firmware status {status:?}");
    if status.is_some_and(|st| st & wlfw::FW_READY != 0) {
        println!("[modemd] wlfw: the firmware is ready already");
        return;
    }
    let txn = node.next_txn();
    let n = wlfw::host_cap_8bit(&mut req, txn).unwrap_or(0);
    ask(s, node, &req[..n], "HOST_CAP");
    let txn = node.next_txn();
    let n = wlfw::msa_info(&mut req, txn, WLAN_MSA_PA, WLAN_MSA_BYTES as u32).unwrap_or(0);
    let Some(r) = ask(s, node, &req[..n], "MSA_INFO") else { return };
    let Some(m) = Message::parse(&r) else { return };
    let regions: alloc::vec::Vec<(u64, u32, bool)> = wlfw::msa_regions(&m).collect();
    println!("[modemd] wlfw: MSA regions {regions:x?}");
    sleep_us(20_000);
    for &(addr, size, secure) in &regions {
        if addr < WLAN_MSA_PA || addr + size as u64 > WLAN_MSA_PA + WLAN_MSA_BYTES {
            println!("[modemd] wlfw: region {addr:#x}+{size:#x} lies outside the carve-out: stopping");
            return;
        }
        let mut dests = alloc::vec![(VMID_MSS_MSA, PERM_RW), (VMID_WLAN, PERM_RW)];
        if !secure {
            dests.push((VMID_WLAN_CE, PERM_RW));
        }
        let r = mem_assign(SLOT_WLAN_MSA, addr - WLAN_MSA_PA, size as u64, &[VMID_HLOS], &dests);
        println!("[modemd] wlfw: region {addr:#x}+{size:#x} (secure {secure}) to the modem, the WLAN firmware{}: {r}", if secure { "" } else { " and its copy engines" });
        // (after a restart the region is still shared as the task before shared it, so the call is refused)
        if r != 0 && !restarted() {
            return;
        }
    }
    let txn = node.next_txn();
    let n = wlfw::empty(&mut req, txn, wlfw::msg::MSA_READY).unwrap_or(0);
    ask(s, node, &req[..n], "MSA_READY");
    let txn = node.next_txn();
    let n = wlfw::empty(&mut req, txn, wlfw::msg::CAP).unwrap_or(0);
    if let Some(r) = ask(s, node, &req[..n], "CAP") {
        if let Some(m) = Message::parse(&r) {
            let (chip, board, soc) = wlfw::cap_info(&m);
            let (ver, ts, id) = wlfw::fw_version(&m);
            println!("[modemd] wlfw: chip (id, family) {chip:x?}, board {board:x?}, SoC {soc:x?}, firmware {ver:x?} built {ts:?}, build id {id:?}");
        }
    }
    let bdf = fwd::open(SLOT_FWD, fwd::FW_WLAN_BDF, 29);
    if bdf.is_empty() {
        println!("[modemd] wlfw: no board data: stopping before the download");
        return;
    }
    let pieces = bdf.len().div_ceil(wlfw::BDF_CHUNK);
    for (seg, chunk) in bdf.chunks(wlfw::BDF_CHUNK).enumerate() {
        let txn = node.next_txn();
        let end = seg + 1 == pieces;
        let n = wlfw::bdf_download(&mut req, txn, bdf.len() as u32, seg as u32, chunk, end).unwrap_or(0);
        let r = ask(s, node, &req[..n], "BDF_DOWNLOAD");
        // (the last piece starts a CRC check that some released board files fail; ath10k goes on whatever the last piece's answer says)
        if r.as_deref().and_then(Message::parse).is_none_or(|m| m.result().is_err() && !end) {
            println!("[modemd] wlfw: board data refused at piece {seg} of {pieces}");
            return;
        }
    }
    println!("[modemd] wlfw: board data sent ({} bytes, {pieces} pieces)", bdf.len());
    let txn = node.next_txn();
    let n = wlfw::cal_report_none(&mut req, txn).unwrap_or(0);
    ask(s, node, &req[..n], "CAL_REPORT");
    // the FW_READY indication (message 0x21, from the WLAN firmware's server)
    let w = node.lookup(wlfw::SERVICE).map(|w| (w.node, w.port));
    let t0 = ticks_us();
    let ready = node.run(s, 10_000, |n| {
        n.unsolicited.as_ref().is_some_and(|u| Some(u.from) == w && Message::parse(&u.buf[..u.len]).is_some_and(|m| m.msg == wlfw::msg::FW_READY_IND))
    });
    println!("[modemd] wlfw: firmware ready indication {}", if ready { alloc::format!("after {} ms", (ticks_us() - t0) / 1000) } else { "not within 10 s".into() });
    if !ready {
        return;
    }
    // ath10k_snoc_hif_power_up: the copy engines' layout and mission mode (WLAN_CFG, WLAN_MODE), then the host's rings
    let txn = node.next_txn();
    let n = wlfw::wlan_cfg(&mut req, txn).unwrap_or(0);
    let cfg_ok = ask(s, node, &req[..n], "WLAN_CFG (12 pipes, 21 service routes, 12 shadow registers)").as_deref().and_then(Message::parse).is_some_and(|m| m.result().is_ok());
    if !cfg_ok {
        return;
    }
    let txn = node.next_txn();
    let n = wlfw::wlan_mode(&mut req, txn, wlfw::mode::MISSION).unwrap_or(0);
    let mode_ok = ask(s, node, &req[..n], "WLAN_MODE mission").as_deref().and_then(Message::parse).is_some_and(|m| m.result().is_ok());
    if !mode_ok {
        return;
    }
    match wlan_ce_start(s, node) {
        Ok(()) => {}
        Err(e) => println!("[modemd] wlan: copy engines: {e}"),
    }
}

/// The copy engines' register window as `ce::Regs`.
struct CeWin(usize);
impl metallium_qcom::ce::Regs for CeWin {
    fn rd(&self, off: usize) -> u32 {
        // SAFETY: inside the mapped window (offsets from the ce module's register map)
        unsafe { read_volatile((self.0 + off) as *const u32) }
    }
    fn wr(&self, off: usize, v: u32) {
        // SAFETY: as above
        unsafe { write_volatile((self.0 + off) as *mut u32, v) }
    }
}

/// The host's copy engines (`ath10k_ce_alloc_rri`, `ath10k_snoc_init_pipes`, `ath10k_snoc_rx_post` for the two pipes the control messages come down): the chip's streams
/// through the SMMU, the read indexes in memory, every engine's rings (a source ring for each the host sends on, a destination ring for each it receives on; empty), eight
/// 2 KiB buffers on pipes 1 and 2, then up to 5 s (polling, no interrupts yet) for the first message, which should be HTC READY on pipe 2.
///
/// The DMA memory: +0 the read indexes; source rings CE0 +0x1000, CE3 +0x2000, CE4 +0x3000 (32 KiB), CE7 +0xB000; destination rings CE1 +0xC000 (8 KiB), CE2 +0xE000,
/// CE5 +0xF000, CE7 +0x11000, CE8 +0x12000, CE9 +0x13000, CE10 +0x15000, CE11 +0x17000; receive buffers from +0x20000, 2 KiB each.
fn wlan_ce_start(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) -> Result<(), &'static str> {
    use metallium_qcom::ce;
    let r = coproc_start(6);
    println!("[modemd] wlan: the chip's streams through the SMMU: {r}");
    if r != 0 {
        return Err("no SMMU entries for the chip's streams: no DMA");
    }
    let (st, pa, pages, _) = cap_info(SLOT_WLAN_DMA);
    if st < 0 || (pages as usize) * 4096 < WLAN_DMA_BYTES {
        return Err("no DMA memory (kernel FAJITA_WLAN)");
    }
    let maps = [mem_map(SLOT_WLAN_CE, WLAN_CE_VA, true), mem_map(SLOT_WLAN_SHADOW, WLAN_SHADOW_VA, true), mem_map(SLOT_WLAN_DMA, WLAN_DMA_VA, true)];
    if maps.iter().any(|&r| r != 0) {
        println!("[modemd] wlan: mapping the registers, the shadow registers, the DMA memory: {maps:?}");
        return Err("windows not mapped");
    }
    let m = CeWin(va(WLAN_CE_VA));
    let dma = va(WLAN_DMA_VA);
    println!("[modemd] wlan: DMA memory {} KiB at {pa:#x}; CE0 CTRL1 {:#x}, CE2 read index {:#x}", pages * 4, ce::Regs::rd(&m, 0x18), ce::Regs::rd(&m, 0x2048));
    ce::rri_setup(&m, pa);
    const SRC: [(usize, usize); 4] = [(0, 0x1000), (3, 0x2000), (4, 0x3000), (7, 0xB000)];
    const DST: [(usize, usize); 8] = [(1, 0xC000), (2, 0xE000), (5, 0xF000), (7, 0x11000), (8, 0x12000), (9, 0x13000), (10, 0x15000), (11, 0x17000)];
    for &(c, off) in &SRC {
        ce::init_src(&m, c, pa + off as u64);
    }
    let mut rings = [ce::Ring::default(); 12];
    for &(c, off) in &DST {
        rings[c] = ce::init_dest(&m, c, pa + off as u64);
    }
    // eight buffers each on pipes 1 and 2
    const BUF: usize = 0x800;
    let mut bufs = alloc::boxed::Box::new([[0usize; 8]; 12]);
    // eight buffers on every receive pipe but the diagnostic one (7), as ath10k_snoc_rx_post: pipes 1 and 2 at +0x20000, the others at +0x80000
    for (k, &(c, off)) in DST.iter().filter(|d| d.0 != 7).enumerate() {
        for b in 0..8 {
            let at = if k < 2 { 0x20000 + (k * 8 + b) * BUF } else { 0x80000 + ((k - 2) * 8 + b) * BUF };
            bufs[c][rings[c].write as usize] = at;
            let d = ce::desc(pa + at as u64, 0, 0);
            let slot = dma + off + rings[c].at(rings[c].write);
            // SAFETY: inside the mapped DMA window (layout above)
            unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), slot as *mut u8, d.len()) };
            dsb_st();
            rings[c].post_rx(&m);
        }
    }
    println!("[modemd] wlan: rings set up; pipes 1 and 2 have 8 buffers each (write indexes {} {}, chip read indexes {} {})", rings[1].write, rings[2].write, rings[1].hw_read(&m, true), rings[2].hw_read(&m, true));
    let shadow = CeWin(va(WLAN_SHADOW_VA));
    let mut src0 = ce::init_src(&m, 0, pa + 0x1000); // (again: the ring state for sending)
    const TXBUF: usize = 0x3_C000; // one 2 KiB send buffer (sends wait for completion)
    // Take what pipes 1 and 2 brought within `ms`, until `want` says stop; each buffer goes back to the chip.
    let mut poll = |rings: &mut [ce::Ring; 12], bufs: &mut [[usize; 8 * 8]; 12], ms: u64, want: &mut dyn FnMut(usize, &[u8]) -> bool| -> bool {
        let t = ticks_us();
        while ticks_us() - t < ms * 1000 {
            let mut any = false;
            for &(c, off) in DST.iter().filter(|d| d.0 != 7) {
                let r = &mut rings[c];
                let d = dma + off + r.at(r.sw);
                // SAFETY: inside the mapped DMA window
                let desc: [u8; 16] = unsafe { core::ptr::read_volatile(d as *const [u8; 16]) };
                let n = ce::filled(&desc) as usize;
                if n == 0 {
                    continue;
                }
                any = true;
                let at = bufs[c][r.sw as usize % 64];
                // SAFETY: the buffer is inside the mapped DMA window; the chip wrote `n` bytes (at most 2 KiB)
                let data = unsafe { core::slice::from_raw_parts((dma + at) as *const u8, n.min(BUF)) };
                let stop = want(c, data);
                r.sw = (r.sw + 1) & r.mask();
                // the same buffer back at the write end
                bufs[c][r.write as usize % 64] = at;
                let fresh = ce::desc(pa + at as u64, 0, 0);
                // SAFETY: inside the mapped DMA window
                unsafe { core::ptr::copy_nonoverlapping(fresh.as_ptr(), (dma + off + r.at(r.write)) as *mut u8, 16) };
                dsb_st();
                r.post_rx(&m);
                if stop {
                    return true;
                }
            }
            if !any {
                sleep_us(500);
            }
        }
        false
    };
    // Send `body` on endpoint `eid` through a source ring (CE0's at +0x1000, CE3's at +0x2000), each with its own 2 KiB buffer; waits for the engine to take it.
    let send_on = |src: &mut ce::Ring, eid: u8, seq: u8, flags: u8, body: &[u8]| -> bool {
        let (ring_at, buf) = match src.ce {
            0 => (0x1000, TXBUF),
            3 => (0x2000, TXBUF + 0x800),
            _ => (0x3000, TXBUF + 0x1000),
        };
        // SAFETY: the send buffer is inside the mapped DMA window
        let out = unsafe { core::slice::from_raw_parts_mut((dma + buf) as *mut u8, 0x800) };
        let Some(n) = ce::htc_frame(out, eid, seq, body) else { return false };
        out[1] = flags;
        let d = ce::desc(pa + buf as u64, n as u16, (eid as u16) << 4);
        let src0 = src;
        // SAFETY: inside the mapped DMA window
        unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), (dma + ring_at + src0.at(src0.write)) as *mut u8, 16) };
        dsb_st();
        src0.post_tx(&shadow);
        let t = ticks_us();
        while src0.hw_read(&m, false) != src0.write && ticks_us() - t < 100_000 {}
        src0.sw = src0.hw_read(&m, false);
        src0.sw == src0.write
    };
    let send = |src0: &mut ce::Ring, eid: u8, seq: u8, body: &[u8]| send_on(src0, eid, seq, 0, body);
    let mut bufs64 = alloc::boxed::Box::new([[0usize; 64]; 12]);
    for c in [1, 2, 5, 8, 9, 10, 11] {
        for i in 0..8 {
            bufs64[c][i] = bufs[c][i];
        }
    }
    let mut ready = None;
    poll(&mut rings, &mut bufs64, 5000, &mut |_, d| {
        ready = ce::htc(d).and_then(|h| ce::ready(&h));
        ready.is_some()
    });
    let Some(ready) = ready else {
        println!("[modemd] wlan: no HTC READY in 5 s (chip read indexes {} {}; CE1 IE {:#x}, misc {:#x})", rings[1].hw_read(&m, true), rings[2].hw_read(&m, true), ce::Regs::rd(&m, 0x1000 + 0x2C), ce::Regs::rd(&m, 0x1000 + 0x38));
        return Ok(());
    };
    println!("[modemd] wlan: HTC READY: {ready:?}");
    // ath10k_core_init order: HTT, then WMI control (all the credits, credit flow on), then setup complete
    let mut seq = 0u8;
    for (svc, flags) in [(ce::svc::HTT_DATA as u16, ce::CONN_DISABLE_CREDIT_FLOW), (ce::svc::WMI_CONTROL as u16, ready.credits << ce::CONN_RECV_ALLOC_SHIFT)] {
        let sent = send(&mut src0, 0, seq, &ce::connect(svc, flags));
        seq = seq.wrapping_add(1);
        let mut got = None;
        poll(&mut rings, &mut bufs64, 1000, &mut |_, d| {
            got = ce::htc(d).and_then(|h| ce::connected(&h));
            got.is_some()
        });
        println!("[modemd] wlan: HTC connect {svc:#x} (sent {sent}): {got:?}");
        if got.is_none_or(|c| c.status != 0) {
            return Err("HTC connect refused");
        }
    }
    let sent = send(&mut src0, 0, seq, &ce::setup_complete());
    println!("[modemd] wlan: HTC setup complete sent: {sent}");
    // (while the Wi-Fi service runs, the modem's services are still answered: its WLAN domain needs the remote file system and the locator)
    let mut serve = || {
        node.run(s, 2, |_| false);
    };
    wlan_wmi(&mut rings, &mut bufs64, &mut poll, &send_on, ready.credits as u32, pa, dma, &m, &mut serve)
}

/// What the WLAN chip said, as `wlan_wmi`'s event handler keeps it: WMI credits, the events waited for, the networks and beacons heard, what else came.
#[derive(Default)]
struct Heard {
    credits: u32,
    svc: Option<alloc::vec::Vec<u8>>,
    rdy: Option<metallium_qcom::wmi::Ready>,
    scan_done: Option<metallium_qcom::wmi::ScanEvent>,
    started: bool,
    /// ssid, bssid, channel, best dBm, protected, times heard
    nets: alloc::vec::Vec<(alloc::vec::Vec<u8>, [u8; 6], u8, i32, bool, u32)>,
    /// The latest beacon of each network (by its address).
    beacons: alloc::vec::Vec<([u8; 6], alloc::vec::Vec<u8>)>,
    /// (event id, count) not handled
    others: alloc::vec::Vec<(u32, u32)>,
    frames: u32,
    htt_ver: Option<(u8, u8)>,
    /// The join's events (VDEV_START_RESP, INSTALL_KEY_COMPLETE, MGMT_TX completions, kickouts, ...) as (id, body); management frames that are not beacons
    /// (with dBm); HTT messages from the chip (receive indications, peer maps, transmit completions).
    evs: alloc::vec::Vec<(u32, alloc::vec::Vec<u8>)>,
    mgmt: alloc::vec::Vec<(alloc::vec::Vec<u8>, i32)>,
    htt: alloc::vec::Vec<alloc::vec::Vec<u8>>,
}

/// The Wi-Fi status page (`metallium_wifi::page`), mapped: written under its sequence word (odd while writing).
struct WifiPages {
    status: usize,
    cmd: usize,
    /// The frame exchange with the network driver (`metallium_wifi::page::frames`), after the command page.
    frames: usize,
    seq: u32,
    /// The number of the last command taken.
    last: u32,
}

impl WifiPages {
    fn rd(&self, at: usize) -> u32 {
        // SAFETY: `at` is one of the exchange's word offsets, inside its mapped pages
        unsafe { read_volatile((self.frames + at) as *const u32) }
    }
    fn wr(&self, at: usize, v: u32) {
        // SAFETY: as `rd`
        unsafe { write_volatile((self.frames + at) as *mut u32, v) }
    }

    /// The link for the network driver: up with the station's address (it then tells netd, which asks DHCP), or down.
    fn link(&self, up: bool, mac: &[u8; 6]) {
        use metallium_wifi::page::frames as fx;
        self.wr(fx::LINK, 0);
        dsb_st();
        if up {
            for (i, b) in mac.iter().enumerate() {
                // SAFETY: the address bytes lie in the exchange's words page
                unsafe { write_volatile((self.frames + fx::MAC + i) as *mut u8, *b) };
            }
            // (frames to send from before are stale)
            self.wr(fx::TX_TAIL, self.rd(fx::TX_HEAD));
            dsb_st();
            self.wr(fx::LINK, 1);
        }
    }

    /// A received frame (Ethernet) for the network driver, if its ring has room.
    fn push_rx(&self, eth: &[u8]) -> bool {
        use metallium_wifi::page::frames as fx;
        let (head, tail) = (self.rd(fx::RX_HEAD), self.rd(fx::RX_TAIL));
        if fx::waiting(head, tail) >= fx::SLOTS || eth.len() > fx::MAX_FRAME {
            return false;
        }
        let at = self.frames + fx::rx_slot(head as usize);
        // SAFETY: the slot lies inside the exchange's mapped pages (length bounded above)
        unsafe { core::ptr::copy_nonoverlapping(eth.as_ptr(), (at + 4) as *mut u8, eth.len()) };
        // SAFETY: as above
        unsafe { write_volatile(at as *mut u32, eth.len() as u32) };
        dsb_st();
        self.wr(fx::RX_HEAD, head.wrapping_add(1));
        true
    }

    /// The next frame (Ethernet) the network driver wants sent, copied into `out`: its length.
    fn pop_tx(&self, out: &mut [u8]) -> Option<usize> {
        use metallium_wifi::page::frames as fx;
        let (head, tail) = (self.rd(fx::TX_HEAD), self.rd(fx::TX_TAIL));
        if fx::waiting(head, tail) == 0 {
            return None;
        }
        let at = self.frames + fx::tx_slot(tail as usize);
        // SAFETY: the slot lies inside the exchange's mapped pages
        let n = (unsafe { read_volatile(at as *const u32) } as usize).min(fx::MAX_FRAME).min(out.len());
        // SAFETY: as above
        unsafe { core::ptr::copy_nonoverlapping((at + 4) as *const u8, out.as_mut_ptr(), n) };
        self.wr(fx::TX_TAIL, tail.wrapping_add(1));
        Some(n)
    }

    fn open() -> Option<WifiPages> {
        let r = mem_map(SLOT_WIFI, WIFI_VA, true);
        if r != 0 {
            println!("[modemd] wifi: no pages for Settings ({r}): the kernel was built without them");
            return None;
        }
        let (status, cmd) = (va(WIFI_VA), va(WIFI_VA) + metallium_wifi::page::PAGE);
        // SAFETY: the command page is mapped at `cmd`
        let last = unsafe { read_volatile(cmd as *const u32) };
        Some(WifiPages { status, cmd, frames: cmd + metallium_wifi::page::PAGE, seq: 0, last })
    }

    fn write(&mut self, st: &metallium_wifi::page::Status) {
        let mut page = alloc::vec![0u8; metallium_wifi::page::PAGE];
        metallium_wifi::page::encode_status(st, &mut page);
        let seq_at = (self.status + metallium_wifi::page::SEQ_AT) as *mut u32;
        self.seq = self.seq.wrapping_add(1) | 1;
        // SAFETY: the status page is mapped writable at `status`, a page long; the sequence word odd while it is written, even after
        unsafe {
            write_volatile(seq_at, self.seq);
            dsb_st();
            for (i, w) in page.chunks_exact(4).enumerate() {
                if i * 4 != metallium_wifi::page::SEQ_AT {
                    write_volatile((self.status + 4 * i) as *mut u32, u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
                }
            }
            dsb_st();
            self.seq = self.seq.wrapping_add(1);
            write_volatile(seq_at, self.seq);
        }
    }

    /// A new command, if Settings wrote one (its passphrase wiped from the page at once).
    fn take(&mut self) -> Option<metallium_wifi::page::Command> {
        // SAFETY: the command page is mapped at `cmd`
        let n = unsafe { read_volatile(self.cmd as *const u32) };
        if n == self.last {
            return None;
        }
        self.last = n;
        let mut page = alloc::vec![0u8; metallium_wifi::page::PAGE];
        for (i, b) in page.iter_mut().enumerate() {
            // SAFETY: as above
            *b = unsafe { read_volatile((self.cmd + i) as *const u8) };
        }
        let c = metallium_wifi::page::decode_command(&page);
        for i in metallium_wifi::page::PASS_AT {
            // SAFETY: as above (writable)
            unsafe { write_volatile((self.cmd + i) as *mut u8, 0) };
        }
        page.fill(0);
        c
    }
}

/// Whether WPA2 takes `p` as a passphrase (8 to 63 printable characters) or as the key itself (64 hexadecimal digits).
fn wpa_passphrase_ok(p: &[u8]) -> bool {
    match p.len() {
        8..=63 => p.iter().all(|&b| (0x20..0x7F).contains(&b)),
        64 => p.iter().all(u8::is_ascii_hexdigit),
        _ => false,
    }
}

/// WMI over the HTC endpoint 2 (pipe 3 up, pipe 2 down), credit-counted (each command one credit; the chip returns them in message trailers): SERVICE_READY (its
/// memory requests answered from the DMA memory at +0x28000, 80 KiB), INIT, READY (the chip's address), a station interface, then a passive scan of the 2.4 and
/// 5 GHz channels (listen only: nothing is transmitted) with the beacons and probe responses heard, one line per network.
#[allow(clippy::too_many_arguments)]
fn wlan_wmi(
    rings: &mut [metallium_qcom::ce::Ring; 12],
    bufs: &mut [[usize; 64]; 12],
    poll: &mut dyn FnMut(&mut [metallium_qcom::ce::Ring; 12], &mut [[usize; 64]; 12], u64, &mut dyn FnMut(usize, &[u8]) -> bool) -> bool,
    send_on: &dyn Fn(&mut metallium_qcom::ce::Ring, u8, u8, u8, &[u8]) -> bool,
    credits0: u32,
    pa: u64,
    dma: usize,
    m: &CeWin,
    serve: &mut dyn FnMut(),
) -> Result<(), &'static str> {
    use alloc::vec::Vec;
    use metallium_qcom::{ce, wmi};
    const EID: u8 = 2;
    let mut src3 = ce::init_src(m, 3, pa + 0x2000);
    let mut seq = 0u8;
    let t0 = ticks_us();
    // what the chip says, kept (as owned bytes) until asked for
    let mut hd = Heard { credits: credits0, ..Heard::default() };
    let handle = |c: usize, d: &[u8], hd: &mut Heard| {
        let Some(h) = ce::htc(d) else { return };
        hd.credits += h.credits_for(EID);
        if c == 1 && h.eid == 1 {
            if let Some(v) = metallium_qcom::htt::version_conf(h.body()) {
                hd.htt_ver = Some(v);
            } else if hd.htt.len() < 128 {
                // (receive indications, peer maps, transmit completions: the join and the data path read them)
                hd.htt.push(h.body().to_vec());
            }
            return;
        }
        if c != 2 || h.eid != EID {
            // (diagnostics: what else comes, as (0x1_0000 | pipe << 8 | endpoint) pseudo-ids, and the first bytes of the first few)
            let id = 0x1_0000 | (c as u32) << 8 | h.eid as u32;
            match hd.others.iter_mut().find(|o| o.0 == id) {
                Some(o) => o.1 += 1,
                None => hd.others.push((id, 1)),
            }
            if hd.others.iter().find(|o| o.0 == id).is_some_and(|o| o.1 <= 3) {
                println!("[modemd] wlan: pipe {c} endpoint {} {} bytes: {:02x?}", h.eid, d.len(), &d[..d.len().min(40)]);
            }
            return;
        }
        let Some(e) = wmi::event(h.body()) else { return };
        match e.id {
            wmi::ev::SERVICE_READY => hd.svc = Some(e.body.to_vec()),
            wmi::ev::VDEV_START_RESP | wmi::ev::VDEV_STOPPED | wmi::ev::VDEV_INSTALL_KEY_COMPLETE | wmi::ev::PEER_STA_KICKOUT | wmi::ev::MGMT_TX_COMPLETION | wmi::ev::MGMT_TX_BUNDLE_COMPLETION | 0x6006 => {
                if hd.evs.len() < 32 {
                    hd.evs.push((e.id, e.body.to_vec()));
                }
            }
            wmi::ev::READY => hd.rdy = wmi::ready(e.body),
            wmi::ev::SCAN => {
                if let Some(s) = wmi::scan_event(e.body) {
                    if s.event & wmi::scan::STARTED != 0 {
                        hd.started = true;
                    }
                    if s.event & (wmi::scan::COMPLETED | wmi::scan::START_FAILED | wmi::scan::DEQUEUED) != 0 {
                        hd.scan_done = Some(s);
                    }
                }
            }
            wmi::ev::MGMT_RX => {
                hd.frames += 1;
                if let Some(r) = wmi::mgmt_rx(e.body) {
                    if metallium_wifi::frame::Bss::parse(r.frame).is_err() && hd.mgmt.len() < 16 {
                        // (authentication and association answers, deauthentications: the station reads them)
                        hd.mgmt.push((r.frame.to_vec(), r.signal));
                    }
                    if let Ok(b) = metallium_wifi::frame::Bss::parse(r.frame) {
                        let ch = b.channel.unwrap_or(r.channel as u8);
                        if let Some(n) = hd.nets.iter_mut().find(|n| n.1 == b.bssid) {
                            n.3 = n.3.max(r.signal);
                            n.5 += 1;
                        } else if hd.nets.len() < 64 {
                            hd.nets.push((b.ssid.to_vec(), b.bssid, ch, r.signal, b.protected(), 1));
                        }
                        // (the latest beacon of each: joining repeats its RSN element)
                        if r.frame.len() <= 1024 {
                            match hd.beacons.iter().position(|x| x.0 == b.bssid) {
                                Some(i) => hd.beacons[i].1 = r.frame.to_vec(),
                                None if hd.beacons.len() < 64 => hd.beacons.push((b.bssid, r.frame.to_vec())),
                                None => {}
                            }
                        }
                    }
                }
            }
            0x4002 => {
                // CHAN_INFO (`wmi_chan_info_event`: error, MHz, flags, noise floor, busy count, cycle count): the first few
                let n = hd.others.iter().find(|o| o.0 == 0x4002).map_or(0, |o| o.1);
                if n < 6 {
                    if let Some((_, v)) = wmi::tlvs(e.body).next() {
                        let w: Vec<u32> = v.chunks_exact(4).take(6).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
                        println!("[modemd] wlan: channel info {w:?}");
                    }
                }
                match hd.others.iter_mut().find(|o| o.0 == 0x4002) {
                    Some(o) => o.1 += 1,
                    None => hd.others.push((0x4002, 1)),
                }
            }
            id => match hd.others.iter_mut().find(|o| o.0 == id) {
                Some(o) => o.1 += 1,
                None => hd.others.push((id, 1)),
            },
        }
    };
    macro_rules! pump {
        ($ms:expr, $done:expr) => {{
            poll(rings, bufs, $ms, &mut |c, d| {
                handle(c, d, &mut hd);
                $done(&hd)
            })
        }};
    }
    macro_rules! wmi_send {
        ($msg:expr, $what:expr) => {{
            if hd.credits == 0 {
                pump!(1000, |h: &Heard| h.credits > 0);
            }
            if hd.credits == 0 {
                println!("[modemd] wlan: no WMI credit for {}", $what);
                return Err("no WMI credits");
            }
            hd.credits -= 1;
            let ok = send_on(&mut src3, EID, seq, ce::FLAG_NEED_CREDIT_UPDATE, $msg);
            seq = seq.wrapping_add(1);
            println!("[modemd] wlan: WMI {} sent: {ok} ({} bytes; credits left {})", $what, $msg.len(), hd.credits);
            ok
        }};
    }
    // The same, for taking a link down: without a credit the command is left out (and said so) instead of ending the whole Wi-Fi task, which left Settings' buttons dead and, a moment
    // later, the modem fatal (2026-12-25: Disconnect on a joined network).
    macro_rules! wmi_soft {
        ($msg:expr, $what:expr) => {{
            if hd.credits == 0 {
                pump!(1000, |h: &Heard| h.credits > 0);
            }
            if hd.credits == 0 {
                println!("[modemd] wlan: no WMI credit for {}: left out", $what);
                false
            } else {
                wmi_send!($msg, $what)
            }
        }};
    }
    let _ = &mut hd.credits;
    // SERVICE_READY came right after setup complete
    pump!(2000, |h: &Heard| h.svc.is_some());
    let Some(body) = hd.svc.clone() else { return Err("no SERVICE_READY") };
    let sr = wmi::service_ready(&body).ok_or("SERVICE_READY unreadable")?;
    println!("[modemd] wlan: SERVICE_READY {sr:x?}");
    // memory requests: one chunk each from the free DMA area
    let mut chunks: Vec<wmi::Chunk> = Vec::new();
    let mut at = 0x28000u64;
    for r in wmi::mem_reqs(&body) {
        let bytes = wmi::mem_req_bytes(r, 4, 33);
        println!("[modemd] wlan: memory request {r:?}: {bytes} bytes");
        let start = (at + 0xFFF) & !0xFFF;
        if start + bytes as u64 > 0x3C000 {
            return Err("the firmware asks for more memory than the DMA area has");
        }
        chunks.push(wmi::Chunk { req_id: r[0], pa: pa + start, size: bytes });
        at = start + bytes as u64;
    }
    let mut msg = alloc::vec![0u8; 2048];
    let n = wmi::init(&mut msg, &wmi::resource_config(1056), &chunks, false).ok_or("INIT too big")?;
    wmi_send!(&msg[..n], "INIT");
    pump!(3000, |h: &Heard| h.rdy.is_some());
    let Some(r) = hd.rdy else {
        println!("[modemd] wlan: no READY within 3 s; other events {:x?}", hd.others);
        return Err("no READY");
    };
    println!("[modemd] wlan: READY at {} ms: firmware {:#x}, ABI {}, status {}, address {:02x}:{:02x}:{:02x}:xx:xx:xx", (ticks_us() - t0) / 1000, r.sw_version, r.abi, r.status, r.mac[0], r.mac[1], r.mac[2]);
    // the chip has no address of its own (READY gives zeros): a locally administered one for now (bit 1 of the first byte set, not a group address)
    let mut mac = r.mac;
    if mac == [0; 6] {
        let t = ticks_us();
        mac = [0x02, 0x4D, 0x45, (t >> 16) as u8, (t >> 8) as u8, t as u8];
        println!("[modemd] wlan: no address from the chip: using a locally administered one, 02:4d:45:xx:xx:xx");
    }
    // HTT (`ath10k_htt_setup`, after READY): version, the transmit fragment bank, then the receive ring, which switches the chip's receive filter on.
    // DMA memory: +0x40000 the ring's fill index, +0x41000 the ring (64 addresses), +0x42000 the fragment bank (1056 x 72 bytes), +0x60000 the ring's buffers (2 KiB each).
    let mut src4 = ce::init_src(m, 4, pa + 0x3000);
    {
        use metallium_qcom::htt;
        let ok = send_on(&mut src4, 1, 0, 0, &htt::version_req());
        pump!(1000, |h: &Heard| h.htt_ver.is_some());
        println!("[modemd] wlan: HTT version request sent {ok}: {:?}", hd.htt_ver);
        const RING: u16 = 64;
        for i in 0..RING as usize {
            let at = 0x41000 + 8 * i;
            // SAFETY: inside the mapped DMA window (layout above)
            unsafe { write_volatile((dma + at) as *mut u64, pa + 0x60000 + (i as u64) * htt::RX_BUF as u64) };
        }
        // SAFETY: as above
        unsafe { write_volatile((dma + 0x40000) as *mut u32, (RING - 1) as u32) };
        dsb_st();
        let ok1 = send_on(&mut src4, 1, 1, 0, &htt::frag_desc_bank_cfg(pa + 0x42000, 1056));
        let ok2 = send_on(&mut src4, 1, 2, 0, &htt::rx_ring_cfg(pa + 0x40000, pa + 0x41000, RING, RING - 1));
        pump!(300, |_: &Heard| false);
        // SAFETY: as above
        let idx = unsafe { read_volatile((dma + 0x40000) as *const u32) };
        println!("[modemd] wlan: HTT fragment bank sent {ok1}, receive ring (64 x 2 KiB) sent {ok2}; fill index now {idx}");
    }
    // 2.4 GHz 1-13, 5 GHz 36-64, 100-140, 149-165
    let mut freqs: Vec<u32> = (1..=13).map(wmi::chan_mhz).collect();
    freqs.extend([36, 40, 44, 48, 52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 149, 153, 157, 161, 165].map(wmi::chan_mhz));
    let n = wmi::scan_chan_list(&mut msg, &freqs, true, 40).ok_or("SCAN_CHAN_LIST")?;
    wmi_send!(&msg[..n], "SCAN_CHAN_LIST (37 channels, passive)");
    pump!(200, |_: &Heard| false);
    // ath10k_start's radio parameters (power-save idle, chain masks, noise immunity, ...)
    for (id, v) in wmi::pdev::start_params(sr.rf_chains) {
        let n = wmi::pdev_set_param(&mut msg, id, v).ok_or("PDEV_SET_PARAM")?;
        wmi_send!(&msg[..n], alloc::format!("PDEV_SET_PARAM {id:#x} = {v:#x}"));
    }
    pump!(100, |_: &Heard| false);
    // ath10k_start's ath10k_regd_update: the channel list, then the regulatory domain; then the interface (add_interface)
    let n = wmi::pdev_set_regdomain(&mut msg, wmi::RD_FCC3_FCCA, wmi::CTL_FCC).ok_or("PDEV_SET_REGDOMAIN")?;
    wmi_send!(&msg[..n], "PDEV_SET_REGDOMAIN (0x3a, Linux's choice for an empty EEPROM domain)");
    pump!(200, |_: &Heard| false);
    let n = wmi::vdev_create(&mut msg, 0, wmi::VDEV_TYPE_STA, &mac).ok_or("VDEV_CREATE")?;
    wmi_send!(&msg[..n], "VDEV_CREATE (station 0)");
    pump!(200, |_: &Heard| false);
    let n = wmi::start_scan(&mut msg, 0, 0, &freqs, &[]).ok_or("START_SCAN")?;
    let ts = ticks_us();
    wmi_send!(&msg[..n], "START_SCAN (passive, 37 channels)");
    pump!(25_000, |h: &Heard| h.scan_done.is_some());
    println!("[modemd] wlan: scan started {}, ended {:?} after {} ms; {} management frames, {} networks; other events {:x?}", hd.started, hd.scan_done, (ticks_us() - ts) / 1000, hd.frames, hd.nets.len(), hd.others);
    hd.nets.sort_by(|a, b| b.3.cmp(&a.3));
    for (ssid, _, ch, dbm, prot, seen) in &hd.nets {
        let name = core::str::from_utf8(ssid).ok().filter(|s| !s.is_empty() && s.bytes().all(|b| b >= 0x20)).unwrap_or("(hidden)");
        println!("[modemd] wlan:   {name:<32} channel {ch:>3}  {dbm:>4} dBm  {}  (heard {seen}x)", if *prot { "secured" } else { "open" });
    }
    // The Wi-Fi service for Settings: what was heard goes on the status page; commands are taken from the command page. Scans stay passive (listen only). Joining
    // (stage 3: authentication, association, the 4-way handshake; the user agreed to the radio sending then, on Connect only) is not built yet: a Connect is
    // answered "unsupported" and nothing is sent.
    use metallium_wifi::page::{self as wp, Failure, State};
    let Some(mut pages) = WifiPages::open() else { return Ok(()) };
    let to_page = |nets: &Vec<(Vec<u8>, [u8; 6], u8, i32, bool, u32)>, st: &mut wp::Status| {
        st.count = nets.len().min(wp::MAX_NETS) as u8;
        for (i, (ssid, bssid, ch, dbm, prot, _)) in nets.iter().take(wp::MAX_NETS).enumerate() {
            let mut n = wp::Net { ssid_len: ssid.len().min(32) as u8, bssid: *bssid, channel: *ch, signal: (*dbm).clamp(-128, 0) as i8, protected: *prot, ..wp::Net::default() };
            n.ssid[..n.ssid_len as usize].copy_from_slice(&ssid[..n.ssid_len as usize]);
            st.nets[i] = n;
        }
    };
    // (on the heap: 3 KiB of networks; the modem's services are answered from inside this function, deep in a 64 KiB stack)
    let mut st = alloc::boxed::Box::new(wp::Status { state: State::Idle, mac, ..wp::Status::default() });
    to_page(&hd.nets, &mut st);
    pages.write(&st);
    println!("[modemd] wifi: serving Settings ({} networks on the status page)", st.count);
    // Joining (stage 3). The DMA memory: management frames to send at +0xA0000 (4 x 2 KiB), data frames to send at +0xA4000 (4 x 2 KiB, their fragment descriptors
    // in the bank at +0x42000), the receive ring's buffers at +0x60000 (64 x 2 KiB, handed back to the chip as they are read).
    use metallium_qcom::htt;
    use metallium_wifi::sta::{self, Station};
    const MGMT_BUF: usize = 0xA0000;
    const DATA_BUF: usize = 0xA4000; // (32 x 2 KiB: a frame's buffer is reused only after 31 others, long after the chip has read it)
    let mut ring = [0u64; 64];
    for (i, a) in ring.iter_mut().enumerate() {
        *a = pa + 0x60000 + (i as u64) * htt::RX_BUF as u64;
    }
    let (mut rx_rd, mut rx_fill) = (0usize, 63usize);
    let (mut tx_id, mut mgmt_id, mut seq_htt) = (0u16, 0u32, 3u8);
    // the access point joined: the station (for a deauthentication), its address
    let mut link: Option<(alloc::boxed::Box<Station>, [u8; 6])> = None;
    // (Settings' Wi-Fi switch: while it is off nothing is scanned or joined, and the state says `Off`)
    let mut radio_on = true;
    macro_rules! refill {
        ($bpa:expr) => {{
            let bpa: u64 = $bpa;
            ring[rx_fill] = bpa;
            // SAFETY: the ring (64 addresses at +0x41000) and its fill index (+0x40000) are inside the mapped DMA window
            unsafe { write_volatile((dma + 0x41000 + 8 * rx_fill) as *mut u64, bpa) };
            rx_fill = (rx_fill + 1) & 63;
            dsb_st();
            // SAFETY: as above
            unsafe { write_volatile((dma + 0x40000) as *mut u32, rx_fill as u32) };
        }};
    }
    macro_rules! rx_buf {
        ($bpa:expr) => {{
            let off = ($bpa).wrapping_sub(pa) as usize;
            if off + htt::RX_BUF as usize <= WLAN_DMA_BYTES {
                // SAFETY: a receive buffer inside the mapped DMA window (the chip wrote it before indicating it)
                Some(unsafe { core::slice::from_raw_parts((dma + off) as *const u8, htt::RX_BUF as usize) })
            } else {
                None
            }
        }};
    }
    // What HTT brought: the data frames received (native wifi: an 802.11 header, LLC/SNAP), the transmit completions; peer maps noted; every buffer read goes back.
    macro_rules! htt_drain {
        () => {{
            let mut frames: Vec<Vec<u8>> = Vec::new();
            let mut done: Vec<u16> = Vec::new();
            for m in core::mem::take(&mut hd.htt) {
                match htt::msg_type(&m) {
                    Some(htt::t2h::PEER_MAP) => {
                        if let Some(p) = htt::peer_map(&m) {
                            println!("[modemd] wifi: peer {} mapped (vdev {})", p.peer_id, p.vdev);
                        }
                    }
                    Some(htt::t2h::RX_IND) => {
                        if let Some(ind) = htt::rx_ind(&m) {
                            for (count, status) in ind.ranges() {
                                for _ in 0..count {
                                    // one MPDU: buffers until the one marked last, each followed by its chained continuation buffers
                                    for _ in 0..8 {
                                        let bpa = ring[rx_rd];
                                        rx_rd = (rx_rd + 1) & 63;
                                        let info = rx_buf!(bpa).and_then(htt::rx_msdu);
                                        let (last, chained) = info.as_ref().map_or((true, 0), |x| (x.last, x.chained));
                                        if let Some(x) = info {
                                            if x.first && status == htt::mpdu_status::OK && !x.fcs_err && frames.len() < 16 {
                                                frames.push(x.payload.to_vec());
                                            }
                                        }
                                        refill!(bpa);
                                        for _ in 0..chained {
                                            let cpa = ring[rx_rd];
                                            rx_rd = (rx_rd + 1) & 63;
                                            refill!(cpa);
                                        }
                                        if last {
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    Some(htt::t2h::RX_IN_ORD_PADDR_IND) => {
                        if let Some(io) = htt::rx_in_ord(&m) {
                            for x in io.msdus() {
                                if let Some(r) = rx_buf!(x.pa).and_then(htt::rx_msdu) {
                                    if r.first && !r.fcs_err && frames.len() < 16 {
                                        frames.push(r.payload.to_vec());
                                    }
                                }
                                refill!(x.pa);
                            }
                        }
                    }
                    Some(htt::t2h::TX_COMPL_IND) => {
                        if let Some(t) = htt::tx_compl(&m) {
                            done.extend(t.msdu_ids());
                        }
                    }
                    _ => {}
                }
            }
            (frames, done)
        }};
    }
    // A management frame out through WMI (its bytes copied to a DMA buffer the chip reads).
    macro_rules! mgmt_tx {
        ($f:expr) => {{
            let f: &[u8] = $f;
            let slot = MGMT_BUF + (mgmt_id as usize % 4) * 0x800;
            // SAFETY: the send buffer is inside the mapped DMA window; frames are at most 512 bytes
            unsafe { core::ptr::copy_nonoverlapping(f.as_ptr(), (dma + slot) as *mut u8, f.len().min(0x800)) };
            dsb_st();
            mgmt_id = mgmt_id.wrapping_add(1);
            let n = wmi::mgmt_tx_send(&mut msg, 0, mgmt_id, pa + slot as u64, f.len() as u32, f).ok_or("MGMT_TX_SEND")?;
            wmi_send!(&msg[..n], alloc::format!("MGMT_TX_SEND ({} bytes, subtype {})", f.len(), f[0] >> 4))
        }};
    }
    // A data frame (native wifi; EAPOL during the handshake) out through HTT: the frame and its fragment descriptor in DMA memory, TX_FRM on endpoint 1.
    macro_rules! data_tx {
        ($f:expr, $plain:expr) => {{
            let f: &[u8] = $f;
            let id = tx_id % 32;
            tx_id = tx_id.wrapping_add(1);
            let fo = DATA_BUF + id as usize * 0x800;
            // SAFETY: inside the mapped DMA window
            unsafe { core::ptr::copy_nonoverlapping(f.as_ptr(), (dma + fo) as *mut u8, f.len().min(0x800)) };
            let ext = htt::ext_desc_pa(pa + 0x42000, id);
            let mut d = [0u8; 72];
            let dn = htt::tx_msdu_ext_desc(&mut d, pa + fo as u64, f.len() as u16).unwrap_or(0);
            // SAFETY: the fragment descriptor bank is inside the mapped DMA window
            unsafe { core::ptr::copy_nonoverlapping(d.as_ptr(), (dma + (ext - pa) as usize) as *mut u8, dn) };
            dsb_st();
            let mut body = [0u8; 128];
            let tf = htt::TxFrm { msdu_id: id, frame_len: f.len() as u16, frag_desc_pa: ext, vdev: 0, tid: htt::eapol_tid(false), no_encrypt: $plain };
            let bn = htt::tx_frm(&mut body, &tf, f).unwrap_or(0);
            let ok = bn > 0 && send_on(&mut src4, 1, seq_htt, 0, &body[..bn]);
            seq_htt = seq_htt.wrapping_add(1);
            if !$plain && !ok {
                println!("[modemd] wifi: a data frame of {} bytes was not taken by the chip", f.len());
            } else if $plain {
                println!("[modemd] wifi: data frame of {} bytes sent through HTT (msdu {id}): {ok}", f.len());
            }
            ok
        }};
    }
    // Wait up to `ms` for a WMI event of the join (its body), answering the modem's services meanwhile.
    macro_rules! wait_ev {
        ($id:expr, $ms:expr) => {{
            let t = ticks_us();
            let mut got: Option<Vec<u8>> = None;
            while ticks_us() - t < ($ms as u64) * 1000 {
                if let Some(i) = hd.evs.iter().position(|e| e.0 == $id) {
                    got = Some(hd.evs.remove(i).1);
                    break;
                }
                pump!(20, |h: &Heard| h.evs.iter().any(|e| e.0 == $id));
                serve();
            }
            got
        }};
    }
    // Undo a join: the station interface down, the access point's peer gone, the interface stopped.
    macro_rules! teardown {
        ($bssid:expr, $up:expr, $peer:expr, $started:expr) => {{
            let b: [u8; 6] = $bssid;
            // (the order is the firmware's rule, kept in `wmi::link_down_steps`: the peer first, then the vdev down, then stopped)
            for step in wmi::link_down_steps($up, $peer, $started) {
                let n = wmi::link_down_msg(step, &mut msg, 0, &b).ok_or("link down message")?;
                match step {
                    wmi::LinkStep::PeerDelete => {
                        if wmi_soft!(&msg[..n], "PEER_DELETE") {
                            // (the chip answers with a PEER_UNMAP on the data endpoint, as Linux's ath10k waits for: the vdev goes down only after it)
                            pump!(1000, |h: &Heard| h.htt.iter().any(|m| htt::peer_unmap(m).is_some()));
                            let gone = hd.htt.iter().any(|m| htt::peer_unmap(m).is_some());
                            println!("[modemd] wlan: peer delete: {}", if gone { "unmapped" } else { "no unmap seen within 1 s" });
                        }
                    }
                    wmi::LinkStep::VdevDown => {
                        wmi_soft!(&msg[..n], "VDEV_DOWN");
                    }
                    wmi::LinkStep::VdevStop => {
                        if wmi_soft!(&msg[..n], "VDEV_STOP") {
                            let _ = wait_ev!(wmi::ev::VDEV_STOPPED, 1000);
                        }
                    }
                }
            }
            let _ = htt_drain!();
            hd.mgmt.clear();
            hd.evs.clear();
            pages.link(false, &mac);
        }};
    }
    let (mut data_seq, mut rx_frames, mut tx_frames, mut stat_at) = (0u16, 0u32, 0u32, ticks_us());
    // (the data path's frame buffers, once, on the heap: this function's stack frame sits deep in a 64 KiB stack)
    let mut eth = alloc::vec![0u8; 1600];
    let mut wf = alloc::vec![0u8; 1700];
    loop {
        // (a link up is polled often: the frames between netd and the access point wait on this loop)
        if link.is_some() {
            pump!(2, |h: &Heard| !h.htt.is_empty());
        } else {
            pump!(50, |_: &Heard| false);
        }
        serve();
        // data from the access point: as Ethernet frames to the network driver (without a link, the buffers only go back to the chip)
        let (frames, _) = htt_drain!();
        if link.is_some() {
            for f in &frames {
                if let Ok(n) = metallium_wifi::frame::data_to_ethernet(f, &mut eth) {
                    if pages.push_rx(&eth[..n]) {
                        rx_frames += 1;
                    }
                }
            }
        }
        if let Some((sta, bssid)) = link.as_mut() {
            let bssid = *bssid;
            // frames netd wants sent: to the access point as native wifi data, encrypted by the chip with the pairwise key
            while let Some(n) = pages.pop_tx(&mut eth) {
                data_seq = (data_seq + 1) & 0xFFF;
                if let Ok((_, t)) = metallium_wifi::frame::ethernet_to_data(&eth[..n], &bssid, &mac, true, data_seq, &mut wf) {
                    data_tx!(&wf[..t], false);
                    tx_frames += 1;
                }
            }
            if ticks_us() - stat_at > 30_000_000 {
                stat_at = ticks_us();
                println!("[modemd] wifi: {rx_frames} frames received, {tx_frames} sent so far");
            }
            let mut out = [0u8; sta::OUT_MIN];
            let mut gone = hd.evs.iter().any(|e| e.0 == wmi::ev::PEER_STA_KICKOUT);
            for (f, dbm) in core::mem::take(&mut hd.mgmt) {
                if let Some(sta::Event::Disconnected(reason)) = sta.rx(ticks_us() / 1000, &f, dbm.clamp(-128, 0) as i8, &mut out).event {
                    println!("[modemd] wifi: the access point ended the link (reason {reason})");
                    gone = true;
                }
            }
            if gone {
                link = None;
                teardown!(bssid, true, true, true);
                st.state = State::Idle;
                st.joined = None;
                st.failure = Failure::Refused;
                pages.write(&st);
            }
        } else {
            hd.mgmt.clear();
        }
        hd.evs.retain(|e| e.0 == wmi::ev::PEER_STA_KICKOUT && link.is_some());
        let Some(mut c) = pages.take() else { continue };
        st.done = c.seq;
        println!("[modemd] wifi: command {} ({:?}) taken, radio {}", c.seq, c.op, if radio_on { "on" } else { "off" });
        if !radio_on && matches!(c.op, wp::Op::Scan | wp::Op::Connect) {
            c.op = wp::Op::None;
        }
        match c.op {
            wp::Op::Scan => {
                println!("[modemd] wifi: Settings asks for a scan (passive)");
                st.state = State::Scanning;
                st.failure = Failure::None;
                pages.write(&st);
                hd.nets.clear();
                hd.scan_done = None;
                let n = wmi::start_scan(&mut msg, 0, 0, &freqs, &[]).ok_or("START_SCAN")?;
                wmi_send!(&msg[..n], "START_SCAN (passive, again)");
                // (in pieces, so that the modem's services are answered meanwhile)
                let t = ticks_us();
                while hd.scan_done.is_none() && ticks_us() - t < 25_000_000 {
                    pump!(200, |h: &Heard| h.scan_done.is_some());
                    serve();
                }
                hd.nets.sort_by(|a, b| b.3.cmp(&a.3));
                println!("[modemd] wifi: scan ended {:?} after {} ms: {} networks", hd.scan_done, (ticks_us() - t) / 1000, hd.nets.len());
                st.joined = None;
                to_page(&hd.nets, &mut st);
                st.state = State::Idle;
            }
            wp::Op::Connect => {
                // (the user agreed to the radio sending from here on: authentication, association, the handshake; 2026-12-20)
                if let Some((mut sta, bssid)) = link.take() {
                    let mut out = [0u8; sta::OUT_MIN];
                    if let Some(n) = sta.disconnect(&mut out).send {
                        mgmt_tx!(&out[..n]);
                    }
                    teardown!(bssid, true, true, true);
                }
                let pick = st.nets().iter().enumerate().filter(|(_, n)| n.ssid() == c.ssid() && (c.bssid == [0; 6] || n.bssid == c.bssid)).max_by_key(|(_, n)| n.signal).map(|(i, n)| (i, *n));
                let mut pass: Vec<u8> = c.pass().to_vec();
                c.wipe();
                let (mut started, mut peer, mut up) = (false, false, false);
                let outcome: Result<(alloc::boxed::Box<Station>, [u8; 6]), Failure> = 'join: {
                    let Some((idx, net)) = pick else { break 'join Err(Failure::NotFound) };
                    if net.protected && !wpa_passphrase_ok(&pass) {
                        break 'join Err(Failure::BadPassphrase);
                    }
                    let Some(beacon) = hd.beacons.iter().find(|b| b.0 == net.bssid).map(|b| b.1.clone()) else { break 'join Err(Failure::NotFound) };
                    let Ok(bss) = metallium_wifi::frame::Bss::parse(&beacon) else { break 'join Err(Failure::NotFound) };
                    let (bssid, ch, bi, cap) = (net.bssid, net.channel, bss.beacon_interval as u32, bss.capability as u32);
                    st.state = State::Connecting;
                    st.joined = Some(idx as u8);
                    st.failure = Failure::None;
                    pages.write(&st);
                    println!("[modemd] wifi: joining a {} network on channel {ch} ({} dBm), beacon interval {bi}", if net.protected { "WPA2" } else { "open" }, net.signal);
                    hd.mgmt.clear();
                    hd.evs.clear();
                    let _ = htt_drain!();
                    // the station interface on the access point's channel (legacy rates: no HT yet)
                    let mode = if ch > 14 { wmi::MODE_11A } else { wmi::MODE_11G };
                    for (id, v) in [(wmi::vdev::TX_ENCAP_TYPE, wmi::vdev::TXRX_NATIVE_WIFI), (wmi::vdev::RTS_THRESHOLD, 0xFFFF_FFFF), (wmi::vdev::BEACON_INTERVAL, bi)] {
                        let n = wmi::vdev_set_param(&mut msg, 0, id, v).ok_or("VDEV_SET_PARAM")?;
                        wmi_send!(&msg[..n], alloc::format!("VDEV_SET_PARAM {id:#x} = {v:#x}"));
                    }
                    let n = wmi::vdev_start(&mut msg, 0, wmi::chan_mhz(ch as u32), mode, bi, 1, 40).ok_or("VDEV_START")?;
                    wmi_send!(&msg[..n], alloc::format!("VDEV_START (channel {ch})"));
                    let resp = wait_ev!(wmi::ev::VDEV_START_RESP, 2000).as_deref().and_then(wmi::vdev_start_resp);
                    println!("[modemd] wifi: VDEV_START answered {resp:?}");
                    if resp.is_none_or(|r| r.status != 0) {
                        break 'join Err(Failure::Driver);
                    }
                    started = true;
                    let n = wmi::peer_create(&mut msg, 0, &bssid, 0).ok_or("PEER_CREATE")?;
                    wmi_send!(&msg[..n], "PEER_CREATE (the access point)");
                    peer = true;
                    pump!(200, |_: &Heard| false);
                    let _ = htt_drain!();
                    // the station: authentication, association, the 4-way handshake (its nonce from the kernel's generator)
                    let pmk_pass = net.protected.then_some(&pass[..]);
                    let Some(cfg) = sta::Config::new(net.ssid(), pmk_pass, mac) else { break 'join Err(Failure::Driver) };
                    pass.fill(0);
                    let rnd = svc(43, 0, 0, 0, 0, 0);
                    if rnd[0] != 0 {
                        println!("[modemd] wifi: no random numbers ({}): no join", rnd[0] as i64);
                        break 'join Err(Failure::Driver);
                    }
                    let mut snonce = [0u8; 32];
                    for (i, w) in rnd[1..5].iter().enumerate() {
                        snonce[8 * i..8 * i + 8].copy_from_slice(&w.to_le_bytes());
                    }
                    let mut sta = alloc::boxed::Box::new(Station::new(cfg));
                    let mut out = [0u8; sta::OUT_MIN];
                    let t0 = ticks_us();
                    let mut o = match sta.join(t0 / 1000, &beacon, net.signal, ch, snonce, &mut out) {
                        Ok(o) => o,
                        Err(_) => break 'join Err(Failure::NotFound),
                    };
                    let mut assoc_done = false;
                    let result: Result<Option<metallium_wifi::wpa::Keys>, Failure> = loop {
                        // what the station asked for: a frame out (management through WMI, data through HTT), an event
                        if let Some(n) = o.send {
                            if out[0] & 0x0C == 0 {
                                mgmt_tx!(&out[..n]);
                            } else {
                                data_tx!(&out[..n], true);
                            }
                        }
                        match o.event {
                            Some(sta::Event::Connected { keys, aid, .. }) => {
                                println!("[modemd] wifi: associated (aid {aid}){}", if keys.is_some() { ", 4-way handshake done" } else { "" });
                                break Ok(keys);
                            }
                            Some(sta::Event::Failed(f)) => {
                                println!("[modemd] wifi: the join failed: {f:?}");
                                break Err(match f {
                                    sta::Failure::NoNetwork => Failure::NotFound,
                                    sta::Failure::AuthTimeout | sta::Failure::AssocTimeout => Failure::Timeout,
                                    sta::Failure::HandshakeTimeout | sta::Failure::WrongPassphrase => Failure::Handshake,
                                    _ => Failure::Refused,
                                });
                            }
                            Some(sta::Event::Disconnected(r)) => {
                                println!("[modemd] wifi: deauthenticated while joining (reason {r})");
                                break Err(Failure::Refused);
                            }
                            None => {}
                        }
                        o = sta::Output::default();
                        if ticks_us() - t0 > 20_000_000 {
                            break Err(Failure::Timeout);
                        }
                        // the next thing heard: a management frame, then a data frame (EAPOL), else the station's timers
                        if let Some((f, dbm)) = (!hd.mgmt.is_empty()).then(|| hd.mgmt.remove(0)) {
                            let now = ticks_us() / 1000;
                            if !assoc_done {
                                if let Ok((0, aid)) = metallium_wifi::frame::assoc_response(&f, &bssid) {
                                    // associated: the access point as an associated peer, the interface up, before the handshake's first message
                                    assoc_done = true;
                                    let rates: Vec<u8> = if ch > 14 { &[60u32, 90, 120, 180, 240, 360, 480, 540][..] } else { &[10u32, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540][..] }.iter().map(|&r| wmi::legacy_rate(r)).collect();
                                    let flags = wmi::peer_flags::AUTH | if net.protected { wmi::peer_flags::NEED_PTK_4_WAY } else { 0 };
                                    let a = wmi::PeerAssoc { mac: bssid, vdev: 0, new_assoc: true, aid: (aid & 0x3FFF) as u32, flags, caps: cap, listen_interval: 1, ht_caps: 0, max_mpdu: 0, mpdu_density: 0, rate_caps: 0, nss: 1, phy_mode: mode, legacy_rates: &rates, ht_rates: &[] };
                                    let n = wmi::peer_assoc(&mut msg, &a).ok_or("PEER_ASSOC")?;
                                    wmi_send!(&msg[..n], "PEER_ASSOC (legacy rates)");
                                    let n = wmi::vdev_up(&mut msg, 0, (aid & 0x3FFF) as u32, &bssid).ok_or("VDEV_UP")?;
                                    wmi_send!(&msg[..n], "VDEV_UP");
                                    up = true;
                                }
                            }
                            o = sta.rx(now, &f, dbm.clamp(-128, 0) as i8, &mut out);
                            continue;
                        }
                        let (frames, _) = htt_drain!();
                        let now = ticks_us() / 1000;
                        if let Some(f) = frames.first() {
                            println!("[modemd] wifi: data frame of {} bytes received", f.len());
                            o = sta.rx(now, f, net.signal, &mut out);
                            continue;
                        }
                        if sta.next_timer().is_some_and(|t| now >= t) {
                            o = sta.poll(now, &mut out);
                            continue;
                        }
                        pump!(10, |h: &Heard| !h.mgmt.is_empty() || !h.htt.is_empty());
                        serve();
                    };
                    let keys = match result {
                        Ok(k) => k,
                        Err(f) => break 'join Err(f),
                    };
                    // the keys: the handshake's last message has gone out unencrypted; then the pairwise key, the peer authorized, the group key
                    pump!(100, |_: &Heard| false);
                    match keys {
                        Some(k) => {
                            let n = wmi::install_key(&mut msg, 0, &bssid, 0, wmi::KEY_PAIRWISE, wmi::CIPHER_AES_CCM, &k.ptk.tk).ok_or("INSTALL_KEY")?;
                            wmi_send!(&msg[..n], "VDEV_INSTALL_KEY (pairwise)");
                            let a = wait_ev!(wmi::ev::VDEV_INSTALL_KEY_COMPLETE, 1000);
                            println!("[modemd] wifi: pairwise key installed: {}", a.is_some());
                            let n = wmi::peer_set_param(&mut msg, 0, &bssid, wmi::peer::AUTHORIZE, 1).ok_or("PEER_SET_PARAM")?;
                            wmi_send!(&msg[..n], "PEER_SET_PARAM authorize");
                            let n = wmi::install_key(&mut msg, 0, &bssid, k.gtk_id as u32, wmi::KEY_GROUP, wmi::CIPHER_AES_CCM, &k.gtk[..k.gtk_len.min(32)]).ok_or("INSTALL_KEY")?;
                            wmi_send!(&msg[..n], alloc::format!("VDEV_INSTALL_KEY (group, id {})", k.gtk_id));
                            let b = wait_ev!(wmi::ev::VDEV_INSTALL_KEY_COMPLETE, 1000);
                            println!("[modemd] wifi: group key installed: {}", b.is_some());
                        }
                        None => {
                            let n = wmi::peer_set_param(&mut msg, 0, &bssid, wmi::peer::AUTHORIZE, 1).ok_or("PEER_SET_PARAM")?;
                            wmi_send!(&msg[..n], "PEER_SET_PARAM authorize (open network)");
                        }
                    }
                    Ok((sta, bssid))
                };
                pass.fill(0);
                match outcome {
                    Ok((sta, bssid)) => {
                        println!("[modemd] wifi: connected: the network driver is told (netd asks DHCP next)");
                        pages.link(true, &mac);
                        link = Some((sta, bssid));
                        st.state = State::Connected;
                        st.failure = Failure::None;
                    }
                    Err(f) => {
                        println!("[modemd] wifi: not connected: {f:?}");
                        if let Some((_, n)) = pick {
                            teardown!(n.bssid, up, peer, started);
                        }
                        st.state = State::Idle;
                        st.joined = None;
                        st.failure = f;
                    }
                }
            }
            wp::Op::Disconnect => {
                if let Some((mut sta, bssid)) = link.take() {
                    let mut out = [0u8; sta::OUT_MIN];
                    if let Some(n) = sta.disconnect(&mut out).send {
                        mgmt_tx!(&out[..n]);
                    }
                    teardown!(bssid, true, true, true);
                    println!("[modemd] wifi: disconnected");
                }
                st.state = State::Idle;
                st.joined = None;
                st.failure = Failure::None;
            }
            wp::Op::Off => {
                if let Some((mut sta, bssid)) = link.take() {
                    let mut out = [0u8; sta::OUT_MIN];
                    if let Some(n) = sta.disconnect(&mut out).send {
                        mgmt_tx!(&out[..n]);
                    }
                    teardown!(bssid, true, true, true);
                }
                radio_on = false;
                println!("[modemd] wifi: switched off in Settings");
                hd.nets.clear();
                to_page(&hd.nets, &mut st);
                st.state = State::Off;
                st.joined = None;
                st.failure = Failure::None;
            }
            wp::Op::On => {
                radio_on = true;
                println!("[modemd] wifi: switched on in Settings");
                st.state = State::Idle;
                st.failure = Failure::None;
            }
            wp::Op::None => {}
        }
        pages.write(&st);
    }
}


/// One QMI request to `service`, answered within `ms`: the answer's bytes (copied), or why not.
fn qmi_ask(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node, service: u32, req: &[u8], ms: u64) -> Result<alloc::vec::Vec<u8>, &'static str> {
    let d = node.lookup(service).ok_or("no server")?;
    let mut rsp = [0u8; 1024];
    match node.call(s, d, req, &mut rsp, ms) {
        Ok(l) => Ok(rsp[..l].to_vec()),
        Err(_) => Err("no answer"),
    }
}

/// FAJITA_WDS builds: a data call, as ModemManager brings one up (the user agreed to the radio being turned on, 2026-12-18). The SIM must be present and ready
/// (no PIN is tried; nothing identifying is logged); the modem is set online and must register (up to 90 s); then WDS: bind the mux data port (EMBEDDED/1,
/// mux id 1), IPv4, start the network on the modem's default profile, read the address settings, keep the call ~15 s while the IPA's rings are watched,
/// stop it, and set the modem back to low power (radio off).
fn wds_connect(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) {
    use metallium_qcom::{dms, qmi::Message, wds};
    let mut req = [0u8; 128];
    fn parse(r: &[u8]) -> Option<(Result<(), u16>, metallium_qcom::qmi::Message<'_>)> {
        Message::parse(r).map(|m| (m.result(), m))
    }
    // the SIM
    let txn = node.next_txn();
    let n = wds::request(&mut req, txn, wds::msg::GET_CARD_STATUS).unwrap_or(0);
    let card = match qmi_ask(s, node, wds::UIM, &req[..n], 5_000) {
        Ok(r) => match Message::parse(&r) {
            Some(m) => {
                let c = wds::card(&m);
                println!("[modemd] uim: card status {:?}: {c:?} (card state 1 = present; application state 7 = ready)", m.result());
                c
            }
            None => None,
        },
        Err(e) => {
            println!("[modemd] uim: {e}");
            None
        }
    };
    if !matches!(card, Some(wds::Card { state: 1, app: Some((_, 7, _)), .. })) {
        println!("[modemd] wds: no ready SIM: no data call (the radio stays off)");
        return;
    }
    // online
    let txn = node.next_txn();
    let n = dms::set_operating_mode(&mut req, txn, 0).unwrap_or(0);
    match qmi_ask(s, node, dms::SERVICE, &req[..n], 10_000) {
        Ok(r) => println!("[modemd] dms: set online: {:?}", parse(&r).map(|x| x.0)),
        Err(e) => println!("[modemd] dms: set online: {e}"),
    }
    // registration
    let t0 = ticks_us();
    let mut last = None;
    let mut registered = false;
    while ticks_us() - t0 < 90_000_000 {
        let txn = node.next_txn();
        let n = wds::request(&mut req, txn, wds::msg::GET_SERVING_SYSTEM).unwrap_or(0);
        if let Ok(r) = qmi_ask(s, node, wds::NAS, &req[..n], 5_000) {
            if let Some(sv) = Message::parse(&r).and_then(|m| wds::serving(&m)) {
                if last != Some(sv) {
                    println!("[modemd] nas: at {} ms: registration {} (1 = registered), PS attach {}, network {}, radio {:?}, PLMN {:?}", (ticks_us() - t0) / 1000, sv.registration, sv.ps_attach, sv.network, sv.radio, sv.plmn);
                    last = Some(sv);
                }
                if sv.registration == 1 && sv.ps_attach == 1 {
                    registered = true;
                    break;
                }
            }
        }
        node.run(s, 2_000, |_| false);
    }
    let mut handle = None;
    if registered {
        if let Err(e) = ipa_modem_start() {
            println!("[modemd] ipa: modem data path not started: {e}");
        }
        let ep = (metallium_qcom::wda::ENDPOINT_EMBEDDED, metallium_qcom::wda::IPA_INTERFACE);
        let txn = node.next_txn();
        let n = wds::bind_mux_data_port(&mut req, txn, ep, 1).unwrap_or(0);
        match qmi_ask(s, node, wds::SERVICE, &req[..n], 5_000) {
            Ok(r) => println!("[modemd] wds: bind mux data port (mux 1): {:?}", parse(&r).map(|x| x.0)),
            Err(e) => println!("[modemd] wds: bind mux data port: {e}"),
        }
        let txn = node.next_txn();
        let n = wds::set_ip_family(&mut req, txn, wds::IP_FAMILY_IPV4).unwrap_or(0);
        match qmi_ask(s, node, wds::SERVICE, &req[..n], 5_000) {
            Ok(r) => println!("[modemd] wds: IPv4: {:?}", parse(&r).map(|x| x.0)),
            Err(e) => println!("[modemd] wds: IPv4: {e}"),
        }
        let txn = node.next_txn();
        let n = wds::start_network(&mut req, txn, None, wds::IP_FAMILY_IPV4).unwrap_or(0);
        match qmi_ask(s, node, wds::SERVICE, &req[..n], 60_000) {
            Ok(r) => {
                if let Some((res, m)) = parse(&r) {
                    let (h, reason, verbose) = wds::start_answer(&m);
                    println!("[modemd] wds: start network: {res:?}, handle {}, end reason {reason:?}, verbose {verbose:?}", h.is_some());
                    handle = h.filter(|_| res.is_ok());
                }
            }
            Err(e) => println!("[modemd] wds: start network: {e}"),
        }
        if handle.is_some() {
            let txn = node.next_txn();
            let n = wds::get_current_settings(&mut req, txn).unwrap_or(0);
            if let Ok(r) = qmi_ask(s, node, wds::SERVICE, &req[..n], 5_000) {
                if let Some((res, m)) = parse(&r) {
                    let st = wds::settings(&m);
                    let ip = |v: Option<u32>| v.map(|a| alloc::format!("{}", wds::Ipv4(a))).unwrap_or_default();
                    println!("[modemd] wds: settings {res:?}: address {} gateway {} mask {} dns {} {} mtu {:?} family {:?}", ip(st.address), ip(st.gateway), ip(st.mask), ip(st.dns1), ip(st.dns2), st.mtu, st.family);
                }
            }
            ipa_watch("with the call up");
            node.run(s, 15_000, |_| false);
            ipa_watch("15 s into the call");
        }
    } else {
        println!("[modemd] nas: not registered within 90 s");
    }
    // tidy up: the call down, the radio off
    if let Some(h) = handle {
        let txn = node.next_txn();
        let n = wds::stop_network(&mut req, txn, h).unwrap_or(0);
        match qmi_ask(s, node, wds::SERVICE, &req[..n], 10_000) {
            Ok(r) => println!("[modemd] wds: stop network: {:?}", parse(&r).map(|x| x.0)),
            Err(e) => println!("[modemd] wds: stop network: {e}"),
        }
    }
    let txn = node.next_txn();
    let n = dms::set_operating_mode(&mut req, txn, 1).unwrap_or(0);
    match qmi_ask(s, node, dms::SERVICE, &req[..n], 10_000) {
        Ok(r) => println!("[modemd] dms: back to low power (radio off): {:?}", parse(&r).map(|x| x.0)),
        Err(e) => println!("[modemd] dms: low power: {e}"),
    }
}

fn dms_mode(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) {
    use metallium_qcom::{dms, qmi::Message};
    let Some(d) = node.lookup(dms::SERVICE) else { return };
    let (mut req, mut rsp) = ([0u8; 32], [0u8; 128]);
    let txn = node.next_txn();
    let Some(n) = dms::request(&mut req, txn, dms::msg::GET_OPERATING_MODE) else { return };
    match node.call(s, d, &req[..n], &mut rsp, 3_000) {
        Ok(l) => {
            let Some(r) = Message::parse(&rsp[..l]) else { return };
            let m = dms::operating_mode(&r);
            let (reason, restricted) = dms::operating_mode_details(&r);
            println!("[modemd] dms: operating mode at the end {:?}, offline reason {reason:?}, hardware restricted {restricted:?}, result {:?}", m.map(|v| (v, dms::mode_name(v))), r.result());
        }
        Err(e) => println!("[modemd] dms: operating mode at the end: {e}"),
    }
}

fn dms_probe(s: &mut metallium_qcom::Session, node: &mut metallium_qcom::qrtr::Node) {
    use metallium_qcom::{dms, qmi::Message};
    let Some(d) = node.lookup(dms::SERVICE) else {
        println!("[modemd] qrtr: no DMS server");
        return;
    };
    let (mut req, mut rsp) = ([0u8; 64], [0u8; 512]);
    for m in [dms::msg::GET_REVISION, dms::msg::GET_OPERATING_MODE] {
        let txn = node.next_txn();
        let Some(n) = dms::request(&mut req, txn, m) else { continue };
        match node.call(s, d, &req[..n], &mut rsp, 3_000) {
            Ok(l) => {
                let Some(r) = Message::parse(&rsp[..l]) else { continue };
                match (m, r.result()) {
                    (_, Err(e)) => println!("[modemd] dms {m:#x}: QMI error {e:#x}"),
                    (dms::msg::GET_REVISION, Ok(())) => println!("[modemd] dms: firmware revision {:?}", dms::revision(&r)),
                    (_, Ok(())) => println!("[modemd] dms: operating mode {:?}", dms::operating_mode(&r).map(|v| (v, dms::mode_name(v)))),
                }
            }
            Err(e) => println!("[modemd] dms {m:#x}: {e}"),
        }
    }
}

/// QRTR on the IPCRTR channel: hello, the modem's services, and two read-only DMS requests (firmware revision, operating mode) to see QMI work end to end.
fn qrtr_probe(s: &mut metallium_qcom::Session, slave: &dyn Fn() -> u32) {
    use metallium_qcom::{dms, ipa_qmi, qrtr::Node, rmtfs};
    // the remote-filesystem server: the six files (the radio partitions through the block driver; writes kept in RAM) and the shared region's inside (mapped once; never its guard pages)
    let mut files: [rmtfs::File; 6] = RADIO_PATHS.map(rmtfs::File::new);
    let store = if option_env!("FAJITA_UFS").is_some() { RadioStore::open() } else { None };
    let have_store = store.is_some();
    let mut store = store.unwrap_or(RadioStore { window: core::ptr::null(), sizes: [0; 6], overlay: alloc::collections::BTreeMap::new(), overlay_bytes: 0, reads: 0 });
    let region = option_env!("FAJITA_MODEM_RMTFS").is_some();
    let mut server = rmtfs::Rmtfs { files: &mut files, backing: &mut store, buf: core::ptr::null_mut(), buf_len: (RMTFS_BYTES - 2 * RMTFS_GUARD) as usize, buf_pa: RMTFS_PA + RMTFS_GUARD, requests: 0, refused: 0, moves: 0 };
    // the IPA handshake's server (ours, instance 1): the modem registers for INIT_COMPLETE and reports its microcontroller there
    let mut ipa = ipa_qmi::HostServer::new();
    // (after a restart the microcontroller is up already: the new modem sends no word about it)
    ipa.uc_ready = restarted();
    // FAJITA_WLAN builds: what the modem needs from us before it starts its WLAN domain (and with it the WLAN firmware service, 0x45): the service-registry locator
    // (pd-mapper's job) with the domains of the phone's own modemr.jsn / modemuw.jsn, and the file server (tqftpserv's job) with the WLAN domain's image
    const DOMAINS: [metallium_qcom::servreg::Domain; 4] =
        [("tms/servreg", "msm/modem/root_pd", 180), ("kernel/elf_loader", "msm/modem/wlan_pd", 180), ("tms/servreg", "msm/modem/wlan_pd", 180), ("wlan/fw", "msm/modem/wlan_pd", 180)];
    let wlan = option_env!("FAJITA_WLAN").is_some();
    let wlan_files: [(&str, &[u8]); 1] = [("wlanmdsp.mbn", if wlan { fwd::open(SLOT_FWD, fwd::FW_WLAN_DSP, 30) } else { &[] })];
    let mut locator = metallium_qcom::servreg::Locator::new(&DOMAINS);
    let mut tftp = metallium_qcom::tftp::Tftp::new(&wlan_files);
    let mut node = Node::new();
    node.host(&mut ipa);
    if wlan {
        println!("[modemd] wlan: serving the locator ({} domains) and wlanmdsp.mbn ({} bytes) over TFTP", DOMAINS.len(), wlan_files[0].1.len());
        node.host(&mut locator);
        node.host(&mut tftp);
    }
    let mut wlfw_seen = false;
    if region && have_store {
        println!("[modemd] rmtfs: serving {} files, shared buffer {:#x} ({} KiB)", server.files.len(), server.buf_pa, server.buf_len / 1024);
        node.host(&mut server);
    } else {
        println!("[modemd] rmtfs: not served (region mapped {region}, partitions {have_store})");
    }
    if let Err(e) = node.start(s) {
        println!("[modemd] qrtr: hello not sent: {e}");
        return;
    }
    // the modem reads its files and brings its services up whenever it is ready (the first read came 30 s in, 2026-12-18): the server answers for up to 180 s, stopping only
    // when the modem is fatal; DMS is asked once it is there and the list has been quiet for 3 s
    let t0 = ticks_us();
    let (mut seen, mut quiet_since, mut asked, mut reported) = (0usize, t0, false, 0u32);
    let mut init_sent = false;
    let mut entries = [0u32; 16];
    while ticks_us() - t0 < 180_000_000 {
        node.run(s, 1_000, |_| false);
        let now = ticks_us();
        modem_entries_changed(&mut entries, (now - t0) / 1000);
        // INIT_DRIVER as soon as the modem's IPA server is there (as Linux's `ipa_client_new_server`), once
        if !init_sent {
            if let Some(m) = node.servers[..node.n_servers].iter().copied().find(|x| x.service == ipa_qmi::SERVICE && x.instance >> 8 == ipa_qmi::MODEM_INSTANCE) {
                init_sent = true;
                ipa_init_driver(s, &mut node, m, (now - t0) / 1000);
            }
        }
        if node.n_servers != seen {
            seen = node.n_servers;
            quiet_since = now;
        }
        if wlan && !wlfw_seen {
            if let Some(w) = node.lookup(metallium_qcom::wlfw::SERVICE) {
                wlfw_seen = true;
                println!("[modemd] wlan: the WLAN firmware service is up at {} ms ({}:{:#x}, instance word {:#x})", (now - t0) / 1000, w.node, w.port, w.instance);
                wlfw_probe(s, &mut node);
            }
        }
        if slave() & 1 != 0 {
            println!("[modemd] qrtr: the modem is fatal at {} ms", (now - t0) / 1000);
            break;
        }
        if !asked && node.lookup(dms::SERVICE).is_some() && now - quiet_since > 3_000_000 {
            asked = true;
            println!("[modemd] qrtr: at {} ms, {} servers:", (now - t0) / 1000, node.n_servers);
            for sv in &node.servers[..node.n_servers] {
                println!("[modemd] qrtr:   service {:#x} v{} instance {} at {}:{:#x}", sv.service, sv.instance & 0xFF, sv.instance >> 8, sv.node, sv.port);
            }
            dms_probe(s, &mut node);
            if option_env!("FAJITA_IPA_SETUP").is_some() && ipa_data_format(s, &mut node) && option_env!("FAJITA_WDS").is_some() {
                wds_connect(s, &mut node);
            }
        }
        let secs = ((now - t0) / 10_000_000) as u32;
        if secs != reported {
            reported = secs;
            let (req, moves) = node.stats_of(rmtfs::PORT).unwrap_or((0, 0));
            let (ipa_req, _) = node.stats_of(ipa_qmi::PORT).unwrap_or((0, 0));
            println!("[modemd] qrtr: {} s: {} servers, rmtfs {req} requests, {moves} transfers; IPA server {ipa_req} requests", secs * 10, node.n_servers);
            if wlan {
                let (lreq, _) = node.stats_of(metallium_qcom::servreg::PORT).unwrap_or((0, 0));
                let (treq, tdone) = node.stats_of(metallium_qcom::tftp::PORT).unwrap_or((0, 0));
                println!("[modemd] wlan: {} s: locator {lreq} requests, TFTP {treq} requests, {tdone} done, WLAN firmware service {}", secs * 10, if wlfw_seen { "up" } else { "not yet" });
            }
        }
        if asked && now - quiet_since > 20_000_000 {
            break;
        }
    }
    if !asked {
        println!("[modemd] qrtr: remote node {:?}, {} servers", node.remote, node.n_servers);
        for sv in &node.servers[..node.n_servers] {
            println!("[modemd] qrtr:   service {:#x} v{} instance {} at {}:{:#x}", sv.service, sv.instance & 0xFF, sv.instance >> 8, sv.node, sv.port);
        }
        println!("[modemd] qrtr: no DMS server");
    }
    if asked {
        // the operating mode again, at the end (it said 5, "shutting down", at 8.6 s on 2026-12-18)
        dms_mode(s, &mut node);
    }
    if option_env!("FAJITA_IPA_START").is_some() {
        ipa_regs_probe("after the IPA handshake");
    }
    let served = node.release() > 1;
    println!("[modemd] ipa: handshake {}: INIT_DRIVER ok {}, microcontroller up {}, indication asked {} sent {}, {} requests", if ipa.complete() { "complete" } else { "not complete" }, ipa.modem_ready, ipa.uc_ready, ipa.indication_requested, ipa.indication_sent, ipa.requests);
    if option_env!("FAJITA_IPA_SETUP").is_some() && ipa.complete() && !restarted() {
        match ipa_modem_start() {
            Ok(()) => println!("[modemd] ipa: modem data path started"),
            Err(e) => println!("[modemd] ipa: modem data path not started: {e}"),
        }
        ipa_watch("after the modem data path start");
    }
    if served {
        println!("[modemd] rmtfs: {} requests, {} transfers, {} refused", server.requests, server.moves, server.refused);
        for f in server.files.iter() {
            println!("[modemd] rmtfs:   {}: opened {}, {} sectors read, {} written (kept in RAM)", f.path, f.opened, f.sectors_read, f.sectors_written);
        }
        println!("[modemd] rmtfs: {} window reads, {} KiB of writes held in RAM", store.reads, store.overlay_bytes / 1024);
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
        at += 16 + sz + (pad >> 16); // the size already holds the data padding; the header padding is the high half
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
                // (not with FAJITA_MODEM_GLINK: Lineage sends nothing on the edge until the modem is up; an early bit-12 interrupt made the modem raise fatal, 2026-12-18)
                if option_env!("FAJITA_MODEM_GLINKPRE").is_some() && option_env!("FAJITA_MODEM_GLINK").is_none() && made >= 4 && kicks < 40 {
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
            // FAJITA_MODEM_GLINK: on to the GLINK link half a second after READY (Lineage's modem sends its GLINK VERSION within milliseconds of READY)
            if extra > if option_env!("FAJITA_MODEM_GLINK").is_some() { 500 } else { 15_000 } {
                break;
            }
        }
        sleep_us(if ssr { 1_000 } else { 100_000 });
    }
    w.mailbox("after watching the shared memory");
    if option_env!("FAJITA_MODEM_GLINKPRE").is_some() || option_env!("FAJITA_MODEM_GLINK").is_some() {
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
        if ready && option_env!("FAJITA_MODEM_GLINK") == Some("bisect") {
            glink_bisect();
        } else if ready && (shaken || option_env!("FAJITA_MODEM_GLINK").is_some()) {
            glink_probe(w);
        }
    }
}

/// FAJITA_MODEM_GLINK=bisect: which of our GLINK steps makes the modem raise its fatal bit. Each step is followed by 3 s of watching (every millisecond: the modem's
/// `slave-kernel` entry, the four descriptor words, the first words of the modem's FIFO): 0 nothing at all, 1 our FIFO (item 479) allocated, 2 a VERSION written into it
/// and our head moved (no interrupt), 3 the modem's GLINK interrupt (mailbox bit 12). Stops at the first fatal.
fn glink_bisect() {
    let Some(base) = smem_base() else { return };
    if !aux_map() {
        return;
    }
    let part = 0xB9000usize;
    let Some(item) = smem_find(base, part, 435) else {
        println!("[modemd] bisect: no modem SMP2P item");
        return;
    };
    let slave = || {
        let valid = (rd(base, item + 12) >> 16) as usize;
        (0..valid.min(16)).map(|i| rd(base, item + 20 + 20 * i + 16)).nth(1).unwrap_or(0)
    };
    let snapshot = |what: &str| {
        let d = smem_find(base, part, 478);
        let f = smem_find(base, part, 480);
        let dw = d.map(|d| [rd(base, d), rd(base, d + 4), rd(base, d + 8), rd(base, d + 12)]);
        let fw = f.map(|f| [rd(base, f), rd(base, f + 4), rd(base, f + 8), rd(base, f + 12)]);
        println!("[modemd] bisect {what}: slave-kernel {:#x}, descriptor {dw:x?}, modem FIFO {fw:x?}, our FIFO {:?}", slave(), smem_find(base, part, 479).map(|a| a + 0x8600_0000));
    };
    // watch for 3 s; true if the fatal bit came up
    let watch = |step: &str| -> bool {
        let t0 = ticks_us();
        let mut last = (slave(), smem_find(base, part, 478).map(|d| rd(base, d) ^ rd(base, d + 12) << 16));
        while ticks_us() - t0 < 3_000_000 {
            let now = (slave(), smem_find(base, part, 478).map(|d| rd(base, d) ^ rd(base, d + 12) << 16));
            if now != last {
                last = now;
                snapshot(&alloc::format!("{step}, change at {} ms", (ticks_us() - t0) / 1000));
            }
            if now.0 & 1 != 0 {
                println!("[modemd] bisect: FATAL {} ms after step \"{step}\"", (ticks_us() - t0) / 1000);
                return true;
            }
            sleep_us(1_000);
        }
        snapshot(&alloc::format!("{step}, after 3 s"));
        false
    };
    snapshot("start");
    if watch("0 nothing") {
        return;
    }
    // 1: our FIFO, as glink_prealloc allocates (under the shared-memory lock)
    let mutex = va(MUTEX_VA);
    let mut locked = false;
    for _ in 0..1_000_000 {
        wr(mutex, 0, 1);
        if rd(mutex, 0) == 1 {
            locked = true;
            break;
        }
    }
    if !locked {
        println!("[modemd] bisect: could not take the shared memory's lock");
        return;
    }
    let (free, cached) = (rd(base, part + 12) as usize, rd(base, part + 16) as usize);
    let fifo = part + free + 16;
    if smem_find(base, part, 479).is_none() && free + 16 + 0x4000 <= cached {
        wr(base, part + free, 0xA5A5 | 479 << 16);
        wr(base, part + free + 4, 0x4000);
        wr(base, part + free + 8, 0);
        wr(base, part + free + 12, 0);
        for i in 0..0x4000 / 4 {
            wr(base, fifo + 4 * i, 0);
        }
        wr(base, part + 12, (free + 16 + 0x4000) as u32);
    }
    wr(mutex, 0, 0);
    if watch("1 our FIFO allocated") {
        return;
    }
    // 2: VERSION 1, features 1 (intent reuse), and our head moved past it; no interrupt
    let (Some(fifo), Some(d)) = (smem_find(base, part, 479), smem_find(base, part, 478)) else {
        println!("[modemd] bisect: no FIFO or no descriptor");
        return;
    };
    wr(base, fifo, 1 << 16);
    wr(base, fifo + 4, 1);
    wr(base, d + 4, 8);
    if watch("2 VERSION written, no interrupt") {
        return;
    }
    // 3: the interrupt
    wr(va(MBOX_VA), 0xC, 1 << 12);
    if watch("3 GLINK interrupt (bit 12)") {
        return;
    }
    println!("[modemd] bisect: no fatal after all steps");
}

/// The bytes of a string of hex digits (an odd digit count drops the last).
fn hex_bytes(s: &str) -> alloc::vec::Vec<u8> {
    let d = |c: u8| (c as char).to_digit(16).unwrap_or(0) as u8;
    s.as_bytes().chunks_exact(2).map(|p| d(p[0]) << 4 | d(p[1])).collect()
}

fn crc_update(c: u32, b: u8) -> u32 {
    CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8)
}

/// The modem image: wait until the kernel's staging buffer is full (from the boot image, or a `load` from the host), check the staged copy against the kernel's CRC-32, copy each segment to its
/// address in the modem's memory, read it back, and compare the CRC-32 of the two copies segment by segment.
fn deliver() {
    if mem_map(SLOT_STAGE, STAGE_VA, false) != 0 {
        println!("[modemd] load: no staging buffer in this machine");
        return;
    }
    let hdr = va(STAGE_VA) as *const u32;
    // SAFETY: the first page of the mapped staging buffer; aligned 32-bit volatile reads.
    let word = |i: usize| unsafe { read_volatile(hdr.add(i)) };
    if word(0) == 0x4441_4F4C && word(1) == 1 {
        println!("[modemd] load: the modem image is there (from the boot image)");
    } else {
        println!("[modemd] load: waiting for the host (scripts/usb-load.py)");
    }
    let total: u64 = segments().map(|(_, f, _)| f as u64).sum();
    // (a `load` that is not the modem image, such as a program pushed over USB by `phone-push.sh` while this waits, is ignored: the buffer is shared, and the next load is waited for)
    let mut skip = u32::MAX;
    let (len, want, data, t0) = loop {
        let mut waited = 0u64;
        while !(word(0) == 0x4441_4F4C && word(1) == 1 && word(5) != skip) {
            sleep_us(500_000);
            waited += 1;
            if waited % 40 == 0 {
                println!("[modemd] load: still waiting ({} s)", waited / 2);
            }
        }
        let (len, want) = (word(2) as u64 | (word(3) as u64) << 32, word(4));
        if total != len {
            println!("[modemd] load: {len} bytes staged, but the metadata's segments hold {total}: not the modem image (a pushed program?), still waiting");
            skip = word(5);
            continue;
        }
        // SAFETY: the data after the header page, `len` bytes (the kernel checked the length against the buffer); read-only mapping.
        let data = unsafe { core::slice::from_raw_parts((va(STAGE_VA) + 4096) as *const u8, len as usize) };
        break (len, want, data, ticks_us());
    };
    let mut c = !0u32;
    for &b in data {
        c = crc_update(c, b);
    }
    println!("[modemd] load: {len} bytes staged, CRC-32 of the staged copy {:08x}, the kernel's {want:08x}: {}", !c, if !c == want { "same" } else { "DIFFERENT" });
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

/// Whether this is not the first modem task since the machine started: the one before it left the modem running and its memory with the modem's side.
fn restarted() -> bool {
    (0..128u64).any(|t| {
        let r = sysinfo_at(3, t);
        r[0] == 0 && r[3] != 0 && r[5] == 25 && r[4] > 0
    })
}

/// Take down the modem the task before this one left running, as `q6v5_stop` and `q6v5_mss_reclaim` do, before anything here writes to its memory (a write to memory the modem's
/// side owns stops the whole machine): the bus ports halted, the modem held in reset, its memory and the boot agent's given back, its power votes dropped, and what its
/// shared-memory entries said (ready, above all) cleared.
fn stop_old_modem(w: &Windows) {
    println!("[modemd] restarted: stopping the modem that is running");
    // (the Wi-Fi chip too: it stays as the old session set it up, and the new modem's Wi-Fi firmware dies on it unless it starts from off)
    println!("[modemd] Wi-Fi chip off: {:?}", powerd::ask(SLOT_POWERD, OP_WLAN_POWER, 0));
    let ports = [w.halt_port(HALT_Q6), w.halt_port(HALT_MODEM), w.halt_port(HALT_NC)];
    println!("[modemd] bus ports halted: Q6 {}, modem {}, NoC {}", ports[0], ports[1], ports[2]);
    w.reset_assert();
    let _ = give(SLOT_MBA, 0, MBA_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX);
    // The boot agent locked the image's memory when it checked it, and a reset leaves the lock: the agent started once more takes it off (Linux's `q6v5_reload_mba`
    // before it reads a stopped modem's memory). Only then is the memory taken back.
    println!("[modemd] power on: {:?}", ask(SLOT_POWERD, OP_MODEM_POWER, 1));
    w.reset_deassert();
    w.copy_mba();
    let lent = give(SLOT_MBA, 0, MBA_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW);
    wr(w.rmb, RMB_MBA_IMAGE, MBA_PA);
    let pbl = w.boot_q6();
    let mut status = 0;
    wait_us(5_000_000, || {
        status = rd(w.rmb, RMB_MBA_STATUS);
        status != 0
    });
    println!("[modemd] boot agent started again: lent {lent}, boot ROM {pbl:?}, status {status:#x}");
    let region = give(SLOT_REGION, 0, REGION_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX);
    let ports = [w.halt_port(HALT_Q6), w.halt_port(HALT_MODEM), w.halt_port(HALT_NC)];
    println!("[modemd] bus ports halted: Q6 {}, modem {}, NoC {}", ports[0], ports[1], ports[2]);
    w.reset_assert();
    let mba = give(SLOT_MBA, 0, MBA_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX);
    println!("[modemd] its memory back to the apps: {region}, the boot agent's: {mba}");
    println!("[modemd] power off: {:?}", ask(SLOT_POWERD, OP_MODEM_POWER, 0));
    // (writing the image into memory that is still locked stops the machine: without the agent's word, give up here and leave the phone running)
    // (a refused hand-back means the memory is with the apps already: the task before took it back itself)
    if !matches!(status, 1 | 2) {
        println!("[modemd] the old modem's memory could not be unlocked: no modem until the next boot");
        loop {
            sleep(60_000);
        }
    }
    if let Some((item, _)) = smem_item_present() {
        let base = va(SMEM_VA);
        for i in 0..((rd(base, item + 12) >> 16) as usize).min(16) {
            wr(base, item + 20 + 20 * i + 16, 0);
        }
        println!("[modemd] its shared-memory flags cleared");
    }
    // (and the message link's read and write positions, item 478, as Linux sets them to 0 when it attaches again: the new modem would read the old session's from them)
    if let Some(base) = smem_base() {
        let toc = SMEM_BYTES - 0x1000;
        for i in 0..(rd(base, toc + 8) as usize).min(12) {
            let e = toc + 32 + 48 * i;
            let (off, size, hosts) = (rd(base, e) as usize, rd(base, e + 4) as usize, rd(base, e + 12));
            if off != 0 && off + size <= SMEM_BYTES && hosts & 0xFFFF == 0 && hosts >> 16 == 1 {
                if let Some(desc) = smem_find(base, off, 478) {
                    (0..8).for_each(|k| wr(base, desc + 4 * k, 0));
                    println!("[modemd] the message link's positions cleared");
                }
            }
        }
    }
    sleep_us(500_000);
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
    if restarted() {
        stop_old_modem(&w);
    }
    if option_env!("FAJITA_MODEM_LOAD").is_some() {
        deliver();
    }
    println!("[modemd] flags: early {:?} ssr {:?} glink {:?} glinkpre {:?} ipa {:?} rmtfs {:?}", option_env!("FAJITA_MODEM_EARLY"), option_env!("FAJITA_MODEM_SSR"), option_env!("FAJITA_MODEM_GLINK"), option_env!("FAJITA_MODEM_GLINKPRE"), option_env!("FAJITA_IPA_START"), option_env!("FAJITA_MODEM_RMTFS"));
    if option_env!("FAJITA_MODEM_EARLY").is_some() {
        smp2p_handshake(true);
    }
    if option_env!("FAJITA_MODEM_GLINKPRE").is_some() {
        glink_prealloc();
    }
    // (after a restart the packet block is left as it is, firmware, microcontroller and channels, as Linux leaves it when the modem crashes)
    if restarted() {
        println!("[modemd] IPA clock: {:?}", ask(SLOT_POWERD, OP_IPA_CLOCK, 1));
    } else if option_env!("FAJITA_IPA_START").is_some() {
        // Lineage has the IPA's own firmware loaded and running before it boots the modem (the notifier tells the IPA driver "before power up" first)
        let mode = option_env!("FAJITA_IPA_START").unwrap_or("1");
        if mode != "fw" {
            println!("[modemd] IPA clock: {:?}", ask(SLOT_POWERD, OP_IPA_CLOCK, 1));
            sleep_us(500_000);
        }
        if option_env!("FAJITA_IPA_HW").is_some() && mode != "fw" {
            ipa_hw_config();
        }
        if mode != "clock" {
            println!("[modemd] IPA firmware start ...");
            sleep_us(500_000);
            println!("[modemd] IPA firmware start: {}", coproc_start(3));
            sleep_us(500_000);
            ipa_regs_probe("after the IPA firmware started");
            if option_env!("FAJITA_IPA_SETUP").is_some() {
                match ipa_setup() {
                    Ok(()) => println!("[modemd] ipa: setup complete"),
                    Err(e) => println!("[modemd] ipa: setup stopped: {e}"),
                }
            }
        }
    }
    if option_env!("FAJITA_MODEM_RMTFS").is_some() {
        // the whole region (sharing only the inside, as Linux's rmtfs_mem does with `qcom,use-guard-pages`, left the modem without its services and fatal after ~40 s, 2026-12-18);
        // this side still never touches the first and the last page (an access from the apps to the first one stopped the phone, 2026-12-15)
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


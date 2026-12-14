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
const SLOT_HALT: u64 = 5;
const SLOT_MBA: u64 = 6;
const SLOT_META: u64 = 7;
const META_VA: usize = 0x8025_0000; // 16 KiB
const META_PA: u32 = 0x9801_0000;
static META: &[u8] = include_bytes!("modemd_meta.bin");
const RMB_COMMAND: usize = 0x08;
const RMB_META: usize = 0x10;
const CMD_META_DATA_READY: u32 = 1;
const HALT_VA: usize = 0x8024_0000; // 3 pages: a big handle is not needed (64 KiB a handle)
const MBA_VA: usize = 0xA000_0000; // 2 MiB: a big handle
const MBA_PA: u32 = 0x9660_0000;
static MBA: &[u8] = include_bytes!("modemd_mba.mbn");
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
}

impl Windows {
    /// A reset control's "reset": assert (set the bit), a microsecond, deassert.
    fn pulse(base: usize, off: usize) {
        wr(base, off, rd(base, off) | 1);
        sleep_us(2);
        wr(base, off, rd(base, off) & !1);
    }

    /// `q6v5_reset_deassert` for a machine with the alternate reset: the PDC sync reset held, the alternate reset set, the modem restart pulsed, the alternate reset cleared, the PDC released.
    fn reset_deassert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | 1);
        wr(self.rmb, RMB_ALT_RESET, 1);
        Self::pulse(self.aoss, 0);
        wr(self.rmb, RMB_ALT_RESET, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !1);
    }

    /// `q6v5_reset_assert`: the same without the alternate reset word.
    fn reset_assert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | 1);
        Self::pulse(self.aoss, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !1);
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
        for (i, c) in MBA.chunks(4).enumerate() {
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

pub fn modemd() -> ! {
    println!("[modemd] starting");
    let maps = [(SLOT_Q6, Q6_VA), (SLOT_RMB, RMB_VA), (SLOT_AOSS, AOSS_VA), (SLOT_PDC, PDC_VA), (SLOT_HALT, HALT_VA), (SLOT_MBA, MBA_VA), (SLOT_META, META_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[modemd] mapping failed");
        exit(1)
    }
    let w = Windows { q6: va(Q6_VA), rmb: va(RMB_VA), aoss: va(AOSS_VA), pdc: va(PDC_VA), halt: va(HALT_VA), mba: va(MBA_VA), meta: va(META_VA) };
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
    let bad = [mem_assign(SLOT_META, 0, META_BYTES + 0x1000, VMID_HLOS, VMID_MSS_MSA, PERM_RW), mem_assign(SLOT_META, 0x800, 0x1000, VMID_HLOS, VMID_MSS_MSA, PERM_RW), mem_assign(SLOT_META, 0, META_BYTES, VMID_HLOS, 0x2, PERM_RW)];
    println!("[modemd] MEM_ASSIGN refusals (past the end, unaligned, unknown id; want -5, -5, -1): {bad:?}");
    if MBA.is_empty() {
        println!("[modemd] no MBA image in this build (FAJITA_MBA): nothing to load");
    } else {
        mba_test(&w);
    }
    // down again: the ports halted before the reset (a core reset mid-transfer can hang the bus), the reset, then the memory back to the apps
    let ports = [w.halt_port(HALT_Q6), w.halt_port(HALT_MODEM), w.halt_port(HALT_NC)];
    println!("[modemd] bus ports halted: Q6 {}, modem {}, NoC {}", ports[0], ports[1], ports[2]);
    w.reset_assert();
    w.mailbox("after holding it in reset again");
    if !MBA.is_empty() {
        println!("[modemd] MBA memory back to the apps: {}", mem_assign(SLOT_MBA, 0, MBA_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX));
    }
    println!("[modemd] power off: {:?}", ask(SLOT_POWERD, OP_MODEM_POWER, 0));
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
    println!("[modemd] MBA image: {} bytes; copying to {MBA_PA:#x}", MBA.len());
    w.copy_mba();
    let r = mem_assign(SLOT_MBA, 0, MBA_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW);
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
            if (mba == 1 || mba == 2) && !META.is_empty() {
                meta_test(w);
            }
        }
    }
    w.mailbox("after the MBA step");
}

/// `q6v5_mpss_init_image`: the modem image's metadata copied into the unmanaged DRAM, handed to the modem, its address in the mailbox, the "metadata ready" command, and the MBA's
/// answer: status 3 when the metadata's signature chain and its hash segment check out, a negative status when not. Then the memory is taken back.
fn meta_test(w: &Windows) {
    println!("[modemd] modem metadata: {} bytes", META.len());
    for (i, c) in META.chunks(4).enumerate() {
        let mut b = [0u8; 4];
        b[..c.len()].copy_from_slice(c);
        wr(w.meta, 4 * i, u32::from_le_bytes(b));
    }
    let r = mem_assign(SLOT_META, 0, META_BYTES, VMID_HLOS, VMID_MSS_MSA, PERM_RW);
    println!("[modemd] metadata memory to the modem: {r}");
    if r != 0 {
        return;
    }
    wr(w.rmb, RMB_META, META_PA);
    wr(w.rmb, RMB_COMMAND, CMD_META_DATA_READY);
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
    println!("[modemd] metadata memory back to the apps: {}", mem_assign(SLOT_META, 0, META_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX));
}


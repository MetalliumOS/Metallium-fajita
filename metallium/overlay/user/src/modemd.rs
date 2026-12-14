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
/// The start of the modem image as it lies in the modem's memory (FAJITA_MODEM_HEAD=<file>: the first segments at their offsets, zeros between them).
static HEAD: &[u8] = include_bytes!("modemd_head.bin");
const RMB_CODE_START: usize = 0x14;
const RMB_CODE_LENGTH: usize = 0x18;
const CMD_LOAD_READY: u32 = 2;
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
    region: usize,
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
    let maps = [(SLOT_Q6, Q6_VA), (SLOT_RMB, RMB_VA), (SLOT_AOSS, AOSS_VA), (SLOT_PDC, PDC_VA), (SLOT_HALT, HALT_VA), (SLOT_MBA, MBA_VA), (SLOT_META, META_VA), (SLOT_REGION, REGION_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[modemd] mapping failed");
        exit(1)
    }
    let w = Windows { q6: va(Q6_VA), rmb: va(RMB_VA), aoss: va(AOSS_VA), pdc: va(PDC_VA), halt: va(HALT_VA), mba: va(MBA_VA), meta: va(META_VA), region: va(REGION_VA) };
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
        println!("[modemd] MBA memory back to the apps: {}", give(SLOT_MBA, 0, MBA_BYTES, VMID_MSS_MSA, VMID_HLOS, PERM_RWX));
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
    if st == 3 && !HEAD.is_empty() {
        seg_test(w);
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
    let u32at = |o: usize| u32::from_le_bytes([META[o], META[o + 1], META[o + 2], META[o + 3]]);
    let phoff = u32at(0x1C) as usize;
    let phnum = u16::from_le_bytes([META[0x2C], META[0x2D]]) as usize;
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
    let span = (HEAD.len() as u64 + 0xFFF) & !0xFFF;
    let n = segments().take_while(|&(pa, filesz, _)| (pa - REGION_PA) as usize + filesz as usize <= HEAD.len()).count();
    println!("[modemd] segment test {exp}: {} bytes of the image, {n} segments", HEAD.len());
    for (i, c) in HEAD.chunks(4).enumerate() {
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
    let shared = (3..=6).contains(&exp);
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
    wr(w.rmb, RMB_CODE_START, REGION_PA);
    wr(w.rmb, RMB_COMMAND, CMD_LOAD_READY);
    if exp == 4 {
        probe("the last segment, after 'load ready'", later, true);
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


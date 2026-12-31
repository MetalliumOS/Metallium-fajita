// SPDX-License-Identifier: GPL-2.0-only
//! The USB device driver (role 30): the board's USB-C port is a serial port the build computer sees as `/dev/ttyACM0`, which streams the kernel log and takes commands, and a
//! file-transfer (MTP) function whose pipes it shares with the file-transfer service (`mtpd`). A confined user task: what the kernel keeps of the port is in
//! `kernel/src/platform/usbdev.rs` (power, the PHY, the SMMU entry, the switches' page).
//!
//! The controller is a DWC3 in device mode. The task sleeps on its interrupt (with a time-out that is the watchdog's clock): it reads the event buffer, answers the host's
//! control requests on endpoint 0 and keeps one bulk-IN transfer of the log going. High speed only. VID:PID 1209:0001, the open "internal testing" pair of pid.codes:
//! a released system needs its own.
//!
//! Written from the DWC3 programming model as the Linux driver (`drivers/usb/dwc3/core.h`, `gadget.c`, `ep0.c`) uses it, and the USB 2.0 and CDC PSTN (ACM)
//! specifications for the descriptors and requests.
use crate::*;
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{fence, Ordering::SeqCst};
use metallium_driver_rt::{cap_info, coproc_start, dma, irq_wait_timeout, mem_map, sleep_us, va};

// ---- what the platform gives the task (`platform.rs`, `boot_caps`) -----------------------------------------------------------------------------
const SL_DWC3: u64 = 0;
const SL_WRAPPER: u64 = 1;
const SL_IRQ: u64 = 2;
const SL_DMA: u64 = 3;
const SL_LOG: u64 = 4;
const SL_CTL: u64 = 5;
const SL_MTP: u64 = 6;
const SL_STAGE: u64 = 7;
const SL_INJECT: u64 = 8;
const DWC3_AT: usize = 0x8020_0000;
const WRAPPER_AT: usize = 0x8022_0000;
const DMA_AT: usize = 0x8023_0000;
const CTL_AT: usize = 0x8024_0000;
const INJECT_AT: usize = 0x8025_0000;
const LOG_AT: usize = 0xA000_0000;
const MTP_AT: usize = 0xA010_0000;
const STAGE_AT: usize = 0xA100_0000;
/// The platform calls (`COPROC_START` of this role): restart, restart into the boot loader.
const CALL_REBOOT: u64 = 1;
const CALL_BOOTLOADER: u64 = 2;

/// The switches' page (the platform's `usbdev.rs` has the same words): log bytes written since boot (two words), "USB control", "file access", whether the log stream waits
/// for something to send, whether an interrupt for it is already asked for, and how often "USB control" has gone off.
const C_TOTAL: usize = 0;
const C_ALLOWED: usize = 2;
const C_FILES: usize = 3;
const C_TX_IDLE: usize = 4;
const C_KICKED: usize = 5;
const C_FORGET: usize = 6;

fn ctl(i: usize) -> u32 {
    // SAFETY: a word of the mapped switches' page; the kernel writes it at any time, so volatile.
    unsafe { read_volatile((va(CTL_AT) + 4 * i) as *const u32) }
}

fn set_ctl(i: usize, v: u32) {
    // SAFETY: as `ctl`.
    unsafe { write_volatile((va(CTL_AT) + 4 * i) as *mut u32, v) };
}

// The kernel's log ring (the pstore console zone, mapped read-only and uncached): a 12-byte header, then the text; byte `i` of the stream is at `i % RING`.
const LOG_HEADER: usize = 12;
const RING: u64 = 0x4_0000 - LOG_HEADER as u64;

fn log_total() -> u64 {
    // SAFETY: the first two words of the switches' page, 8-byte aligned, written as one by the kernel.
    unsafe { read_volatile((va(CTL_AT) + 4 * C_TOTAL) as *const u64) }
}

fn log_byte(i: u64) -> u8 {
    // SAFETY: inside the mapped ring (`i % RING` is below its size).
    unsafe { read_volatile((va(LOG_AT) + LOG_HEADER + (i % RING) as usize) as *const u8) }
}

/// The buffers between the controller and the file-transfer service: a page of counters, `MTP_BUF_PAGES` from the computer, as many to it.
const MTP_BUF_PAGES: usize = 16;

fn mtp_get(i: usize) -> u32 {
    // SAFETY: a word of the mapped counter page; the service writes it at any time, so volatile.
    unsafe { read_volatile((va(MTP_AT) + 4 * i) as *const u32) }
}

fn mtp_set(i: usize, v: u32) {
    fence(SeqCst);
    // SAFETY: as `mtp_get`.
    unsafe { write_volatile((va(MTP_AT) + 4 * i) as *mut u32, v) };
}

fn barrier() {
    // SAFETY: a pure barrier.
    unsafe { core::arch::asm!("dsb sy", options(nostack)) };
}

fn now_us() -> u64 {
    let (c, f): (u64, u64);
    // SAFETY: reads of the virtual counter and its frequency, allowed at EL0.
    unsafe {
        core::arch::asm!("isb", "mrs {}, cntvct_el0", out(reg) c, options(nomem, nostack));
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack));
    }
    c / (f / 1_000_000).max(1)
}

fn delay_us(us: u64) {
    if us >= 1000 {
        sleep_us(us);
        return;
    }
    let end = now_us() + us;
    while now_us() < end {}
}

// ---- the controller ----------------------------------------------------------------------------------------------------------------------------
const GCTL: usize = 0xC110;
const DCTL: usize = 0xC704;
const DSTS: usize = 0xC70C;
const DCTL_RUN_STOP: u32 = 1 << 31;
const DCTL_CSFTRST: u32 = 1 << 30;
const DSTS_DEVCTRLHLT: u32 = 1 << 22;
const GCTL_PRTCAPDIR_MASK: u32 = 3 << 12;

/// A register of the controller (`off` from its base).
fn r(off: usize) -> u32 {
    // SAFETY: a register inside the mapped 13 pages of the controller; aligned volatile read.
    unsafe { read_volatile((va(DWC3_AT) + off) as *const u32) }
}

fn w(off: usize, v: u32) {
    barrier(); // (what was written to the DMA page is there before the controller is told)
    // SAFETY: as `r`.
    unsafe { write_volatile((va(DWC3_AT) + off) as *mut u32, v) };
}

/// The Qualcomm wrapper's registers ("QSCRATCH", 0x800 into its page).
const GENERAL_CFG: usize = 0x08;
const HS_PHY_CTRL: usize = 0x10;
const SS_PHY_CTRL: usize = 0x30;
const UTMI_OTG_VBUS_VALID: u32 = 1 << 20;
const SW_SESSVLD_SEL: u32 = 1 << 28;
const LANE0_PWR_PRESENT: u32 = 1 << 24;

fn qr(off: usize) -> u32 {
    // SAFETY: a wrapper register inside the mapped page; aligned volatile read.
    unsafe { read_volatile((va(WRAPPER_AT) + 0x800 + off) as *const u32) }
}

fn qw(off: usize, v: u32) {
    // SAFETY: as `qr`.
    unsafe { write_volatile((va(WRAPPER_AT) + 0x800 + off) as *mut u32, v) };
}

/// Wait (at most 100 ms) for a register to say so.
fn wait(mut done: impl FnMut() -> bool) -> bool {
    let end = now_us() + 100_000;
    loop {
        if done() {
            return true;
        }
        if now_us() > end {
            return false;
        }
    }
}

/// A computer that reset the bus and has not configured the device after this many seconds has given up (enumeration takes well under one).
const RETRY_SECS: u32 = 8;
/// With no bus reset seen (no cable, a charger, or a controller that went deaf) the port is still built again now and then.
const QUIET_SECS: u32 = 30;

// ---- DWC3 registers (offsets from the core's base) -------------------------------------------------------------------------------------------
const GEVNTADRLO: usize = 0xC400;
const GEVNTADRHI: usize = 0xC404;
const GEVNTSIZ: usize = 0xC408;
const GEVNTCOUNT: usize = 0xC40C;
const DCFG: usize = 0xC700;
const DEVTEN: usize = 0xC708;
/// The DWC3 core's id register: "U3" in the upper half.
const GSNPSID: usize = 0xC120;
/// The endpoint of the power service (`powerd.rs`), which powers the port.
const SL_POWERD: u64 = 9;
const DALEPENA: usize = 0xC720;
/// The endpoint command registers of physical endpoint `ep` (0 = EP0 OUT, 1 = EP0 IN, 2 = EP1 OUT, 3 = EP1 IN, ...).
const fn par2(ep: usize) -> usize {
    0xC800 + 16 * ep
}
const fn par1(ep: usize) -> usize {
    0xC804 + 16 * ep
}
const fn par0(ep: usize) -> usize {
    0xC808 + 16 * ep
}
const fn depcmd(ep: usize) -> usize {
    0xC80C + 16 * ep
}

const GCTL_PRTCAP_DEVICE: u32 = 2 << 12;
const DCFG_DEVADDR_MASK: u32 = 0x7F << 3;
const DCFG_SPEED_MASK: u32 = 7;
/// DCFG.DevSpd and DSTS.ConnectSpd for high speed.
const SPEED_HIGH: u32 = 0;

// endpoint commands
const CMD_DEPCFG: u32 = 1;
const CMD_DEPXFERCFG: u32 = 2;
const CMD_SETSTALL: u32 = 4;
const CMD_STARTTRANSFER: u32 = 6;
const CMD_ENDTRANSFER: u32 = 8;
const CMD_STARTNEWCONFIG: u32 = 9;
const CMD_ACT: u32 = 1 << 10;
const CMD_HIPRI_FORCERM: u32 = 1 << 11;

// TRB control word
const TRB_HWO: u32 = 1 << 0;
const TRB_LST: u32 = 1 << 1;
const TRB_IOC: u32 = 1 << 11;
const TRB_ISP_IMI: u32 = 1 << 10;
const TRB_CSP: u32 = 1 << 3;
const TRBCTL_NORMAL: u32 = 1 << 4;
const TRBCTL_SETUP: u32 = 2 << 4;
const TRBCTL_STATUS2: u32 = 3 << 4;
const TRBCTL_STATUS3: u32 = 4 << 4;
const TRBCTL_DATA: u32 = 5 << 4;

// physical endpoints used
const EP0_OUT: usize = 0;
const EP0_IN: usize = 1;
/// The bulk-IN endpoint (0x81) and the bulk-OUT endpoint (0x02).
const EP_BULK_IN: usize = 3;
const EP_BULK_OUT: usize = 4;
/// The file-transfer (MTP) function's endpoints: bulk IN (0x82), bulk OUT (0x03) and the event interrupt IN (0x84).
const EP_MTP_IN: usize = 5;
const EP_MTP_OUT: usize = 6;
const EP_MTP_EVT: usize = 9;

// layout of the one DMA page: every TRB gets a cache line of its own (the controller writes a finished TRB back; a clean of a neighbour must not undo that)
const EVT: usize = 0x000;
const EVT_BYTES: usize = 256;
const SETUP_BUF: usize = 0x100;
const TRB_SETUP: usize = 0x140;
const TRB_EP0: usize = 0x180;
const TRB_BIN: usize = 0x1C0;
const TRB_BOUT: usize = 0x200;
const TRB_MOUT: usize = 0x240;
const TRB_MIN: usize = 0x280;
/// One MTP transfer takes up to this many bytes (the buffers' size).
const MTP_LEN: u32 = (MTP_BUF_PAGES * 4096) as u32;
/// The words of the MTP buffers' counter page (the file-transfer service's `user/src/mtpd.rs` has the same).
const M_ALLOWED: usize = 0;
const M_RESETS: usize = 1;
const M_OUT_SEQ: usize = 2;
const M_OUT_LEN: usize = 3;
const M_OUT_DONE: usize = 4;
const M_IN_SEQ: usize = 5;
const M_IN_LEN: usize = 6;
const M_IN_END: usize = 7;
const M_IN_DONE: usize = 8;
const EP0_BUF: usize = 0x300;
const TX_BUF: usize = 0x400;
const RX_BUF: usize = 0x600;
const BULK_MPS: u32 = 512;
/// One bulk-OUT transfer takes up to this many bytes (four packets; a short packet ends it earlier).
const RX_LEN: u32 = 4 * BULK_MPS;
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

/// The log is cut into transfers of this many bytes.
const TX_CHUNK: u64 = 512;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Stage {
    /// A setup transfer is armed on EP0 OUT.
    Setup,
    /// Waiting for the host's data stage (IN: send `len` bytes of `EP0_BUF`; OUT: take `len`), then the status stage.
    WantDataIn(usize),
    WantDataOut(usize),
    DataBusy { out: bool },
    WantStatus { three: bool, out: bool },
    StatusBusy,
}

struct Gadget {
    pa: usize,
    va: usize,
    ev_pos: usize,
    stage: Stage,
    /// NotReady events seen for the data (1) and status (2) phases since the setup was armed.
    nrdy: u8,
    rsc: [u8; 16],
    active: [bool; 16],
    mtp_in_busy: bool,
    mtp_out_busy: bool,
    /// The transfer to the computer that is under way ends a container on a packet boundary: an empty one follows.
    mtp_zlp: bool,
    configured: bool,
    open: bool,
    tx_cur: u64,
    tx_len: u64,
    tx_busy: bool,
    rx_busy: bool,
    rx_bytes: u64,
    addr: u8,
    logged: u32,
    config_value: u8,
    /// The port was just opened: the next transfer starts again from the oldest log the ring still holds, so a reader sees the whole boot.
    replay: bool,
    /// The line being typed by the host (a command: `reboot`, `bootloader`).
    rx_line: [u8; 24],
    rx_len: usize,
    /// `load <bytes>`: how many raw bytes are still to come, the total, and the running CRC-32 (the data goes to the staging buffer for the modem task).
    load_left: u64,
    load_len: u64,
    load_crc: u32,
    /// The host has reset the bus at least once (a cable to a host is plugged in).
    reset_seen: bool,
    /// The buffers shared with the file-transfer service (physical address; 0: none) and the staging buffer of `load` (its length; 0: none).
    mtp_pa: usize,
    stage_bytes: usize,
    /// What the file-access and USB control switches were when last looked at.
    files: bool,
    forget_seen: u32,
    /// The `wedge` test command.
    wedge: bool,
    /// Error messages so far (`loud`).
    errors: u32,
}

/// Run one endpoint command and wait for it. `Err(status)` is the command's status field (0 is success).
fn ep_cmd(ep: usize, cmd: u32, p0: u32, p1: u32, p2: u32) -> Result<u32, u32> {
    w(par2(ep), p2);
    w(par1(ep), p1);
    w(par0(ep), p0);
    w(depcmd(ep), cmd | CMD_ACT);
    if cmd & 0xF == CMD_ENDTRANSFER {
        // Not waited for by the status (without the interrupt-on-complete bit there is no completion event), but the controller must have taken the command before another one for the
        // same endpoint is written: a StartTransfer written while the end is still being processed is the one that never completed (status 0xff) and wedged the endpoint.
        for _ in 0..200_000 {
            if r(depcmd(ep)) & CMD_ACT == 0 {
                break;
            }
        }
        return Ok(0);
    }
    for _ in 0..200_000 {
        let v = r(depcmd(ep));
        if v & CMD_ACT == 0 {
            return if (v >> 12) & 0xF == 0 { Ok(v) } else { Err((v >> 12) & 0xF) };
        }
    }
    Err(0xFF)
}

impl Gadget {
    fn p(&self, off: usize) -> *mut u8 {
        (self.va + off) as *mut u8
    }

    fn put(&self, off: usize, bytes: &[u8]) {
        for (i, &b) in bytes.iter().enumerate() {
            // SAFETY: `off + i` is inside the DMA page this gadget owns (the offsets above and the lengths used with them are all below 4096).
            unsafe { write_volatile(self.p(off + i), b) };
        }
    }

    fn get(&self, off: usize, n: usize) -> [u8; 64] {
        let mut out = [0u8; 64];
        for (i, o) in out.iter_mut().enumerate().take(n.min(64)) {
            // SAFETY: as `put`, for a read.
            *o = unsafe { read_volatile(self.p(off + i)) };
        }
        out
    }

    // (the DMA page is mapped uncached: there is nothing to clean or drop, only the order of the accesses against the controller's)
    fn clean(&self, _off: usize, _len: usize) {
        barrier();
    }

    fn invalidate(&self, _off: usize, _len: usize) {
        barrier();
    }

    /// Fill the TRB at `trb` for `len` bytes at `buf` (an offset in the page) and hand it to the controller.
    fn trb(&self, trb: usize, buf: usize, len: u32, ctl: u32) {
        // (as Linux: the one TRB of a request is also the last of its transfer, so it carries "last" and "interrupt on complete": the controller then ends the transfer itself and reports
        // XferComplete, and nothing has to be ended by hand before the next one starts. A bulk OUT one also continues on a short packet.)
        let bulk = ctl == TRBCTL_NORMAL;
        let flags = if !bulk { TRB_HWO | TRB_LST | TRB_IOC | TRB_ISP_IMI } else if trb == TRB_BOUT { TRB_HWO | TRB_LST | TRB_IOC | TRB_CSP } else { TRB_HWO | TRB_LST | TRB_IOC };
        let a = (self.pa + buf) as u64;
        let words = [a as u32, (a >> 32) as u32, len & 0xFF_FFFF, ctl | flags];
        for (i, v) in words.iter().enumerate() {
            // SAFETY: the TRB's 16 bytes inside the DMA page; aligned 32-bit volatile writes.
            unsafe { write_volatile((self.va + trb + 4 * i) as *mut u32, *v) };
        }
        self.clean(trb, 16);
        if len > 0 {
            self.clean(buf, (len as usize).min(1024));
        }
    }

    fn start(&mut self, ep: usize, trb: usize) -> bool {
        // (a bulk transfer is over when its XferComplete event has been taken: `active` is cleared there. One that is still active here was never completed, say because the host went
        // away: it is ended first.)
        if matches!(ep, EP_BULK_IN | EP_BULK_OUT | EP_MTP_IN | EP_MTP_OUT | EP_MTP_EVT) && self.active[ep] {
            self.end(ep);
            delay_us(1000);
        }
        let a = (self.pa + trb) as u64;
        // (a start the controller does not take is retried after ending whatever it may still hold for the endpoint: the first IN transfer after the host opened the port used to fail
        // this way and leave the log silent)
        for attempt in 0..4 {
            match ep_cmd(ep, CMD_STARTTRANSFER, (a >> 32) as u32, a as u32, 0) {
                Ok(v) => {
                    self.rsc[ep] = ((v >> 16) & 0x7F) as u8;
                    self.active[ep] = true;
                    return true;
                }
                Err(s) => {
                    if attempt == 3 && self.loud() {
                        println!("[usbd] start transfer on endpoint {ep} failed (status {s:#x}, {} tries)", attempt + 1);
                    }
                    self.active[ep] = true; // (so that `end` really ends it)
                    self.end(ep);
                    delay_us(1000);
                }
            }
        }
        false
    }

    fn end(&mut self, ep: usize) {
        if self.active[ep] {
            let _ = ep_cmd(ep, CMD_ENDTRANSFER | CMD_HIPRI_FORCERM | (self.rsc[ep] as u32) << 16, 0, 0, 0);
            self.active[ep] = false;
        }
    }

    fn arm_setup(&mut self) {
        self.nrdy = 0;
        self.stage = Stage::Setup;
        self.trb(TRB_SETUP, SETUP_BUF, 8, TRBCTL_SETUP);
        self.start(EP0_OUT, TRB_SETUP);
    }

    /// Configure physical endpoint `ep` as `drivers/usb/dwc3/gadget.c` does (`dwc3_gadget_set_ep_config`): a control endpoint reports completions, endpoints 0 and 1
    /// also report "not ready"; any other type reports transfers in progress; only an IN endpoint is given a transmit FIFO (the one of its endpoint number).
    fn ep_config(&mut self, ep: usize, kind: u32, mps: u32, interval: u32) -> bool {
        let mut p0 = (kind << 1) | (mps << 3);
        if ep & 1 == 1 {
            p0 |= ((ep >> 1) as u32) << 17;
        }
        let mut p1 = (ep as u32) << 25 | interval << 16;
        p1 |= 1 << 8; // XferComplete events (the in-progress ones, bit 9, are for isochronous endpoints)
        if ep <= 1 {
            p1 |= 1 << 10;
        }
        if let Err(s) = ep_cmd(ep, CMD_DEPCFG, p0, p1, 0) {
            if self.loud() { println!("[usbd] configuring endpoint {ep} failed (status {s:#x})"); }
            return false;
        }
        if let Err(s) = ep_cmd(ep, CMD_DEPXFERCFG, 1, 0, 0) {
            if self.loud() { println!("[usbd] transfer resource for endpoint {ep} failed (status {s:#x})"); }
            return false;
        }
        w(DALEPENA, r(DALEPENA) | 1 << ep);
        true
    }

    fn configure(&mut self) {
        if ep_cmd(EP0_OUT, CMD_STARTNEWCONFIG | 2 << 16, 0, 0, 0).is_err() {
            if self.loud() { println!("[usbd] start of the new configuration failed"); }
        }
        let ok = self.ep_config(EP_BULK_IN, 2, BULK_MPS, 0) && self.ep_config(EP_BULK_OUT, 2, BULK_MPS, 0);
        self.configured = ok;
        let mtp = self.ep_config(EP_MTP_IN, 2, BULK_MPS, 0) && self.ep_config(EP_MTP_OUT, 2, BULK_MPS, 0) && self.ep_config(EP_MTP_EVT, 3, 28, 5);
        if !mtp {
            println!("[usbd] file transfer (MTP): its endpoints did not configure");
        }
        self.mtp_reset();
        self.tx_busy = false;
        self.rx_busy = false;
        if ok {
            println!("[usbd] configured: bulk endpoints up");
            self.arm_rx();
        }
    }

    fn arm_rx(&mut self) {
        if self.rx_busy || !self.configured {
            return;
        }
        self.trb(TRB_BOUT, RX_BUF, RX_LEN, TRBCTL_NORMAL);
        self.rx_busy = self.start(EP_BULK_OUT, TRB_BOUT);
    }

    /// Hand the controller one transfer of `len` bytes at the physical address `at`.
    fn mtp_trb(&mut self, trb: usize, at: usize, len: u32, csp: bool) {
        let flags = TRB_HWO | TRB_LST | TRB_IOC | if csp { TRB_CSP } else { 0 };
        let words = [at as u32, ((at as u64) >> 32) as u32, len & 0xFF_FFFF, TRBCTL_NORMAL | flags];
        for (i, v) in words.iter().enumerate() {
            // SAFETY: the TRB's 16 bytes inside the DMA page; aligned 32-bit volatile writes.
            unsafe { write_volatile((self.va + trb + 4 * i) as *mut u32, *v) };
        }
        self.clean(trb, 16);
    }

    /// What is left of a finished MTP transfer's size.
    fn mtp_left(&self, trb: usize) -> u32 {
        self.invalidate(trb, 16);
        // SAFETY: the TRB's size word inside the DMA page, after the invalidate.
        unsafe { read_volatile((self.va + trb + 8) as *const u32) & 0xFF_FFFF }
    }

    /// The computer started again (a reset, a cancel): what was under way is dropped, and the service is told.
    fn mtp_reset(&mut self) {
        for ep in [EP_MTP_IN, EP_MTP_OUT, EP_MTP_EVT] {
            self.end(ep);
        }
        (self.mtp_in_busy, self.mtp_out_busy, self.mtp_zlp) = (false, false, false);
        if self.mtp_pa == 0 {
            return;
        }
        mtp_set(M_IN_DONE, mtp_get(M_IN_SEQ));
        mtp_set(M_RESETS, mtp_get(M_RESETS).wrapping_add(1));
    }

    /// Keep the file-transfer pipes going: a transfer from the computer whenever the service has taken the last one, one to it whenever the service filled the buffer.
    fn pump_mtp(&mut self) {
        let pa = self.mtp_pa;
        if pa == 0 || !self.configured {
            return;
        }
        if !self.mtp_out_busy && mtp_get(M_OUT_DONE) == mtp_get(M_OUT_SEQ) {
            let at = pa + 4096;
            dma::flush(va(MTP_AT) + 4096, MTP_LEN as usize);
            self.mtp_trb(TRB_MOUT, at, MTP_LEN, true);
            self.mtp_out_busy = self.start(EP_MTP_OUT, TRB_MOUT);
        }
        if !self.mtp_in_busy && mtp_get(M_IN_SEQ) != mtp_get(M_IN_DONE) {
            core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
            let at = pa + 4096 + MTP_LEN as usize;
            let len = mtp_get(M_IN_LEN).min(MTP_LEN);
            dma::clean(va(MTP_AT) + 4096 + MTP_LEN as usize, len as usize);
            self.mtp_zlp = mtp_get(M_IN_END) != 0 && len != 0 && len % BULK_MPS == 0;
            self.mtp_trb(TRB_MIN, at, len, false);
            self.mtp_in_busy = self.start(EP_MTP_IN, TRB_MIN);
        }
    }

    /// Keep one transfer of the log going.
    fn pump(&mut self) {
        set_ctl(C_TX_IDLE, (self.configured && !self.tx_busy) as u32);
        if !self.configured || self.tx_busy || ctl(C_ALLOWED) == 0 {
            return;
        }
        let total = log_total();
        if self.replay {
            self.replay = false;
            self.tx_cur = total.saturating_sub(RING);
        }
        if self.tx_cur + RING < total {
            self.tx_cur = total - RING; // (the ring wrapped over what was not sent)
        }
        let n = (total - self.tx_cur).min(TX_CHUNK);
        if n == 0 {
            return;
        }
        for i in 0..n {
            // SAFETY: `i < 512` bytes into the page's TX buffer.
            unsafe { write_volatile(self.p(TX_BUF + i as usize), log_byte(self.tx_cur + i)) };
        }
        self.trb(TRB_BIN, TX_BUF, n as u32, TRBCTL_NORMAL);
        self.tx_len = n;
        self.tx_busy = self.start(EP_BULK_IN, TRB_BIN);
        set_ctl(C_TX_IDLE, !self.tx_busy as u32);
    }

    // ---- endpoint 0 ----------------------------------------------------------------------------------------------------------------------------

    fn data_in(&mut self, bytes: &[u8], want: usize) {
        let n = bytes.len().min(want).min(256);
        self.put(EP0_BUF, &bytes[..n]);
        self.stage = Stage::WantDataIn(n);
    }

    fn stall(&mut self) {
        println!("[usbd] stall (request not supported)");
        let _ = ep_cmd(EP0_OUT, CMD_SETSTALL, 0, 0, 0);
        let _ = ep_cmd(EP0_IN, CMD_SETSTALL, 0, 0, 0);
        self.stage = Stage::Setup;
        self.arm_setup_after_stall();
    }

    fn arm_setup_after_stall(&mut self) {
        // (a stalled control endpoint is cleared by the next setup packet; the setup transfer must be armed again)
        self.end(EP0_OUT);
        self.end(EP0_IN);
        self.arm_setup();
    }

    fn setup(&mut self) {
        self.invalidate(SETUP_BUF, 64);
        let s = self.get(SETUP_BUF, 8);
        let (rt, rq) = (s[0], s[1]);
        let value = s[2] as u16 | (s[3] as u16) << 8;
        let len = (s[6] as u16 | (s[7] as u16) << 8) as usize;
        if self.logged < 40 {
            self.logged += 1;
            println!("[usbd] setup {:02x} {:02x} {:04x} {:02x}{:02x} {}", rt, rq, value, s[5], s[4], len);
        }
        let dir_in = rt & 0x80 != 0;
        let class = rt & 0x60 == 0x20;
        let three = len != 0;
        match (rt & 0x60, rq) {
            (0x00, 6) if dir_in => {
                // GET_DESCRIPTOR
                let (kind, index) = ((value >> 8) as u8, (value & 0xFF) as u8);
                let mut buf = [0u8; 128];
                let n = match kind {
                    1 => copy(&mut buf, &DEVICE),
                    2 => {
                        let n = copy(&mut buf, &CONFIG);
                        buf[1] = 2;
                        n
                    }
                    6 => copy(&mut buf, &QUALIFIER),
                    7 => {
                        let n = copy(&mut buf, &CONFIG);
                        buf[1] = 7;
                        // (other-speed: full speed, bulk packets of 64)
                        for off in [CFG_BULK_OUT_MPS, CFG_BULK_IN_MPS, CFG_MTP_IN_MPS, CFG_MTP_OUT_MPS] {
                            buf[off] = 64;
                            buf[off + 1] = 0;
                        }
                        n
                    }
                    3 => string(index, &mut buf),
                    _ => 0,
                };
                if n == 0 {
                    return self.stall();
                }
                let copy_buf = buf;
                self.data_in(&copy_buf[..n], len);
            }
            (0x00, 5) => {
                // SET_ADDRESS
                self.addr = (value & 0x7F) as u8;
                w(DCFG, (r(DCFG) & !DCFG_DEVADDR_MASK) | (self.addr as u32) << 3);
                self.stage = Stage::WantStatus { three: false, out: false };
            }
            (0x00, 9) => {
                // SET_CONFIGURATION
                self.config_value = (value & 0xFF) as u8;
                if self.config_value == 1 {
                    self.configure();
                }
                self.stage = Stage::WantStatus { three: false, out: false };
            }
            (0x00, 8) if dir_in => self.data_in(&[self.config_value], len),
            (0x00, 0) if dir_in => self.data_in(&[0, 0], len),
            (0x00, 10) if dir_in => self.data_in(&[0], len),
            (0x00, 1) | (0x00, 3) | (0x00, 11) => self.stage = Stage::WantStatus { three: false, out: false },
            (0x20, 0x21) if class && dir_in => self.data_in(&[0x00, 0xC2, 0x01, 0x00, 0, 0, 8], len), // GET_LINE_CODING: 115200 8N1
            (0x20, 0x20) if class && !dir_in => self.stage = Stage::WantDataOut(len.min(64)), // SET_LINE_CODING
            (0x20, 0x22) if class => {
                // SET_CONTROL_LINE_STATE: bit 0 is DTR, "a program has the port open"
                self.open = value & 1 != 0;
                if self.open {
                    // (every open of the port sends this request, whoever has it open already: the new reader gets the whole log, which may repeat lines for the old one)
                    self.replay = true;
                }
                println!("[usbd] port {} by the host", if self.open { "opened" } else { "closed" });
                self.stage = Stage::WantStatus { three: false, out: false };
            }
            // MTP: what Windows and libmtp ask to learn that the third interface is one (the "OS descriptor", named by string 0xEE)
            (0x40, MS_VENDOR) if dir_in && s[4] == 4 => self.data_in(&MS_COMPAT_ID, len),
            // MTP's class requests: cancel, reset, and the status asked after either
            (0x20, 0x64) if class && !dir_in => {
                self.mtp_reset();
                self.stage = Stage::WantDataOut(len.min(64));
            }
            (0x20, 0x66) if class && !dir_in => {
                self.mtp_reset();
                self.stage = Stage::WantStatus { three: false, out: false };
            }
            (0x20, 0x67) if class && dir_in => self.data_in(&[4, 0, 0x01, 0x20], len),
            _ => return self.stall(),
        }
        // the status stage's direction follows the data stage's
        if let Stage::WantStatus { out, .. } = &mut self.stage {
            *out = three && dir_in;
        }
        if let Stage::WantStatus { three: t, .. } = &mut self.stage {
            *t = three;
        }
        self.advance();
    }

    /// Start the next stage of the control transfer if the host has asked for it (a NotReady event for that phase was seen).
    fn advance(&mut self) {
        match self.stage {
            Stage::WantDataIn(n) if self.nrdy & 1 != 0 => {
                self.nrdy &= !1;
                self.trb(TRB_EP0, EP0_BUF, n as u32, TRBCTL_DATA);
                self.stage = Stage::DataBusy { out: false };
                self.start(EP0_IN, TRB_EP0);
            }
            Stage::WantDataOut(n) if self.nrdy & 1 != 0 => {
                self.nrdy &= !1;
                self.trb(TRB_EP0, EP0_BUF, (n.max(1) as u32).div_ceil(64) * 64, TRBCTL_DATA);
                self.stage = Stage::DataBusy { out: true };
                self.start(EP0_OUT, TRB_EP0);
            }
            Stage::WantStatus { three, out } if self.nrdy & 2 != 0 => {
                self.nrdy &= !2;
                self.trb(TRB_EP0, EP0_BUF, 0, if three { TRBCTL_STATUS3 } else { TRBCTL_STATUS2 });
                self.stage = Stage::StatusBusy;
                self.start(if out { EP0_OUT } else { EP0_IN }, TRB_EP0);
            }
            _ => {}
        }
    }

    fn event(&mut self, ev: u32) {
        if ev & 1 == 0 {
            let (ep, kind) = (((ev >> 1) & 0x1F) as usize, (ev >> 6) & 0xF);
            match (ep, kind) {
                (EP0_OUT, 1) | (EP0_IN, 1) => {
                    self.active[ep] = false;
                    match self.stage {
                        Stage::Setup if ep == EP0_OUT => self.setup(),
                        Stage::DataBusy { out } => {
                            self.stage = Stage::WantStatus { three: true, out: !out };
                            self.advance();
                        }
                        Stage::StatusBusy => self.arm_setup(),
                        _ => {}
                    }
                }
                (EP0_OUT, 3) | (EP0_IN, 3) => {
                    let phase = (ev >> 12) & 3;
                    if phase == 1 || phase == 2 {
                        self.nrdy |= phase as u8;
                        self.advance();
                    }
                }
                (EP_BULK_IN, 1) | (EP_BULK_IN, 2) => {
                    self.active[EP_BULK_IN] = false; // (XferComplete: the controller released the transfer with its last TRB)
                    self.tx_cur += self.tx_len;
                    self.tx_busy = false;
                }
                (EP_MTP_IN, 1) | (EP_MTP_IN, 2) => {
                    self.active[EP_MTP_IN] = false;
                    if self.mtp_zlp {
                        self.mtp_zlp = false;
                        let at = self.mtp_pa + 4096 + MTP_LEN as usize;
                        self.mtp_trb(TRB_MIN, at, 0, false);
                        self.mtp_in_busy = self.start(EP_MTP_IN, TRB_MIN);
                    } else {
                        self.mtp_in_busy = false;
                        mtp_set(M_IN_DONE, mtp_get(M_IN_SEQ));
                    }
                }
                (EP_MTP_OUT, 1) | (EP_MTP_OUT, 2) => {
                    self.active[EP_MTP_OUT] = false;
                    self.mtp_out_busy = false;
                    let got = MTP_LEN.saturating_sub(self.mtp_left(TRB_MOUT));
                    dma::flush(va(MTP_AT) + 4096, MTP_LEN as usize);
                    mtp_set(M_OUT_LEN, got);
                    mtp_set(M_OUT_SEQ, mtp_get(M_OUT_SEQ).wrapping_add(1));
                }
                (EP_MTP_EVT, 1) | (EP_MTP_EVT, 2) => self.active[EP_MTP_EVT] = false,
                (EP_BULK_OUT, 1) | (EP_BULK_OUT, 2) => {
                    self.active[EP_BULK_OUT] = false;
                    self.invalidate(TRB_BOUT, 16);
                    // SAFETY: the TRB's size word inside the DMA page, after the invalidate; aligned 32-bit volatile read.
                    let left = unsafe { read_volatile((self.va + TRB_BOUT + 8) as *const u32) } & 0xFF_FFFF;
                    let got = RX_LEN.saturating_sub(left).min(RX_LEN) as u64;
                    self.rx_bytes += got;
                    self.invalidate(RX_BUF, RX_LEN as usize);
                    let forget = ctl(C_FORGET);
                    if forget != self.forget_seen {
                        self.forget_seen = forget;
                        (self.rx_len, self.load_left, self.load_len) = (0, 0, 0);
                    }
                    // (USB control off: what came is not looked at)
                    let got = if ctl(C_ALLOWED) != 0 { got } else { 0 };
                    let mut i = 0usize;
                    while (i as u64) < got {
                        if self.load_left > 0 {
                            // (raw data of a `load`: the rest of this transfer, or what is still expected of it)
                            let n = (got - i as u64).min(self.load_left) as usize;
                            // SAFETY: `n` bytes inside the RX buffer of the DMA page (2048 bytes), after the invalidate.
                            let data = unsafe { core::slice::from_raw_parts(self.p(RX_BUF + i) as *const u8, n) };
                            self.sink(data);
                            i += n;
                        } else {
                            // SAFETY: inside the RX buffer of the DMA page (2048 bytes), after the invalidate; byte volatile read.
                            let b = unsafe { read_volatile(self.p(RX_BUF + i)) };
                            self.command_byte(b);
                            i += 1;
                        }
                    }
                    self.rx_busy = false;
                    if self.logged < 40 && self.load_len == 0 && got > 0 {
                        self.logged += 1;
                        println!("[usbd] {got} bytes from the host ({} so far)", self.rx_bytes);
                    }
                    self.arm_rx();
                }
                _ => {
                    if self.logged < 40 {
                        self.logged += 1;
                        println!("[usbd] endpoint event {ev:#x} (endpoint {ep}, kind {kind})");
                    }
                }
            }
            return;
        }
        match (ev >> 8) & 0xF {
            0 => {
                println!("[usbd] host disconnected");
                self.reset_state();
            }
            1 => {
                println!("[usbd] bus reset");
                self.reset_seen = true;
                self.reset_state();
                w(DCFG, r(DCFG) & !DCFG_DEVADDR_MASK);
                self.end(EP0_OUT);
                self.end(EP0_IN);
                self.arm_setup();
            }
            2 => {
                let speed = r(DSTS) & 7;
                println!("[usbd] connected, speed code {speed} ({})", if speed == SPEED_HIGH { "high speed" } else { "not high speed" });
            }
            3 => {
                if self.logged < 40 {
                    self.logged += 1;
                    println!("[usbd] link state {:#x}", (ev >> 16) & 0xF);
                }
            }
            _ => {}
        }
    }

    /// A byte typed on the host's side of the port: a line is a command.
    fn command_byte(&mut self, b: u8) {
        if b == b'\n' || b == b'\r' {
            // (a line may carry leftovers in front, from a program that had the port open before: the command is what the line ends with)
            let line = &self.rx_line[..self.rx_len];
            if line.ends_with(b"bootloader") {
                println!("[usbd] command: bootloader");
                coproc_start(CALL_BOOTLOADER);
            } else if line.ends_with(b"reboot") {
                println!("[usbd] command: reboot");
                coproc_start(CALL_REBOOT);
            } else if line.ends_with(b"wedge") {
                println!("[usbd] command: wedge (a test: the port goes deaf, the watchdog is to bring it back)");
                self.wedge = true;
            } else if let Some((kind, x, y)) = parse_touch(line) {
                inject_touch(kind, x, y);
            } else if let Some(n) = parse_load(line) {
                self.begin_load(n);
            } else if !line.is_empty() {
                println!("[usbd] unknown command ({} bytes); known: reboot, bootloader, load <bytes>, touch d|m|u|D|M|U <x> <y>", line.len());
            }
            self.rx_len = 0;
        } else {
            // (the last bytes typed are kept: a line longer than the buffer loses its start)
            if self.rx_len == self.rx_line.len() {
                self.rx_line.copy_within(1.., 0);
                self.rx_len -= 1;
            }
            self.rx_line[self.rx_len] = b;
            self.rx_len += 1;
        }
    }

    /// `load <bytes>`: the next `n` bytes go to the staging buffer (a page of header, then the data), with a CRC-32 over them.
    fn begin_load(&mut self, n: u64) {
        if self.stage_bytes == 0 {
            println!("[usbd] load: this build has no staging buffer (FAJITA_MODEM_LOAD, FAJITA_USB_PUSH)");
        } else if n == 0 || n > (self.stage_bytes - 4096) as u64 {
            println!("[usbd] load: {n} bytes do not fit the staging buffer ({} bytes)", self.stage_bytes - 4096);
        } else {
            self.load_left = n;
            self.load_len = n;
            self.load_crc = !0;
            Self::stage_header(0, n, 0);
            println!("[usbd] load: expecting {n} bytes");
        }
    }

    /// Write the header words of the staging buffer (the state word last).
    fn stage_header(state: u32, len: u64, crc: u32) {
        let h = va(STAGE_AT) as *mut u32;
        // SAFETY: the first page of the mapped staging buffer (4096 bytes, aligned); volatile 32-bit writes.
        unsafe {
            write_volatile(h.add(0), LOAD_MAGIC);
            write_volatile(h.add(2), len as u32);
            write_volatile(h.add(3), (len >> 32) as u32);
            write_volatile(h.add(4), crc);
            if state == 1 {
                write_volatile(h.add(5), read_volatile(h.add(5)).wrapping_add(1));
            }
            fence(SeqCst);
            write_volatile(h.add(1), state);
        }
    }

    /// Raw bytes of a `load`: copied after the header page, and into the CRC.
    fn sink(&mut self, data: &[u8]) {
        let done = self.load_len - self.load_left;
        // SAFETY: `done + data.len()` stays below the length checked against the mapped buffer in `begin_load`.
        unsafe { core::ptr::copy_nonoverlapping(data.as_ptr(), (va(STAGE_AT) + 4096 + done as usize) as *mut u8, data.len()) };
        let mut c = self.load_crc;
        for &b in data {
            c = CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8);
        }
        self.load_crc = c;
        self.load_left -= data.len() as u64;
        if self.load_left == 0 {
            let crc = !c;
            dma::clean(va(STAGE_AT) + 4096, self.load_len as usize); // (what the reader of the buffer gets must be in memory)
            Self::stage_header(1, self.load_len, crc);
            println!("[usbd] load: {} bytes received, CRC-32 {crc:08x}", self.load_len);
            self.load_len = 0;
        }
    }

    /// Take the device off the bus and build the controller up again, as at boot: the computer sees it unplugged and plugged in, and starts over even if it had given up.
    /// What `start` set up outside the controller's core (power, clocks, the PHY, the SMMU, the wrapper's registers) stays.
    fn restart(&mut self) -> bool {
        self.reset_state();
        self.end(EP0_OUT);
        self.end(EP0_IN);
        let dctl = DCTL;
        w(dctl, r(dctl) & !DCTL_RUN_STOP);
        // (the controller does not halt while events wait to be taken)
        let halted = wait(|| {
            w(GEVNTCOUNT, r(GEVNTCOUNT) & 0xFFFC);
            r(DSTS) & DSTS_DEVCTRLHLT != 0
        });
        delay_us(5000);
        w(dctl, DCTL_CSFTRST);
        let reset = wait(|| r(dctl) & DCTL_CSFTRST == 0);
        let gctl = GCTL;
        w(gctl, (r(gctl) & !GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAP_DEVICE);
        w(0xC200, r(0xC200) & !(1 << 6 | 1 << 31));
        w(0xC2C0, r(0xC2C0) & !(1 << 17 | 1 << 31));
        delay_us(1000);
        (self.ev_pos, self.nrdy, self.rsc, self.active) = (0, 0, [0; 16], [false; 16]);
        (self.stage, self.addr, self.replay, self.reset_seen) = (Stage::Setup, 0, false, false);
        (self.rx_len, self.load_left, self.load_len) = (0, 0, 0);
        w(GEVNTADRLO, (self.pa + EVT) as u32);
        w(GEVNTADRHI, ((self.pa + EVT) >> 32) as u32);
        w(GEVNTSIZ, EVT_BYTES as u32);
        w(GEVNTCOUNT, 0);
        w(DCFG, (r(DCFG) & !(DCFG_DEVADDR_MASK | DCFG_SPEED_MASK)) | SPEED_HIGH);
        if ep_cmd(EP0_OUT, CMD_STARTNEWCONFIG, 0, 0, 0).is_err() || !self.ep_config(EP0_OUT, 0, 64, 0) || !self.ep_config(EP0_IN, 0, 64, 0) {
            return false;
        }
        w(DEVTEN, 0b1111);
        self.arm_setup();
        w(dctl, r(dctl) | DCTL_RUN_STOP);
        halted && reset && wait(|| r(DSTS) & DSTS_DEVCTRLHLT == 0)
    }

    fn reset_state(&mut self) {
        if self.load_left > 0 {
            println!("[usbd] load: the bus was reset with {} bytes still to come", self.load_left);
            self.load_left = 0;
            self.load_len = 0;
        }
        for ep in [EP_BULK_IN, EP_BULK_OUT] {
            self.end(ep);
        }
        self.mtp_reset();
        w(DALEPENA, r(DALEPENA) & 3);
        self.configured = false;
        self.open = false;
        self.tx_busy = false;
        self.rx_busy = false;
        self.config_value = 0;
    }

    fn loud(&mut self) -> bool {
        self.errors = self.errors.wrapping_add(1);
        self.errors <= 8 || self.errors % 512 == 0
    }

    /// Handle the events the controller has queued and keep the log and the file transfer going. Cheap when nothing happened.
    fn poll(&mut self) {
        let mut n = (r(GEVNTCOUNT) & 0xFFFC) as usize;
        if n != 0 {
            self.invalidate(EVT, EVT_BYTES);
        }
        while n >= 4 {
            // SAFETY: `ev_pos` stays below the event buffer's 256 bytes inside the DMA page; aligned 32-bit volatile read after the barrier above.
            let ev = unsafe { read_volatile((self.va + EVT + self.ev_pos) as *const u32) };
            self.ev_pos = (self.ev_pos + 4) % EVT_BYTES;
            w(GEVNTCOUNT, 4);
            n -= 4;
            self.event(ev);
        }
        self.pump();
        self.pump_mtp();
    }
}

/// `load <bytes>` at the end of a typed line (leftovers in front are ignored): the byte count.
/// `touch d|m|u <x> <y>`: a finger down, moved or up at pixel x, y (debugging from the host: `scripts/phone-ctl.py`); `D|M|U` the same for a second finger (a pinch).
fn parse_touch(line: &[u8]) -> Option<(u32, u32, u32)> {
    let at = line.windows(6).rposition(|w| w == b"touch ")?;
    let mut it = line[at + 6..].split(|&b| b == b' ');
    let kind = match it.next()? {
        b"d" => 0,
        b"m" => 1,
        b"u" => 2,
        b"D" => 3,
        b"M" => 4,
        b"U" => 5,
        _ => return None,
    };
    let mut num = || -> Option<u32> {
        let d = it.next()?;
        if d.is_empty() || d.len() > 5 || !d.iter().all(|c| c.is_ascii_digit()) {
            return None;
        }
        Some(d.iter().fold(0u32, |a, c| a * 10 + (c - b'0') as u32))
    };
    let (x, y) = (num()?, num()?);
    Some((kind, x, y))
}

/// Put one finger entry into the page the input task reads (`OBJ_INJECT`).
fn inject_touch(kind: u32, x: u32, y: u32) {
    if cap_info(SL_INJECT).0 < 0 {
        println!("[usbd] touch: not in this build (FAJITA_TOUCH_INJECT)");
        return;
    }
    let page = va(INJECT_AT) as *mut u32;
    // SAFETY: the mapped injection page, 1024 words; the entries stay below word 4 + 4 * 60.
    unsafe {
        let n = read_volatile(page);
        let e = page.add(4 + 4 * (n as usize % 60));
        write_volatile(e, kind);
        write_volatile(e.add(1), x);
        write_volatile(e.add(2), y);
        write_volatile(e.add(3), n);
        fence(SeqCst);
        write_volatile(page, n.wrapping_add(1));
    }
}

fn parse_load(line: &[u8]) -> Option<u64> {
    let at = line.windows(5).rposition(|w| w == b"load ")?;
    let digits = &line[at + 5..];
    if digits.is_empty() || digits.len() > 12 || !digits.iter().all(|d| d.is_ascii_digit()) {
        return None;
    }
    Some(digits.iter().fold(0u64, |a, d| a * 10 + (d - b'0') as u64))
}

fn copy(dst: &mut [u8], src: &[u8]) -> usize {
    dst[..src.len()].copy_from_slice(src);
    src.len()
}

fn string(index: u8, out: &mut [u8]) -> usize {
    let text: &[u8] = match index {
        0 => {
            out[..4].copy_from_slice(&[4, 3, 0x09, 0x04]);
            return 4;
        }
        1 => b"Metallium-OS",
        2 => b"MetalliumOS phone",
        3 => b"0001",
        4 => b"MTP",
        0xEE => {
            // "MSFT100" and the vendor request that asks for the compatible ID
            out[..18].copy_from_slice(&[18, 3, b'M', 0, b'S', 0, b'F', 0, b'T', 0, b'1', 0, b'0', 0, b'0', 0, MS_VENDOR, 0]);
            return 18;
        }
        _ => return 0,
    };
    out[0] = 2 + 2 * text.len() as u8;
    out[1] = 3;
    for (i, &c) in text.iter().enumerate() {
        out[2 + 2 * i] = c;
        out[3 + 2 * i] = 0;
    }
    out[0] as usize
}

// ---- descriptors (USB 2.0 chapter 9; CDC 1.2 and PSTN 1.2 for the ACM function) -------------------------------------------------------------------
// (class EF/02/01: several functions, grouped by interface associations; release 2.00, so a computer that kept what the serial port alone looked like reads again)
const DEVICE: [u8; 18] = [18, 1, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 0x09, 0x12, 0x01, 0x00, 0x00, 0x02, 1, 2, 3, 1];
const QUALIFIER: [u8; 10] = [10, 6, 0x00, 0x02, 0xEF, 0x02, 0x01, 64, 1, 0];
/// Where the two bulk endpoints' packet sizes are in `CONFIG` (low byte; the high byte follows).
const CFG_BULK_OUT_MPS: usize = 65;
const CFG_BULK_IN_MPS: usize = 72;
const CFG_MTP_IN_MPS: usize = 88;
const CFG_MTP_OUT_MPS: usize = 95;
/// The vendor request of the OS descriptor, and its answer: interface 2 is compatible with "MTP".
const MS_VENDOR: u8 = 0x4D;
const MS_COMPAT_ID: [u8; 40] = [40, 0, 0, 0, 0x00, 0x01, 4, 0, 1, 0, 0, 0, 0, 0, 0, 0, 2, 1, b'M', b'T', b'P', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
const CONFIG: [u8; 105] = [
    // configuration: 105 bytes, 3 interfaces, value 1, self powered
    9, 2, 105, 0, 3, 1, 0, 0xC0, 50,
    // interface association: the two interfaces are one ACM function
    8, 0x0B, 0, 2, 0x02, 0x02, 0x00, 0,
    // communication interface: one interrupt endpoint
    9, 4, 0, 0, 1, 0x02, 0x02, 0x01, 0,
    5, 0x24, 0x00, 0x10, 0x01, // header
    5, 0x24, 0x01, 0x00, 1, // call management: data interface 1
    4, 0x24, 0x02, 0x02, // abstract control management
    5, 0x24, 0x06, 0, 1, // union
    7, 5, 0x83, 3, 16, 0, 16, // interrupt IN 3 (never used)
    // data interface: bulk OUT 2, bulk IN 1
    9, 4, 1, 0, 2, 0x0A, 0, 0, 0,
    7, 5, 0x02, 2, 0x00, 0x02, 0,
    7, 5, 0x81, 2, 0x00, 0x02, 0,
    // file transfer (MTP): bulk IN 2, bulk OUT 3, event interrupt IN 4
    9, 4, 2, 0, 3, 0xFF, 0xFF, 0x00, 4,
    7, 5, 0x82, 2, 0x00, 0x02, 0,
    7, 5, 0x03, 2, 0x00, 0x02, 0,
    7, 5, 0x84, 3, 28, 0, 6,
];

// ---- the task ----------------------------------------------------------------------------------------------------------------------------------

/// Map what the platform gave; the DMA page's physical address, the MTP buffers' (0: none) and the staging buffer's length (0: none).
fn map() -> Option<(usize, usize, usize)> {
    for (slot, at, writable) in [(SL_DWC3, DWC3_AT, true), (SL_WRAPPER, WRAPPER_AT, true), (SL_DMA, DMA_AT, true), (SL_CTL, CTL_AT, true), (SL_LOG, LOG_AT, false)] {
        if mem_map(slot, at, writable) < 0 {
            println!("[usbd] slot {slot} did not map");
            return None;
        }
    }
    let (st, pa, _, _) = cap_info(SL_DMA);
    if st < 0 {
        return None;
    }
    let optional = |slot: u64, at: usize| -> Option<(u64, u64)> {
        let (st, pa, pages, _) = cap_info(slot);
        (st >= 0 && mem_map(slot, at, true) >= 0).then_some((pa, pages))
    };
    let mtp = optional(SL_MTP, MTP_AT).map_or(0, |m| m.0 as usize);
    let stage = optional(SL_STAGE, STAGE_AT).map_or(0, |s| s.1 as usize * 4096);
    let _ = optional(SL_INJECT, INJECT_AT);
    Some((pa as usize, mtp, stage))
}

/// The port has no SuperSpeed PHY set up (it is used as USB 2 only): run the core on the UTMI clock instead of the PIPE clock (`dwc3_qcom_select_utmi_clk` in Linux's
/// dwc3-qcom.c: disable the PIPE/UTMI clock, select UTMI and a software PHY status, enable again). Only the wrapper's registers are used. **Before any register of the core**:
/// without a PIPE clock an access to the core can hang, and with it this processor core, then every other one that waits for it (the boot stopped in the secure monitor).
fn select_utmi() {
    qw(GENERAL_CFG, qr(GENERAL_CFG) | 1 << 8);
    delay_us(200);
    qw(GENERAL_CFG, qr(GENERAL_CFG) | 1 << 0 | 1 << 3);
    delay_us(200);
    qw(GENERAL_CFG, qr(GENERAL_CFG) & !(1 << 8));
    delay_us(200);
}

/// Bring the controller up as a device from however it was left (by the boot loader, or by this task's last life). `Err` says which step failed.
fn start(gd: &mut Gadget) -> Result<(), &'static str> {
    if r(DCTL) & DCTL_RUN_STOP != 0 {
        w(DCTL, r(DCTL) & !DCTL_RUN_STOP);
        if !wait(|| {
            w(GEVNTCOUNT, r(GEVNTCOUNT) & 0xFFFC);
            r(DSTS) & DSTS_DEVCTRLHLT != 0
        }) {
            return Err("the controller did not halt");
        }
    }
    qw(HS_PHY_CTRL, qr(HS_PHY_CTRL) | UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL);
    qw(SS_PHY_CTRL, qr(SS_PHY_CTRL) | LANE0_PWR_PRESENT);
    w(DCTL, DCTL_CSFTRST);
    if !wait(|| r(DCTL) & DCTL_CSFTRST == 0) {
        return Err("the core soft reset did not finish");
    }
    w(GCTL, (r(GCTL) & !GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAP_DEVICE);
    // (The core runs on the UTMI clock: `select_utmi`.) Neither PHY may be suspended, or the core's commands never finish.
    w(0xC200, r(0xC200) & !(1 << 6 | 1 << 31)); // GUSB2PHYCFG: not suspended, not in reset
    w(0xC2C0, r(0xC2C0) & !(1 << 17 | 1 << 31)); // GUSB3PIPECTL: the same
    delay_us(1000);
    w(GEVNTADRLO, (gd.pa + EVT) as u32);
    w(GEVNTADRHI, ((gd.pa + EVT) as u64 >> 32) as u32);
    w(GEVNTSIZ, EVT_BYTES as u32);
    w(GEVNTCOUNT, 0);
    w(DCFG, (r(DCFG) & !(DCFG_DEVADDR_MASK | DCFG_SPEED_MASK)) | SPEED_HIGH);
    if ep_cmd(EP0_OUT, CMD_STARTNEWCONFIG, 0, 0, 0).is_err() {
        return Err("start of the first configuration failed");
    }
    if !gd.ep_config(EP0_OUT, 0, 64, 0) || !gd.ep_config(EP0_IN, 0, 64, 0) {
        return Err("endpoint 0 did not configure");
    }
    w(DEVTEN, 0b1111);
    gd.arm_setup();
    w(DCTL, r(DCTL) | DCTL_RUN_STOP);
    if !wait(|| r(DSTS) & DSTS_DEVCTRLHLT == 0) {
        return Err("the controller did not start");
    }
    Ok(())
}

pub fn usbd() -> ! {
    let Some((pa, mtp_pa, stage_bytes)) = map() else {
        println!("[usbd] the platform gave no USB port");
        exit(0);
    };
    set_ctl(C_TX_IDLE, 0);
    set_ctl(C_KICKED, 0);
    let mut gd = Gadget {
        pa,
        va: va(DMA_AT),
        ev_pos: 0,
        stage: Stage::Setup,
        nrdy: 0,
        rsc: [0; 16],
        active: [false; 16],
        mtp_in_busy: false,
        mtp_out_busy: false,
        mtp_zlp: false,
        configured: false,
        open: false,
        tx_cur: 0,
        tx_len: 0,
        tx_busy: false,
        rx_busy: false,
        rx_bytes: 0,
        addr: 0,
        logged: 0,
        config_value: 0,
        replay: false,
        rx_line: [0; 24],
        rx_len: 0,
        load_left: 0,
        load_len: 0,
        load_crc: 0,
        reset_seen: false,
        mtp_pa,
        stage_bytes,
        files: false,
        forget_seen: ctl(C_FORGET),
        wedge: false,
        errors: 0,
    };
    // Power, clocks and the PHY are the power service's. Nothing of the controller is touched before it says they are on: a register of an unpowered block hangs the chip.
    // (the boot loader leaves the port's power domain and clocks on or off: the power service sets them up either way)
    let left_on = matches!(crate::powerd::ask(SL_POWERD, crate::powerd::OP_USB_DEVICE, 0), Ok(1));
    println!("[usbd] the boot loader left the port {}", if left_on { "on" } else { "off" });
    let mut told = false;
    loop {
        // (a line before each step: a hang here stops the whole phone, and the log is all that is left)
        let mut e = crate::powerd::ask(SL_POWERD, crate::powerd::OP_USB_DEVICE, 1);
        let mut id = 0;
        if e.is_ok() {
            println!("[usbd] reading the wrapper");
            println!("[usbd] wrapper: GENERAL_CFG {:#x}", qr(GENERAL_CFG));
            e = crate::powerd::ask(SL_POWERD, crate::powerd::OP_USB_DEVICE, 2);
        }
        if e.is_ok() {
            println!("[usbd] wrapper with the PHY on: GENERAL_CFG {:#x}; selecting the UTMI clock", qr(GENERAL_CFG));
            select_utmi();
            println!("[usbd] reading the controller's id");
            id = r(GSNPSID);
            println!("[usbd] controller {id:#x}, DCTL {:#x}, DSTS {:#x}", r(DCTL), r(DSTS));
        }
        match e {
            Ok(_) if id >> 16 == 0x5533 => break,
            e => {
                if !told {
                    println!("[usbd] the port is not powered yet ({e:?}); trying again");
                    told = true;
                }
                sleep(200);
            }
        }
    }
    if let Err(e) = start(&mut gd) {
        // (the watchdog below builds it again)
        println!("[usbd] not started: {e}");
    } else {
        println!("[usbd] running: the host should see 1209:0001 \"Metallium-OS serial log\"");
    }
    let mut second = now_us();
    let mut unconfigured = 0u32;
    loop {
        // (the interrupt, or a tenth of a second: in case one was lost, and as the watchdog's clock)
        irq_wait_timeout(SL_IRQ, 10);
        set_ctl(C_KICKED, 0);
        if gd.mtp_pa != 0 {
            mtp_set(M_ALLOWED, ctl(C_FILES));
        }
        gd.poll();
        // "Internal storage access" was switched. A computer asks what storage there is when it finds the device, and the usual services do not listen for the MTP
        // event that says it changed (KDE's never reads events): the device is connected again, as a phone does when its USB mode changes.
        let files = ctl(C_FILES) != 0;
        if files != gd.files {
            gd.files = files;
            println!("[usbd] file access {}", if files { "on" } else { "off" });
            if gd.configured && !gd.restart() && gd.loud() {
                println!("[usbd] the controller did not come back cleanly; trying again later");
            }
        }
        if core::mem::take(&mut gd.wedge) {
            gd.reset_state();
            gd.end(EP0_OUT);
            gd.end(EP0_IN);
            w(DCTL, r(DCTL) & !DCTL_RUN_STOP);
            gd.reset_seen = true;
        }
        if now_us() - second < 1_000_000 {
            continue;
        }
        second = now_us();
        // The watchdog: a computer that does not have the device configured gets the port built again, so a failed or abandoned enumeration never needs a reboot.
        if gd.configured {
            unconfigured = 0;
            continue;
        }
        unconfigured += 1;
        if unconfigured < if gd.reset_seen { RETRY_SECS } else { QUIET_SECS } {
            continue;
        }
        unconfigured = 0;
        // (said, with what it looked like, only when a computer was there: it is what tells why it failed)
        if gd.reset_seen {
            println!("[usbd] not configured (DSTS {:#x}, DCTL {:#x}, events waiting {}, setup armed {}): connecting again", r(DSTS), r(DCTL), r(GEVNTCOUNT) & 0xFFFC, gd.active[EP0_OUT]);
        }
        if !gd.restart() && gd.loud() {
            println!("[usbd] the controller did not come back cleanly; trying again later");
        }
    }
}

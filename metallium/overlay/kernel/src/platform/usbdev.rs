// SPDX-License-Identifier: GPL-2.0-only
//! The 6T's USB-C port as a USB **device**: a CDC-ACM serial port the build computer sees as `/dev/ttyACM0`, which streams the kernel log live (and takes
//! commands later), so a test run needs no timer and no crash-dump mode.
//!
//! The controller is the same DWC3 as in `usb.rs`. Here it is run in device mode by software polling (its interrupt is masked): `poll` reads the event
//! buffer, answers the host's control requests on endpoint 0 and keeps one bulk-IN transfer of the log going. Nothing but this file touches the controller
//! while it runs.
//!
//! Bring-up (`start`), stopping at the first thing that is not as expected: power and clocks; the controller halted; **the SMMU told to let stream 0x740
//! through** (ABL's entries do not cover it: an uncovered stream's DMA ends in Qualcomm's crash-dump mode); the VBUS-valid overrides on (the port has no
//! session detection of its own wired up); a core soft reset; device mode; one DMA page for the event buffer, the TRBs and the buffers; endpoint 0 configured;
//! then Run/Stop.
//!
//! The device is high speed only (the OnePlus trees use the port as USB 2). It uses VID:PID 1209:0001, the open "internal testing" pair of pid.codes: a
//! released system needs its own.
//!
//! Written from the DWC3 programming model as the Linux driver (`drivers/usb/dwc3/core.h`, `gadget.c`, `ep0.c`) uses it, and the USB 2.0 and CDC PSTN
//! (ACM) specifications for the descriptors and requests. Not tried on hardware before the first run of this file: every step logs before the next.
use super::{ramlog, usb};
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

/// The gadget is running (set at the end of `start`), and nobody is inside `poll` (an interrupt on core 0 and `run_blocking` never overlap).
static UP: AtomicBool = AtomicBool::new(false);
static BUSY: AtomicBool = AtomicBool::new(false);
/// The log stream can take another transfer (so a new line of log is worth an interrupt), and one is already asked for.
static TX_IDLE: AtomicBool = AtomicBool::new(false);
static KICKED: AtomicBool = AtomicBool::new(false);
// The watchdog (`tick`): the interrupt drives the gadget from here on; jiffies seen; seconds the host has not had the device configured; the `wedge` test command.
static LIVE: AtomicBool = AtomicBool::new(false);
static TICKS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static UNCONFIGURED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static WEDGE: AtomicBool = AtomicBool::new(false);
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
const EVNTINTRMASK: u32 = 1 << 31;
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
const TRB_EVT: usize = 0x2C0;
const EVT_BUF: usize = 0xE00;
/// One MTP transfer takes up to this many bytes (the buffers' size).
const MTP_LEN: u32 = (super::MTP_BUF_PAGES * 4096) as u32;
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
/// The "USB control" switch (Settings, Developer options): off at every start, until the session service turns a remembered "on" back. Off, the computer on the cable gets nothing and can do nothing: no log (screen dumps travel in it),
/// and what it sends (restart commands, `load`: apps and drivers, touches) is thrown away. The port itself stays enumerated.
static ALLOWED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Set when the switch goes off: a half-typed command or a half-received `load` is forgotten before the next byte is looked at.
static FORGET: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Whether the computer may see the files (the "file access" switch, and the phone unlocked): the window service says. Off at every start.
static FILES: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// The computer is to be told that the storage came or went (an MTP event).
static FILES_CHANGED: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// The MTP counter page's word `i`.
fn mtp_word(i: usize) -> Option<*mut u32> {
    let pa = super::MTP_AT.load(Relaxed);
    (pa != 0).then(|| (crate::frame::phys::va(pa) as *mut u32).wrapping_add(i))
}

fn mtp_get(i: usize) -> u32 {
    // SAFETY: a word of the counter page, kernel owned memory in the direct map; the service writes it at any time, so volatile.
    mtp_word(i).map_or(0, |p| unsafe { read_volatile(p) })
}

fn mtp_set(i: usize, v: u32) {
    core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
    if let Some(p) = mtp_word(i) {
        // SAFETY: as `mtp_get`.
        unsafe { write_volatile(p, v) };
    }
}

/// Look at the controller and the MTP buffers from its interrupt: raise the line from software.
pub fn mtp_kick() {
    if UP.load(Relaxed) {
        let id = usb::IRQ_ID as usize;
        let d = super::gicv3::GICD.load(Relaxed);
        // SAFETY: as in `kick`.
        unsafe { write_volatile((d + 0x200 + 4 * (id / 32)) as *mut u32, 1 << (id % 32)) };
    }
}

/// `arg` 0 off, 1 on, 2 asks; answers 0 or 1.
pub fn control(arg: u64) -> i64 {
    if !UP.load(Relaxed) {
        return crate::syscall::E_NOSYS;
    }
    // (4 file access off, 5 on: the window service's, which has the switch and knows whether the phone is locked)
    if arg == 4 || arg == 5 {
        if FILES.swap(arg == 5, Relaxed) != (arg == 5) {
            mtp_set(M_ALLOWED, (arg == 5) as u32);
            FILES_CHANGED.store(true, Relaxed);
            crate::kprintln!("[usbdev] file access {}", if arg == 5 { "on" } else { "off" });
            mtp_kick();
        }
        return 0;
    }
    if arg < 2 && ALLOWED.swap(arg == 1, Relaxed) != (arg == 1) {
        if arg == 0 {
            FORGET.store(true, Relaxed);
        }
        crate::kprintln!("[usbdev] USB control {}", if arg == 1 { "on" } else { "off" });
        kick();
    }
    ALLOWED.load(Relaxed) as i64
}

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
}

static mut G: Option<Gadget> = None;

fn g() -> Option<&'static mut Gadget> {
    // SAFETY: the gadget is started once, before anything polls, and `poll` runs from one place at a time (the blocking test loop, or the single polling context
    // that replaces it); nothing else takes this reference.
    unsafe { (*core::ptr::addr_of_mut!(G)).as_mut() }
}

fn now_us() -> u64 {
    let (c, f): (u64, u64);
    // SAFETY: reads of the generic timer's counter and frequency registers, always accessible at EL1; no memory is touched.
    unsafe {
        core::arch::asm!("isb; mrs {}, cntpct_el0", out(reg) c, options(nomem, nostack));
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f, options(nomem, nostack));
    }
    c * 1_000_000 / f.max(1)
}

fn delay_us(us: u64) {
    let end = now_us() + us;
    while now_us() < end {}
}

fn r(off: usize) -> u32 {
    usb::r(usb::DWC3 + off)
}

fn w(off: usize, v: u32) {
    usb::w(usb::DWC3 + off, v)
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

    fn clean(&self, off: usize, len: usize) {
        crate::cache::clean(self.pa + off, len);
    }

    fn invalidate(&self, off: usize, len: usize) {
        crate::cache::invalidate(self.pa + off, len);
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
                    if attempt == 3 && loud() {
                        crate::kprintln!("[usbdev] start transfer on endpoint {ep} failed (status {s:#x}, {} tries)", attempt + 1);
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
            if loud() { crate::kprintln!("[usbdev] configuring endpoint {ep} failed (status {s:#x})"); }
            return false;
        }
        if let Err(s) = ep_cmd(ep, CMD_DEPXFERCFG, 1, 0, 0) {
            if loud() { crate::kprintln!("[usbdev] transfer resource for endpoint {ep} failed (status {s:#x})"); }
            return false;
        }
        w(DALEPENA, r(DALEPENA) | 1 << ep);
        true
    }

    fn configure(&mut self) {
        if ep_cmd(EP0_OUT, CMD_STARTNEWCONFIG | 2 << 16, 0, 0, 0).is_err() {
            if loud() { crate::kprintln!("[usbdev] start of the new configuration failed"); }
        }
        let ok = self.ep_config(EP_BULK_IN, 2, BULK_MPS, 0) && self.ep_config(EP_BULK_OUT, 2, BULK_MPS, 0);
        self.configured = ok;
        let mtp = self.ep_config(EP_MTP_IN, 2, BULK_MPS, 0) && self.ep_config(EP_MTP_OUT, 2, BULK_MPS, 0) && self.ep_config(EP_MTP_EVT, 3, 28, 5);
        if !mtp {
            crate::kprintln!("[usbdev] file transfer (MTP): its endpoints did not configure");
        }
        self.mtp_reset();
        self.tx_busy = false;
        self.rx_busy = false;
        if ok {
            crate::kprintln!("[usbdev] configured: bulk endpoints up");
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
        mtp_set(M_IN_DONE, mtp_get(M_IN_SEQ));
        mtp_set(M_RESETS, mtp_get(M_RESETS).wrapping_add(1));
    }

    /// Keep the file-transfer pipes going: a transfer from the computer whenever the service has taken the last one, one to it whenever the service filled the buffer.
    fn pump_mtp(&mut self) {
        let pa = super::MTP_AT.load(Relaxed);
        if pa == 0 || !self.configured {
            return;
        }
        if !self.mtp_out_busy && mtp_get(M_OUT_DONE) == mtp_get(M_OUT_SEQ) {
            let at = pa + 4096;
            crate::cache::invalidate(at, MTP_LEN as usize);
            self.mtp_trb(TRB_MOUT, at, MTP_LEN, true);
            self.mtp_out_busy = self.start(EP_MTP_OUT, TRB_MOUT);
        }
        if !self.mtp_in_busy && mtp_get(M_IN_SEQ) != mtp_get(M_IN_DONE) {
            core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
            let at = pa + 4096 + MTP_LEN as usize;
            let len = mtp_get(M_IN_LEN).min(MTP_LEN);
            crate::cache::clean(at, len as usize);
            self.mtp_zlp = mtp_get(M_IN_END) != 0 && len != 0 && len % BULK_MPS == 0;
            self.mtp_trb(TRB_MIN, at, len, false);
            self.mtp_in_busy = self.start(EP_MTP_IN, TRB_MIN);
        }
        if FILES_CHANGED.swap(false, Relaxed) {
            // StoreAdded / StoreRemoved of the one storage: an event container of 16 bytes
            let code: u16 = if FILES.load(Relaxed) { 0x4004 } else { 0x4005 };
            let mut ev = [0u8; 16];
            ev[0] = 16;
            ev[4] = 4;
            ev[6..8].copy_from_slice(&code.to_le_bytes());
            ev[12..16].copy_from_slice(&0x0001_0001u32.to_le_bytes());
            self.end(EP_MTP_EVT); // (one nobody took is dropped)
            self.put(EVT_BUF, &ev);
            self.clean(EVT_BUF, 16);
            self.mtp_trb(TRB_EVT, self.pa + EVT_BUF, 16, false);
            self.start(EP_MTP_EVT, TRB_EVT);
        }
    }

    /// Keep one transfer of the log going.
    fn pump(&mut self) {
        TX_IDLE.store(self.configured && !self.tx_busy, Relaxed);
        if !self.configured || self.tx_busy || !ALLOWED.load(Relaxed) {
            return;
        }
        let total = ramlog::total();
        if self.replay {
            self.replay = false;
            self.tx_cur = total.saturating_sub(ramlog::RING);
        }
        if self.tx_cur + ramlog::RING < total {
            self.tx_cur = total - ramlog::RING; // (the ring wrapped over what was not sent)
        }
        let n = (total - self.tx_cur).min(TX_CHUNK);
        if n == 0 {
            return;
        }
        for i in 0..n {
            // SAFETY: `i < 512` bytes into the page's TX buffer.
            unsafe { write_volatile(self.p(TX_BUF + i as usize), ramlog::byte_at(self.tx_cur + i)) };
        }
        self.trb(TRB_BIN, TX_BUF, n as u32, TRBCTL_NORMAL);
        self.tx_len = n;
        self.tx_busy = self.start(EP_BULK_IN, TRB_BIN);
        TX_IDLE.store(!self.tx_busy, Relaxed);
    }

    // ---- endpoint 0 ----------------------------------------------------------------------------------------------------------------------------

    fn data_in(&mut self, bytes: &[u8], want: usize) {
        let n = bytes.len().min(want).min(256);
        self.put(EP0_BUF, &bytes[..n]);
        self.stage = Stage::WantDataIn(n);
    }

    fn stall(&mut self) {
        crate::kprintln!("[usbdev] stall (request not supported)");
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
            crate::kprintln!("[usbdev] setup {:02x} {:02x} {:04x} {:02x}{:02x} {}", rt, rq, value, s[5], s[4], len);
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
                crate::kprintln!("[usbdev] port {} by the host", if self.open { "opened" } else { "closed" });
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
                        let at = super::MTP_AT.load(Relaxed) + 4096 + MTP_LEN as usize;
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
                    crate::cache::invalidate(super::MTP_AT.load(Relaxed) + 4096, MTP_LEN as usize);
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
                    if FORGET.swap(false, Relaxed) {
                        (self.rx_len, self.load_left, self.load_len) = (0, 0, 0);
                    }
                    // (USB control off: what came is not looked at)
                    let got = if ALLOWED.load(Relaxed) { got } else { 0 };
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
                        crate::kprintln!("[usbdev] {got} bytes from the host ({} so far)", self.rx_bytes);
                    }
                    self.arm_rx();
                }
                _ => {
                    if self.logged < 40 {
                        self.logged += 1;
                        crate::kprintln!("[usbdev] endpoint event {ev:#x} (endpoint {ep}, kind {kind})");
                    }
                }
            }
            return;
        }
        match (ev >> 8) & 0xF {
            0 => {
                crate::kprintln!("[usbdev] host disconnected");
                self.reset_state();
            }
            1 => {
                crate::kprintln!("[usbdev] bus reset");
                self.reset_seen = true;
                self.reset_state();
                w(DCFG, r(DCFG) & !DCFG_DEVADDR_MASK);
                self.end(EP0_OUT);
                self.end(EP0_IN);
                self.arm_setup();
            }
            2 => {
                let speed = r(usb::DSTS) & 7;
                crate::kprintln!("[usbdev] connected, speed code {speed} ({})", if speed == SPEED_HIGH { "high speed" } else { "not high speed" });
            }
            3 => {
                if self.logged < 40 {
                    self.logged += 1;
                    crate::kprintln!("[usbdev] link state {:#x}", (ev >> 16) & 0xF);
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
                crate::kprintln!("[usbdev] command: bootloader");
                super::reboot_bootloader();
            } else if line.ends_with(b"reboot") {
                crate::kprintln!("[usbdev] command: reboot");
                super::warm_reset();
            } else if line.ends_with(b"wedge") {
                crate::kprintln!("[usbdev] command: wedge (a test: the port goes deaf, the watchdog is to bring it back)");
                WEDGE.store(true, Relaxed);
            } else if let Some((kind, x, y)) = parse_touch(line) {
                inject_touch(kind, x, y);
            } else if let Some(n) = parse_load(line) {
                self.begin_load(n);
            } else if !line.is_empty() {
                crate::kprintln!("[usbdev] unknown command ({} bytes); known: reboot, bootloader, load <bytes>, touch d|m|u|D|M|U <x> <y>", line.len());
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
        let pa = super::STAGE_AT.load(core::sync::atomic::Ordering::Relaxed);
        if pa == 0 {
            crate::kprintln!("[usbdev] load: this build has no staging buffer (FAJITA_MODEM_LOAD, FAJITA_USB_PUSH)");
        } else if n == 0 || n > ((super::LOAD_PAGES - 1) * 4096) as u64 {
            crate::kprintln!("[usbdev] load: {n} bytes do not fit the staging buffer ({} bytes)", (super::LOAD_PAGES - 1) * 4096);
        } else {
            self.load_left = n;
            self.load_len = n;
            self.load_crc = !0;
            Self::stage_header(pa, 0, n, 0);
            crate::kprintln!("[usbdev] load: expecting {n} bytes");
        }
    }

    /// Write the header words of the staging buffer (the state word last) and write them back to memory.
    fn stage_header(pa: usize, state: u32, len: u64, crc: u32) {
        let h = crate::frame::phys::va(pa) as *mut u32;
        // SAFETY: the first page of the staging buffer (kernel owned, 4096 bytes, aligned); volatile 32-bit writes.
        unsafe {
            write_volatile(h.add(0), LOAD_MAGIC);
            write_volatile(h.add(2), len as u32);
            write_volatile(h.add(3), (len >> 32) as u32);
            write_volatile(h.add(4), crc);
            if state == 1 {
                write_volatile(h.add(5), read_volatile(h.add(5)).wrapping_add(1));
            }
            write_volatile(h.add(1), state);
        }
        crate::cache::clean(pa, 64);
    }

    /// Raw bytes of a `load`: copied after the header page, and into the CRC.
    fn sink(&mut self, data: &[u8]) {
        let pa = super::STAGE_AT.load(core::sync::atomic::Ordering::Relaxed);
        let done = self.load_len - self.load_left;
        // SAFETY: `done + data.len()` stays below the length checked against the buffer in `begin_load`; the buffer is kernel owned memory in the direct map.
        unsafe { core::ptr::copy_nonoverlapping(data.as_ptr(), (crate::frame::phys::va(pa + 4096) + done as usize) as *mut u8, data.len()) };
        let mut c = self.load_crc;
        for &b in data {
            c = CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8);
        }
        self.load_crc = c;
        self.load_left -= data.len() as u64;
        if self.load_left == 0 {
            let crc = !c;
            crate::cache::clean(pa + 4096, self.load_len as usize); // (the modem task maps the buffer: what it reads must be in memory)
            Self::stage_header(pa, 1, self.load_len, crc);
            crate::kprintln!("[usbdev] load: {} bytes received, CRC-32 {crc:08x}", self.load_len);
            self.load_len = 0;
        }
    }

    /// Take the device off the bus and build the controller up again, as at boot: the computer sees it unplugged and plugged in, and starts over even if it had given up.
    /// What `start` set up outside the controller's core (power, clocks, the PHY, the SMMU, the wrapper's registers) stays.
    fn restart(&mut self) -> bool {
        self.reset_state();
        self.end(EP0_OUT);
        self.end(EP0_IN);
        let dctl = usb::DCTL;
        w(dctl, r(dctl) & !usb::DCTL_RUN_STOP);
        // (the controller does not halt while events wait to be taken)
        let halted = usb::wait(|| {
            w(GEVNTCOUNT, r(GEVNTCOUNT) & 0xFFFC);
            r(usb::DSTS) & usb::DSTS_DEVCTRLHLT != 0
        });
        delay_us(5000);
        w(dctl, usb::DCTL_CSFTRST);
        let reset = usb::wait(|| r(dctl) & usb::DCTL_CSFTRST == 0);
        let gctl = usb::GCTL;
        w(gctl, (r(gctl) & !usb::GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAP_DEVICE);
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
        w(dctl, r(dctl) | usb::DCTL_RUN_STOP);
        halted && reset && usb::wait(|| r(usb::DSTS) & usb::DSTS_DEVCTRLHLT == 0)
    }

    fn reset_state(&mut self) {
        if self.load_left > 0 {
            crate::kprintln!("[usbdev] load: the bus was reset with {} bytes still to come", self.load_left);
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
}

/// Mark the staging buffer at `pa` as holding `len` bytes after its header page, as a finished `load` does (the modem image the boot image carries).
pub fn publish_loaded(pa: usize, len: usize) {
    // SAFETY: the caller filled `len` bytes after the header page of its buffer; the kernel's direct map.
    let data = unsafe { core::slice::from_raw_parts(crate::frame::phys::va(pa + 4096) as *const u8, len) };
    let crc = !data.iter().fold(!0u32, |c, &b| CRC[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8));
    crate::cache::clean(pa + 4096, len);
    Gadget::stage_header(pa, 1, len as u64, crc);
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

/// Put one finger entry into the page the input task reads (`platform::OBJ_INJECT`).
fn inject_touch(kind: u32, x: u32, y: u32) {
    let pa = super::INJECT_AT.load(core::sync::atomic::Ordering::Relaxed);
    if pa == 0 {
        crate::kprintln!("[usbdev] touch: not in this build (FAJITA_TOUCH_INJECT)");
        return;
    }
    let page = crate::frame::phys::va(pa) as *mut u32;
    // SAFETY: the page is kernel owned memory in the direct map, 1024 words; the entries stay below word 4 + 4 * 60.
    unsafe {
        let n = core::ptr::read_volatile(page);
        let e = page.add(4 + 4 * (n as usize % 60));
        core::ptr::write_volatile(e, kind);
        core::ptr::write_volatile(e.add(1), x);
        core::ptr::write_volatile(e.add(2), y);
        core::ptr::write_volatile(e.add(3), n);
        crate::cache::clean(pa, 4096);
        core::ptr::write_volatile(page, n.wrapping_add(1));
        crate::cache::clean(pa, 64);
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

/// A line of the controller's state for the log: DCTL, DSTS, GSTS, the event count, the bus-error address and DCFG.
fn diag() -> alloc_free::Line {
    alloc_free::Line([r(usb::DCTL), r(usb::DSTS), r(0xC118), r(GEVNTCOUNT), r(0xC130), r(0xC134), r(DCFG)])
}

mod alloc_free {
    pub struct Line(pub [u32; 7]);
    impl core::fmt::Display for Line {
        fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
            let v = &self.0;
            write!(f, "DCTL {:#x} DSTS {:#x} GSTS {:#x} EVCOUNT {:#x} BUSERRADDR {:#x}:{:#x} DCFG {:#x}", v[0], v[1], v[2], v[3], v[5], v[4], v[6])
        }
    }
}

/// The SMMU's fault state: global fault status and syndromes, and the controller's context bank's fault status, syndrome and address.
fn smmu_diag() {
    let idr1 = usb::r(SMMU + 0x24);
    let pages = 1usize << (((idr1 >> 28) & 7) + 1);
    let bank = BANK.load(core::sync::atomic::Ordering::Relaxed);
    crate::kprintln!(
        "[usbdev] SMMU faults: GFSR {:#x} GFSYNR0 {:#x} 1 {:#x} 2 {:#x}; bank {bank}: FSR {:#x} FSYNR0 {:#x} FAR {:#x}",
        usb::r(SMMU + 0x48),
        usb::r(SMMU + 0x50),
        usb::r(SMMU + 0x54),
        usb::r(SMMU + 0x58),
        usb::r(cb(bank, 0x58, pages)),
        usb::r(cb(bank, 0x68, pages)),
        usb::r(cb(bank, 0x60, pages)),
    );
}

static BANK: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(3);

/// Start the controller as a device. `Err` says which step failed.
pub fn start() -> Result<(), &'static str> {
    let id = usb::power_on()?;
    crate::kprintln!("[usbdev] DWC3 {id:#x}: powered");
    qusb2_init()?;
    if r(usb::DCTL) & usb::DCTL_RUN_STOP != 0 {
        w(usb::DCTL, r(usb::DCTL) & !usb::DCTL_RUN_STOP);
        if !usb::wait(|| r(usb::DSTS) & usb::DSTS_DEVCTRLHLT != 0) {
            return Err("the controller did not halt");
        }
    }
    usb::w(usb::QSCRATCH + usb::HS_PHY_CTRL, usb::r(usb::QSCRATCH + usb::HS_PHY_CTRL) | usb::UTMI_OTG_VBUS_VALID | usb::SW_SESSVLD_SEL);
    usb::w(usb::QSCRATCH + usb::SS_PHY_CTRL, usb::r(usb::QSCRATCH + usb::SS_PHY_CTRL) | usb::LANE0_PWR_PRESENT);
    let dctl = usb::DCTL;
    w(dctl, usb::DCTL_CSFTRST);
    if !usb::wait(|| r(dctl) & usb::DCTL_CSFTRST == 0) {
        return Err("the core soft reset did not finish");
    }
    let gctl = usb::GCTL;
    w(gctl, (r(gctl) & !usb::GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAP_DEVICE);
    crate::kprintln!("[usbdev] reset, device mode");
    // The port has no SuperSpeed PHY set up (the OnePlus trees use it as USB 2 only): the core runs on the UTMI clock instead of the PIPE clock
    // (`dwc3_qcom_select_utmi_clk` in dwc3-qcom.c: QSCRATCH GENERAL_CFG, disable the PIPE/UTMI clock, select UTMI and a software PHY status, enable again), and
    // neither PHY may be suspended, or the core's commands never finish.
    const GENERAL_CFG: usize = 0x08;
    let gc = usb::QSCRATCH + GENERAL_CFG;
    crate::kprintln!("[usbdev] GENERAL_CFG {:#x}, GUSB2PHYCFG {:#x}, GUSB3PIPECTL {:#x}, GSTS {:#x}, DSTS {:#x}", usb::r(gc), r(0xC200), r(0xC2C0), r(0xC118), r(usb::DSTS));
    usb::w(gc, usb::r(gc) | 1 << 8);
    delay_us(200);
    usb::w(gc, usb::r(gc) | 1 << 0 | 1 << 3);
    delay_us(200);
    usb::w(gc, usb::r(gc) & !(1 << 8));
    w(0xC200, r(0xC200) & !(1 << 6 | 1 << 31)); // GUSB2PHYCFG: not suspended, not in reset
    w(0xC2C0, r(0xC2C0) & !(1 << 17 | 1 << 31)); // GUSB3PIPECTL: the same
    delay_us(1000);
    crate::kprintln!("[usbdev] now GENERAL_CFG {:#x}, GUSB2PHYCFG {:#x}, GUSB3PIPECTL {:#x}", usb::r(gc), r(0xC200), r(0xC2C0));
    let pa = crate::mem::alloc_contig(1, crate::mem::OWNER_KERNEL).ok_or("no memory for the controller's DMA page")?;
    let va = crate::frame::phys::va(pa);
    for i in 0..4096 / 8 {
        // SAFETY: the page just allocated (4096 bytes, kernel owned); aligned 64-bit volatile writes through the direct map.
        unsafe { write_volatile((va + 8 * i) as *mut u64, 0) };
    }
    crate::cache::clean(pa, 4096);
    smmu_bypass()?;
    // SAFETY: nothing polls before this returns; see `g`.
    unsafe {
        *core::ptr::addr_of_mut!(G) = Some(Gadget {
            pa,
            va,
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
        })
    };
    let gd = g().ok_or("no gadget")?;
    w(GEVNTADRLO, (pa + EVT) as u32);
    w(GEVNTADRHI, ((pa + EVT) >> 32) as u32);
    w(GEVNTSIZ, EVT_BYTES as u32 | EVNTINTRMASK);
    w(GEVNTCOUNT, 0);
    w(DCFG, (r(DCFG) & !(DCFG_DEVADDR_MASK | DCFG_SPEED_MASK)) | SPEED_HIGH);
    crate::kprintln!("[usbdev] event buffer at {pa:#x}");
    if ep_cmd(EP0_OUT, CMD_STARTNEWCONFIG, 0, 0, 0).is_err() {
        return Err("start of the first configuration failed");
    }
    if !gd.ep_config(EP0_OUT, 0, 64, 0) || !gd.ep_config(EP0_IN, 0, 64, 0) {
        return Err("endpoint 0 did not configure");
    }
    w(DEVTEN, 0b1111);
    gd.arm_setup();
    w(dctl, r(dctl) | usb::DCTL_RUN_STOP);
    let started = usb::wait(|| r(usb::DSTS) & usb::DSTS_DEVCTRLHLT == 0);
    crate::kprintln!("[usbdev] run/stop set, controller {} ({})", if started { "running" } else { "still halted" }, diag());
    smmu_diag();
    crate::kprintln!("[usbdev] running: the host should see 1209:0001 \"Metallium-OS serial log\"");
    UP.store(true, Relaxed);
    Ok(())
}

/// Look at the controller once: handle the events it has queued and keep the log going. Cheap when nothing happened.
pub fn poll() {
    let Some(gd) = g() else { return };
    let mut n = (r(GEVNTCOUNT) & 0xFFFC) as usize;
    if n != 0 {
        gd.invalidate(EVT, EVT_BYTES);
    }
    while n >= 4 {
        // SAFETY: `ev_pos` stays below the event buffer's 256 bytes inside the DMA page; aligned 32-bit volatile read after the invalidate above.
        let ev = unsafe { read_volatile((gd.va + EVT + gd.ev_pos) as *const u32) };
        gd.ev_pos = (gd.ev_pos + 4) % EVT_BYTES;
        w(GEVNTCOUNT, 4);
        n -= 4;
        gd.event(ev);
    }
    gd.pump();
    gd.pump_mtp();
}

/// From now on the controller's own interrupt drives it: events interrupt (SPI 133, routed to core 0), and a new line of log asks for one (`kick`). Until this is called the
/// gadget only moves when `poll` is called.
pub fn enable_irq() {
    if !UP.load(Relaxed) {
        return;
    }
    crate::gic::configure_spi(usb::IRQ_ID);
    crate::gic::enable(usb::IRQ_ID);
    w(GEVNTSIZ, EVT_BYTES as u32); // (the interrupt is no longer masked)
    LIVE.store(true, Relaxed);
}

/// The watchdog, from core 0's jiffy tick. Every tenth of a second: look at the controller, in case an interrupt was lost. Every second: count how long the computer
/// has not had the device configured, and past the limit build the port again ([`Gadget::restart`]), so a failed or abandoned enumeration never needs a reboot.
pub fn tick() {
    let n = TICKS.fetch_add(1, Relaxed).wrapping_add(1);
    if n % 10 != 0 || !LIVE.load(Relaxed) || BUSY.swap(true, Relaxed) {
        return;
    }
    poll();
    if let Some(gd) = g() {
        if WEDGE.swap(false, Relaxed) {
            gd.reset_state();
            gd.end(EP0_OUT);
            gd.end(EP0_IN);
            w(usb::DCTL, r(usb::DCTL) & !usb::DCTL_RUN_STOP);
            gd.reset_seen = true;
        }
        if n % 100 == 0 {
            if gd.configured {
                UNCONFIGURED.store(0, Relaxed);
            } else {
                let secs = UNCONFIGURED.fetch_add(1, Relaxed) + 1;
                if secs >= if gd.reset_seen { RETRY_SECS } else { QUIET_SECS } {
                    UNCONFIGURED.store(0, Relaxed);
                    // (said, with what it looked like, only when a computer was there: it is what tells why it failed)
                    let seen = gd.reset_seen;
                    if seen {
                        crate::kprintln!("[usbdev] not configured after {secs} s (DSTS {:#x}, DCTL {:#x}, events waiting {}, setup armed {}): connecting again", r(usb::DSTS), r(usb::DCTL), r(GEVNTCOUNT) & 0xFFFC, gd.active[EP0_OUT]);
                    }
                    if !gd.restart() && loud() {
                        crate::kprintln!("[usbdev] the controller did not come back cleanly; trying again later");
                    }
                }
            }
        }
    }
    BUSY.store(false, Relaxed);
}

/// The interrupt: look at the controller (skipped if another core is already doing so; the line stays raised until the events are taken).
pub fn irq() {
    KICKED.store(false, Relaxed);
    if UP.load(Relaxed) && !BUSY.swap(true, Relaxed) {
        poll();
        BUSY.store(false, Relaxed);
    }
}

/// A line of log was written: if the log stream is waiting for something to send, raise the interrupt line from software, so the transfer is started from the interrupt handler
/// (the console's own context takes no part in USB).
pub fn kick() {
    if UP.load(Relaxed) && TX_IDLE.load(Relaxed) && !KICKED.swap(true, Relaxed) {
        let id = usb::IRQ_ID as usize;
        let d = super::gicv3::GICD.load(Relaxed);
        // SAFETY: GICD_ISPENDR for the controller's SPI, in the distributor the platform mapped at `GICD`; setting a pending bit is what a software kick is.
        unsafe { write_volatile((d + 0x200 + 4 * (id / 32)) as *mut u32, 1 << (id % 32)) };
    }
}

/// At boot: poll until a host has configured the device, so it is enumerated before the interrupt can be taken (user programs start later: the host would give up on a device that
/// does not answer). Stops early when no host has reset the bus after 2 s (nothing is plugged in) and after 10 s at the latest.
/// Error messages: the first few, then one in 512, so a transfer that fails again and again does not fill the log (and, through it, the link).
static ERRS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
fn loud() -> bool {
    let n = ERRS.fetch_add(1, Relaxed);
    n < 8 || n % 512 == 0
}

pub fn wait_for_host() {
    let start = now_us();
    let mut configured_at = 0;
    loop {
        poll();
        let Some(gd) = g() else { return };
        let now = now_us();
        let waited = now - start;
        if gd.configured && configured_at == 0 {
            configured_at = now;
        }
        // No cable (the host never reset the bus): give up after a second. Otherwise leave a moment after the host configured the device: what it asks next (the line
        // coding, the port being opened) is answered from the interrupt once the user tasks run, a second or so later, well inside the host's timeouts, and the log is
        // replayed whenever the port is opened, so nothing is missed. 5 s caps a host that never finishes.
        if (!gd.reset_seen && waited > 1_000_000) || waited > 5_000_000 || (configured_at != 0 && now - configured_at > 300_000) {
            return;
        }
    }
}

/// For the first runs: poll for `secs` seconds (the boot waits here), so the host can be seen to enumerate it without anything else running.
pub fn run_blocking(secs: u64) {
    let end = now_us() + secs * 1_000_000;
    let mut last = 0;
    while now_us() < end {
        poll();
        let s = now_us() / 1_000_000;
        if s != last && s % 10 == 0 {
            last = s;
            if let Some(gd) = g() {
                crate::kprintln!("[usbdev] alive: configured {}, open {}, sent {} of {} log bytes; {}", gd.configured, gd.open, gd.tx_cur, ramlog::total(), diag());
                smmu_diag();
            }
        }
    }
}

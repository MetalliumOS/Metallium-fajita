// SPDX-License-Identifier: GPL-2.0-only
//! The audio DSP's side of the shared memory, as the apps processor sees it, for the audio service (`../audiod.rs`): the shared-memory partition the kernel maps (the
//! apps' private partition with the DSP, host 2), the hardware mutex that guards allocation in it, SMP2P (the DSP's "I am up" handshake) and GLINK (the channels
//! the DSP opens), with APR (the audio services' packets) on top. Linux `drivers/soc/qcom/smem.c`, `smp2p.c`, `qcom_glink_native.c`, `qcom_glink_smem.c`,
//! `drivers/soc/qcom/apr.c`, `sound/soc/qcom/qdsp6/q6core.c`.
use crate::*;
use core::sync::atomic::{AtomicUsize, Ordering::Relaxed};

/// Where the kernel's objects are mapped (set by `map`): the partition, the mailbox page and the mutex page.
static SMEM_VA: AtomicUsize = AtomicUsize::new(0);
static MAILBOX_VA: AtomicUsize = AtomicUsize::new(0);
static MUTEX_VA: AtomicUsize = AtomicUsize::new(0);
const SMEM_PART_PA: u64 = 0x8600_0000 + 0x1AF000;
const SMEM_PART_LEN: u64 = 0x30000;

pub fn map(smem: usize, mailbox: usize, mutex: usize) {
    SMEM_VA.store(smem, Relaxed);
    MAILBOX_VA.store(mailbox, Relaxed);
    MUTEX_VA.store(mutex, Relaxed);
}

pub fn micros() -> u64 {
    svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
}

/// The address in this task of the physical address `pa` (inside one of the three mapped objects; anything else is a bug and stops the service).
fn low_ptr(pa: u64) -> usize {
    if (SMEM_PART_PA..SMEM_PART_PA + SMEM_PART_LEN).contains(&pa) {
        SMEM_VA.load(Relaxed) + (pa - SMEM_PART_PA) as usize
    } else if (MAILBOX & !0xFFF..(MAILBOX & !0xFFF) + 0x1000).contains(&pa) {
        MAILBOX_VA.load(Relaxed) + (pa & 0xFFF) as usize
    } else if (MUTEX_SMEM & !0xFFF..(MUTEX_SMEM & !0xFFF) + 0x1000).contains(&pa) {
        MUTEX_VA.load(Relaxed) + (pa & 0xFFF) as usize
    } else {
        println!("[audio] address {pa:#x} is outside the service's windows");
        exit(2)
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

// ---- SMP2P (Linux `drivers/soc/qcom/smp2p.c`) ----------------------------------------------------------------------------------------------
//
// Two shared-memory items per remote processor, each a header and 16 (name, value) entries: the remote's (item 443 for the audio DSP) and ours (item 429, which we
// allocate in the partition and mark valid with `version = 1`). A write of bit 10 to the mailbox at 0x1799_000C (APCS "apss shared", channel 10, offset 12 for
// the SDM845) tells the DSP to look. Allocating in a partition both sides use takes the shared-memory hardware lock (TCSR mutex 3: write our id 1, read it back).
const SMEM_BASE: u64 = 0x8600_0000;
const SMEM_PART_ADSP: usize = 0x1AF000;
const SMP2P_IN: usize = 443;
const SMP2P_OUT: usize = 429;
const MAILBOX: u64 = 0x1799_000C;
const MUTEX_SMEM: u64 = 0x01F4_0000 + 3 * 0x1000;

fn rd(pa: u64) -> u32 {
    // SAFETY: a word in the shared-memory carve-out or a device register, in the device window, aligned.
    unsafe { core::ptr::read_volatile(low_ptr(pa) as *const u32) }
}

fn wr(pa: u64, v: u32) {
    // SAFETY: as `rd`.
    unsafe { core::ptr::write_volatile(low_ptr(pa) as *mut u32, v) }
}

fn mutex_lock() -> bool {
    for _ in 0..1_000_000 {
        wr(MUTEX_SMEM, 1);
        if rd(MUTEX_SMEM) == 1 {
            return true;
        }
    }
    false
}

fn mutex_unlock() {
    wr(MUTEX_SMEM, 0);
}

/// The data address (physical) of `item` in the partition, if allocated.
pub fn find_item(item: usize) -> Option<u64> {
    let part = SMEM_BASE + SMEM_PART_ADSP as u64;
    let free = rd(part + 12) as u64;
    let mut p = 32u64;
    while p + 16 <= free {
        let w0 = rd(part + p);
        if w0 as u16 != 0xA5A5 {
            return None;
        }
        let (size, pads) = (rd(part + p + 4) as u64, rd(part + p + 8));
        if (w0 >> 16) as usize == item {
            return Some(part + p + 16 + (pads >> 16) as u64);
        }
        p += 16 + (pads >> 16) as u64 + size;
    }
    None
}

pub fn alloc_item(item: usize, size: u64) -> Result<u64, &'static str> {
    if !mutex_lock() {
        return Err("could not take the shared-memory lock");
    }
    let part = SMEM_BASE + SMEM_PART_ADSP as u64;
    let r = (|| {
        if let Some(a) = find_item(item) {
            return Ok(a);
        }
        let free = rd(part + 12) as u64;
        let cached = rd(part + 16) as u64;
        let asize = (size + 7) & !7;
        if free + 16 + asize > cached {
            return Err("the partition is full");
        }
        let hdr = part + free;
        wr(hdr, 0xA5A5 | (item as u32) << 16);
        wr(hdr + 4, asize as u32);
        wr(hdr + 8, (asize - size) as u32); // padding_data (low half), padding_hdr 0
        wr(hdr + 12, 0);
        wr(part + 12, (free + 16 + asize) as u32); // after the header: the remote may read the list without the lock
        Ok(hdr + 16)
    })();
    mutex_unlock();
    r
}

// ---- GLINK over shared memory (Linux `drivers/rpmsg/qcom_glink_smem.c`, `qcom_glink_native.c`) -----------------------------------------------------
//
// Item 478 (32 bytes, the DSP allocates it): [0] our TX tail, [1] our TX head, [2] our RX tail, [3] our RX head (the DSP's). Item 479 (we allocate it, 16 KiB) is the
// FIFO we send in, item 480 (the DSP's, 16 KiB) the one we read. A message is an 8-byte header (cmd u16, param1 u16, param2 u32) and its payload, padded to 8 bytes;
// the mailbox bit 8 tells the DSP to look. This first version only talks enough to see what the DSP offers: it answers the version exchange, acknowledges and
// mirrors a channel the DSP opens, and logs everything else.
const GLINK_DESC: usize = 478;
const GLINK_TX: usize = 479;
const GLINK_RX: usize = 480;
const FIFO_LEN: u32 = 0x4000;
const GLINK_FEATURES: u32 = 1; // GLINK_FEATURE_INTENT_REUSE

pub struct Glink {
    desc: u64,
    tx: u64,
    rx: u64,
}

impl Glink {
    fn avail(&self) -> u32 {
        let (head, tail) = (rd(self.desc + 12), rd(self.desc + 8));
        if head < tail { FIFO_LEN - tail + head } else { head - tail }
    }

    fn peek(&self, out: &mut [u8], offset: u32) {
        let mut at = rd(self.desc + 8) + offset;
        for b in out.iter_mut() {
            if at >= FIFO_LEN {
                at -= FIFO_LEN;
            }
            // SAFETY: inside the 16 KiB receive FIFO (the offsets are taken modulo its length), device window, byte access.
            *b = unsafe { core::ptr::read_volatile(low_ptr(self.rx + at as u64) as *const u8) };
            at += 1;
        }
    }

    fn advance(&self, n: u32) {
        let mut tail = rd(self.desc + 8) + n;
        if tail >= FIFO_LEN {
            tail -= FIFO_LEN;
        }
        wr(self.desc + 8, tail);
    }

    fn send(&self, hdr: [u8; 8], data: &[u8]) {
        let mut head = rd(self.desc + 4);
        for &b in hdr.iter().chain(data) {
            // SAFETY: inside the 16 KiB transmit FIFO we allocated, device window, byte access; the DSP's read side is limited by the head word written last.
            unsafe { core::ptr::write_volatile(low_ptr(self.tx + head as u64) as *mut u8, b) };
            head += 1;
            if head >= FIFO_LEN {
                head -= FIFO_LEN;
            }
        }
        head = (head + 7) & !7;
        if head >= FIFO_LEN {
            head -= FIFO_LEN;
        }
        wr(self.desc + 4, head);
        wr(MAILBOX, 1 << 8);
    }

    fn cmd(&self, cmd: u16, p1: u16, p2: u32, data: &[u8]) {
        let mut h = [0u8; 8];
        h[..2].copy_from_slice(&cmd.to_le_bytes());
        h[2..4].copy_from_slice(&p1.to_le_bytes());
        h[4..].copy_from_slice(&p2.to_le_bytes());
        self.send(h, data);
    }
}

fn cmd_name(c: u16) -> &'static str {
    match c {
        0 => "VERSION", 1 => "VERSION_ACK", 2 => "OPEN", 3 => "CLOSE", 4 => "OPEN_ACK", 5 => "INTENT", 6 => "RX_DONE", 7 => "RX_INTENT_REQ",
        8 => "RX_INTENT_REQ_ACK", 9 => "TX_DATA", 11 => "CLOSE_ACK", 12 => "TX_DATA_CONT", 13 => "READ_NOTIF", 14 => "RX_DONE_W_REUSE", 15 => "SIGNALS",
        _ => "?",
    }
}

pub const APR_BASIC_RSP_RESULT: u32 = 0x0001_10E8;
pub const SVC_CORE: u8 = 3;
pub const SVC_AFE: u8 = 4;

#[derive(Clone, Copy, Default)]
pub struct Reply {
    pub opcode: u32,
    /// The first four words of the payload (for a basic result: the command acknowledged and its status).
    pub p: [u32; 4],
}

/// One GLINK session with the DSP: the channels it opened, the intents it gave us for the APR channel, and the last APR result.
pub struct Session {
    g: Glink,
    pub next_lcid: u16,
    pub lcid_of: [u16; 16],
    pub apr: Option<(u16, u16)>, // (our id, their id) of apr_audio_svc
    pub apr_open: bool,
    pub intents: [u32; 64], // intents of the DSP we may send into (a stack)
    pub n_intents: usize,
    pub next_iid: u32,
    pub last_req: u64,
    pub replies: [Reply; 8], // APR packets received and not yet looked at (oldest first)
    pub n_replies: usize,
    /// Destination port of the next APR packet when it differs from the source port (taken once).
    pub dport: Option<u16>,
    pub verbose: bool,
}

impl Session {
    /// Handle one message from the DSP if there is one. Returns whether there was.
    pub fn poll(&mut self) -> bool {
        let g = &self.g;
        let n = g.avail();
        if n < 8 {
            return false;
        }
        let mut h = [0u8; 8];
        g.peek(&mut h, 0);
        let (c, p1, p2) = (u16::from_le_bytes([h[0], h[1]]), u16::from_le_bytes([h[2], h[3]]), u32::from_le_bytes([h[4], h[5], h[6], h[7]]));
        let mut used = 8u32;
        match c {
            0 => {
                println!("[glink] rx VERSION {p1} features {p2:#x}");
                g.cmd(1, 1, GLINK_FEATURES & p2, &[]);
            }
            1 => println!("[glink] rx VERSION_ACK {p1} features {p2:#x}"),
            2 => {
                let len = p2 as usize; // name length incl. NUL
                let l = len.min(32);
                if n < 8 + ((len as u32 + 7) & !7) {
                    return false;
                }
                let mut name = [0u8; 32];
                g.peek(&mut name[..l], 8);
                let nm = core::str::from_utf8(&name[..l.saturating_sub(1)]).unwrap_or("?");
                if self.verbose {
                    println!("[glink] rx OPEN rcid {p1} \"{nm}\"");
                }
                used = 8 + ((len as u32 + 7) & !7);
                if (p1 as usize) < 16 {
                    self.lcid_of[p1 as usize] = self.next_lcid;
                }
                if nm == "apr_audio_svc" {
                    self.apr = Some((self.next_lcid, p1));
                }
                g.cmd(4, p1, 0, &[]); // OPEN_ACK for their id
                g.cmd(2, self.next_lcid, len as u32, &name[..(len + 7) & !7]); // and our own OPEN of the same name
                self.next_lcid += 1;
            }
            4 => {
                if self.verbose {
                    println!("[glink] rx OPEN_ACK lcid {p1}");
                }
                if self.apr.is_some_and(|(l, _)| l == p1) {
                    self.apr_open = true;
                    for _ in 0..4 {
                        // our receive intents: four buffers of 1024 bytes the DSP may send into
                        let mut d = [0u8; 8];
                        d[..4].copy_from_slice(&1024u32.to_le_bytes());
                        d[4..].copy_from_slice(&self.next_iid.to_le_bytes());
                        g.cmd(5, p1, 1, &d);
                        self.next_iid += 1;
                    }
                }
            }
            5 => {
                let mut w = [0u8; 8];
                g.peek(&mut w, 8);
                let iid = u32::from_le_bytes([w[4], w[5], w[6], w[7]]);
                if self.apr.is_some_and(|(_, r)| r == p1) && self.n_intents < self.intents.len() {
                    self.intents[self.n_intents] = iid;
                    self.n_intents += 1;
                }
                used = 8 + 8 * p2.max(1);
            }
            6 | 14 => {
                // the DSP is done with an intent of its that we sent into (14: it may be used again)
                if c == 14 && self.apr.is_some_and(|(_, r)| r == p1) && self.n_intents < self.intents.len() {
                    self.intents[self.n_intents] = p2;
                    self.n_intents += 1;
                }
            }
            9 | 12 => {
                let mut w = [0u8; 8];
                g.peek(&mut w, 8);
                let chunk = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                let mut buf = [0u8; 64];
                let l = (chunk as usize).min(64);
                g.peek(&mut buf[..l], 16);
                if self.apr.is_some_and(|(_, r)| r == p1) && l >= 20 {
                    // the DSP's header is longer than ours (hdr_field's size nibble counts 4-byte words: 8 = 32 bytes); the opcode stays at offset 16
                    let hdr = (((buf[0] >> 4) & 0xF) as usize * 4).max(20);
                    let opcode = u32::from_le_bytes([buf[16], buf[17], buf[18], buf[19]]);
                    println!("[apr] rx service {} opcode {opcode:#x}, {chunk} bytes, header {hdr}: {:02x?}", buf[4], &buf[hdr.min(l)..l.min(hdr + 24)]);
                    let mut r = Reply { opcode, p: [0; 4] };
                    for (i, w) in r.p.iter_mut().enumerate() {
                        let at = hdr + 4 * i;
                        if at + 4 <= l {
                            *w = u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]]);
                        }
                    }
                    if self.n_replies == self.replies.len() {
                        self.replies.copy_within(1.., 0);
                        self.n_replies -= 1;
                    }
                    self.replies[self.n_replies] = r;
                    self.n_replies += 1;
                } else {
                    println!("[glink] rx {} cid {p1} intent {p2} chunk {chunk}", cmd_name(c));
                }
                if (p1 as usize) < 16 && self.lcid_of[p1 as usize] != 0 {
                    g.cmd(14, self.lcid_of[p1 as usize], p2, &[]); // RX_DONE_W_REUSE: the intent can be used again (a plain RX_DONE frees it: four messages later the DSP has none left)
                }
                used = 16 + chunk;
            }
            7 => {
                // RX_INTENT_REQ: the DSP wants a receive buffer from us; refused (RX_INTENT_REQ_ACK, not granted)
                if (p1 as usize) < 16 && self.lcid_of[p1 as usize] != 0 {
                    g.cmd(8, self.lcid_of[p1 as usize], 0, &[]);
                }
            }
            8 | 5 | 15 | 13 => {
                if self.verbose {
                    println!("[glink] rx {} {p1} {p2:#x}", cmd_name(c));
                }
            }
            _ => println!("[glink] rx {} ({c}) {p1} {p2:#x}", cmd_name(c)),
        }
        g.advance((used + 7) & !7);
        true
    }

    /// Pump the channel for `ms` milliseconds or until `done` says so.
    pub fn run_until(&mut self, ms: u64, mut done: impl FnMut(&Session) -> bool) -> bool {
        let t = micros();
        while micros() - t < ms * 1000 {
            if self.poll() {
                continue;
            }
            if done(self) {
                return true;
            }
            sleep_us(100);
        }
        done(self)
    }

    /// Send one APR packet to `svc` (header with `port` as source and destination port and `token`, then `payload`) in one of the DSP's intents (asking for more when
    /// none is left) and wait up to `ms` for the answer: a packet with opcode `expect`, or the basic result of `opcode`. Other packets (events) that arrive meanwhile are
    /// logged and dropped. For a basic result the reply is that packet (p[0] the command, p[1] the status).
    pub fn apr_send(&mut self, svc: u8, port: u16, token: u32, opcode: u32, payload: &[u8]) -> Result<(), &'static str> {
        let Some((lcid, _)) = self.apr else { return Err("no APR channel") };
        let mut tries = 0;
        while self.n_intents == 0 {
            if tries > 20 {
                return Err("the DSP gave no intent");
            }
            tries += 1;
            self.g.cmd(7, lcid, 128, &[]);
            self.run_until(100, |s| s.n_intents > 0);
        }
        // the oldest intent first (a queue: a returned one goes to the back)
        let iid = self.intents[0];
        self.intents.copy_within(1..self.n_intents, 0);
        self.n_intents -= 1;
        let total = 20 + payload.len();
        if total > 120 {
            return Err("packet too long for an intent");
        }
        let mut d = [0u8; 8 + 128];
        d[..4].copy_from_slice(&(total as u32).to_le_bytes()); // chunk size
        // (left size 0)
        let p = &mut d[8..8 + total];
        p[..2].copy_from_slice(&0x0250u16.to_le_bytes());
        p[2..4].copy_from_slice(&(total as u16).to_le_bytes());
        p[4] = svc;
        p[5] = 5; // apps
        p[6..8].copy_from_slice(&port.to_le_bytes());
        p[8] = svc;
        p[9] = 4; // audio DSP
        p[10..12].copy_from_slice(&self.dport.take().unwrap_or(port).to_le_bytes());
        p[12..16].copy_from_slice(&token.to_le_bytes());
        p[16..20].copy_from_slice(&opcode.to_le_bytes());
        p[20..].copy_from_slice(payload);
        self.g.cmd(9, lcid, iid, &d[..8 + total]);
        Ok(())
    }

    /// Wait up to `ms` for a packet with opcode `expect` or the basic result of `opcode` (earlier packets that nobody asked for are dropped first).
    pub fn apr_wait(&mut self, opcode: u32, expect: u32, ms: u64) -> Result<Reply, &'static str> {
        let t = micros();
        loop {
            self.poll();
            let mut i = 0;
            while i < self.n_replies {
                let r = self.replies[i];
                if r.opcode == expect || (r.opcode == APR_BASIC_RSP_RESULT && r.p[0] == opcode) {
                    self.replies.copy_within(i + 1.., i);
                    self.n_replies -= 1;
                    return Ok(r);
                }
                i += 1;
            }
            if micros() - t > ms * 1000 {
                return Err("no answer");
            }
            sleep_us(100);
        }
    }

    pub fn apr_call_exp(&mut self, svc: u8, port: u16, token: u32, opcode: u32, payload: &[u8], expect: u32, ms: u64) -> Result<Reply, &'static str> {
        self.n_replies = 0;
        self.apr_send(svc, port, token, opcode, payload)?;
        self.apr_wait(opcode, expect, ms)
    }

    /// The common case: the basic result of `opcode`; `Ok(status)`.
    pub fn apr_call(&mut self, svc: u8, token: u32, opcode: u32, payload: &[u8]) -> Result<(u32, u32), &'static str> {
        let r = self.apr_call_exp(svc, 0, token, opcode, payload, APR_BASIC_RSP_RESULT, 2000)?;
        Ok((r.p[0], r.p[1]))
    }

    /// AFE_PORT_CMD_SET_PARAM_V2 / AFE_SVC_CMD_SET_PARAM wrappers.
    pub fn afe_set_param(&mut self, port: Option<u16>, module: u32, param: u32, data: &[u8]) -> Result<(u32, u32), &'static str> {
        let mut pl = [0u8; 96];
        let mut n = 0;
        let put = |pl: &mut [u8; 96], n: &mut usize, b: &[u8]| {
            pl[*n..*n + b.len()].copy_from_slice(b);
            *n += b.len();
        };
        let psize = (12 + data.len()) as u32;
        let opcode = if let Some(port) = port {
            put(&mut pl, &mut n, &port.to_le_bytes());
            put(&mut pl, &mut n, &(psize as u16).to_le_bytes());
            0x0001_00EF
        } else {
            put(&mut pl, &mut n, &psize.to_le_bytes());
            0x0001_00F3
        };
        put(&mut pl, &mut n, &[0u8; 12][..if port.is_some() { 12 } else { 12 }]); // payload address lsw, msw, memory map handle: all 0 (the data follows inline)
        put(&mut pl, &mut n, &module.to_le_bytes());
        put(&mut pl, &mut n, &param.to_le_bytes());
        put(&mut pl, &mut n, &(data.len() as u16).to_le_bytes());
        put(&mut pl, &mut n, &[0, 0]);
        put(&mut pl, &mut n, data);
        self.apr_call(SVC_AFE, 0, opcode, &pl[..n])
    }
}
/// The handshake: wait for the DSP's entry, allocate and publish ours, tell the DSP.
pub fn smp2p_handshake() -> Result<(), &'static str> {
    let mut input = None;
    for _ in 0..80 {
        input = find_item(SMP2P_IN);
        if input.is_some() {
            break;
        }
        sleep_us(50_000);
    }
    if input.is_none() {
        return Err("the DSP has not published its SMP2P entry");
    }
    let out = alloc_item(SMP2P_OUT, 20 + 16 * 20)?;
    // the header: magic, features (all: 1 = SSR ack), pids, 16 entries total, none valid; the version last
    for i in 0..(340 / 4) {
        wr(out + i * 4, 0);
    }
    wr(out, 0x504D_5324);
    wr(out + 8, 2 << 16); // local pid 0, remote pid 2
    wr(out + 12, 16); // total entries 16, valid 0
    wr(out + 4, 1 | 1 << 8); // version 1, features SSR_ACK
    wr(MAILBOX, 1 << 10);
    println!("[smp2p] our entry published at {out:#x}, DSP told");
    sleep_us(500_000);
    Ok(())
}

/// The GLINK session with the DSP up to an open APR channel with a send intent.
pub fn open_session() -> Result<Session, &'static str> {
    let (Some(desc), Some(rx)) = (find_item(GLINK_DESC), find_item(GLINK_RX)) else {
        return Err("the DSP has not published its GLINK descriptor and FIFO");
    };
    let tx = alloc_item(GLINK_TX, FIFO_LEN as u64)?;
    let g = Glink { desc, tx, rx };
    wr(desc + 4, 0); // our transmit head
    g.cmd(0, 1, GLINK_FEATURES, &[]); // VERSION 1
    let mut s = Session { g, next_lcid: 3, lcid_of: [0; 16], apr: None, apr_open: false, intents: [0; 64], n_intents: 0, next_iid: 1, last_req: 0, replies: [Reply::default(); 8], n_replies: 0, dport: None, verbose: false };
    if !s.run_until(4000, |s| s.apr_open && s.n_intents > 0) {
        // the DSP gives no send intent until asked
        if let Some((lcid, _)) = s.apr {
            s.g.cmd(7, lcid, 128, &[]);
        }
        s.run_until(2000, |s| s.apr_open && s.n_intents > 0);
    }
    if !(s.apr_open && s.n_intents > 0) {
        return Err("the APR channel did not open");
    }
    s.last_req = 0;
    println!("[glink] APR channel open: {:?}, {} intents", s.apr, s.n_intents);
    Ok(s)
}

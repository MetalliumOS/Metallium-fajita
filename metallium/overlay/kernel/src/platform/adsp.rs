// SPDX-License-Identifier: GPL-2.0-only
//! Starting the audio DSP (Qualcomm "ADSP", a Hexagon core in the LPASS block). Nothing runs on it at boot (the shared-memory survey shows its partition
//! empty): the kernel loads its firmware and has the secure monitor release it, as Linux's `drivers/remoteproc/qcom_q6v5_pas.c` (`adsp_start`) and
//! `drivers/soc/qcom/mdt_loader.c` (`qcom_mdt_pas_init`, `qcom_mdt_load_no_init`) do, with the same secure-monitor calls the zap shader uses (`adreno.rs`):
//! PAS_INIT_IMAGE (the ELF header, program headers and hash segment) for PAS id 1, PAS_MEM_SETUP for the 26 MiB carve-out the phone's tree gives it
//! (`adsp@8c500000`), the loadable segments copied in, PAS_AUTH_AND_RESET. The firmware is the phone's own (`/vendor/firmware_mnt/image/adsp.mdt` and
//! `adsp.bNN`, joined into one ELF by `scripts/build-metallium.sh` from `FAJITA_ADSP_FW=<directory>`); it is never committed. With `FAJITA_ADSP_START=1`
//! the kernel starts the DSP at boot and then watches its shared-memory partition for the entries it publishes.
use super::adreno::{scm, SCM_BUF, SVC_PIL};
use super::fdt::low_ptr;

static ADSP_FW: &[u8] = include_bytes!("adsp.elf");

const PAS_ID_ADSP: u64 = 1;
const ADSP_REGION: u64 = 0x8C50_0000;
const ADSP_REGION_SIZE: u64 = 0x01A0_0000;
/// The apps' private shared-memory partition with the audio DSP (host 2), see `smem::survey`.
const SMEM_PART_ADSP: usize = 0x1AF000;

fn micros() -> u64 {
    let c: u64;
    // SAFETY: reads the generic counter (19.2 MHz); no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c, options(nomem, nostack)) };
    c / 19
}

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Copy `src` to the physical address `pa` through the device window (uncached: eight bytes at a time where `pa` is aligned, the long copies of the firmware would
/// take seconds a byte at a time, longer than the watchdog allows).
fn write_bytes(pa: u64, src: &[u8]) {
    let dst = low_ptr(pa);
    let mut i = 0;
    if dst % 8 == 0 {
        while i + 8 <= src.len() {
            let v = u64::from_le_bytes([src[i], src[i + 1], src[i + 2], src[i + 3], src[i + 4], src[i + 5], src[i + 6], src[i + 7]]);
            // SAFETY: callers pass ranges inside the DSP's carve-out or the unmanaged buffer (checked against the memory map), mapped through the device window; aligned.
            unsafe { core::ptr::write_volatile((dst + i) as *mut u64, v) };
            i += 8;
        }
    }
    while i < src.len() {
        // SAFETY: as above.
        unsafe { core::ptr::write_volatile((dst + i) as *mut u8, src[i]) };
        i += 1;
    }
}

fn zero(pa: u64, len: u64) {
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

/// How far `start` goes (debug, `FAJITA_ADSP_STAGE=1..4`: 1 the metadata, 2 and the memory setup, 3 and the segments, 4 and the release; default 4), to find out which step a
/// phone that restarts at once dislikes.
fn stage() -> u32 {
    match option_env!("FAJITA_ADSP_STAGE") {
        Some("0") => 0,
        Some("1") => 1,
        Some("2") => 2,
        Some("3") => 3,
        _ => 4,
    }
}

pub fn start() -> Result<(), &'static str> {
    let fw = ADSP_FW;
    if fw.len() < 52 + 32 || &fw[..4] != b"\x7fELF" {
        return Err("no audio DSP firmware in this build (FAJITA_ADSP_FW)");
    }
    let (phoff, phentsize, phnum) = (le32(fw, 0x1C) as usize, u16::from_le_bytes([fw[0x2A], fw[0x2B]]) as usize, u16::from_le_bytes([fw[0x2C], fw[0x2D]]) as usize);
    let ph = |i: usize| -> [u32; 8] {
        let mut v = [0u32; 8];
        for (k, x) in v.iter_mut().enumerate() {
            *x = le32(fw, phoff + i * phentsize + 4 * k); // type, offset, vaddr, paddr, filesz, memsz, flags, align
        }
        v
    };
    let mut hash = None;
    for i in 0..phnum {
        let p = ph(i);
        if p[6] & 0x0700_0000 == 0x0200_0000 {
            hash = Some(p); // the hash segment (QCOM_MDT_TYPE_HASH)
        }
    }
    let hash = hash.ok_or("no hash segment in the audio DSP firmware")?;
    let head = ph(0)[4] as usize;
    let meta_len = head + hash[4] as usize;
    if hash[1] as usize + hash[4] as usize > fw.len() || meta_len > 0x10_0000 {
        return Err("a malformed audio DSP image");
    }
    crate::kprintln!("[adsp] firmware {} bytes, {phnum} segments, metadata {meta_len:#x} bytes", fw.len());
    if stage() < 1 {
        return Err("stopped before the metadata (FAJITA_ADSP_STAGE)");
    }
    // the metadata into the unmanaged DRAM the secure side protects while it checks it
    write_bytes(SCM_BUF, &fw[..head]);
    write_bytes(SCM_BUF + head as u64, &fw[hash[1] as usize..hash[1] as usize + hash[4] as usize]);
    let (e, res) = scm(SVC_PIL, 0x01, 0x82, [PAS_ID_ADSP, SCM_BUF, 0, 0]); // PAS_INIT_IMAGE
    crate::kprintln!("[adsp] SCM PAS_INIT_IMAGE: error {e:#x}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the audio DSP's metadata");
    }
    if stage() < 2 {
        return Err("stopped after the metadata (FAJITA_ADSP_STAGE)");
    }
    let (e, res) = scm(SVC_PIL, 0x02, 0x3, [PAS_ID_ADSP, ADSP_REGION, ADSP_REGION_SIZE, 0]); // PAS_MEM_SETUP
    crate::kprintln!("[adsp] SCM PAS_MEM_SETUP: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the audio DSP's memory");
    }
    if stage() < 3 {
        return Err("stopped after the memory setup (FAJITA_ADSP_STAGE)");
    }
    for i in 0..phnum {
        let p = ph(i);
        if p[0] != 1 || p[5] == 0 {
            continue; // not loadable
        }
        let (pa, off, filesz, memsz) = (p[3] as u64, p[1] as usize, p[4] as usize, p[5] as u64);
        if pa < ADSP_REGION || pa + memsz > ADSP_REGION + ADSP_REGION_SIZE || (filesz > 0 && off + filesz > fw.len()) || filesz as u64 > memsz {
            return Err("an audio DSP segment lies outside its memory");
        }
        if filesz > 0 {
            write_bytes(pa, &fw[off..off + filesz]);
        }
        zero(pa + filesz as u64, memsz - filesz as u64);
    }
    crate::kprintln!("[adsp] segments loaded");
    if stage() < 4 {
        return Err("stopped before the release (FAJITA_ADSP_STAGE)");
    }
    let (e, res) = scm(SVC_PIL, 0x05, 0x1, [PAS_ID_ADSP, 0, 0, 0]); // PAS_AUTH_AND_RESET
    crate::kprintln!("[adsp] SCM PAS_AUTH_AND_RESET: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor did not release the audio DSP");
    }
    crate::kprintln!("[adsp] released");
    Ok(())
}

// ---- SMP2P (Linux `drivers/soc/qcom/smp2p.c`) ----------------------------------------------------------------------------------------------
//
// Two shared-memory items per remote processor, each a header and 16 (name, value) entries: the remote's (item 443 for the audio DSP) and ours (item 429, which we
// allocate in the partition and mark valid with `version = 1`). A write of bit 10 to the mailbox at 0x1799_000C (APCS "apss shared", channel 10, offset 12 for
// the SDM845) tells the DSP to look. Allocating in a partition both sides use takes the shared-memory hardware lock (TCSR mutex 3: write our id 1, read it back).
const SMEM_BASE: u64 = 0x8600_0000;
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
fn find_item(item: usize) -> Option<u64> {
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

fn alloc_item(item: usize, size: u64) -> Result<u64, &'static str> {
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

fn dump_smp2p(tag: &str, base: u64) {
    let (magic, w1) = (rd(base), rd(base + 4));
    let pids = rd(base + 8);
    let counts = rd(base + 12);
    crate::kprintln!("[smp2p] {tag}: magic {magic:#x} version {} features {:#x} pids {}->{} entries {}/{} flags {:#x}", w1 as u8, w1 >> 8, pids as u16, pids >> 16, counts >> 16, counts as u16, rd(base + 16));
    for i in 0..((counts >> 16) as u64).min(16) {
        let e = base + 20 + i * 20;
        let mut name = [0u8; 16];
        for k in 0..4 {
            name[k * 4..k * 4 + 4].copy_from_slice(&rd(e + k as u64 * 4).to_le_bytes());
        }
        let n = name.iter().position(|&c| c == 0).unwrap_or(16);
        crate::kprintln!("[smp2p]   {:?} = {:#x}", core::str::from_utf8(&name[..n]).unwrap_or("?"), rd(e + 16));
    }
}

/// The handshake: wait for the DSP's entry, allocate and publish ours, kick, and show what the two sides say for a few seconds.
fn smp2p_handshake() {
    let mut input = None;
    for _ in 0..40 {
        input = find_item(SMP2P_IN);
        if input.is_some() {
            break;
        }
        let t = micros();
        while micros() - t < 50_000 {}
    }
    let Some(input) = input else {
        crate::kprintln!("[smp2p] the DSP has not published its entry");
        return;
    };
    dump_smp2p("remote (443)", input);
    let out = match alloc_item(SMP2P_OUT, 20 + 16 * 20) {
        Ok(a) => a,
        Err(e) => {
            crate::kprintln!("[smp2p] cannot allocate ours: {e}");
            return;
        }
    };
    // the header: magic, features (all: 1 = SSR ack), pids, 16 entries total, none valid; the version last
    for i in 0..(340 / 4) {
        wr(out + i * 4, 0);
    }
    wr(out, 0x504D_5324);
    wr(out + 8, 0 | 2 << 16); // local pid 0, remote pid 2
    wr(out + 12, 16); // total entries 16, valid 0
    wr(out + 4, 1 | 1 << 8); // version 1, features SSR_ACK
    wr(MAILBOX, 1 << 10);
    crate::kprintln!("[smp2p] our entry published at {out:#x}, DSP told");
    for _ in 0..8 {
        let t = micros();
        while micros() - t < 250_000 {}
        dump_smp2p("remote", input);
        dump_smp2p("ours", out);
    }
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

struct Glink {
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

const APR_BASIC_RSP_RESULT: u32 = 0x0001_10E8;
const SVC_CORE: u8 = 3;
const SVC_AFE: u8 = 4;

#[derive(Clone, Copy, Default)]
struct Reply {
    opcode: u32,
    /// The first four words of the payload (for a basic result: the command acknowledged and its status).
    p: [u32; 4],
}

/// One GLINK session with the DSP: the channels it opened, the intents it gave us for the APR channel, and the last APR result.
struct Session {
    g: Glink,
    next_lcid: u16,
    lcid_of: [u16; 16],
    apr: Option<(u16, u16)>, // (our id, their id) of apr_audio_svc
    apr_open: bool,
    intents: [u32; 64], // intents of the DSP we may send into (a stack)
    n_intents: usize,
    next_iid: u32,
    last_req: u64,
    replies: [Reply; 8], // APR packets received and not yet looked at (oldest first)
    n_replies: usize,
    /// Destination port of the next APR packet when it differs from the source port (taken once).
    dport: Option<u16>,
    verbose: bool,
}

impl Session {
    /// Handle one message from the DSP if there is one. Returns whether there was.
    fn poll(&mut self) -> bool {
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
                crate::kprintln!("[glink] rx VERSION {p1} features {p2:#x}");
                g.cmd(1, 1, GLINK_FEATURES & p2, &[]);
            }
            1 => crate::kprintln!("[glink] rx VERSION_ACK {p1} features {p2:#x}"),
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
                    crate::kprintln!("[glink] rx OPEN rcid {p1} \"{nm}\"");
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
                    crate::kprintln!("[glink] rx OPEN_ACK lcid {p1}");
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
                    crate::kprintln!("[apr] rx service {} opcode {opcode:#x}, {chunk} bytes, header {hdr}: {:02x?}", buf[4], &buf[hdr.min(l)..l.min(hdr + 24)]);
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
                    crate::kprintln!("[glink] rx {} cid {p1} intent {p2} chunk {chunk}", cmd_name(c));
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
                    crate::kprintln!("[glink] rx {} {p1} {p2:#x}", cmd_name(c));
                }
            }
            _ => crate::kprintln!("[glink] rx {} ({c}) {p1} {p2:#x}", cmd_name(c)),
        }
        g.advance((used + 7) & !7);
        true
    }

    /// Pump the channel for `ms` milliseconds or until `done` says so.
    fn run_until(&mut self, ms: u64, mut done: impl FnMut(&Session) -> bool) -> bool {
        let t = micros();
        while micros() - t < ms * 1000 {
            if !self.poll() && done(self) {
                return true;
            }
            if done(self) {
                return true;
            }
        }
        done(self)
    }

    /// Send one APR packet to `svc` (header with `port` as source and destination port and `token`, then `payload`) in one of the DSP's intents (asking for more when
    /// none is left) and wait up to `ms` for the answer: a packet with opcode `expect`, or the basic result of `opcode`. Other packets (events) that arrive meanwhile are
    /// logged and dropped. For a basic result the reply is that packet (p[0] the command, p[1] the status).
    fn apr_send(&mut self, svc: u8, port: u16, token: u32, opcode: u32, payload: &[u8]) -> Result<(), &'static str> {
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
    fn apr_wait(&mut self, opcode: u32, expect: u32, ms: u64) -> Result<Reply, &'static str> {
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
        }
    }

    fn apr_call_exp(&mut self, svc: u8, port: u16, token: u32, opcode: u32, payload: &[u8], expect: u32, ms: u64) -> Result<Reply, &'static str> {
        self.n_replies = 0;
        self.apr_send(svc, port, token, opcode, payload)?;
        self.apr_wait(opcode, expect, ms)
    }

    /// The common case: the basic result of `opcode`; `Ok(status)`.
    fn apr_call(&mut self, svc: u8, token: u32, opcode: u32, payload: &[u8]) -> Result<(u32, u32), &'static str> {
        let r = self.apr_call_exp(svc, 0, token, opcode, payload, APR_BASIC_RSP_RESULT, 2000)?;
        Ok((r.p[0], r.p[1]))
    }

    /// AFE_PORT_CMD_SET_PARAM_V2 / AFE_SVC_CMD_SET_PARAM wrappers.
    fn afe_set_param(&mut self, port: Option<u16>, module: u32, param: u32, data: &[u8]) -> Result<(u32, u32), &'static str> {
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

fn glink_observe() {
    let (Some(desc), Some(rx)) = (find_item(GLINK_DESC), find_item(GLINK_RX)) else {
        crate::kprintln!("[glink] the DSP has not published its descriptor and FIFO");
        return;
    };
    let tx = match alloc_item(GLINK_TX, FIFO_LEN as u64) {
        Ok(a) => a,
        Err(e) => {
            crate::kprintln!("[glink] cannot allocate the transmit FIFO: {e}");
            return;
        }
    };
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
    s.last_req = 0;
    crate::kprintln!("[glink] APR channel open: {:?}, {} intents", s.apr, s.n_intents);
    s.verbose = false;
    audio_frontend(&mut s);
    s.run_until(500, |_| false);
    crate::kprintln!("[glink] done: descriptor {:x?}", [rd(desc), rd(desc + 4), rd(desc + 8), rd(desc + 12)]);
}

const SVC_ASM: u8 = 7;
const SVC_ADM: u8 = 8;
const PCM_BUF_SIZE: u32 = 0x2000;

/// The speaker as the audio stack sees it (`metallium_audio::Output`): 48 kHz, 16-bit, stereo into the DSP's playback stream. Samples are collected into 4 KiB buffers
/// (1024 frames, 21 ms) in the shared-memory item the DSP may read; two buffers are in flight, each refilled when the DSP reports it played. The amplifier's output is
/// switched on once the second buffer is queued (the stream is running by then) and watched for faults at every buffer; at the first fault everything is muted.
struct Speaker<'a> {
    s: &'a mut Session,
    port: u16,
    handle: u32,
    pcm_buf: u64,
    amp_ready: bool,
    enabled: bool,
    started: bool,
    fault: Option<&'static str>,
    stage: [i16; 2048],
    staged: usize,
    seq: u32,
    in_flight: u32,
}

impl Speaker<'_> {
    /// One buffer is full: wait for a free slot, copy it into the shared item and queue it.
    fn flush(&mut self) -> Result<(), metallium_audio::OutputError> {
        use metallium_audio::OutputError::Device;
        if self.fault.is_some() {
            return Err(Device);
        }
        while self.in_flight >= 2 {
            if self.s.apr_wait(0x0001_0DAB, 0x0001_0D99, 500).is_err() {
                crate::kprintln!("[speaker] no buffer done");
                self.fault = Some("the DSP stopped answering");
                return Err(Device);
            }
            self.in_flight -= 1;
            if self.enabled {
                if let Err(e) = super::tfa9894::check() {
                    self.fault = Some(e);
                    return Err(Device);
                }
            }
        }
        let idx = self.seq % 2;
        let at = self.pcm_buf + idx as u64 * 0x1000;
        let mut bytes = [0u8; 4096];
        for (i, v) in self.stage.iter().enumerate() {
            bytes[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
        }
        write_bytes(at, &bytes);
        let mut w = [0u8; 32];
        w[0..4].copy_from_slice(&(at as u32).to_le_bytes());
        w[4..8].copy_from_slice(&((at >> 32) as u32).to_le_bytes());
        w[8..12].copy_from_slice(&self.handle.to_le_bytes());
        w[12..16].copy_from_slice(&0x1000u32.to_le_bytes());
        w[16..20].copy_from_slice(&self.seq.to_le_bytes());
        if self.s.apr_send(SVC_ASM, self.port, idx | 0x1000 << 16, 0x0001_0DAB, &w).is_err() {
            self.fault = Some("could not queue a buffer");
            return Err(Device);
        }
        self.seq += 1;
        self.in_flight += 1;
        self.staged = 0;
        if self.amp_ready && !self.enabled && self.seq == 2 {
            match super::tfa9894::enable() {
                Ok(()) => self.enabled = true,
                Err(e) => {
                    self.fault = Some(e);
                    return Err(Device);
                }
            }
        }
        Ok(())
    }
}

impl metallium_audio::Output for Speaker<'_> {
    fn preferred(&self) -> metallium_audio::Format {
        metallium_audio::Format::new(48000, 2)
    }

    fn start(&mut self, format: metallium_audio::Format) -> Result<(), metallium_audio::OutputError> {
        if format != self.preferred() {
            return Err(metallium_audio::OutputError::Unsupported);
        }
        self.s.n_replies = 0;
        self.started = true;
        Ok(())
    }

    fn write(&mut self, samples: &[i16]) -> Result<usize, metallium_audio::OutputError> {
        if !self.started {
            return Err(metallium_audio::OutputError::NotStarted);
        }
        let whole = samples.len() / 2 * 2;
        let mut taken = 0;
        while taken < whole {
            let n = (self.stage.len() - self.staged).min(whole - taken);
            self.stage[self.staged..self.staged + n].copy_from_slice(&samples[taken..taken + n]);
            self.staged += n;
            taken += n;
            if self.staged == self.stage.len() {
                self.flush()?;
            }
        }
        Ok(taken)
    }

    /// The last partial buffer is padded with silence and played, then the output is muted and powered down.
    fn stop(&mut self) -> Result<(), metallium_audio::OutputError> {
        if !self.started {
            return Err(metallium_audio::OutputError::NotStarted);
        }
        self.started = false;
        if self.staged > 0 && self.fault.is_none() {
            self.stage[self.staged..].fill(0);
            let _ = self.flush();
        }
        while self.in_flight > 0 && self.fault.is_none() {
            if self.s.apr_wait(0x0001_0DAB, 0x0001_0D99, 500).is_err() {
                break;
            }
            self.in_flight -= 1;
        }
        if self.amp_ready {
            super::tfa9894::power_down(); // the output goes off as soon as the sound is over (or anything went wrong)
        }
        match self.fault {
            Some(e) => {
                crate::kprintln!("[speaker] FAULT: {e}: muted");
                Err(metallium_audio::OutputError::Device)
            }
            None => Ok(()),
        }
    }
}

/// Play one second of 1 kHz through the speaker with the audio stack's tone generator.
fn play(s: &mut Session, port: u16, handle: u32, pcm_buf: u64, amp_ready: bool) {
    use metallium_audio::{Format, Output, Tone};
    let mut sp = Speaker { s, port, handle, pcm_buf, amp_ready, enabled: false, started: false, fault: None, stage: [0; 2048], staged: 0, seq: 0, in_flight: 0 };
    let format = Format::new(48000, 2);
    let mut tone = Tone::new(format, 1000, 50); // (50 % as asked after the 10 % test was not heard)
    if let Err(e) = sp.start(format) {
        crate::kprintln!("[speaker] start: {e:?}");
        return;
    }
    let mut block = [0i16; 960]; // 10 ms
    for _ in 0..100 {
        tone.next(&mut block);
        if sp.write(&block).is_err() {
            break;
        }
    }
    let r = sp.stop();
    crate::kprintln!("[speaker] played {} buffers, amplifier enabled: {}, result {:?}", sp.seq, sp.enabled, r);
}

/// The playback chain for the quaternary MI2S port, as Linux sets it up for "MultiMedia1": a copp on the port (ADM), a playback stream (ASM) with its PCM format, a
/// mapped buffer, the stream routed to the copp, run; then two buffers of silence are written and the DSP's completion events are watched. Torn down after.
fn stream_test(s: &mut Session, amp_ready: bool) {
    let rd32 = |r: &Reply, i: usize| r.p[i];
    // ADM: open a copp (`q6adm_device_open`): flags 0, playback (path 1), the AFE port, topology NULL (0x10312), 2 channels, 16 bits, 48 kHz, channel map FL FR
    let mut open = [0u8; 28];
    open[2..4].copy_from_slice(&1u16.to_le_bytes());
    open[4..6].copy_from_slice(&QUAT_MI2S_RX.to_le_bytes());
    open[8..12].copy_from_slice(&0x0001_0312u32.to_le_bytes());
    open[12..14].copy_from_slice(&2u16.to_le_bytes());
    open[14..16].copy_from_slice(&16u16.to_le_bytes());
    open[16..20].copy_from_slice(&48000u32.to_le_bytes());
    open[20] = 1; // FL
    open[21] = 2; // FR
    let copp = match s.apr_call_exp(SVC_ADM, QUAT_MI2S_RX, (QUAT_MI2S_RX as u32) << 16, 0x0001_0326, &open, 0x0001_0329, 3000) {
        Ok(r) => {
            crate::kprintln!("[asm] copp open: reply {:#x} {:x?}", r.opcode, r.p);
            if r.opcode == 0x0001_0329 { (r.p[1] & 0xFFFF) as u16 } else { 0xFF }
        }
        Err(e) => {
            crate::kprintln!("[asm] copp open: {e}");
            return;
        }
    };
    let (session, stream) = (1u32, 1u32);
    let port = ((session << 8) | stream) as u16;
    // ASM: open a playback stream: legacy session, sink = matrix, 16 bits, no post-processing, multi-channel PCM
    let mut o = [0u8; 16];
    o[4..6].copy_from_slice(&0u16.to_le_bytes());
    o[6..8].copy_from_slice(&16u16.to_le_bytes());
    o[8..12].copy_from_slice(&0x0001_0C68u32.to_le_bytes());
    o[12..16].copy_from_slice(&0x0001_0DA5u32.to_le_bytes());
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0DB3, &o, APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] stream open: {:?}", r.map(|r| r.p));
    // the PCM format of the stream
    let mut f = [0u8; 24];
    f[..4].copy_from_slice(&20u32.to_le_bytes()); // format block size
    f[4..6].copy_from_slice(&2u16.to_le_bytes());
    f[6..8].copy_from_slice(&16u16.to_le_bytes());
    f[8..12].copy_from_slice(&48000u32.to_le_bytes());
    f[12..14].copy_from_slice(&1u16.to_le_bytes()); // signed
    f[16] = 1;
    f[17] = 2;
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0D98, &f, APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] media format: {:?}", r.map(|r| r.p));
    // the buffer: silence (zeros) in the free DRAM, mapped to the DSP (a pool of 4 KiB pages, one region)
    // the buffer lives in the shared-memory partition with the DSP (an item of its own, aligned to a page): memory the DSP is certain to be allowed to read
    let pcm_buf = match alloc_item(900, PCM_BUF_SIZE as u64 + 0x1000) {
        Ok(a) => (a + 0xFFF) & !0xFFF,
        Err(e) => {
            crate::kprintln!("[asm] no buffer: {e}");
            return;
        }
    };
    crate::kprintln!("[asm] PCM buffer at {pcm_buf:#x}");
    zero(pcm_buf, PCM_BUF_SIZE as u64);
    let mut m = [0u8; 20];
    m[0..2].copy_from_slice(&3u16.to_le_bytes()); // ADSP_MEMORY_MAP_SHMEM8_4K_POOL
    m[2..4].copy_from_slice(&1u16.to_le_bytes());
    m[8..12].copy_from_slice(&(pcm_buf as u32).to_le_bytes());
    m[12..16].copy_from_slice(&((pcm_buf >> 32) as u32).to_le_bytes());
    m[16..20].copy_from_slice(&PCM_BUF_SIZE.to_le_bytes());
    let handle = match s.apr_call_exp(SVC_ASM, 0, session << 8, 0x0001_0D92, &m, 0x0001_0D93, 3000) {
        Ok(r) => {
            crate::kprintln!("[asm] map buffer: reply {:#x} {:x?}", r.opcode, r.p);
            if r.opcode == 0x0001_0D93 { Some(rd32(&r, 0)) } else { None }
        }
        Err(e) => {
            crate::kprintln!("[asm] map buffer: {e}");
            None
        }
    };
    // route the stream to the copp (ADM_CMD_MATRIX_MAP_ROUTINGS_V5: RX matrix, one session, one copp)
    let mut mm = [0u8; 16];
    mm[4..8].copy_from_slice(&1u32.to_le_bytes());
    mm[8..10].copy_from_slice(&(session as u16).to_le_bytes());
    mm[10..12].copy_from_slice(&1u16.to_le_bytes());
    mm[12..14].copy_from_slice(&copp.to_le_bytes());
    let r = s.apr_call_exp(SVC_ADM, 0, 0, 0x0001_0325, &mm, APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] route: {:?}", r.map(|r| r.p));
    // run the stream
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0DAA, &[0u8; 12], APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] run: {:?}", r.map(|r| r.p));
    if let Some(h) = handle {
        play(s, port, h, pcm_buf, amp_ready);
    }
    s.run_until(300, |_| false);
    // tear down: stop the stream, unmap, close the copp
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0BCD, &[], APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] stream close: {:?}", r.map(|r| r.p));
    if let Some(h) = handle {
        let r = s.apr_call_exp(SVC_ASM, 0, session << 8, 0x0001_0D94, &h.to_le_bytes(), APR_BASIC_RSP_RESULT, 3000);
        crate::kprintln!("[asm] unmap: {:?}", r.map(|r| r.p));
    }
    s.dport = Some(copp);
    let r = s.apr_call_exp(SVC_ADM, QUAT_MI2S_RX, (QUAT_MI2S_RX as u32) << 16, 0x0001_0327, &[], APR_BASIC_RSP_RESULT, 3000);
    crate::kprintln!("[asm] copp close: {:?}", r.map(|r| r.p));
}

const QUAT_MI2S_RX: u16 = 0x1006;

/// The front end for the quaternary MI2S output, as Linux's `q6afe` and the SDM845 sound card set it up: the bit clock, the port's I2S configuration, then the port started.
fn audio_frontend(s: &mut Session) {
    match s.apr_call_exp(SVC_CORE, 0, 0, 0x0001_290C, &[], 0x0001_290D, 2000) {
        Ok(r) => crate::kprintln!("[afe] core state answer {:x?}", r.p),
        Err(e) => crate::kprintln!("[afe] core state: {e}"),
    }
    // the port's four pins (GPIO 58 bit clock, 59 word select, 60 and 61 data, NORTH tile, function 1 = qua_mi2s, 8 mA, no pull; `sdm845.dtsi` quat_mi2s_active): the
    // two clock pins start high (output-high in the tree)
    for n in 58..=61 {
        super::touch::w(super::touch::pin(super::touch::TLMM_NORTH, n), 1 << 2 | 3 << 6);
    }
    // The amplifier's status register is 0x10 (PLLS bit 1, CLKS bit 6, NOCLK bit 8: `tfa9894_tfafieldnames_N2.h`); register 0 holds its controls (PWDN bit 0, CFE bit 2,
    // AMPE bit 3): it sits in power-down (0x8245) where the status says nothing. For this check only PWDN is cleared (the amplifier stays disabled: AMPE 0) and set again after.
    let status = || super::amp::read_reg(0x10);
    crate::kprintln!("[afe] amplifier status (powered down): {:x?}", status());
    super::amp::write_reg(0x00, 0x8244);
    let t = micros();
    while micros() - t < 20_000 {}
    crate::kprintln!("[afe] amplifier powered up, no clock yet: control {:x?}, status {:x?}", super::amp::read_reg(0x00), status());
    // the bit clock: AFE_MODULE_CLOCK_SET / AFE_PARAM_ID_CLOCK_SET, internal source, 1.536 MHz (48 kHz x 16 bits x 2 channels)
    let mut clk = [0u8; 20];
    clk[0..4].copy_from_slice(&1u32.to_le_bytes()); // minor version
    clk[4..8].copy_from_slice(&0x106u32.to_le_bytes()); // QUAD_MI2S_IBIT
    clk[8..12].copy_from_slice(&1_536_000u32.to_le_bytes());
    clk[12..14].copy_from_slice(&1u16.to_le_bytes()); // attribute: couple no
    clk[14..16].copy_from_slice(&0u16.to_le_bytes()); // root: default
    clk[16..20].copy_from_slice(&1u32.to_le_bytes()); // enable
    crate::kprintln!("[afe] bit clock: {:?}", s.afe_set_param(None, 0x0001_028F, 0x0001_0290, &clk));
    // the I2S configuration of the port: AFE_MODULE_AUDIO_DEV_INTERFACE / AFE_PARAM_ID_I2S_CONFIG
    let mut i2s = [0u8; 16];
    i2s[0..4].copy_from_slice(&1u32.to_le_bytes()); // minor version
    i2s[4..6].copy_from_slice(&16u16.to_le_bytes()); // bit width
    i2s[6..8].copy_from_slice(&2u16.to_le_bytes()); // channel mode: SD1 (the 6T's device tree: quaternary MI2S RX `qcom,sd-lines = <1>`, GPIO 61; SD0 is the capture line)
    i2s[8..10].copy_from_slice(&1u16.to_le_bytes()); // stereo
    i2s[10..12].copy_from_slice(&1u16.to_le_bytes()); // word select: internal (the DSP is the clock provider)
    i2s[12..16].copy_from_slice(&48000u32.to_le_bytes());
    // (data format 0 = linear PCM and the reserved half-word are the last four bytes, zero)
    let mut i2s20 = [0u8; 20];
    i2s20[..16].copy_from_slice(&i2s);
    crate::kprintln!("[afe] I2S config: {:?}", s.afe_set_param(Some(QUAT_MI2S_RX), 0x0001_020C, 0x0001_020D, &i2s20));
    // start the port
    let mut st = [0u8; 4];
    st[..2].copy_from_slice(&QUAT_MI2S_RX.to_le_bytes());
    crate::kprintln!("[afe] port start: {:?}", s.apr_call(SVC_AFE, 0, 0x0001_00E5, &st));
    let amp_ready = option_env!("FAJITA_TFA_DSP").is_some() && super::tfa9894::prepare();
    stream_test(s, amp_ready);
    if amp_ready {
        super::tfa9894::power_down();
    }
    s.run_until(1000, |_| false);
    crate::kprintln!("[afe] amplifier status with the port running: {:x?}, control {:x?}", status(), super::amp::read_reg(0));
    crate::kprintln!("[afe] intents left {}", s.n_intents);
    s.verbose = true;
    if let Some(i) = find_item(SMP2P_IN) {
        dump_smp2p("remote before stop", i);
    }
    // is the DSP still answering at all? (the core service)
    crate::kprintln!("[afe] port stop: {:?}", s.apr_call(SVC_AFE, 0, 0x0001_00E6, &st));
    crate::kprintln!("[afe] amplifier status after the stop: {:x?}", status());
    super::amp::write_reg(0x00, 0x8245); // back to power-down
    if let Some(i) = find_item(SMP2P_IN) {
        dump_smp2p("remote after stop", i);
    }
    let mut off = clk;
    off[8..12].copy_from_slice(&0u32.to_le_bytes());
    off[16..20].copy_from_slice(&0u32.to_le_bytes());
    crate::kprintln!("[afe] bit clock off: {:?}", s.afe_set_param(None, 0x0001_028F, 0x0001_0290, &off));
}

/// Start the DSP, then for 10 s watch its shared-memory partition (read only) for the entries it publishes.
pub fn start_and_watch() {
    if let Err(e) = start() {
        crate::kprintln!("[adsp] not started: {e}");
        return;
    }
    let mut last = 0;
    for s in 0..40 {
        let free = super::smem::free_uncached(SMEM_PART_ADSP);
        if free != last {
            crate::kprintln!("[adsp] {} ms: shared-memory partition in use {free:#x}", s * 250);
            last = free;
        }
        let t = micros();
        while micros() - t < 250_000 {}
    }
    super::smem::items(SMEM_PART_ADSP, 0x30000, last as usize);
    smp2p_handshake();
    glink_observe();
}

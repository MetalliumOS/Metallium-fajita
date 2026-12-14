//! The loudspeaker amplifier of the OnePlus 6T: an NXP TFA9894 (revision 0x1A94, silicon "N1") on I2C address 0x34 (see amp.rs for the bus).
//!
//! The amplifier protects the speaker with its own DSP (excursion and temperature limits) that has to be loaded with a firmware patch, the speaker's parameters and the
//! tuning of a profile before the output stage may be switched on. The vendor's "container" file `tfa98xx.cnt` holds all of it; it is read from the phone's firmware
//! at build time (FAJITA_TFA_CNT=<file>) and is never part of the sources.
//!
//! Derived from NXP's out-of-tree driver (`tfa_dsp.c`, `tfa_container.c`, `tfa_init.c` in LineageOS's android_kernel_oneplus_sdm845, GPL-2.0), see PROVENANCE-FAJITA.md.

use super::amp;

static CONTAINER: &[u8] = include_bytes!("tfa98xx.cnt");

// the registers of the N1 silicon
const CF_CTRL: u8 = 0x90; // RST bit 0, DMEM bits 1-2, AIF bit 3, CFINT bit 4, REQCMD bit 8
const CF_MAD: u8 = 0x91;
const CF_MEM: u8 = 0x92; // the data port of the DSP memory
const CF_STATUS: u8 = 0x93; // ACKCMD bit 8

const DMEM_XMEM: u16 = 1;
const DMEM_IOMEM: u16 = 3;

// bit fields as the container and the vendor's tables write them: 0xRRPL = register, first bit, length - 1
const BF_PWDN: u16 = 0x0000;
const BF_SBSL: u16 = 0x0050;
const BF_MANSCONF: u16 = 0x0120;
const BF_CLKS: u16 = 0x1060;
const BF_ACS: u16 = 0x1090;
const BF_AUDFS: u16 = 0x0203;
const BF_RST: u16 = 0x9000;
const BF_DMEM: u16 = 0x9011;

const FW_VAR_API_VERSION: u16 = 521;
const CF_CONTROL: u16 = 0x8100; // the cold-start flag (IO memory)

fn micros() -> u64 {
    let f: u64;
    let v: u64;
    unsafe {
        core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f);
        core::arch::asm!("mrs {}, cntvct_el0", out(reg) v);
    }
    v * 1_000_000 / f
}

fn wait_ms(ms: u64) {
    let t = micros();
    while micros() - t < ms * 1000 {}
}

fn rr(r: u8) -> Result<u16, &'static str> {
    amp::read_reg(r).ok_or("register read failed")
}

fn rw(r: u8, v: u16) -> Result<(), &'static str> {
    if amp::write_reg(r, v) { Ok(()) } else { Err("register write failed") }
}

fn bf_get(f: u16) -> Result<u16, &'static str> {
    let (pos, len) = ((f >> 4) & 0xF, (f & 0xF) + 1);
    Ok((rr((f >> 8) as u8)? >> pos) & ((1u32 << len) - 1) as u16)
}

fn bf_set(f: u16, v: u16) -> Result<(), &'static str> {
    let (pos, len) = ((f >> 4) & 0xF, (f & 0xF) + 1);
    let mask = (((1u32 << len) - 1) as u16) << pos;
    let r = (f >> 8) as u8;
    let old = rr(r)?;
    rw(r, (old & !mask) | ((v << pos) & mask))
}

fn mem_write_word(addr: u16, value: u32, dmem: u16) -> Result<(), &'static str> {
    bf_set(BF_DMEM, dmem)?;
    rw(CF_MAD, addr)?;
    if amp::write_raw(&[CF_MEM, (value >> 16) as u8, (value >> 8) as u8, value as u8]) { Ok(()) } else { Err("memory write failed") }
}

fn mem_read_word(addr: u16, dmem: u16) -> Result<u32, &'static str> {
    bf_set(BF_DMEM, dmem)?;
    rw(CF_MAD, addr)?;
    let mut b = [0u8; 3];
    if !amp::read_block(CF_MEM, &mut b) {
        return Err("memory read failed");
    }
    Ok((b[0] as u32) << 16 | (b[1] as u32) << 8 | b[2] as u32)
}

// ---- the container

fn u32_at(o: usize) -> u32 {
    u32::from_le_bytes([CONTAINER[o], CONTAINER[o + 1], CONTAINER[o + 2], CONTAINER[o + 3]])
}

fn u16_at(o: usize) -> u16 {
    u16::from_le_bytes([CONTAINER[o], CONTAINER[o + 1]])
}

/// A descriptor pointer: (offset, type).
fn ptr(o: usize) -> (usize, u8) {
    let v = u32_at(o);
    ((v & 0xFF_FFFF) as usize, (v >> 24) as u8)
}

const T_PROFILE: u8 = 1;
const T_REGISTER: u8 = 2;
const T_FILE: u8 = 4;
const T_PATCH: u8 = 5;
const T_BITFIELD: u8 = 16;
const T_DEFAULT: u8 = 17;
const T_CMD: u8 = 21;

fn cstr(o: usize) -> &'static str {
    let mut e = o;
    while CONTAINER[e] != 0 {
        e += 1;
    }
    core::str::from_utf8(&CONTAINER[o..e]).unwrap_or("?")
}

/// The items of the (only) device list: (count, offset of the item pointers).
fn device_items() -> (usize, usize) {
    let (o, _) = ptr(0x2e);
    (CONTAINER[o] as usize, o + 12)
}

/// The items of profile `n` (counting the profiles in the device list): (count, offset of the item pointers).
fn profile_items(n: usize) -> Option<(usize, usize)> {
    let (count, items) = device_items();
    let mut seen = 0;
    for k in 0..count {
        let (o, t) = ptr(items + 4 * k);
        if t == T_PROFILE {
            if seen == n {
                let len = (u32_at(o) & 0xFF) as usize;
                return Some((len - 1, o + 8));
            }
            seen += 1;
        }
    }
    None
}

/// Write the bit fields and registers of an item list up to the first file, patch, profile or default marker. The amplifier's own enable bits (AMPE, DCA: register 0 bits 3
/// and 4) are skipped: the output stage stays off until the protection is loaded.
fn write_settings(count: usize, items: usize, stop_at_default: bool) -> Result<(), &'static str> {
    for k in 0..count {
        let (o, t) = ptr(items + 4 * k);
        match t {
            T_PATCH | T_FILE | T_PROFILE => break,
            T_DEFAULT if stop_at_default => break,
            T_BITFIELD => {
                let (v, f) = (u16_at(o), u16_at(o + 2));
                if f == 0x0030 || f == 0x0040 {
                    continue;
                }
                bf_set(f, v)?;
            }
            T_REGISTER => {
                let (a, v, m) = (CONTAINER[o], u16_at(o + 1), u16_at(o + 3));
                let old = rr(a)?;
                rw(a, (old & !m) | (v & m))?;
            }
            _ => {}
        }
    }
    Ok(())
}

// ---- messages to the amplifier's DSP

/// Send one message (the 3-byte command id, then the parameters as 24-bit words) to the DSP, wait for its acknowledgement and check its status word (0 = done).
fn dsp_msg(msg: &[u8]) -> Result<(), &'static str> {
    // the message goes to xmem[1..] (xmem[0] is the status word), through the auto-incrementing data port
    let cf = rr(CF_CTRL)?;
    let cf = (cf & !(3 << 1) & !(1 << 3)) | (DMEM_XMEM << 1); // data memory = xmem, auto increment on
    rw(CF_CTRL, cf)?;
    rw(CF_MAD, 1)?;
    let mut buf = [0u8; 1 + 240];
    buf[0] = CF_MEM;
    for chunk in msg.chunks(240) {
        buf[1..1 + chunk.len()].copy_from_slice(chunk);
        if !amp::write_raw(&buf[..1 + chunk.len()]) {
            return Err("message write failed");
        }
    }
    rw(CF_CTRL, cf | 1 << 8 | 1 << 4)?; // request the command, interrupt the DSP
    let mut status = u32::MAX;
    for _ in 0..200 {
        if rr(CF_STATUS)? >> 8 & 1 == 1 {
            // the answer: the status word at xmem[0]
            rw(CF_CTRL, 0x0002)?;
            rw(CF_MAD, 0)?;
            let mut b = [0u8; 3];
            if !amp::read_block(CF_MEM, &mut b) {
                return Err("status read failed");
            }
            status = (b[0] as u32) << 16 | (b[1] as u32) << 8 | b[2] as u32;
            if status != 0xC {
                break; // (not "busy")
            }
        }
        wait_ms(1);
    }
    if status == 0 {
        Ok(())
    } else {
        crate::kprintln!("[tfa] message {:02x?} answered with status {:#x}", &msg[..3.min(msg.len())], status);
        Err("the DSP did not accept the message")
    }
}

/// One file of the container (a descriptor: name pointer, size, the file): messages and the speaker file are sent, the volume-step file's first step is sent and its
/// register settings written. Header types (u16 little endian of two letters): "MG" message, "SP" speaker, "VP" volume steps.
fn write_file(o: usize) -> Result<(), &'static str> {
    let hdr = o + 8;
    let id = u16_at(hdr);
    let size = u16_at(hdr + 6) as usize; // length of the whole file
    match id {
        0x474D => {
            // "MG": 36-byte header, then the message
            crate::kprintln!("[tfa] message file {} bytes", size - 36);
            dsp_msg(&CONTAINER[hdr + 36..hdr + size])
        }
        0x5053 => {
            // "SP": the speaker file: 73-byte header, 3 bytes of firmware version, then the message
            crate::kprintln!("[tfa] speaker file {} (name {}) {} bytes", cstr(hdr + 36), cstr(hdr + 36 + 8), size - 76);
            dsp_msg(&CONTAINER[hdr + 76..hdr + size])
        }
        0x5056 => {
            // "VP": header, version (3), number of steps (1), then step 0: registers, messages
            let mut p = hdr + 36 + 4;
            let nregs = CONTAINER[p] as usize;
            let regs = p + 1;
            p = regs + 4 * nregs;
            let nmsg = CONTAINER[p] as usize;
            p += 1;
            for _ in 0..nmsg {
                let (t, len) = (CONTAINER[p], (CONTAINER[p + 1] as usize) << 16 | (CONTAINER[p + 2] as usize) << 8 | CONTAINER[p + 3] as usize);
                let body = p + 4;
                p = body + if t == 3 { len } else { len * 3 };
                if t == 3 {
                    continue; // tuning-tool information, not for the DSP
                }
                crate::kprintln!("[tfa] volume step 0: message type {t}, {len} words");
                dsp_msg(&CONTAINER[body..body + len * 3])?;
            }
            for k in 0..nregs {
                let at = regs + 4 * k;
                let field = u16::from_le_bytes([CONTAINER[at + 1], CONTAINER[at]]);
                let value = CONTAINER[at + 2] as u16;
                crate::kprintln!("[tfa] volume step 0: bit field {field:04x} = {value}");
                bf_set(field, value)?;
            }
            Ok(())
        }
        _ => Err("unknown file type in the container"),
    }
}

/// The device list's commands and files, then the profile's files (the vendor's `tfaContWriteFiles` and `tfaContWriteFilesProf`).
fn write_files() -> Result<(), &'static str> {
    let (count, items) = device_items();
    for k in 0..count {
        let (o, t) = ptr(items + 4 * k);
        match t {
            T_CMD => {
                let n = u16_at(o) as usize;
                dsp_msg(&CONTAINER[o + 2..o + 2 + n])?;
            }
            T_FILE => write_file(o)?,
            _ => {}
        }
    }
    let (pc, pi) = profile_items(0).ok_or("no profile")?;
    for k in 0..pc {
        let (o, t) = ptr(pi + 4 * k);
        if t == T_FILE {
            write_file(o)?;
        }
    }
    Ok(())
}

// ---- the sequence

/// reset, the optimal settings for revision 0x1A94 and the container's settings (the vendor's `tfa98xx_init`, `tfa9894_specific` and `tfaRunStartup`)
fn startup() -> Result<(), &'static str> {
    rw(0x00, 1 << 1)?; // I2CR: all registers to their defaults
    wait_ms(5);
    bf_set(BF_RST, 1)?; // the DSP in reset
    rw(0x0F, 0x5A6B)?; // unlock the settings
    let v = rr(0xFB)?;
    rw(0xA0, v ^ 0x005A)?;
    let rev = rr(0x03)?;
    if rev != 0x1A94 {
        return Err("not the TFA9894 revision this sequence is for");
    }
    for (r, v) in [(0x00, 0xA245), (0x01, 0x15DA), (0x02, 0x5288), (0x52, 0xBE17), (0x53, 0x0DBE), (0x56, 0x05C3), (0x57, 0x0344), (0x61, 0x0032), (0x71, 0x00CF), (0x72, 0x34A9), (0x73, 0x38C8), (0x76, 0x0067), (0x80, 0x0000), (0x81, 0x5799), (0x82, 0x0104)] {
        rw(r, v)?;
    }
    let (count, items) = device_items();
    write_settings(count, items, false)?; // the device's settings
    let (pc, pi) = profile_items(0).ok_or("no profile")?;
    write_settings(pc, pi, true)?; // the profile's settings (before its default section)
    // state "initCF": coolflux hardware accessible
    bf_set(BF_SBSL, 0)?;
    bf_set(BF_MANSCONF, 1)?;
    bf_set(BF_PWDN, 0)?;
    for _ in 0..50 {
        if bf_get(BF_CLKS)? == 1 {
            return Ok(());
        }
        wait_ms(1);
    }
    Err("the amplifier's clocks did not become stable")
}

/// set the cold-start flag (the vendor's `tfaRunColdboot`)
fn coldboot() -> Result<(), &'static str> {
    for _ in 0..10 {
        if bf_get(BF_ACS)? == 1 {
            return Ok(());
        }
        mem_write_word(CF_CONTROL, 1, DMEM_IOMEM)?;
    }
    Err("the cold-start flag does not set")
}

/// the patch of the device list: a header (6 bytes), then records of a 16-bit length and a raw I2C block
fn load_patch() -> Result<usize, &'static str> {
    let (count, items) = device_items();
    for k in 0..count {
        let (o, t) = ptr(items + 4 * k);
        if t != T_PATCH {
            continue;
        }
        let size = u32_at(o + 4) as usize; // the file
        let hdr = o + 8; // the vendor's header: 36 bytes, its size field (u16 at 6) is the length of the whole file
        let total = u16_at(hdr + 6) as usize;
        if total != size {
            crate::kprintln!("[tfa] patch sizes: file {size}, header {total}");
        }
        let data = &CONTAINER[hdr + 36..hdr + total];
        if data.len() < 6 {
            return Err("patch too short");
        }
        crate::kprintln!("[tfa] patch {} bytes, header {:02x?}", data.len(), &data[..6]);
        // the ROM check
        let rev = rr(0x03)?;
        let (check_rev, addr, val) = (data[0] as u16, (data[1] as u16) << 8 | data[2] as u16, (data[3] as u32) << 16 | (data[4] as u32) << 8 | data[5] as u32);
        if check_rev != 0xFF && check_rev != rev & 0xFF {
            return Err("patch is for another revision");
        }
        if addr != 0xFFFF {
            if bf_get(BF_CLKS)? != 1 {
                return Err("DSP subsystem not running");
            }
            if mem_read_word(addr, DMEM_XMEM)? != val {
                return Err("patch ROM id check failed");
            }
        } else if val != 0xFF_FFFF && val != 0 {
            let full = (data[5] as u16) << 8 | data[0] as u16;
            if full != rev {
                return Err("patch device check failed");
            }
        }
        coldboot()?;
        let mut i = 6;
        let mut records = 0;
        while i < data.len() {
            let n = data[i] as usize | (data[i + 1] as usize) << 8;
            i += 2;
            if i + n > data.len() {
                return Err("patch record outside the data");
            }
            if !amp::write_raw(&data[i..i + n]) {
                return Err("patch write failed");
            }
            i += n;
            records += 1;
        }
        return Ok(records);
    }
    Err("no patch in the container")
}

/// Bring the amplifier's DSP up, load its protection settings and read its firmware interface version. The output stage stays off (AMPE and DCA are not set).
/// Returns whether the amplifier is ready for `enable`.
pub fn prepare() -> bool {
    if CONTAINER.len() < 0x40 {
        crate::kprintln!("[tfa] no container file in this build (FAJITA_TFA_CNT)");
        return false;
    }
    crate::kprintln!("[tfa] container {} bytes", CONTAINER.len());
    let r = (|| -> Result<(), &'static str> {
        startup()?;
        crate::kprintln!("[tfa] initCF reached, status {:04x}, control {:04x}", rr(0x10)?, rr(0x00)?);
        let records = load_patch()?;
        crate::kprintln!("[tfa] patch loaded: {records} records");
        mem_write_word(512, 0, DMEM_XMEM)?; // the boot counter
        bf_set(BF_RST, 0)?; // release the DSP
        wait_ms(20);
        let v = mem_read_word(FW_VAR_API_VERSION, DMEM_XMEM)?;
        crate::kprintln!("[tfa] DSP released, firmware interface version word {v:06x}");
        write_files()?;
        crate::kprintln!("[tfa] all configuration messages accepted; status {:04x}, control {:04x}", rr(0x10)?, rr(0x00)?);
        Ok(())
    })();
    match r {
        Ok(()) => true,
        Err(e) => {
            crate::kprintln!("[tfa] stopped: {e}");
            power_down();
            false
        }
    }
}

const BF_CFSM: u16 = 0x5130;
const BF_AMPE: u16 = 0x0030;
const BF_DCA: u16 = 0x0040;

/// The bits of the status register that were set before the output was enabled and must stay so (over-temperature, over-voltage and under-voltage flags).
static BASE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

fn manstate() -> Result<u16, &'static str> {
    bf_get(0x1433)
}

/// Switch the output on (the vendor's operating state and un-mute): the amplifier's DSP is configured (SBSL), the boost converter on, the DSP's soft mute and the amplifier
/// still off; then the mute is released and the amplifier enabled. The audio stream must already run.
pub fn enable() -> Result<(), &'static str> {
    let st = rr(0x10)?;
    BASE.store((st & 0x1C) as u32, core::sync::atomic::Ordering::Relaxed);
    crate::kprintln!("[tfa] enabling: status {st:04x}, state {}, temperature {} C, battery code {}", manstate()?, rr(0x16)? & 0xFF, rr(0x15)? & 0x1FF);
    bf_set(BF_CFSM, 1)?; // muted by the DSP
    bf_set(BF_AMPE, 0)?;
    bf_set(BF_DCA, 1)?; // boost converter
    bf_set(BF_SBSL, 1)?; // coolflux configured: operating state
    wait_ms(20);
    crate::kprintln!("[tfa] operating, muted: status {:04x}, state {}", rr(0x10)?, manstate()?);
    check()?;
    bf_set(BF_CFSM, 0)?; // un-mute
    bf_set(BF_AMPE, 1)?; // output stage on
    wait_ms(20);
    crate::kprintln!("[tfa] output on: status {:04x}, state {}, control {:04x}", rr(0x10)?, manstate()?, rr(0x00)?);
    check()
}

/// Look for faults: the status flags for over-temperature, over-voltage and under-voltage must not change, no over-current, no watchdog, no alarm state and no
/// speaker-damage request from the DSP.
pub fn check() -> Result<(), &'static str> {
    let st = rr(0x10)?;
    let base = BASE.load(core::sync::atomic::Ordering::Relaxed) as u16;
    if st & 0x1C != base {
        return Err("a protection flag changed");
    }
    if st & (1 << 5) != 0 {
        return Err("over-current");
    }
    if st & (1 << 10) != 0 {
        return Err("watchdog");
    }
    if rr(0x11)? & (1 << 9) != 0 {
        return Err("alarm state");
    }
    if rr(CF_CTRL)? & (1 << 13) != 0 {
        return Err("speaker damage requested by the DSP");
    }
    Ok(())
}

/// Mute, switch the output stage off and put the amplifier into power-down.
pub fn power_down() {
    let _ = bf_set(BF_CFSM, 1);
    let _ = bf_set(BF_AMPE, 0);
    let _ = bf_set(BF_DCA, 0);
    wait_ms(10);
    let _ = rw(0x00, 0x8245); // powered down, amplifier off
    crate::kprintln!("[tfa] powered down: control {:x?}, status {:x?}", amp::read_reg(0x00), amp::read_reg(0x10));
}

// SPDX-License-Identifier: GPL-2.0-only
//! Reading the PM8998 power-management chip over SPMI, through the SDM845's PMIC arbiter (v3) and its "observer" (read-only) channels. Used for
//! the volume keys, which are PM8998 GPIOs: volume down is GPIO 5, volume up GPIO 6, both inputs with pull-ups (pressed = 0), from the phone's
//! own device tree and `sdm845-oneplus-common.dtsi`.
//!
//! Nothing is ever written to the PMIC: a channel's command register in the observer region only starts a read.
//!
//! Arbiter layout: Linux `drivers/spmi/spmi-pmic-arb.c` (v2/v3: the APID table at core + 0x800 + 4*apid, entry bits 19:8 = PPID; the channel of
//! `apid` at `0x1000*ee + 0x8000*apid`; command = opcode << 27 | (register & 0xff) << 4 | (bytes - 1); STATUS bit 0 done, bits 1..3 failure;
//! RDATA0 at 0x18). Addresses from the phone's tree (`qcom,spmi-pmic-arb`: core 0x0C44_0000, obsrvr 0x0E60_0000, ee 0).
use core::ptr::{read_volatile, write_volatile};

pub const CORE: usize = 0x0C44_0000;
const CORE_SIZE: usize = 0x1100;
pub const OBSRVR: usize = 0x0E60_0000;
const APID_MAP: usize = 0x800;
const APID_MAP_V5: usize = 0x900;
const EE: usize = 0;
const CMD: usize = 0x00;
const STATUS: usize = 0x08;
const RDATA0: usize = 0x18;
const OP_EXT_READL: u32 = 1;

fn r32(pa: usize) -> u32 {
    // SAFETY: callers pass a register of the PMIC arbiter (core table or an observer channel), which lies in the device block `map_devices`
    // maps; aligned volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

/// The arbiter's version register (v3: 0x3000_0000..0x5000_0000).
pub fn version() -> u32 {
    r32(CORE)
}

/// The channel (APID) of peripheral `ppid` = slave id << 8 | (register >> 8). The table starts at core + 0x800 (v2, v3) or + 0x900 (v5).
fn apid_of(ppid: u32, map: usize) -> Option<usize> {
    (0..(CORE_SIZE - map) / 4).find(|&apid| {
        let v = r32(CORE + map + 4 * apid);
        v != 0 && (v >> 8) & 0xFFF == ppid
    })
}

/// The arbiter's configuration block: the ownership table at +0x700, a word an APID, bits 2:0 = the execution environment that may write the peripheral (`pmic_arb_apid_owner_v2`).
const CNFG: usize = 0x0C40_A000;

/// The write channel of peripheral `ppid` (slave id << 8 | peripheral) for execution environment 0: its physical address, `chnls` (0x0C60_0000) + 0x10000 an APID (v5:
/// `pmic_arb_offset_v5`, the read-write channel; the observer channels the input task reads through are 0x80 apart and are another region). Only an APID this environment owns
/// qualifies (a peripheral can be on several, as Linux's `pmic_arb_read_apid_map_v5` handles it); a channel of one it does not own would answer "denied". A channel is 64 KiB of its
/// own: a window on it reaches nothing else.
pub fn write_channel(ppid: u32) -> Option<usize> {
    if !(0x5000_0000..0x7000_0000).contains(&version()) {
        return None;
    }
    let apid = (0..(CORE_SIZE - APID_MAP_V5) / 4).find(|&apid| {
        let v = r32(CORE + APID_MAP_V5 + 4 * apid);
        v != 0 && (v >> 8) & 0xFFF == ppid && r32(CNFG + 0x700 + 4 * apid) & 7 == EE as u32
    })?;
    Some(0x0C60_0000 + 0x10000 * apid)
}

/// Read one register (`sid`: the chip's slave id, 0 for PM8998; `addr`: 16-bit register address).
pub fn read(sid: u32, addr: u32) -> Option<u8> {
    let v = version();
    // v2/v3: table at 0x800, observer channels 0x8000 apart; v5 (the 6T reads 0x5000_0000): table at 0x900, channels 0x80 apart
    // (`pmic_arb_apid_map_offset_v5`, `pmic_arb_offset_v5`); register layout and command format are the same
    let (map, ee_stride, apid_stride) = match v {
        0x2000_0000..0x5000_0000 => (APID_MAP, 0x1000, 0x8000),
        0x5000_0000..0x7000_0000 => (APID_MAP_V5, 0x10000, 0x80),
        _ => return None, // (an arbiter version whose layout this file does not know)
    };
    let chan = OBSRVR + ee_stride * EE + apid_stride * apid_of(sid << 8 | addr >> 8, map)?;
    // SAFETY: the command register of an observer channel (read-only channels: a command only starts a read); aligned volatile write.
    unsafe { write_volatile((chan + CMD) as *mut u32, OP_EXT_READL << 27 | (addr & 0xFF) << 4) };
    for _ in 0..100_000 {
        let st = r32(chan + STATUS);
        if st & 0b1110 != 0 {
            return None; // failed, denied or dropped
        }
        if st & 1 != 0 {
            return Some(r32(chan + RDATA0) as u8);
        }
    }
    None
}

/// PM8998 GPIO `n` (1-based, as the device tree numbers them): pressed if it is an enabled input reading 0. `None` if it could not be read.
fn key_down(n: u32) -> Option<bool> {
    let base = 0xC000 + (n - 1) * 0x100;
    if read(0, base + 0x04)? != 0x10 {
        return None; // (TYPE: not a GPIO peripheral answering: the read went somewhere else)
    }
    let en = read(0, base + 0x46)?; // EN_CTL: bit 7 = the pin is enabled
    let rt = read(0, base + 0x10)?; // RT_STS: bit 0 = the pin's level
    Some(en & 0x80 != 0 && rt & 1 == 0)
}

/// Volume down; `None` when it cannot be read, or when both keys read as held (taken as a bad read rather than a request: holding
/// volume-down makes the kernel run its self-tests, and a false "held" did that on the phone once).
pub fn volume_down() -> Option<bool> {
    let (down, up) = (key_down(5)?, key_down(6)?);
    (!(down && up)).then_some(down)
}

pub fn volume_up() -> Option<bool> {
    key_down(6)
}

/// The PM8998's real-time clock (peripheral 0x60, the `qcom,pm8941-rtc` register set of Linux `drivers/rtc/rtc-pm8xxx.c`): `(seconds, enabled)`. CTRL (0x6046) bit 7 = the counter
/// runs; READ (0x6048..0x604B) is the 32-bit count, least significant byte first (reading that one latches the others). Read twice, and only a pair that agrees counts (a carry between
/// the bytes would give a wild value). Read only, like everything in this file.
pub fn rtc_seconds() -> Option<(u32, bool)> {
    let enabled = read(0, 0x6046)? & 0x80 != 0;
    let once = || -> Option<u32> {
        let b0 = read(0, 0x6048)? as u32;
        let (b1, b2, b3) = (read(0, 0x6049)? as u32, read(0, 0x604A)? as u32, read(0, 0x604B)? as u32);
        Some(b0 | b1 << 8 | b2 << 16 | b3 << 24)
    };
    let (a, b) = (once()?, once()?);
    // (a second can pass between the two: one apart is the same time)
    (b.wrapping_sub(a) <= 1).then_some((b, enabled))
}


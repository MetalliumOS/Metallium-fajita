// SPDX-License-Identifier: GPL-2.0-only
//! Reading the PM8998 power-management chip over SPMI, through the SDM845's PMIC arbiter (v3) and its "observer" (read-only) channels. Used for
//! the volume keys, which are PM8998 GPIOs: volume down is GPIO 5, volume up GPIO 6, both inputs with pull-ups (pressed = 0), from the phone's
//! own device tree and `sdm845-oneplus-common.dtsi`.
//!
//! A channel's command register in the observer region only starts a read. The one thing this file writes to the PMIC is what the phone does when the SoC lets go of PS_HOLD
//! ([`arm_power_off`]); the haptics' registers are the power service's, through a window on their own write channel.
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

/// The PM8998's power-on peripheral (slave 0, peripheral 0x08) and its registers, as Linux `drivers/input/misc/pm8941-pwrkey.c` uses them.
const PON_PPID: u32 = 0x008;
const PON_REV2: u32 = 0x801;
const PON_PS_HOLD_RST_CTL: u32 = 0x85A;
const PON_PS_HOLD_RST_CTL2: u32 = 0x85B;
const PON_PS_HOLD_ENABLE: u8 = 0x80;
const PON_PS_HOLD_SHUTDOWN: u8 = 4;

fn write(channel: usize, addr: u32, v: u8) -> bool {
    // SAFETY: the data and command registers of a PMIC arbiter write channel this environment owns (`write_channel`), in the device block `map_devices` maps; aligned volatile writes.
    unsafe {
        write_volatile((channel + 0x10) as *mut u32, v as u32);
        write_volatile((channel + CMD) as *mut u32, (addr & 0xFF) << 4); // (opcode 0: extended write long; one byte)
    }
    for _ in 0..100_000 {
        let st = r32(channel + STATUS);
        if st & 0b1110 != 0 {
            return false;
        }
        if st & 1 != 0 {
            return true;
        }
    }
    false
}

/// What the power-on block is set to, for the log: (its write channel if this environment owns it, revision, PS_HOLD control, PS_HOLD control 2).
pub fn power_on_state() -> (Option<usize>, Option<u8>, Option<u8>, Option<u8>) {
    (write_channel(PON_PPID), read(0, PON_REV2), read(0, PON_PS_HOLD_RST_CTL), read(0, PON_PS_HOLD_RST_CTL2))
}

/// Have the PMIC switch the phone off, rather than reset it, when PS_HOLD drops (PSCI SYSTEM_OFF drops it). Without this the "switched off" phone kept its state, and the next
/// boot stopped where it loads the IPA's firmware. The order is Linux's: the function off, three sleep clock cycles, the kind, the function on. `false`: nothing to do it with.
pub fn arm_power_off(pause: impl Fn()) -> bool {
    let (Some(ch), Some(rev), Some(ctl), Some(ctl2)) = power_on_state() else { return false };
    let (enable_at, enable) = if rev == 0 { (PON_PS_HOLD_RST_CTL, ctl) } else { (PON_PS_HOLD_RST_CTL2, ctl2) };
    if !write(ch, enable_at, enable & !PON_PS_HOLD_ENABLE) {
        return false;
    }
    pause();
    let kind = write(ch, PON_PS_HOLD_RST_CTL, (ctl & !0x0F) | PON_PS_HOLD_SHUTDOWN);
    pause();
    // (on again whether or not the kind was taken: PS_HOLD must keep doing something)
    let after = if enable_at == PON_PS_HOLD_RST_CTL { (ctl & !0x0F) | PON_PS_HOLD_SHUTDOWN } else { enable };
    write(ch, enable_at, after | PON_PS_HOLD_ENABLE) && kind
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


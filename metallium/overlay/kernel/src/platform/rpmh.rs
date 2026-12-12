// SPDX-License-Identifier: GPL-2.0-only
//! Requests to the SDM845's always-on processor (AOP) through RPMh: how the application cores switch a PMIC regulator on. The regulators of
//! the PM8998 belong to the AOP; a core asks for a voltage, a mode and "enabled" by writing commands into a TCS (trigger command set) of its
//! RSC (resource state coordinator), and the AOP votes them in.
//!
//! * The address of a resource ("ldoa28") is looked up in the command database the boot firmware leaves in memory (`aop-cmd-db` at
//!   0x85FE_0000): Linux `drivers/soc/qcom/cmd-db.c`.
//! * The apps RSC's DRV 2 (0x179E_0000, TCS block at +0xD00; active TCSes 0 and 1): `sdm845.dtsi`, `drivers/soc/qcom/rpmh-rsc.c` (register
//!   offsets for RSC v2.7 and v3.0, chosen from the RSC's id register as Linux does).
//! * Regulator registers inside a resource (+0 voltage in mV, +4 enable, +8 mode; PMIC4 LDO high-power mode = 7):
//!   `drivers/regulator/qcom-rpmh-regulator.c`.
//!
//! Only active TCS 0 is used, only while nothing else does (the kernel owns the application cores; ABL has handed over), and each request
//! waits for the AOP's completion.
use core::ptr::{read_volatile, write_volatile};

const CMD_DB: u64 = 0x85FE_0000;
const CMD_DB_SIZE: u64 = 0x2_0000;
const DRV: usize = 0x179E_0000;
const TCS_BASE: usize = DRV + 0xD00;
const TCS_STRIDE: usize = 672;
const IRQ_ENABLE: usize = 0x00;
const IRQ_STATUS: usize = 0x04;
const IRQ_CLEAR: usize = 0x08;
const AMC_MODE_ENABLE: u32 = 1 << 16;
const AMC_MODE_TRIGGER: u32 = 1 << 24;
/// MSGID: a write of 4 bytes that wants a response (`CMD_MSGID_LEN` 8 | `RESP_REQ` | `WRITE`).
const MSGID_WRITE_RESP: u32 = 8 | 1 << 8 | 1 << 16;
const TCS: usize = 0;

/// Per-TCS and per-command register offsets of an RSC version.
struct Layout {
    cmd_stride: usize,
    control: usize,
    cmd_enable: usize,
    msgid: usize,
    addr: usize,
    data: usize,
}
const V2_7: Layout = Layout { cmd_stride: 20, control: 0x14, cmd_enable: 0x1C, msgid: 0x30, addr: 0x34, data: 0x38 };
const V3_0: Layout = Layout { cmd_stride: 24, control: 0x24, cmd_enable: 0x2C, msgid: 0x34, addr: 0x38, data: 0x3C };

fn r(pa: usize) -> u32 {
    // SAFETY: callers pass a register of the apps RSC's DRV 2 (0x179E_0000..+0x10000), in the device block `map_devices` maps. Aligned
    // volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write: only TCS 0's registers and the TCS block's IRQ registers are written.
    unsafe { write_volatile(pa as *mut u32, v) }
}

fn byte(pa: u64) -> u8 {
    // SAFETY: `pa` is inside the command database's 128 KiB (checked by callers), firmware-reserved DRAM in the first GiB, read through the
    // low device window; single-byte volatile read.
    unsafe { read_volatile(super::fdt::low_ptr(pa) as *const u8) }
}

fn le(pa: u64, n: u64) -> u64 {
    (0..n).fold(0, |v, i| v | (byte(pa + i) as u64) << (8 * i))
}

/// The RPMh address of resource `name` (at most 8 characters), from the command database.
pub fn address(name: &[u8]) -> Option<u32> {
    if name.len() > 8 || [byte(CMD_DB + 4), byte(CMD_DB + 5), byte(CMD_DB + 6), byte(CMD_DB + 7)] != [0xDB, 0x30, 0x03, 0x0C] {
        return None;
    }
    let data = CMD_DB + 0x90;
    for i in 0..8u64 {
        let h = CMD_DB + 8 + 16 * i; // rsc_hdr: slv_id, header_offset, data_offset, cnt
        if le(h, 2) == 0 {
            break;
        }
        let (first, cnt) = (data + le(h + 2, 2), le(h + 6, 2));
        for k in 0..cnt {
            let e = first + 24 * k; // entry_header: id[8], priority[2], addr, len, offset
            if e + 24 > CMD_DB + CMD_DB_SIZE {
                return None;
            }
            if (0..8).all(|j| byte(e + j as u64) == name.get(j).copied().unwrap_or(0)) {
                return Some(le(e + 16, 4) as u32);
            }
        }
    }
    None
}

/// The auxiliary data of resource `name` in the command database (`cmd_db_read_aux_data`): up to `out.len()` little-endian 16-bit words (the ARC
/// level lists of "cx.lvl", "gfx.lvl", "mx.lvl"). Returns how many the database holds (0 if the resource is not there).
pub fn aux_u16(name: &[u8], out: &mut [u16]) -> usize {
    if name.len() > 8 || [byte(CMD_DB + 4), byte(CMD_DB + 5), byte(CMD_DB + 6), byte(CMD_DB + 7)] != [0xDB, 0x30, 0x03, 0x0C] {
        return 0;
    }
    let data = CMD_DB + 0x90;
    for i in 0..8u64 {
        let h = CMD_DB + 8 + 16 * i;
        if le(h, 2) == 0 {
            break;
        }
        let (first, cnt, data_off) = (data + le(h + 2, 2), le(h + 6, 2), le(h + 4, 2));
        for k in 0..cnt {
            let e = first + 24 * k;
            if e + 24 > CMD_DB + CMD_DB_SIZE {
                return 0;
            }
            if (0..8).all(|j| byte(e + j as u64) == name.get(j).copied().unwrap_or(0)) {
                let (len, off) = (le(e + 20, 2), le(e + 22, 2));
                let at = data + data_off + off;
                if at + len > CMD_DB + CMD_DB_SIZE {
                    return 0;
                }
                for (n, o) in out.iter_mut().enumerate().take((len / 2) as usize) {
                    *o = le(at + 2 * n as u64, 2) as u16;
                }
                return (len / 2) as usize;
            }
        }
    }
    0
}

fn now() -> u64 {
    let c: u64;
    // SAFETY: reads the generic counter (the build makes this the virtual one); no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntpct_el0", out(reg) c, options(nomem, nostack)) };
    c
}

/// Send `cmds` (address, data) as one request through TCS 0 and wait (at most 50 ms) for the AOP's completion.
pub fn write(cmds: &[(u32, u32)]) -> Result<(), &'static str> {
    if cmds.is_empty() || cmds.len() > 16 {
        return Err("bad request");
    }
    let l = if (r(DRV) >> 16) & 0xFF >= 3 { &V3_0 } else { &V2_7 };
    let tcs = TCS_BASE + TCS_STRIDE * TCS;
    if r(tcs + l.control) & AMC_MODE_TRIGGER != 0 || r(tcs + l.cmd_enable) != 0 {
        return Err("TCS 0 is busy");
    }
    w(TCS_BASE + IRQ_CLEAR, 1 << TCS);
    w(TCS_BASE + IRQ_ENABLE, r(TCS_BASE + IRQ_ENABLE) | 1 << TCS);
    let mut enable = 0;
    for (j, &(addr, data)) in cmds.iter().enumerate() {
        let c = tcs + l.cmd_stride * j;
        w(c + l.msgid, MSGID_WRITE_RESP);
        w(c + l.addr, addr);
        w(c + l.data, data);
        enable |= 1 << j;
    }
    w(tcs + l.cmd_enable, enable);
    // the trigger as Linux sets it: clear TRIGGER, clear ENABLE, set ENABLE, then ENABLE | TRIGGER
    let ctl = r(tcs + l.control) & !(AMC_MODE_TRIGGER | AMC_MODE_ENABLE);
    w(tcs + l.control, ctl);
    w(tcs + l.control, ctl | AMC_MODE_ENABLE);
    w(tcs + l.control, ctl | AMC_MODE_ENABLE | AMC_MODE_TRIGGER);
    let start = now();
    let done = loop {
        if r(TCS_BASE + IRQ_STATUS) & 1 << TCS != 0 {
            break true;
        }
        if now().wrapping_sub(start) > 960_000 {
            break false; // 50 ms at 19.2 MHz
        }
    };
    // release the TCS either way
    w(tcs + l.control, r(tcs + l.control) & !(AMC_MODE_TRIGGER | AMC_MODE_ENABLE));
    w(tcs + l.cmd_enable, 0);
    w(TCS_BASE + IRQ_CLEAR, 1 << TCS);
    if done { Ok(()) } else { Err("the AOP did not complete the request") }
}

/// Switch a PMIC4 LDO on at `mv` millivolts in high-power mode (voltage, mode, then enable, in one request: what Linux's driver sends).
pub fn ldo_on(name: &[u8], mv: u32) -> Result<u32, &'static str> {
    let a = address(name).ok_or("not in the command database")?;
    write(&[(a, mv), (a + 8, 7), (a + 4, 1)])?;
    Ok(a)
}

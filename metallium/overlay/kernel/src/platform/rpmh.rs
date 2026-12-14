// SPDX-License-Identifier: GPL-2.0-only
//! The command database the boot firmware leaves in memory (`aop-cmd-db` at 0x85FE_0000): Linux `drivers/soc/qcom/cmd-db.c`. The kernel only reads the auxiliary data (the ARC
//! level lists of "cx.lvl", "gfx.lvl", "mx.lvl") for the GPU's bring-up (`adreno.rs`, until it moves to the GPU task). Requests to the always-on processor through RPMh (switching
//! a regulator on) are the power service's (`user/src/powerd.rs`), the RSC's one owner.
//!
use core::ptr::read_volatile;

const CMD_DB: u64 = 0x85FE_0000;
const CMD_DB_SIZE: u64 = 0x2_0000;
fn byte(pa: u64) -> u8 {
    // SAFETY: `pa` is inside the command database's 128 KiB (checked by callers), firmware-reserved DRAM in the first GiB, read through the
    // low device window; single-byte volatile read.
    unsafe { read_volatile(super::fdt::low_ptr(pa) as *const u8) }
}

fn le(pa: u64, n: u64) -> u64 {
    (0..n).fold(0, |v, i| v | (byte(pa + i) as u64) << (8 * i))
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

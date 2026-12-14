// SPDX-License-Identifier: GPL-2.0-only
//! Survey of the loudspeaker amplifier: the 6T has an NXP TFA9894 smart amplifier at I2C address 0x34 on `i2c4` (the SDM845's QUP wrapper 0, serial engine 4 at
//! 0x0089_0000, GPIO 89 (function 2) and 90 (function 3) "qup4" on the SOUTH tile; `sdm845-oneplus-fajita.dts`: "nxp,tfa9894 @ 0x34", `sdm845.dtsi`: `i2c4`, `pinctrl-sdm845.c`,
//! `gcc-sdm845.c`: wrapper 0 master AHB bit 6 / halt 0x17004, slave AHB bit 7 / 0x17008, `gcc_qupv3_wrap0_s4_clk` bit 14 / halt 0x174F0, root 0x174F4).
//! With `FAJITA_AMP_SURVEY=1` the kernel clocks the engine, sets the pins, scans the bus with one-byte reads (nothing is written to any device) and reads the
//! amplifier's identification register (the TFA98xx registers are 16 bits, big endian, one-byte register number; register 0x03 holds the device id, 0x94xx for
//! the TFA9894). The master is the one the input task uses (`user/src/i2c.rs`), here with the kernel's counter for time-outs.
use super::touch::{pin, r, w, GCC, GCC_BRANCH_VOTE_1};
use core::ptr::{read_volatile, write_volatile};

const SE: usize = 0x0089_0000;
const TLMM_SOUTH: usize = 0x0340_0000 + 0x0090_0000;
const BRANCH: usize = 0x174F0;
const CMD_RCGR: usize = 0x174F4;

const FW_REVISION_RO: usize = 0x68;
const HW_PARAM_0: usize = 0xE24;
const M_CMD0: usize = 0x600;
const M_CMD_CTRL: usize = 0x604;
const M_IRQ_STATUS: usize = 0x610;
const M_IRQ_EN: usize = 0x614;
const M_IRQ_CLEAR: usize = 0x618;
const S_IRQ_CLEAR: usize = 0x648;
const TX_FIFO: usize = 0x700;
const RX_FIFO: usize = 0x780;
const TX_FIFO_STATUS: usize = 0x800;
const RX_FIFO_STATUS: usize = 0x804;

fn micros() -> u64 {
    let c: u64;
    // SAFETY: reads the generic counter (19.2 MHz); no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c, options(nomem, nostack)) };
    c / 19
}

fn se_r(off: usize) -> u32 {
    // SAFETY: a register of serial engine 4 (16 KiB in the low device block), clocked by `power_on`; aligned volatile read.
    unsafe { read_volatile((SE + off) as *const u32) }
}

fn se_w(off: usize, v: u32) {
    // SAFETY: as `se_r`, for a write.
    unsafe { write_volatile((SE + off) as *mut u32, v) }
}

fn power_on() -> Result<(), &'static str> {
    w(GCC + GCC_BRANCH_VOTE_1, r(GCC + GCC_BRANCH_VOTE_1) | 1 << 6 | 1 << 7 | 1 << 14);
    for branch in [0x17004, 0x17008, BRANCH] {
        if !(0..1_000_000).any(|_| r(GCC + branch) & 1 << 31 == 0) {
            return Err("a serial-engine clock did not start");
        }
    }
    let level = if r(GCC + CMD_RCGR + 0x14) & 1 == 0 {
        w(GCC + CMD_RCGR + 4, 0x1);
        w(GCC + CMD_RCGR, r(GCC + CMD_RCGR) | 1);
        if !(0..1_000_000).any(|_| r(GCC + CMD_RCGR) & 1 == 0) {
            return Err("the serial engine's clock root did not update");
        }
        0
    } else {
        (0..8)
            .find(|&l| {
                let c = r(GCC + CMD_RCGR + 0x1C + 4 * l);
                c & 0x1F == 1 && (c >> 8) & 7 == 0 && (c >> 12) & 3 == 0
            })
            .ok_or("no 19.2 MHz level in the serial engine's clock table")?
    };
    se_w(0x7C, level as u32);
    // function numbers count the names in `pinctrl-sdm845.c`'s PINGROUP lines (1 is the first): gpio89 = tsif1_clk, qup4 (2); gpio90 = tsif1_en, mdp_vsync0, qup4 (3)
    w(pin(TLMM_SOUTH, 89), 2 << 2); // function qup4, 2 mA, no pull (the board has the pull-ups)
    w(pin(TLMM_SOUTH, 90), 3 << 2);
    crate::kprintln!("[amp] serial engine 4 clocked (DFS level {level}), pins 89/90 set");
    Ok(())
}

fn init() -> Result<u32, &'static str> {
    if (se_r(FW_REVISION_RO) >> 8) & 0xFF != 3 {
        return Err("serial engine 4 is not loaded with the I2C protocol");
    }
    let depth = (se_r(HW_PARAM_0) >> 16) & 0x3F;
    se_w(0xE18, 0);
    se_w(M_IRQ_CLEAR, !0);
    se_w(S_IRQ_CLEAR, !0);
    se_w(0xE1C, !0);
    se_w(0x28, se_r(0x28) | 0x7F);
    se_w(0xE30, se_r(0xE30) | 0xF);
    se_w(0x24, 0x7F);
    se_w(0x20, 1);
    se_w(0x258, se_r(0x258) & !1);
    se_w(0x810, depth - 1);
    se_w(0x814, depth);
    se_w(M_IRQ_EN, 0x33C0_007E | 1 << 0 | 1 << 26 | 1 << 27 | 1 << 30);
    se_w(0x260, 0x7F8FE);
    se_w(0x264, 0xFFEFE);
    se_w(0x284, 0x7F8FE);
    se_w(0x288, 0xFFEFE);
    se_w(0x254, 0);
    se_w(0x48, 7 << 4 | 1); // 100 kHz
    se_w(0x278, 10 << 20 | 11 << 10 | 26);
    Ok(depth)
}

const M_ERR: u32 = 1 << 1 | 1 << 2 | 1 << 3 | 1 << 5 | 1 << 10;

fn finish() -> Result<(), &'static str> {
    let t = micros();
    loop {
        let st = se_r(M_IRQ_STATUS);
        if st & M_ERR != 0 {
            se_w(M_IRQ_CLEAR, st);
            return Err(if st & 1 << 10 != 0 { "NACK" } else { "bus error" });
        }
        if st & 1 != 0 {
            se_w(M_IRQ_CLEAR, st);
            return Ok(());
        }
        if micros() - t > 50_000 {
            se_w(M_CMD_CTRL, 1 << 2);
            let t2 = micros();
            while micros() - t2 < 1000 {}
            se_w(M_CMD_CTRL, 1 << 1);
            let t3 = micros();
            while micros() - t3 < 1000 {}
            se_w(M_IRQ_CLEAR, !0);
            return Err("timed out");
        }
    }
}

fn write(addr: u32, data: &[u8], depth: u32) -> Result<(), &'static str> {
    se_w(M_IRQ_CLEAR, !0);
    se_w(0x26C, data.len() as u32);
    se_w(M_CMD0, 1 << 27 | addr << 9 | 1 << 2); // write, stop stretched (a repeated start follows)
    for chunk in data.chunks(4) {
        let t = micros();
        while se_r(TX_FIFO_STATUS) & 0x0FFF_FFFF >= depth {
            if micros() - t > 5000 || se_r(M_IRQ_STATUS) & M_ERR != 0 {
                return finish();
            }
        }
        se_w(TX_FIFO, chunk.iter().enumerate().fold(0, |v, (i, &b)| v | (b as u32) << (8 * i)));
    }
    finish()
}

fn read(addr: u32, out: &mut [u8]) -> Result<(), &'static str> {
    se_w(M_IRQ_CLEAR, !0);
    se_w(0x270, out.len() as u32);
    se_w(M_CMD0, 2 << 27 | addr << 9);
    let (mut got, t) = (0, micros());
    while got < out.len() {
        let words = se_r(RX_FIFO_STATUS) & 0x1FF_FFFF;
        for _ in 0..words {
            let v = se_r(RX_FIFO);
            for i in 0..4 {
                if got < out.len() {
                    out[got] = (v >> (8 * i)) as u8;
                    got += 1;
                }
            }
        }
        if words == 0 && (se_r(M_IRQ_STATUS) & M_ERR != 0 || micros() - t > 5000) {
            return finish().and(Err("short read"));
        }
    }
    finish()
}

static DEPTH: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// A 16-bit register of the amplifier, once `survey` has set the bus up (None before that or when the chip does not answer).
pub fn read_reg(reg: u8) -> Option<u16> {
    let depth = DEPTH.load(core::sync::atomic::Ordering::Relaxed);
    if depth == 0 {
        return None;
    }
    let mut v = [0u8; 2];
    write(0x34, &[reg], depth).and_then(|_| read(0x34, &mut v)).ok().map(|_| u16::from_be_bytes(v))
}

/// Write a 16-bit register (big endian) of the amplifier, once `survey` has set the bus up.
pub fn write_reg(reg: u8, val: u16) -> bool {
    let depth = DEPTH.load(core::sync::atomic::Ordering::Relaxed);
    depth != 0 && write(0x34, &[reg, (val >> 8) as u8, val as u8], depth).is_ok()
}

/// `data[0]` is the register, the rest the bytes written to it and the following registers (one I2C transfer), once `survey` has set the bus up.
pub fn write_raw(data: &[u8]) -> bool {
    let depth = DEPTH.load(core::sync::atomic::Ordering::Relaxed);
    depth != 0 && write(0x34, data, depth).is_ok()
}

/// Read `out.len()` bytes starting at register `reg` (a register-address write, then a repeated-start read).
pub fn read_block(reg: u8, out: &mut [u8]) -> bool {
    let depth = DEPTH.load(core::sync::atomic::Ordering::Relaxed);
    depth != 0 && write(0x34, &[reg], depth).and_then(|_| read(0x34, out)).is_ok()
}

pub fn survey() {
    if let Err(e) = power_on() {
        crate::kprintln!("[amp] not powered: {e}");
        return;
    }
    let depth = match init() {
        Ok(d) => d,
        Err(e) => {
            crate::kprintln!("[amp] {e}");
            return;
        }
    };
    crate::kprintln!("[amp] pins: gpio89 (SDA) cfg {:#x} in {}, gpio90 (SCL) cfg {:#x} in {}", r(pin(TLMM_SOUTH, 89)), r(pin(TLMM_SOUTH, 89) + 4) & 1, r(pin(TLMM_SOUTH, 90)), r(pin(TLMM_SOUTH, 90) + 4) & 1);
    crate::kprintln!("[amp] engine: fw rev {:#x}, tx depth {depth}, status {:#x}, geni status {:#x}", se_r(FW_REVISION_RO), se_r(M_IRQ_STATUS), se_r(0x40));
    DEPTH.store(depth, core::sync::atomic::Ordering::Relaxed);
    // who answers a one-byte read?
    let mut found = [0u8; 16];
    let mut n = 0;
    for addr in 0x08u32..0x78 {
        let mut b = [0u8; 1];
        if read(addr, &mut b).is_ok() && n < found.len() {
            found[n] = addr as u8;
            n += 1;
        }
    }
    {
        let mut b = [0u8; 1];
        let e = read(0x34, &mut b);
        crate::kprintln!("[amp] one read at 0x34: {:?}; status {:#x}, geni {:#x}", e, se_r(M_IRQ_STATUS), se_r(0x40));
    }
    crate::kprintln!("[amp] i2c4: addresses answering a read: {:02x?}", &found[..n]);
    // the amplifier's id: register 0x03, then a few more
    for reg in [0x00u8, 0x01, 0x02, 0x03, 0x04, 0x05, 0x09, 0x0F] {
        let mut v = [0u8; 2];
        let res = write(0x34, &[reg], depth).and_then(|_| read(0x34, &mut v));
        match res {
            Ok(()) => crate::kprintln!("[amp] tfa 0x34 reg {reg:#04x} = {:#06x}", u16::from_be_bytes(v)),
            Err(e) => crate::kprintln!("[amp] tfa 0x34 reg {reg:#04x}: {e}"),
        }
    }
}

// SPDX-License-Identifier: GPL-2.0-only
//! A QUP v3 serial engine as an I2C master, polled, FIFO mode: the engine's registers are mapped by the caller (a kernel object the platform hands
//! the input task). Shared by the touchscreen (`touch.rs`, engine 12) and the battery gauge (`gauge.rs`, engine 10). The kernel has powered the
//! engine, set its pins and its clock root before (`kernel/src/platform/touch.rs`, `gauge.rs`).
//! Linux `drivers/i2c/busses/i2c-qcom-geni.c`, `drivers/soc/qcom/qcom-geni-se.c`, `include/linux/soc/qcom/geni-se.h`
//! (4 bytes a FIFO word, first byte lowest).
use core::ptr::{read_volatile, write_volatile};
use metallium_driver_rt::*;

// GENI serial-engine registers
const FORCE_DEFAULT: usize = 0x20;
const OUTPUT_CTRL: usize = 0x24;
const CGC_CTRL: usize = 0x28;
const SER_M_CLK_CFG: usize = 0x48;
const IF_DISABLE_RO: usize = 0x64;
const FW_REVISION_RO: usize = 0x68;
const BYTE_GRAN: usize = 0x254;
const DMA_MODE_EN: usize = 0x258;
const TX_PACKING_CFG0: usize = 0x260;
const TX_PACKING_CFG1: usize = 0x264;
const I2C_TX_TRANS_LEN: usize = 0x26C;
const I2C_RX_TRANS_LEN: usize = 0x270;
const I2C_SCL_COUNTERS: usize = 0x278;
const RX_PACKING_CFG0: usize = 0x284;
const RX_PACKING_CFG1: usize = 0x288;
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
const RX_WATERMARK: usize = 0x810;
const RX_RFR_WATERMARK: usize = 0x814;
const GSI_EVENT_EN: usize = 0xE18;
const SE_IRQ_EN: usize = 0xE1C;
const HW_PARAM_0: usize = 0xE24;
const DMA_GENERAL_CFG: usize = 0xE30;
const M_CMD_DONE: u32 = 1 << 0;
/// Overrun, illegal command, failure, abort, and the NACK (general-purpose interrupt 1): `SE_I2C_ERR` and the NACK bit.
const M_ERR: u32 = 1 << 1 | 1 << 2 | 1 << 3 | 1 << 5 | 1 << 10;
const OP_WRITE: u32 = 1;
const OP_READ: u32 = 2;
const STOP_STRETCH: u32 = 1 << 2;

pub struct Bus {
    se: usize,
    tx_depth: u32,
}

impl Bus {
    pub const fn new(se: usize) -> Bus {
        Bus { se, tx_depth: 0 }
    }

    fn r(&self, off: usize) -> u32 {
        // SAFETY: the serial engine's registers (16 KiB, device memory) mapped by the caller; `off` < 0x4000.
        unsafe { read_volatile((self.se + off) as *const u32) }
    }

    fn w(&self, off: usize, v: u32) {
        // SAFETY: as `r`, for a write.
        unsafe { write_volatile((self.se + off) as *mut u32, v) }
    }

    /// FIFO-mode set-up of the engine (`geni_se_init`, `geni_se_select_mode`, `geni_se_config_packing`, the I2C clock).
    pub fn init(&mut self, name: &str, fast: bool) -> Result<(), &'static str> {
        if (self.r(FW_REVISION_RO) >> 8) & 0xFF != 3 {
            return Err("the serial engine is not loaded with the I2C protocol");
        }
        if self.r(IF_DISABLE_RO) & 1 != 0 {
            return Err("the serial engine has no FIFO interface (DMA only)");
        }
        self.tx_depth = (self.r(HW_PARAM_0) >> 16) & 0x3F;
        if self.tx_depth == 0 {
            return Err("the serial engine reports no transmit FIFO");
        }
        self.w(GSI_EVENT_EN, 0);
        self.w(M_IRQ_CLEAR, !0);
        self.w(S_IRQ_CLEAR, !0);
        self.w(SE_IRQ_EN, !0);
        self.w(CGC_CTRL, self.r(CGC_CTRL) | 0x7F);
        self.w(DMA_GENERAL_CFG, self.r(DMA_GENERAL_CFG) | 0xF);
        self.w(OUTPUT_CTRL, 0x7F);
        self.w(FORCE_DEFAULT, 1);
        self.w(DMA_MODE_EN, self.r(DMA_MODE_EN) & !1);
        self.w(RX_WATERMARK, self.tx_depth - 1);
        self.w(RX_RFR_WATERMARK, self.tx_depth);
        self.w(M_IRQ_EN, 0x33C0_007E | 1 << 0 | 1 << 26 | 1 << 27 | 1 << 30);
        // 8 bits a byte, 4 bytes a word (the values Linux's I2C driver configures)
        self.w(TX_PACKING_CFG0, 0x7F8FE);
        self.w(TX_PACKING_CFG1, 0xFFEFE);
        self.w(RX_PACKING_CFG0, 0x7F8FE);
        self.w(RX_PACKING_CFG1, 0xFFEFE);
        self.w(BYTE_GRAN, 0);
        // 400 kHz (or 100 kHz) from the 19.2 MHz the kernel gave the engine (it also chose the clock level, SE_GENI_CLK_SEL): divider 2 and SCL
        // counters 5/11/22 (the touchscreen, working on the phone); divider 7 and 10/11/26 for 100 kHz (Linux's `geni_i2c_clk_map`)
        if fast {
            self.w(SER_M_CLK_CFG, 2 << 4 | 1);
            self.w(I2C_SCL_COUNTERS, 5 << 20 | 11 << 10 | 22);
        } else {
            self.w(SER_M_CLK_CFG, 7 << 4 | 1);
            self.w(I2C_SCL_COUNTERS, 10 << 20 | 11 << 10 | 26);
        }
        let _ = name;
        Ok(())
    }

    /// Wait for the command in flight; on an error or after ~50 ms, cancel it.
    fn finish(&self) -> Result<(), &'static str> {
        let deadline = ticks() + 5;
        loop {
            let st = self.r(M_IRQ_STATUS);
            if st & M_ERR != 0 {
                self.w(M_IRQ_CLEAR, st);
                return Err(if st & 1 << 10 != 0 { "no answer (NACK)" } else { "bus error" });
            }
            if st & M_CMD_DONE != 0 {
                self.w(M_IRQ_CLEAR, st);
                return Ok(());
            }
            if ticks() > deadline {
                self.w(M_CMD_CTRL, 1 << 2); // cancel
                sleep_us(1000);
                self.w(M_CMD_CTRL, 1 << 1); // abort
                sleep_us(1000);
                self.w(M_IRQ_CLEAR, !0);
                return Err("the bus command timed out");
            }
        }
    }

    pub fn write(&self, addr: u32, data: &[u8], stretch: bool) -> Result<(), &'static str> {
        self.w(M_IRQ_CLEAR, !0);
        self.w(I2C_TX_TRANS_LEN, data.len() as u32);
        self.w(M_CMD0, OP_WRITE << 27 | addr << 9 | if stretch { STOP_STRETCH } else { 0 });
        for chunk in data.chunks(4) {
            let deadline = ticks() + 5;
            while self.r(TX_FIFO_STATUS) & 0x0FFF_FFFF >= self.tx_depth {
                if ticks() > deadline || self.r(M_IRQ_STATUS) & M_ERR != 0 {
                    return self.finish();
                }
            }
            self.w(TX_FIFO, chunk.iter().enumerate().fold(0, |v, (i, &b)| v | (b as u32) << (8 * i)));
        }
        self.finish()
    }

    pub fn read(&self, addr: u32, out: &mut [u8]) -> Result<(), &'static str> {
        self.w(M_IRQ_CLEAR, !0);
        self.w(I2C_RX_TRANS_LEN, out.len() as u32);
        self.w(M_CMD0, OP_READ << 27 | addr << 9);
        let mut got = 0;
        let deadline = ticks() + 5;
        while got < out.len() {
            let words = self.r(RX_FIFO_STATUS) & 0x1FF_FFFF;
            for _ in 0..words {
                let v = self.r(RX_FIFO);
                for i in 0..4 {
                    if got < out.len() {
                        out[got] = (v >> (8 * i)) as u8;
                        got += 1;
                    }
                }
            }
            if words == 0 && (self.r(M_IRQ_STATUS) & M_ERR != 0 || ticks() > deadline) {
                return self.finish().and(Err("short read"));
            }
        }
        self.finish()
    }
}

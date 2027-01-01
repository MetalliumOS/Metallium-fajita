// SPDX-License-Identifier: GPL-2.0-only
//! The panel's brightness: the 6T's panel (Samsung AMOLED) takes it as a DCS command through DSI controller 0, which the boot firmware leaves running. The display driver
//! owns the panel, so the command is sent from here: the kernel mapped the controller's registers (slot 18) and the page of the splash region where the packet is built
//! (slot 19, 32 MiB into the region, far behind the scanned-out buffers; the DSI DMA reads it).
//! Linux `drivers/gpu/drm/msm/dsi/dsi_host.c` (`dsi_cmd_dma_add`, `dsi_cmd_dma_tx`, `msm_dsi_host_cmd_xfer_commit`), registers from `registers/display/dsi.xml`: the packet sits
//! in memory as `[word count low, word count high, data type | virtual channel << 6, flags]` and its payload, padded to a multiple of four bytes with 0xFF (flags: 0x80 the last
//! packet, 0x40 a long packet); DMA_BASE gets its bus address, DMA_LEN its length, TRIG_DMA a 1; INTR_CTRL bit 0 says the transfer is done (written back to acknowledge).
//! This controller is a 6G one: the registers of dsi.xml sit 4 bytes up.
use core::ptr::{read_volatile, write_volatile};
use metallium_driver_rt::*;

const DSI_VA: usize = 0x8038_0000;
const PKT_VA: usize = 0x803A_0000;
const SHIFT: usize = 4;
const STATUS0: usize = 0x04 + SHIFT;
const DMA_BASE: usize = 0x44 + SHIFT;
const DMA_LEN: usize = 0x48 + SHIFT;
const TRIG_DMA: usize = 0x8C + SHIFT;
const INTR_CTRL: usize = 0x10C + SHIFT;
const DMA_CMD_DONE: u32 = 1 << 0;

pub struct Dsi {
    regs: usize,
    pkt: usize,
    pkt_pa: u64,
    /// A transfer was started without waiting for it and has not been seen to finish.
    pending: bool,
    /// The panel's brightness level as last asked for (full until then), and whether the display is off.
    level: u16,
    off: bool,
}

impl Dsi {
    /// Map the controller and the packet page; None where the kernel gave neither (a build without them).
    pub fn open() -> Option<Dsi> {
        if mem_map(18, DSI_VA, true) != 0 || mem_map(19, PKT_VA, true) != 0 {
            return None;
        }
        let (s, pa, pages, _) = cap_info(19);
        if s != 0 || pages < 1 {
            return None;
        }
        Some(Dsi { regs: va(DSI_VA), pkt: va(PKT_VA), pkt_pa: pa, pending: false, level: 1023, off: false })
    }

    fn r(&self, off: usize) -> u32 {
        // SAFETY: a register of DSI controller 0 (slot 18, device memory, 1 page); `off` < 0x200; aligned. The controller is clocked: the boot firmware's display is on.
        unsafe { read_volatile((self.regs + off) as *const u32) }
    }

    fn w(&self, off: usize, v: u32) {
        // SAFETY: as `r`, for a write: DMA_BASE, DMA_LEN, TRIG_DMA and the interrupt acknowledge.
        unsafe { write_volatile((self.regs + off) as *mut u32, v) }
    }

    fn micros() -> u64 {
        svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
    }

    /// One DCS write (`payload` = the command byte and its parameters; a command alone is a short write, else a long one) to the panel, as the last packet of its own transfer. With `wait` false it returns once the
    /// transfer is started (about 20 us instead of 3 to 11 ms, one display frame): the next command waits for the engine to be idle first, so a stream of them (a slider)
    /// is never faster than the panel, and the caller is never held up by it.
    pub fn dcs_send(&mut self, payload: &[u8], wait: bool) -> Result<(), &'static str> {
        if payload.is_empty() || payload.len() > 64 {
            return Err("no room for the packet");
        }
        // (a command alone goes as a DCS short write, which is what panels take for display off and on; the others as a long one)
        let short = payload.len() == 1;
        let size = if short { 4 } else { 4 + payload.len() };
        let len = (size + 3) & !3;
        let mut pkt = [0xFFu8; 72];
        pkt[0] = payload.len() as u8;
        pkt[1] = 0;
        pkt[2] = 0x39; // DCS long write, virtual channel 0
        pkt[3] = 0x80 | 0x40;
        pkt[4..4 + payload.len()].copy_from_slice(payload);
        if short {
            pkt[..4].copy_from_slice(&[payload[0], 0, 0x05, 0x80]); // DCS short write, no parameter, the last packet
        }
        // the previous transfer, if it was not waited for, must be done before its packet is overwritten
        if core::mem::take(&mut self.pending) {
            let t = Self::micros();
            while self.r(INTR_CTRL) & DMA_CMD_DONE == 0 {
                if Self::micros() - t > 200_000 {
                    return Err("the previous transfer did not finish in 200 ms");
                }
            }
            self.w(INTR_CTRL, self.r(INTR_CTRL) | DMA_CMD_DONE);
        }
        for (i, b) in pkt[..len].iter().enumerate() {
            // SAFETY: the packet page (slot 19, device memory, 1 page); `len` <= 68.
            unsafe { write_volatile((self.pkt + i) as *mut u8, *b) };
        }
        // the DMA engine must be idle: bit 1 of STATUS0 (the command DMA is busy)
        let t0 = Self::micros();
        while self.r(STATUS0) & 2 != 0 {
            if Self::micros() - t0 > 50_000 {
                return Err("the command DMA stayed busy");
            }
        }
        self.w(INTR_CTRL, self.r(INTR_CTRL) | DMA_CMD_DONE); // (acknowledge an old completion)
        self.w(DMA_BASE, self.pkt_pa as u32);
        self.w(DMA_LEN, len as u32);
        self.w(TRIG_DMA, 1);
        if !wait {
            self.pending = true;
            return Ok(());
        }
        let t1 = Self::micros();
        loop {
            let st = self.r(INTR_CTRL);
            if st & DMA_CMD_DONE != 0 {
                self.w(INTR_CTRL, st);
                return Ok(());
            }
            if Self::micros() - t1 > 200_000 {
                return Err("the transfer did not finish in 200 ms");
            }
        }
    }

    /// The backlight as a percentage: the panel takes 1..=1023 (DCS 0x51, high byte first); 0..=100 percent maps to 8..=1023 on a curve (the square: a linear slider is far too
    /// bright in the lower half), and never to black: the lowest level still shows the screen.
    pub fn set_percent(&mut self, percent: u32) -> Result<(), &'static str> {
        let p = percent.min(100);
        let level = (8 + p * p * 1015 / 10_000).clamp(1, 1023) as u16;
        self.level = level;
        // (a display that is off takes the new level when it comes on)
        if self.off {
            return Ok(());
        }
        self.dcs_send(&[0x51, (level >> 8) as u8, level as u8], false)
    }

    /// The display itself off and on: brightness zero and DCS display off (an AMOLED's pixels then give no light; what is scanned out stays), then back.
    pub fn display(&mut self, on: bool) -> Result<(), &'static str> {
        self.off = !on;
        if on {
            self.dcs_send(&[0x29], true)?;
            let level = self.level;
            self.dcs_send(&[0x51, (level >> 8) as u8, level as u8], true)
        } else {
            self.dcs_send(&[0x51, 0, 0], true)?;
            self.dcs_send(&[0x28], true)
        }
    }
}

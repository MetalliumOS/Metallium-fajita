// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's touchscreen, as a pointer of the input driver (role 14): a Synaptics S3706 on I2C (address 0x20) behind the SDM845's QUP v3
//! serial engine 12. The kernel powers it, sets its pins and clocks (`kernel/src/platform/touch.rs`) and hands this task the engine's
//! registers (slot 12) and the interrupt pin's register page (slot 13). The general input driver calls `init` once and `poll` with its other
//! devices; a finger becomes the absolute pointer events a virtio tablet would send (ABS_X / ABS_Y scaled to 0..32767, BTN_LEFT, SYN), which is
//! what the greeter's on-screen keyboard reads. (Hooked in by scripts/build-metallium.sh: four checked lines in the general `kbd.rs`.)
//!
//! * The I2C engine, polled, FIFO mode: Linux `drivers/i2c/busses/i2c-qcom-geni.c`, `drivers/soc/qcom/qcom-geni-se.c`,
//!   `include/linux/soc/qcom/geni-se.h` (400 kHz from 19.2 MHz: divider 2, SCL counters 5/11/22; 4 bytes a FIFO word, first byte lowest).
//! * The chip, RMI4: `drivers/input/rmi4/rmi_i2c.c`, `rmi_driver.c`, `rmi_f01.c`, `rmi_f12.c` (page select register 0xFF; the function table
//!   from 0xE9 down in 6-byte entries; F01 for device control and interrupt status, F12 for finger reports, 8 bytes an object).
use crate::xhci::Sink;
use metallium_driver_rt::*;

/// Mapping handles: must lie in the driver runtime's handle window (0x8020_0000..0x8040_0000), or the kernel refuses the mapping for a boot
/// task (first touch run on the phone: "[kbd] init failed: no input device"). The input driver's own use 0x8020..0x8027.
const SE_H: usize = 0x8030_0000;
const PIN_H: usize = 0x8031_0000;
const SLOT_SE: u64 = 12;
const SLOT_PIN: u64 = 13;
const ADDR: u32 = 0x20;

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

// evdev numbers, as the input driver's pointer path takes them
const EV_SYN: u16 = 0;
const EV_KEY: u16 = 1;
const EV_ABS: u16 = 3;
const ABS_X: u16 = 0;
const ABS_Y: u16 = 1;
const BTN_LEFT: u16 = 0x110;
/// The panel's last pixel column and row (`sdm845-oneplus-fajita.dts`): touch coordinates are pixels, clipped to these.
const CLIP_X: u32 = 1079;
const CLIP_Y: u32 = 2339;

/// One RMI4 function from the table: its four register bases (page included) and its first interrupt bit.
#[derive(Clone, Copy, Default)]
struct Func {
    query: u16,
    command: u16,
    control: u16,
    data: u16,
    irq_pos: u32,
    present: bool,
}

struct Touch {
    se: usize,
    pin: usize,
    tx_depth: u32,
    page: u8,
    ready: bool,
    f01: Func,
    f12: Func,
    irq_regs: usize,
    /// F12's data packet: its size, where the finger objects start and how many there are.
    pkt_size: usize,
    obj_offset: usize,
    objects: usize,
    max_x: u32,
    max_y: u32,
    down: bool,
    retry_at: u64,
    failures: u32,
    /// Debug status (a build with FAJITA_TOUCH_STATUS: one line every 5 s): reports read, the last error, when the next line is due.
    reports: u32,
    last_err: &'static str,
    status_at: u64,
    /// When the chip is read next (every tick, 10 ms), fingers seen, and the last one's position (for the status line).
    next_read: u64,
    fingers: u32,
    last_xy: (u32, u32),
    /// Lift-off detection: when the chip last raised F12's interrupt bit (it does every frame while a finger is down), whether it ever has,
    /// the previous finger object's bytes and how many reads in a row returned them unchanged.
    last_irq: u64,
    irq_seen: bool,
    prev_obj: [u8; 8],
    same: u32,
    /// Debug (FAJITA_TOUCH_STATUS): how often `poll` is called and the longest gap between two calls, in 10 ms ticks, since the last status line.
    calls: u32,
    last_call: u64,
    max_gap: u64,
}

static mut STATE: Option<Touch> = None;

fn state() -> Option<&'static mut Touch> {
    // SAFETY: the input task is single-threaded and only this module touches STATE; each caller uses the reference for one call.
    unsafe { (*(&raw mut STATE)).as_mut() }
}

impl Touch {
    fn r(&self, off: usize) -> u32 {
        // SAFETY: the serial engine's registers (slot 12, 16 KiB, device memory) mapped in `init`; `off` < 0x4000.
        unsafe { read_volatile((self.se + off) as *const u32) }
    }

    fn w(&self, off: usize, v: u32) {
        // SAFETY: as `r`, for a write.
        unsafe { write_volatile((self.se + off) as *mut u32, v) }
    }

    /// The interrupt pin's level (active low: the chip holds it low while it has something to report).
    fn pin_low(&self) -> bool {
        // SAFETY: GPIO 125's register page (slot 13) mapped in `init`; IN_OUT at +4.
        unsafe { read_volatile((self.pin + 4) as *const u32) & 1 == 0 }
    }

    /// FIFO-mode set-up of the engine (`geni_se_init`, `geni_se_select_mode`, `geni_se_config_packing`, the I2C clock).
    fn engine_init(&mut self) -> Result<(), &'static str> {
        if (self.r(FW_REVISION_RO) >> 8) & 0xFF != 3 {
            return Err("serial engine 12 is not loaded with the I2C protocol");
        }
        if self.r(IF_DISABLE_RO) & 1 != 0 {
            return Err("serial engine 12 has no FIFO interface (DMA only)");
        }
        self.tx_depth = (self.r(HW_PARAM_0) >> 16) & 0x3F;
        if self.tx_depth == 0 {
            return Err("serial engine 12 reports no transmit FIFO");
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
        // 400 kHz from the 19.2 MHz the kernel gave the engine (it also chose the clock level, SE_GENI_CLK_SEL)
        self.w(SER_M_CLK_CFG, 2 << 4 | 1);
        self.w(I2C_SCL_COUNTERS, 5 << 20 | 11 << 10 | 22);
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

    fn i2c_write(&self, data: &[u8], stretch: bool) -> Result<(), &'static str> {
        self.w(M_IRQ_CLEAR, !0);
        self.w(I2C_TX_TRANS_LEN, data.len() as u32);
        self.w(M_CMD0, OP_WRITE << 27 | ADDR << 9 | if stretch { STOP_STRETCH } else { 0 });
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

    fn i2c_read(&self, out: &mut [u8]) -> Result<(), &'static str> {
        self.w(M_IRQ_CLEAR, !0);
        self.w(I2C_RX_TRANS_LEN, out.len() as u32);
        self.w(M_CMD0, OP_READ << 27 | ADDR << 9);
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

    /// RMI4 over I2C: the page register (0xFF), then the register's low byte and a repeated-start read.
    fn set_page(&mut self, page: u8, force: bool) -> Result<(), &'static str> {
        if force || page != self.page {
            self.i2c_write(&[0xFF, page], false)?;
            self.page = page;
        }
        Ok(())
    }

    fn read(&mut self, reg: u16, out: &mut [u8]) -> Result<(), &'static str> {
        self.set_page((reg >> 8) as u8, false)?;
        self.i2c_write(&[reg as u8], true)?;
        self.i2c_read(out)
    }

    fn read8(&mut self, reg: u16) -> Result<u8, &'static str> {
        let mut b = [0u8];
        self.read(reg, &mut b)?;
        Ok(b[0])
    }

    fn write(&mut self, reg: u16, data: &[u8]) -> Result<(), &'static str> {
        self.set_page((reg >> 8) as u8, false)?;
        let mut buf = [0u8; 9];
        let n = data.len().min(8);
        buf[0] = reg as u8;
        buf[1..1 + n].copy_from_slice(&data[..n]);
        self.i2c_write(&buf[..1 + n], false)
    }

    /// The function table: F01 and F12, and every function's interrupt bits (in table order).
    fn scan(&mut self) -> Result<(), &'static str> {
        let mut irq = 0u32;
        self.f01.present = false;
        self.f12.present = false;
        for page in 0..3u16 {
            let mut any = false;
            let mut at = 0xE9u16;
            while at >= 0x05 {
                let mut e = [0u8; 6];
                self.read(page << 8 | at, &mut e)?;
                if e[5] == 0 || e[5] == 0xFF {
                    break;
                }
                any = true;
                let f = Func {
                    query: page << 8 | e[0] as u16,
                    command: page << 8 | e[1] as u16,
                    control: page << 8 | e[2] as u16,
                    data: page << 8 | e[3] as u16,
                    irq_pos: irq,
                    present: true,
                };
                match e[5] {
                    0x01 => self.f01 = f,
                    0x12 => self.f12 = f,
                    _ => {}
                }
                irq += (e[4] & 7) as u32;
                at -= 6;
            }
            if !any {
                break;
            }
        }
        self.irq_regs = (irq as usize).div_ceil(8).max(1);
        if !self.f01.present || !self.f12.present {
            return Err("the chip's function table has no F01 or no F12");
        }
        Ok(())
    }

    /// An F12 register descriptor at `addr` (presence size, presence bitmap, then one size item per present register): the present registers'
    /// numbers and sizes, in order (at most 32).
    fn descriptor(&mut self, addr: u16) -> Result<([(u8, u32); 32], usize), &'static str> {
        let n = self.read8(addr)? as usize;
        if !(1..=35).contains(&n) {
            return Err("bad F12 descriptor");
        }
        let mut presence = [0u8; 35];
        self.read(addr + 1, &mut presence[..n])?;
        let (struct_size, bitmap) = if presence[0] == 0 {
            (u16::from_le_bytes([presence[1], presence[2]]) as usize, &presence[3..n])
        } else {
            (presence[0] as usize, &presence[1..n])
        };
        let mut items = [0u8; 255];
        let struct_size = struct_size.min(items.len());
        self.read(addr + 2, &mut items[..struct_size])?;
        let mut regs = [(0u8, 0u32); 32];
        let (mut count, mut at) = (0, 0usize);
        for reg in 0..(bitmap.len() * 8).min(256) {
            if bitmap[reg / 8] >> (reg % 8) & 1 == 0 {
                continue;
            }
            let byte = |i: usize| items.get(i).copied().unwrap_or(0) as u32;
            let mut size = byte(at);
            at += 1;
            if size == 0 {
                size = byte(at) | byte(at + 1) << 8;
                at += 2;
                if size == 0 {
                    size = byte(at) | byte(at + 1) << 8 | byte(at + 2) << 16 | byte(at + 3) << 24;
                    at += 4;
                }
            }
            // the subpacket presence bytes: 7 bits each, continued while bit 7 is set
            while at < struct_size && items[at] & 0x80 != 0 {
                at += 1;
            }
            at += 1;
            if count < regs.len() {
                regs[count] = (reg as u8, size);
                count += 1;
            }
        }
        Ok((regs, count))
    }

    /// Configure the chip: F01 awake and configured, F12's layout and range, its interrupt enabled.
    fn configure(&mut self) -> Result<(), &'static str> {
        self.set_page(0, true)?;
        self.scan()?;
        let c = self.f01.control;
        let ctrl0 = self.read8(c)?;
        self.write(c, &[(ctrl0 & !0x03) | 0x80 | 0x04])?; // awake, no sleep, configured
        let mut status = [0u8; 4];
        let n = self.irq_regs.min(4);
        let s = self.f01.data + 1;
        self.read(s, &mut status[..n])?; // (reading the interrupt status clears it)
        let q = self.f12.query;
        if self.read8(q)? & 1 == 0 {
            return Err("F12 has no register descriptors");
        }
        let (ctrl, nctrl) = self.descriptor(q + 4)?;
        let (data, ndata) = self.descriptor(q + 7)?;
        // control register 8 (sensor range): address = control base + its index among the present ones
        if let Some(i) = ctrl[..nctrl].iter().position(|r| r.0 == 8) {
            let mut b = [0u8; 4];
            let c8 = self.f12.control + i as u16;
            if ctrl[i].1 >= 4 && self.read(c8, &mut b).is_ok() {
                self.max_x = u16::from_le_bytes([b[0], b[1]]) as u32;
                self.max_y = u16::from_le_bytes([b[2], b[3]]) as u32;
            }
        }
        if self.max_x == 0 || self.max_y == 0 {
            (self.max_x, self.max_y) = (1079, 2339);
        }
        // data register 1 (the finger objects): its byte offset in the packet, the packet's size
        let mut off = 0usize;
        self.obj_offset = usize::MAX;
        for &(reg, size) in &data[..ndata] {
            if reg == 1 {
                self.obj_offset = off;
                self.objects = (size as usize / 8).clamp(1, 10);
            }
            off += size as usize;
        }
        self.pkt_size = off.min(256);
        if self.obj_offset == usize::MAX || self.obj_offset + 8 > self.pkt_size {
            return Err("F12 reports no finger objects");
        }
        // interrupts: F12's absolute-data bit only
        let mut mask = [0u8; 4];
        let bit = self.f12.irq_pos as usize;
        if bit / 8 < n {
            mask[bit / 8] |= 1 << (bit % 8);
        }
        let ce = self.f01.control + 1;
        self.write(ce, &mask[..n])?;
        println!(
            "[touch] Synaptics RMI4 ready: F01 at {:#x}, F12 at {:#x}, {} interrupt register(s), sensor {}x{}, {} finger object(s) at byte {} of {}",
            self.f01.query, self.f12.query, self.irq_regs, self.max_x + 1, self.max_y + 1, self.objects, self.obj_offset, self.pkt_size
        );
        Ok(())
    }

    /// Read what the chip has and turn the first finger into pointer events.
    fn report<S: Sink>(&mut self, s: &mut S) -> Result<(), &'static str> {
        let mut status = [0u8; 4];
        let n = self.irq_regs.min(4);
        let st = self.f01.data + 1;
        self.read(st, &mut status[..n])?;
        let devstat = self.read8(self.f01.data)?;
        if devstat & 0x80 != 0 {
            return Err("the chip was reset (unconfigured)");
        }
        // Lift-off. The chip raises F12's interrupt bit with every frame while a finger is down and once more for the lift; its finger slots
        // can keep showing the last finger afterwards, and reads on a 10 ms timer miss the lift frame easily (first touch runs on the phone:
        // presses without releases, so taps hardly ever registered). So a finger is down only while frames keep coming: no F12 interrupt for
        // 50 ms is a lift. Until the interrupt bit has been seen at all (in case its position were wrong), the packet is read every time and
        // five unchanged reads in a row (50 ms) count as a lift instead.
        let bit = self.f12.irq_pos as usize;
        let irq = status.get(bit / 8).is_some_and(|b| b >> (bit % 8) & 1 != 0);
        let now = ticks();
        if irq {
            self.last_irq = now;
            self.irq_seen = true;
        }
        let lifted = |t: &Self| if t.irq_seen { now.saturating_sub(t.last_irq) > 5 } else { t.same >= 5 };
        if self.irq_seen && !irq {
            if self.down && lifted(self) {
                self.release(s);
            }
            return Ok(());
        }
        let mut pkt = [0u8; 256];
        let (d, len) = (self.f12.data, self.pkt_size);
        self.read(d, &mut pkt[..len])?;
        let finger = (0..self.objects).map(|i| &pkt[self.obj_offset + 8 * i..self.obj_offset + 8 * i + 8]).find(|o| (1..=4).contains(&o[0]));
        match finger {
            Some(o) => {
                let obj: [u8; 8] = o.try_into().unwrap_or([0; 8]);
                self.same = if obj == self.prev_obj { self.same + 1 } else { 0 };
                self.prev_obj = obj;
                if lifted(self) {
                    if self.down {
                        self.release(s);
                    }
                    return Ok(());
                }
                let (x, y) = (u16::from_le_bytes([o[1], o[2]]) as u32, u16::from_le_bytes([o[3], o[4]]) as u32);
                self.fingers += 1;
                self.last_xy = (x, y);
                // The chip reports screen pixels; the range it advertises (control 8) is larger than the panel, which is why Linux's tree for
                // this phone clips it (`syna,clip-x-high = <1079>`, `syna,clip-y-high = <2339>`).
                s.pointer(EV_ABS, ABS_X, x.min(CLIP_X) * 32767 / CLIP_X);
                s.pointer(EV_ABS, ABS_Y, y.min(CLIP_Y) * 32767 / CLIP_Y);
                s.pointer(EV_SYN, 0, 0);
                if !self.down {
                    self.down = true;
                    s.pointer(EV_KEY, BTN_LEFT, 1);
                }
            }
            None => {
                self.same = 0;
                self.prev_obj = [0; 8];
                if self.down {
                    self.release(s);
                }
            }
        }
        Ok(())
    }

    fn release<S: Sink>(&mut self, s: &mut S) {
        self.down = false;
        s.pointer(EV_KEY, BTN_LEFT, 0);
    }

    fn try_configure(&mut self) {
        self.ready = match self.engine_init().and_then(|_| self.configure()) {
            Ok(()) => true,
            Err(e) => {
                self.last_err = e;
                self.failures += 1;
                if self.failures <= 3 || self.failures % 20 == 0 {
                    println!("[touch] not ready ({e}); trying again in 3 s");
                }
                self.retry_at = ticks() + 300;
                false
            }
        };
    }
}

/// Called once by the input driver: whether this machine has the touchscreen's objects. (The chip itself may answer later: `poll` keeps
/// trying, so the input driver, and with it the greeter's question "is there a pointer", is up either way.)
pub fn init() -> bool {
    if mem_map(SLOT_SE, SE_H, true) != 0 || mem_map(SLOT_PIN, PIN_H, true) != 0 {
        return false;
    }
    let mut t = Touch {
        se: va(SE_H),
        pin: va(PIN_H),
        tx_depth: 0,
        page: 0,
        ready: false,
        f01: Func::default(),
        f12: Func::default(),
        irq_regs: 1,
        pkt_size: 0,
        obj_offset: 0,
        objects: 0,
        max_x: 0,
        max_y: 0,
        down: false,
        retry_at: 0,
        failures: 0,
        reports: 0,
        last_err: "none",
        status_at: 0,
        next_read: 0,
        fingers: 0,
        last_xy: (0, 0),
        last_irq: 0,
        irq_seen: false,
        prev_obj: [0; 8],
        same: 0,
        calls: 0,
        last_call: 0,
        max_gap: 0,
    };
    t.try_configure();
    // SAFETY: see `state`; set once, here, before any `poll`.
    unsafe { *(&raw mut STATE) = Some(t) };
    true
}

/// Whether there is a touchscreen to report as a pointer (the greeter then shows its on-screen keyboard).
pub fn present() -> bool {
    state().is_some()
}

/// Called with the input driver's other devices: report a touch if the chip signals one.
pub fn poll<S: Sink>(s: &mut S) {
    let Some(t) = state() else { return };
    if option_env!("FAJITA_TOUCH_STATUS").is_some() {
        let now = ticks();
        t.calls += 1;
        if t.last_call != 0 {
            t.max_gap = t.max_gap.max(now - t.last_call);
        }
        t.last_call = now;
    }
    if option_env!("FAJITA_TOUCH_STATUS").is_some() && ticks() >= t.status_at {
        t.status_at = ticks() + 500;
        // how long a one-tick sleep and a 1 ms sleep really take (a task that sleeps is woken by the timer interrupt: if that is late, this is where it shows)
        let a = ticks();
        sleep(1);
        let b = ticks();
        sleep_us(1000);
        let c = ticks();
        println!("[touch] {} poll call(s) in the last 5 s, longest gap {} ticks; sleep(1) took {} ticks, sleep_us(1000) took {} ticks", t.calls, t.max_gap, b - a, c - b);
        let (frq, pct, vct): (u64, u64, u64);
        // SAFETY: CNTFRQ_EL0, CNTPCT_EL0 and CNTVCT_EL0 are readable at EL0 (the kernel sets CNTKCTL_EL1 = 3); no memory is touched.
        unsafe {
            core::arch::asm!("mrs {}, cntfrq_el0", out(reg) frq, options(nomem, nostack));
            core::arch::asm!("mrs {}, cntpct_el0", out(reg) pct, options(nomem, nostack));
            core::arch::asm!("mrs {}, cntvct_el0", out(reg) vct, options(nomem, nostack));
        }
        println!("[touch] cntfrq {frq}, cntpct {pct}, cntvct {vct}, offset {}", pct.wrapping_sub(vct) as i64);
        (t.calls, t.max_gap) = (0, 0);
        println!(
            "[touch] status: {}, {}, pin {}, F12 interrupt {}, {} read(s), {} finger sample(s), last at {:?} (sensor range {}x{}), {} failure(s), last error: {}",
            if t.ready { "ready" } else { "not ready" },
            if t.down { "pressed" } else { "released" },
            if t.pin_low() { "low" } else { "high" },
            if t.irq_seen { "seen" } else { "never seen" },
            t.reports,
            t.fingers,
            t.last_xy,
            t.max_x,
            t.max_y,
            t.failures,
            t.last_err
        );
    }
    if !t.ready {
        if ticks() >= t.retry_at {
            t.try_configure();
        }
        return;
    }
    // The chip's attention line only pulses (first runs on the phone: the pin read high nearly always and taps were missed), so the chip is
    // read every tick (10 ms) whatever the pin says, and at once when the pin is low.
    if !t.pin_low() && ticks() < t.next_read {
        return;
    }
    t.next_read = ticks() + 1;
    t.reports += 1;
    if let Err(e) = t.report(s) {
        t.last_err = e;
        println!("[touch] {e}: configuring again");
        t.ready = false;
        t.retry_at = ticks();
    }
}

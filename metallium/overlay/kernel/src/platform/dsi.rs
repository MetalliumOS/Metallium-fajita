// SPDX-License-Identifier: GPL-2.0-only
//! The display's DSI host (survey): the 6T's panel hangs off DSI controller 0 (0x0AE9_4000, 0x400 bytes of registers in the phone's tree:
//! `qcom,mdss_dsi_ctrl0@ae94000`); the boot firmware leaves it running, and the display driver only changes where the display processor reads
//! from. Registers (names and offsets) from Linux's `drivers/gpu/drm/msm/registers/display/dsi.xml`. Nothing is written here: with
//! `FAJITA_DSI_SURVEY=1` the first 0x200 bytes are printed once, 16 bytes a line, a line announcing it before the first read (a controller whose
//! clock is off would hang the bus, so the log shows where a hang stopped).
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, Ordering::Relaxed};

const DSI0: usize = 0x0AE9_4000;

fn r(off: usize) -> u32 {
    // SAFETY: a register of DSI controller 0, in the low device block `map_devices` maps; aligned volatile read (the controller is clocked: the boot
    // firmware's display is on).
    unsafe { read_volatile((DSI0 + off) as *const u32) }
}

pub fn survey() {
    crate::kprintln!("[dsi] reading DSI controller 0 (read only)");
    let v = r(0x1F0);
    crate::kprintln!("[dsi] VERSION {v:#010x}, CTRL {:#010x}, STATUS0 {:#010x}, CLK_CTRL {:#010x}, CLK_STATUS {:#010x}", r(0x00), r(0x04), r(0x118), r(0x11C));
    for line in 0..0x200 / 16 {
        let o = line * 16;
        crate::kprintln!("[dsi] {o:03x}: {:08x} {:08x} {:08x} {:08x}", r(o), r(o + 4), r(o + 8), r(o + 12));
    }
}

// ---- sending a DCS command (the panel's brightness) ----
//
// Linux `drivers/gpu/drm/msm/dsi/dsi_host.c` (`dsi_cmd_dma_add`, `dsi_cmd_dma_tx`, `msm_dsi_host_cmd_xfer_commit`): the packet sits in memory as
// `[word count low, word count high, data type | virtual channel << 6, flags]` and its payload, padded to a multiple of four bytes with 0xFF
// (flags: 0x80 the last packet, 0x40 a long packet); DMA_BASE gets its bus address, DMA_LEN its length, TRIG_DMA a 1; INTR_CTRL bit 0 says the
// transfer is done (written back to acknowledge). This controller is a 6G one: the registers of dsi.xml sit 4 bytes up.
const SHIFT: usize = 4;
const STATUS0: usize = 0x04 + SHIFT;
const FIFO_STATUS: usize = 0x08 + SHIFT;
const DMA_BASE: usize = 0x44 + SHIFT;
const DMA_LEN: usize = 0x48 + SHIFT;
const ACK_ERR_STATUS: usize = 0x64 + SHIFT;
const TRIG_DMA: usize = 0x8C + SHIFT;
const INTR_CTRL: usize = 0x10C + SHIFT;
const DMA_CMD_DONE: u32 = 1 << 0;
/// Where the packet is built: inside the splash region (the display's own memory, which its DMA reads: the display processor reads our second frame buffer there), 32 MiB in,
/// well behind the two scanned-out buffers (0 and 10 MiB, 9.6 MiB each).
const BUF_OFF: usize = 0x200_0000;

/// A transfer was started without waiting for it (`dcs_send` with `wait` false) and has not been seen to finish.
static PENDING: AtomicBool = AtomicBool::new(false);

fn w(off: usize, v: u32) {
    // SAFETY: as `r`, for a write: DMA_BASE, DMA_LEN, TRIG_DMA and the interrupt acknowledge of DSI controller 0.
    unsafe { write_volatile((DSI0 + off) as *mut u32, v) }
}

fn micros() -> u64 {
    let c: u64;
    // SAFETY: reads the generic counter (virtual, as everything on this phone: the build makes it so); no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c, options(nomem, nostack)) };
    c / 19
}

/// One DCS long write (`payload` = the command byte and its parameters) to the panel, as the last packet of its own transfer. Waits for the transfer to finish.
pub fn dcs_write(payload: &[u8]) -> Result<(), &'static str> {
    dcs_send(payload, true)
}

/// As `dcs_write`; with `wait` false it returns once the transfer is started (about 20 us instead of 3 to 11 ms, one display frame): the next command waits for the
/// engine to be idle first, so a stream of them (a slider) is never faster than the panel, and the caller is never held up by it.
pub fn dcs_send(payload: &[u8], wait: bool) -> Result<(), &'static str> {
    let pa = super::mdp::SPLASH_PA + BUF_OFF;
    if BUF_OFF + 0x1000 > super::mdp::SPLASH_BYTES || payload.is_empty() || payload.len() > 64 {
        return Err("no room for the packet");
    }
    let va = super::LOW_WINDOW_VA + (pa - super::LOW_WINDOW_PA);
    let size = 4 + payload.len();
    let len = (size + 3) & !3;
    let mut pkt = [0xFFu8; 72];
    pkt[0] = payload.len() as u8;
    pkt[1] = 0;
    pkt[2] = 0x39; // DCS long write, virtual channel 0
    pkt[3] = 0x80 | 0x40;
    pkt[4..4 + payload.len()].copy_from_slice(payload);
    for (i, b) in pkt[..len].iter().enumerate() {
        // SAFETY: the packet area in the splash region, mapped through the device window (`map_devices`); it is far from both scanned-out buffers.
        unsafe { write_volatile((va + i) as *mut u8, *b) };
    }
    // the previous transfer, if it was not waited for, must be done before its packet is overwritten
    if PENDING.swap(false, Relaxed) {
        let t = micros();
        while r(INTR_CTRL) & DMA_CMD_DONE == 0 {
            if micros() - t > 200_000 {
                return Err("the previous transfer did not finish in 200 ms");
            }
        }
        w(INTR_CTRL, r(INTR_CTRL) | DMA_CMD_DONE);
    }
    // the DMA engine must be idle: bit 1 of STATUS0 (the command DMA is busy)
    let t0 = micros();
    while r(STATUS0) & 2 != 0 {
        if micros() - t0 > 50_000 {
            return Err("the command DMA stayed busy");
        }
    }
    w(INTR_CTRL, r(INTR_CTRL) | DMA_CMD_DONE); // (acknowledge an old completion)
    w(DMA_BASE, pa as u32);
    w(DMA_LEN, len as u32);
    w(TRIG_DMA, 1);
    if !wait {
        PENDING.store(true, Relaxed);
        return Ok(());
    }
    let t1 = micros();
    loop {
        let st = r(INTR_CTRL);
        if st & DMA_CMD_DONE != 0 {
            w(INTR_CTRL, st);
            break;
        }
        if micros() - t1 > 200_000 {
            crate::kprintln!("[dsi] timeout: INTR_CTRL {st:#x}, STATUS0 {:#x}, FIFO_STATUS {:#x}, ACK_ERR {:#x}", r(STATUS0), r(FIFO_STATUS), r(ACK_ERR_STATUS));
            return Err("the transfer did not finish in 200 ms");
        }
    }
    Ok(())
}

/// The panel's brightness, 1 ..= 1023 (DCS 0x51, high byte first).
pub fn set_brightness(level: u16) -> Result<(), &'static str> {
    let level = level.clamp(1, 1023);
    dcs_send(&[0x51, (level >> 8) as u8, level as u8], false)
}

/// Debug (`FAJITA_DSI_BRIGHT=100,1023,400`): set each level in turn, two seconds apart, and say what each did.
pub fn brightness_test(list: &str) {
    for part in list.split(',') {
        let Ok(level) = part.trim().parse::<u16>() else { continue };
        let t = micros();
        let res = set_brightness(level);
        crate::kprintln!("[dsi] brightness {level}: {res:?} in {} us; STATUS0 {:#x}, FIFO_STATUS {:#x}, ACK_ERR {:#x}", micros() - t, r(STATUS0), r(FIFO_STATUS), r(ACK_ERR_STATUS));
        let t = micros();
        while micros() - t < 2_000_000 {}
    }
}

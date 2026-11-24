// SPDX-License-Identifier: GPL-2.0-only
//! The SDM845's debug UART (QUP v3 serial engine 9, "uart9", 0x00A8_4000, 115200 8N1 as the boot loader set it up), polled, transmit only.
//!
//! **Off unless `ENABLED`.** On the 6T this port is only on test pads inside the phone, and touching a GENI serial engine whose clock the boot
//! loader switched off hangs the bus (the phone freezes rather than faulting), so the default build never touches it. Turn it on only with a
//! wire soldered to the pads and a boot loader known to leave the engine clocked.
//!
//! Register offsets and the polled transmit sequence: Linux `drivers/tty/serial/qcom_geni_serial.c` (`qcom_geni_serial_poll_put_char`) and
//! `include/linux/soc/qcom/geni-se.h`.
use core::ptr::{read_volatile, write_volatile};

pub const ENABLED: bool = false;
const BASE: usize = 0x00A8_4000;
const SE_GENI_STATUS: usize = 0x40;
const M_GENI_CMD_ACTIVE: u32 = 1 << 0;
const SE_UART_TX_TRANS_LEN: usize = 0x270;
const SE_GENI_M_CMD0: usize = 0x600;
const SE_GENI_M_IRQ_STATUS: usize = 0x610;
const SE_GENI_M_IRQ_CLEAR: usize = 0x618;
const SE_GENI_TX_FIFON: usize = 0x700;
const M_CMD_DONE_EN: u32 = 1 << 0;
const UART_START_TX: u32 = 1;
const M_OPCODE_SHFT: u32 = 27;

fn r(off: usize) -> u32 {
    // SAFETY: a GENI serial-engine register (BASE is in the device block `map_devices` maps); only reached when ENABLED. Aligned volatile read.
    unsafe { read_volatile((BASE + off) as *const u32) }
}

fn w(off: usize, v: u32) {
    // SAFETY: as `r`, for a write.
    unsafe { write_volatile((BASE + off) as *mut u32, v) }
}

/// Send one byte and wait (a bounded time) for the engine to finish it.
pub fn putc(b: u8) {
    if !ENABLED {
        return;
    }
    // a command still running (the boot loader's last line) is left to finish
    for _ in 0..100_000 {
        if r(SE_GENI_STATUS) & M_GENI_CMD_ACTIVE == 0 {
            break;
        }
    }
    w(SE_GENI_M_IRQ_CLEAR, M_CMD_DONE_EN);
    w(SE_UART_TX_TRANS_LEN, 1);
    w(SE_GENI_M_CMD0, UART_START_TX << M_OPCODE_SHFT);
    w(SE_GENI_TX_FIFON, b as u32);
    for _ in 0..100_000 {
        if r(SE_GENI_M_IRQ_STATUS) & M_CMD_DONE_EN != 0 {
            break;
        }
    }
    w(SE_GENI_M_IRQ_CLEAR, M_CMD_DONE_EN);
}

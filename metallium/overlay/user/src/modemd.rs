// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's modem subsystem task (role 25): the application processor boots the modem (the Hexagon "MSS" with its boot loader image, MBA) because the wifi chip's
//! firmware service lives on it. This first step does what Linux's `qcom_q6v5_mss.c` (`sdm845_mss`) does before it loads anything: ask the power service for the clocks and rails, then
//! release the modem from reset (`q6v5_reset_deassert`, the `has_alt_reset` path) and read what the boot-loader mailbox says. Nothing is started and no memory is handed over yet.
//! Registers (the phone's tree, `qcom,mss@4080000`): Q6 core 0x4080000; the mailbox (RMB) 0x4180000 (+0x04 PBL status, +0x0C MBA status, +0x40 MSS status, +0x44 alt reset); the modem
//! restart word of the always-on block 0xC2B0000 (bit 0, `AOSS_CC_MSS_RESTART`); the PDC's modem sync reset 0xB2E0100 (bit 0, `PDC_MODEM_SYNC_RESET`).
use crate::powerd::*;
use crate::*;
use core::ptr::{read_volatile, write_volatile};

const SLOT_POWERD: u64 = 0;
const SLOT_Q6: u64 = 1;
const SLOT_RMB: u64 = 2;
const SLOT_AOSS: u64 = 3;
const SLOT_PDC: u64 = 4;
const Q6_VA: usize = 0x8020_0000;
const RMB_VA: usize = 0x8021_0000;
const AOSS_VA: usize = 0x8022_0000;
const PDC_VA: usize = 0x8023_0000;
const PDC_SYNC_OFF: usize = 0x100;
const RMB_MBA_IMAGE: usize = 0x00;
const RMB_PBL_STATUS: usize = 0x04;
const RMB_MBA_STATUS: usize = 0x0C;
const RMB_MSS_STATUS: usize = 0x40;
const RMB_ALT_RESET: usize = 0x44;

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: a register inside a window mapped in `modemd` (device memory), aligned, below the window's size.
    unsafe { read_volatile((base + off) as *const u32) }
}

fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`: the reset words of the reset sequence and the mailbox's image address.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

struct Windows {
    q6: usize,
    rmb: usize,
    aoss: usize,
    pdc: usize,
}

impl Windows {
    /// A reset control's "reset": assert (set the bit), a microsecond, deassert.
    fn pulse(base: usize, off: usize) {
        wr(base, off, rd(base, off) | 1);
        sleep_us(2);
        wr(base, off, rd(base, off) & !1);
    }

    /// `q6v5_reset_deassert` for a machine with the alternate reset: the PDC sync reset held, the alternate reset set, the modem restart pulsed, the alternate reset cleared, the PDC released.
    fn reset_deassert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | 1);
        wr(self.rmb, RMB_ALT_RESET, 1);
        Self::pulse(self.aoss, 0);
        wr(self.rmb, RMB_ALT_RESET, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !1);
    }

    /// `q6v5_reset_assert`: the same without the alternate reset word.
    fn reset_assert(&self) {
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) | 1);
        Self::pulse(self.aoss, 0);
        wr(self.pdc, PDC_SYNC_OFF, rd(self.pdc, PDC_SYNC_OFF) & !1);
    }

    fn mailbox(&self, what: &str) {
        println!("[modemd] {what}: image {:#x}, PBL {:#x}, MBA {:#x}, MSS {:#x}", rd(self.rmb, RMB_MBA_IMAGE), rd(self.rmb, RMB_PBL_STATUS), rd(self.rmb, RMB_MBA_STATUS), rd(self.rmb, RMB_MSS_STATUS));
    }
}

pub fn modemd() -> ! {
    println!("[modemd] starting");
    let maps = [(SLOT_Q6, Q6_VA), (SLOT_RMB, RMB_VA), (SLOT_AOSS, AOSS_VA), (SLOT_PDC, PDC_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[modemd] mapping failed");
        exit(1)
    }
    let w = Windows { q6: va(Q6_VA), rmb: va(RMB_VA), aoss: va(AOSS_VA), pdc: va(PDC_VA) };
    let _ = w.q6;
    match ask(SLOT_POWERD, OP_MODEM_POWER, 1) {
        Ok(_) => println!("[modemd] clocks and rails on"),
        Err(e) => {
            println!("[modemd] the power service refused or failed: {e}");
            loop {
                sleep(60_000);
            }
        }
    }
    println!("[modemd] reset: deassert");
    w.reset_deassert();
    w.mailbox("after the reset release");
    sleep_us(100_000);
    w.mailbox("100 ms later");
    w.reset_assert();
    w.mailbox("after holding it in reset again");
    println!("[modemd] power off: {:?}", ask(SLOT_POWERD, OP_MODEM_POWER, 0));
    loop {
        sleep(60_000);
    }
}

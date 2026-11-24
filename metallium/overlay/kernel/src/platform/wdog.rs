// SPDX-License-Identifier: GPL-2.0-only
//! The application processors' watchdog (APSS WDT at 0x1798_0000). If the boot loader left it running, nothing pets it under Metallium-OS and
//! the phone would reset itself after its bite time; it is switched off at boot instead (WDT_EN = 0). Linux's `qcom-wdt` driver treats the same
//! block ("qcom,kpss-wdt" register layout: WDT_RST 0x4, WDT_EN 0x8, WDT_BARK_TIME 0x10, WDT_BITE_TIME 0x14).
use core::ptr::{read_volatile, write_volatile};

const BASE: usize = 0x1798_0000;
/// The bark: SPI 0 (`sdm845.dtsi`: `interrupts = <GIC_SPI 0 IRQ_TYPE_EDGE_RISING>`).
pub const BARK_IRQ: u32 = 32;
const WDT_RST: usize = 0x4;
const WDT_EN: usize = 0x8;
const WDT_BARK_TIME: usize = 0x10;
const WDT_BITE_TIME: usize = 0x14;

/// Pet it once and switch it off; returns whether it had been running and its bite time in 32 kHz sleep-clock ticks.
pub fn disable() -> (bool, u32) {
    // SAFETY: the watchdog's registers (BASE in the device block `map_devices` maps; the block runs from the always-on sleep clock). Aligned
    // volatile accesses: read the enable and bite time, write a reset (pet), then clear the enable.
    unsafe {
        let was = read_volatile((BASE + WDT_EN) as *const u32) & 1 != 0;
        let bite = read_volatile((BASE + WDT_BITE_TIME) as *const u32);
        write_volatile((BASE + WDT_RST) as *mut u32, 1);
        write_volatile((BASE + WDT_EN) as *mut u32, 0);
        (was, bite)
    }
}

/// Debugging aid (a build with FAJITA_WATCHDOG=<seconds>): leave the watchdog running with a bite after `secs` seconds (at most 31: the counter
/// is 20 bits of the 32 kHz sleep clock). Nothing pets it, so the phone restarts after that time whatever happens: a hang, or a run that
/// simply goes on. RAM is kept through that restart, so the pstore log can be read afterwards without a long press of the power key
/// (which loses it).
pub fn arm(secs: u32) {
    let bark = secs.clamp(1, 25) * 32_768;
    let ticks = (bark + 5 * 32_768).min(0xF_FFFF); // (the bite, 5 s after the bark: only if the bark was not answered)
    // SAFETY: as `disable`: the watchdog's own registers. Pet, set the bark and bite times, then enable. The bark is the interrupt
    // `BARK_IRQ`, which the platform answers with a clean PSCI restart (that keeps the pstore log intact; the bite's hard reset may not).
    unsafe {
        write_volatile((BASE + WDT_RST) as *mut u32, 1);
        write_volatile((BASE + WDT_BARK_TIME) as *mut u32, bark);
        write_volatile((BASE + WDT_BITE_TIME) as *mut u32, ticks);
        write_volatile((BASE + WDT_EN) as *mut u32, 1);
    }
}

// SPDX-License-Identifier: GPL-2.0-only
//! Power and wiring for the 6T's touchscreen (Synaptics S3706, RMI4 over I2C at address 0x20 on QUP serial engine 12), before its user-space
//! driver (`user/src/touch.rs`, in the input task) talks to it. From the phone's own tree and mainline `sdm845-oneplus-common.dtsi`:
//!
//! * `vdd` 2.8-3.0 V from PM8998 LDO 28 (an RPMh resource, `rpmh.rs`), `vio` 1.8 V from a switch enabled by TLMM GPIO 88;
//! * the interrupt on GPIO 125 (falling edge; input, pull-up, 16 mA), GPIO 99 in the same pin group (input, pull-up);
//! * the I2C bus on GPIO 49/50 (function "qup12" = 1, 2 mA, no pull), engine clocks voted in the GCC (`gcc-sdm845.c`: wrapper 1 master and
//!   slave AHB, serial engine 4 of wrapper 1), the engine's clock at 19.2 MHz;
//! * 200 ms after power before the chip answers (`syna,startup-delay-ms`).
//!
//! TLMM register layout (`pinctrl-msm.c`, `pinctrl-sdm845.c`): pin n's CFG at its tile + 0x1000 * n (bits 1:0 pull, 5:2 function, 8:6 drive
//! = mA/2 - 1, 9 output enable), IN_OUT at +4 (bit 0 in, bit 1 out). Tiles: NORTH 0x0390_0000, EAST 0x0350_0000.
use core::ptr::{read_volatile, write_volatile};

pub(super) const TLMM_NORTH: usize = 0x0340_0000 + 0x0050_0000;
const TLMM_EAST: usize = 0x0340_0000 + 0x0010_0000;
/// The I2C engine (QUP v3 wrapper 1, serial engine 4: "i2c12") and the interrupt pin's register page, handed to the input task.
pub const I2C_SE: usize = 0x00A9_0000;
pub const I2C_SE_PAGES: usize = 4;
pub const IRQ_PIN_PAGE: usize = TLMM_EAST + 0x1000 * 125;

pub(super) const GCC: usize = 0x0010_0000;
pub(super) const GCC_BRANCH_VOTE_1: usize = 0x5200C;
/// (vote bit, branch register): wrapper 1 master AHB, slave AHB, serial engine 4.
const CLOCKS: [(u32, usize); 3] = [(20, 0x1800C), (21, 0x18010), (26, 0x184D4)];
const SE4_CMD_RCGR: usize = 0x184D8;

pub(super) fn r(pa: usize) -> u32 {
    // SAFETY: callers pass a GCC or TLMM register (both in the device block `map_devices` maps); aligned volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

pub(super) fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write: only the GCC vote register, the serial engine's clock root, and the CFG / IN_OUT registers of pins 49, 50,
    // 88, 99 and 125 are written.
    unsafe { write_volatile(pa as *mut u32, v) }
}

pub(super) fn pin(tile: usize, n: usize) -> usize {
    tile + 0x1000 * n
}

fn wait_ms(ms: u64) {
    let c = || {
        let v: u64;
        // SAFETY: reads the generic counter (the build makes this the virtual one); no memory is accessed.
        unsafe { core::arch::asm!("mrs {}, cntpct_el0", out(reg) v, options(nomem, nostack)) };
        v
    };
    let start = c();
    while c().wrapping_sub(start) < ms * 19_200 {
        core::hint::spin_loop();
    }
}

/// Everything the chip needs to answer on the bus. `Err` names the step that failed (later steps were not done).
pub fn power_on() -> Result<(), &'static str> {
    // the engine's clocks
    w(GCC + GCC_BRANCH_VOTE_1, r(GCC + GCC_BRANCH_VOTE_1) | CLOCKS.iter().fold(0, |m, &(bit, _)| m | 1 << bit));
    for &(_, branch) in CLOCKS.iter() {
        if !(0..1_000_000).any(|_| r(GCC + branch) & 1 << 31 == 0) {
            return Err("a serial-engine clock did not start");
        }
    }
    // its clock root: 19.2 MHz from the crystal (CFG 0x1: source 0, divider 1), unless the boot firmware left it in DFS mode (then the engine
    // picks its rate itself, from SE_GENI_CLK_SEL)
    // (DFS: the levels are SE_PERF_DFSR(l) at CMD_RCGR + 0x1C + 4l, laid out like CFG_RCGR: divider 4:0, source 10:8, mode 13:12; 19.2 MHz is
    // source 0 (the crystal), divider field 1, no M/N. The engine selects a level in its SE_GENI_CLK_SEL register, 0x7C.)
    let level = if r(GCC + SE4_CMD_RCGR + 0x14) & 1 == 0 {
        w(GCC + SE4_CMD_RCGR + 4, 0x1);
        w(GCC + SE4_CMD_RCGR, r(GCC + SE4_CMD_RCGR) | 1);
        if !(0..1_000_000).any(|_| r(GCC + SE4_CMD_RCGR) & 1 == 0) {
            return Err("the serial engine's clock root did not update");
        }
        0
    } else {
        (0..8).find(|&l| {
            let c = r(GCC + SE4_CMD_RCGR + 0x1C + 4 * l);
            c & 0x1F == 1 && (c >> 8) & 7 == 0 && (c >> 12) & 3 == 0
        }).ok_or("no 19.2 MHz level in the serial engine's clock table")?
    };
    // SAFETY: SE_GENI_CLK_SEL of serial engine 12 (I2C_SE, device block), now clocked (above); aligned volatile write.
    unsafe { write_volatile((I2C_SE + 0x7C) as *mut u32, level as u32) };
    crate::kprintln!("[touch] serial engine 12 clock: 19.2 MHz (DFS level {level})");
    // pins: I2C on 49/50; 99 and 125 inputs with pull-up, 16 mA; 88 an output, high (the 1.8 V switch)
    for n in [49, 50] {
        w(pin(TLMM_NORTH, n), 1 << 2); // function qup12, 2 mA, no pull
    }
    w(pin(TLMM_NORTH, 99), 7 << 6 | 3);
    w(pin(TLMM_EAST, 125), 7 << 6 | 3);
    // the supplies: vdd first (LDO 28 at 2.856 V, the bottom of its range in the tree), then vio
    let a = super::rpmh::ldo_on(b"ldoa28", 2856)?;
    crate::kprintln!("[touch] LDO 28 (RPMh {a:#x}) on at 2856 mV");
    w(pin(TLMM_EAST, 88) + 4, 1 << 1);
    w(pin(TLMM_EAST, 88), 1 << 9); // function gpio, 2 mA, output
    wait_ms(200);
    Ok(())
}

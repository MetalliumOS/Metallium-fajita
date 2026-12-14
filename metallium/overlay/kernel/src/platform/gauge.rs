// SPDX-License-Identifier: GPL-2.0-only
//! Power and wiring for the 6T's battery gauge: a TI bq27411 (Linux's tree for this phone, `sdm845-oneplus-common.dtsi`: `bq27441-battery@55`,
//! compatible `ti,bq27411`, I2C address 0x55, 100 kHz) on QUP serial engine 10 (the SDM845's `i2c10`, 0x00A8_8000, wrapper 1 engine 2). The chip
//! is powered by the battery itself, so unlike the touchscreen nothing needs switching on: the engine's clocks (`gcc-sdm845.c`: wrapper 1 master
//! and slave AHB, `gcc_qupv3_wrap1_s2_clk` with its halt register 0x18274, voted by bit 24 of 0x5200C, clock root at 0x18278) and its two pins
//! (GPIO 55 and 56, function "qup10" = 1, `pinctrl-sdm845.c`). The input task's `gauge.rs` talks to the chip.
use super::touch::{pin, r, w, GCC, GCC_BRANCH_VOTE_1, TLMM_NORTH};
use core::ptr::write_volatile;

pub const I2C_SE: usize = 0x00A8_8000;
pub const I2C_SE_PAGES: usize = 4;

const SE2_BRANCH: usize = 0x18274;
const SE2_CMD_RCGR: usize = 0x18278;

pub fn power_on() -> Result<(), &'static str> {
    // wrapper 1 master AHB (bit 20, branch 0x1800C), slave AHB (bit 21, 0x18010), serial engine 2 (bit 24, 0x18274)
    w(GCC + GCC_BRANCH_VOTE_1, r(GCC + GCC_BRANCH_VOTE_1) | 1 << 20 | 1 << 21 | 1 << 24);
    for branch in [0x1800C, 0x18010, SE2_BRANCH] {
        if !(0..1_000_000).any(|_| r(GCC + branch) & 1 << 31 == 0) {
            return Err("a serial-engine clock did not start");
        }
    }
    // the clock root: 19.2 MHz from the crystal, as for the touchscreen's engine (`touch.rs`), or the boot firmware's DFS table
    let level = if r(GCC + SE2_CMD_RCGR + 0x14) & 1 == 0 {
        w(GCC + SE2_CMD_RCGR + 4, 0x1);
        w(GCC + SE2_CMD_RCGR, r(GCC + SE2_CMD_RCGR) | 1);
        if !(0..1_000_000).any(|_| r(GCC + SE2_CMD_RCGR) & 1 == 0) {
            return Err("the serial engine's clock root did not update");
        }
        0
    } else {
        (0..8)
            .find(|&l| {
                let c = r(GCC + SE2_CMD_RCGR + 0x1C + 4 * l);
                c & 0x1F == 1 && (c >> 8) & 7 == 0 && (c >> 12) & 3 == 0
            })
            .ok_or("no 19.2 MHz level in the serial engine's clock table")?
    };
    // SAFETY: SE_GENI_CLK_SEL of serial engine 10 (I2C_SE, device block), now clocked (above); aligned volatile write.
    unsafe { write_volatile((I2C_SE + 0x7C) as *mut u32, level as u32) };
    for n in [55, 56] {
        w(pin(TLMM_NORTH, n), 1 << 2); // function qup10, 2 mA, no pull (the board has the pull-ups)
    }
    crate::kprintln!("[gauge] serial engine 10 clocked (19.2 MHz, DFS level {level}), pins 55/56 set");
    Ok(())
}

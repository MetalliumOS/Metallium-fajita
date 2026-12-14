// SPDX-License-Identifier: GPL-2.0-only
//! The 6T's battery gauge: a TI bq27411 (Linux's tree for this phone, `sdm845-oneplus-common.dtsi`: `bq27441-battery@55`, compatible `ti,bq27411`, I2C address 0x55, 100 kHz) on QUP
//! serial engine 10 (the SDM845's `i2c10`, 0x00A8_8000, wrapper 1 engine 2). The chip is powered by the battery itself; the engine's clocks and its two pins are the power service's
//! (`user/src/powerd.rs`), and the input task's `gauge.rs` talks to the chip. Only the engine's address is the kernel's: the object handed to the input task.
pub const I2C_SE: usize = 0x00A8_8000;
pub const I2C_SE_PAGES: usize = 4;

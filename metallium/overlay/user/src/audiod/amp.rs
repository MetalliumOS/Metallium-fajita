// SPDX-License-Identifier: GPL-2.0-only
//! The loudspeaker amplifier's bus: the OnePlus 6T has an NXP TFA9894 smart amplifier at I2C address 0x34 on `i2c4` (the SDM845's QUP wrapper 0, serial engine 4 at
//! 0x0089_0000; `sdm845-oneplus-fajita.dts`: "nxp,tfa9894 @ 0x34"). The kernel has clocked the engine and set its pins (`kernel/src/platform/audio.rs`); the master is the
//! one the input task uses for the touchscreen and the gauge (`../i2c.rs`). The TFA98xx registers are 16 bits, big endian, with a one-byte register number.
use crate::i2c::Bus;
use core::cell::UnsafeCell;

const ADDR: u32 = 0x34;

struct Global(UnsafeCell<Option<Bus>>);
// SAFETY: the audio service is one task with one thread; nothing else touches the bus.
unsafe impl Sync for Global {}
static BUS: Global = Global(UnsafeCell::new(None));

/// Set the bus up (100 kHz) on the mapped engine at `se`.
pub fn init(se: usize) -> Result<(), &'static str> {
    let mut b = Bus::new(se);
    b.init("amp", false)?;
    // SAFETY: single task, see `Global`; no reference to the old value exists.
    unsafe { *BUS.0.get() = Some(b) };
    Ok(())
}

fn bus() -> Option<&'static Bus> {
    // SAFETY: single task, see `Global`; the value is only replaced by `init`, before any other call.
    unsafe { (*BUS.0.get()).as_ref() }
}

/// A 16-bit register of the amplifier (None when the bus is not set up or the chip does not answer).
pub fn read_reg(reg: u8) -> Option<u16> {
    let b = bus()?;
    let mut v = [0u8; 2];
    b.write(ADDR, &[reg], true).and_then(|_| b.read(ADDR, &mut v)).ok().map(|_| u16::from_be_bytes(v))
}

/// Write a 16-bit register (big endian).
pub fn write_reg(reg: u8, val: u16) -> bool {
    bus().is_some_and(|b| b.write(ADDR, &[reg, (val >> 8) as u8, val as u8], true).is_ok())
}

/// `data[0]` is the register, the rest the bytes written to it and the following registers (one I2C transfer).
pub fn write_raw(data: &[u8]) -> bool {
    bus().is_some_and(|b| b.write(ADDR, data, true).is_ok())
}

/// Read `out.len()` bytes starting at register `reg` (a register-address write, then a repeated-start read).
pub fn read_block(reg: u8, out: &mut [u8]) -> bool {
    bus().is_some_and(|b| b.write(ADDR, &[reg], true).and_then(|_| b.read(ADDR, out)).is_ok())
}

// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's battery gauge: a TI bq27411 ("bq27421 family" command set) on I2C address 0x55, serial engine 10 (`kernel/src/platform/gauge.rs`
//! powers the engine and its pins; the engine's registers come with the touchscreen's object, slot 12, 0x8000 below the touchscreen's engine).
//! Standard commands, two bytes little-endian each: Linux `drivers/power/supply/bq27xxx_battery.c` (`bq27421_regs`: TEMP 0x02 in 0.1 K, VOLT 0x04 in
//! mV, FLAGS 0x06, NAC 0x08, RC 0x0C, FCC 0x0E, AI 0x10 in mA signed, SOC 0x1C in percent) and `bq27xxx_battery_i2c.c` (a read is a write of the
//! register number, then a repeated-start read). The control command 0x00 with sub-command 0x0001 returns the chip's type.
use crate::i2c::Bus;
use metallium_driver_rt::*;

const ADDR: u32 = 0x55;

pub struct Reading {
    /// Percent, 0..=100.
    pub percent: u8,
    pub millivolts: u16,
    /// Milliamps; negative while the battery gives current.
    pub milliamps: i16,
    /// Tenths of a degree Celsius.
    pub temp_dc: i16,
    pub flags: u16,
}

struct Gauge {
    bus: Bus,
    next: u64,
    verbose: bool,
}

static mut STATE: Option<Gauge> = None;

fn state() -> Option<&'static mut Gauge> {
    // SAFETY: the input task is one thread; set once by `init` and used only from that thread.
    unsafe { (*(&raw mut STATE)).as_mut() }
}

impl Gauge {
    fn word(&self, reg: u8) -> Option<u16> {
        let mut b = [0u8; 2];
        self.bus.write(ADDR, &[reg], true).ok()?;
        self.bus.read(ADDR, &mut b).ok()?;
        Some(u16::from_le_bytes(b))
    }

    fn reading(&self) -> Option<Reading> {
        let t = self.word(0x02)?;
        Some(Reading {
            percent: self.word(0x1C)?.min(100) as u8,
            millivolts: self.word(0x04)?,
            milliamps: self.word(0x10)? as i16,
            temp_dc: (t as i32 * 10 / 10 - 2731) as i16, // (0.1 K -> 0.1 C)
            flags: self.word(0x06)?,
        })
    }
}

/// Called once by the input task after the touchscreen's mapping exists (`touch::init`). Without the engine there is no gauge.
pub fn init() {
    let se = va(crate::touch::SE_H);
    if se == 0 {
        return;
    }
    let mut g = Gauge { bus: Bus::new(se), next: 0, verbose: option_env!("FAJITA_PMIC_SURVEY").is_some() };
    if let Err(e) = g.bus.init("serial engine 10", false) {
        println!("[gauge] bus: {e}");
        return;
    }
    // the device type: control command 0x0001 (write 00 01 00, then read the control register)
    let kind = g.bus.write(ADDR, &[0x00, 0x01, 0x00], false).ok().and_then(|_| g.word(0x00));
    match (kind, g.reading()) {
        (Some(k), Some(r)) => println!(
            "[gauge] bq27xxx type {k:#06x}: {} %, {} mV, {} mA, {}.{} C, flags {:#06x}",
            r.percent, r.millivolts, r.milliamps, r.temp_dc / 10, (r.temp_dc % 10).abs(), r.flags
        ),
        (k, _) => println!("[gauge] no answer from address {ADDR:#x} (type {k:?})"),
    }
    // SAFETY: set once, here, before any `poll`.
    unsafe { *(&raw mut STATE) = Some(g) };
}

/// The battery's state now, or `None` if the chip does not answer.
pub fn read() -> Option<Reading> {
    state()?.reading()
}

/// Called with the input task's other devices; in a survey build it prints the battery every 5 s.
pub fn poll(now: u64) {
    let Some(g) = state() else { return };
    if !g.verbose || now < g.next {
        return;
    }
    g.next = now + 500;
    match g.reading() {
        Some(r) => println!(
            "[gauge] {} %, {} mV, {} mA, {}.{} C, flags {:#06x}",
            r.percent, r.millivolts, r.milliamps, r.temp_dc / 10, (r.temp_dc % 10).abs(), r.flags
        ),
        None => println!("[gauge] no answer"),
    }
}

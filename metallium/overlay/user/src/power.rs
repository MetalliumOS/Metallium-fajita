// SPDX-License-Identifier: GPL-2.0-only
//! What the input task tells others about the battery (`proto::input::POWER_STATUS`): the gauge's reading (`gauge.rs`: percent, voltage, current,
//! temperature) and the charger's (the PMI8998's SMB2 block, read through the PMIC arbiter like the keys: `buttons.rs`). The reading is refreshed
//! every 2 s from `poll`, so an IPC call is answered from the cache and never waits for the I2C bus.
//! Charger registers (Linux `drivers/power/supply/qcom_pmi8998_charger.c`): the charger peripheral (slave 2, 0x10): BATTERY_CHARGER_STATUS_1 at +0x06
//! (bits 2:0 the stage: 0 trickle, 1 pre, 2 fast, 3 full-on, 4 taper, 5 terminated, 6 inhibited, 7 disabled), STATUS_2 at +0x07 (bit 5 battery over-voltage);
//! the USB input peripheral (0x13): INT_RT_STS at +0x10, bit 4 = a supply is plugged in. Linux's `get_property` maps stages 0..4 to "charging", 7 to
//! "not charging", 5 and 6 to "full".
use crate::buttons::{channel, read};

const CHARGER: u32 = 0x210;
const USB: u32 = 0x213;
const REFRESH_TICKS: u64 = 200;

#[derive(Clone, Copy, Default)]
struct Cache {
    present: bool,
    plugged: bool,
    stage: u8,
    over_voltage: bool,
    percent: u8,
    millivolts: u16,
    milliamps: i16,
    temp_dc: i16,
    flags: u16,
}

struct Power {
    chg: Option<usize>,
    usb: Option<usize>,
    cache: Cache,
    next: u64,
    last_logged: (u8, bool),
}

static mut STATE: Option<Power> = None;

fn state() -> Option<&'static mut Power> {
    // SAFETY: the input task is one thread; set once by `init`, used only from that thread.
    unsafe { (*(&raw mut STATE)).as_mut() }
}

/// After `buttons::init` has mapped the arbiter.
pub fn init() {
    let p = Power { chg: channel(CHARGER), usb: channel(USB), cache: Cache::default(), next: 0, last_logged: (255, false) };
    // SAFETY: set once, here, before any `poll`.
    unsafe { *(&raw mut STATE) = Some(p) };
}

pub fn poll(now: u64) {
    let Some(p) = state() else { return };
    if now < p.next {
        return;
    }
    p.next = now + REFRESH_TICKS;
    let mut c = p.cache;
    if let Some(g) = crate::gauge::read() {
        (c.present, c.percent, c.millivolts, c.milliamps, c.temp_dc, c.flags) = (true, g.percent, g.millivolts, g.milliamps, g.temp_dc, g.flags);
    } else {
        c.present = false;
    }
    if let Some(u) = p.usb.and_then(|ch| read(ch, 0x10)) {
        c.plugged = u & 0x10 != 0;
    }
    if let Some(ch) = p.chg {
        if let (Some(s1), Some(s2)) = (read(ch, 0x06), read(ch, 0x07)) {
            c.stage = s1 & 7;
            c.over_voltage = s2 & 0x20 != 0;
        }
    }
    p.cache = c;
    // one line when the percentage or the cable changes: the log shows the battery's course without a line every few seconds
    if c.present && (c.percent, c.plugged) != p.last_logged {
        p.last_logged = (c.percent, c.plugged);
        metallium_driver_rt::println!("[power] battery {} % ({} mV, {} mA), {}, charger stage {}", c.percent, c.millivolts, c.milliamps, if c.plugged { "plugged in" } else { "on battery" }, c.stage);
    }
}

fn state_of(c: &Cache) -> u64 {
    use crate::proto::input::power::*;
    if c.over_voltage {
        return NOT_CHARGING;
    }
    if !c.plugged {
        return DISCHARGING;
    }
    match c.stage {
        0..=4 => CHARGING,
        7 => NOT_CHARGING,
        5 | 6 => FULL,
        _ => UNKNOWN,
    }
}

/// The reply of `POWER_STATUS` (layout: `proto::input::POWER_STATUS`).
pub fn status() -> [u64; 3] {
    let Some(p) = state() else { return [0, 0, 0] };
    let c = p.cache;
    if !c.present {
        return [0, 0, 0];
    }
    [
        1 | (c.plugged as u64) << 1 | state_of(&c) << 4 | (c.percent as u64) << 8 | ((c.stage & 7) as u64) << 16,
        c.millivolts as u64 | (c.milliamps as u16 as u64) << 16,
        c.temp_dc as u16 as u64 | (c.flags as u64) << 16,
    ]
}

// ---- the power chip's clock (PM8998, the RTC peripheral 0x60 of slave 0; Linux `drivers/rtc/rtc-pm8xxx.c`, the PM8941 register set: control 0x46 with the
// enable in bit 7, the count's four bytes at 0x48..=0x4B, lowest first). It counts seconds from the battery while the phone is off, and nothing here sets it:
// the time of day is this count plus what the system remembers (`proto::input::CLOCK_COUNTER`). ----
const RTC_PPID: u32 = 0x060;
const RTC_CTRL: u32 = 0x46;
const RTC_ENABLED: u8 = 0x80;
const RTC_RDATA0: u32 = 0x48;

/// The clock's channel, looked for once (`Some(None)`: the chip has none that answers, or it does not run).
static mut RTC: Option<Option<usize>> = None;

/// The reply of `CLOCK_COUNTER`.
pub fn counter() -> [u64; 3] {
    // SAFETY: the input task is one thread; `RTC` is used only here.
    let known = unsafe { &mut *(&raw mut RTC) };
    let chan = *known.get_or_insert_with(|| {
        let chan = crate::buttons::channel(RTC_PPID);
        let ctrl = chan.and_then(|c| crate::buttons::read(c, RTC_CTRL));
        println!("[power] the power chip's clock: channel {}, control {ctrl:x?}", if chan.is_some() { "found" } else { "not found" });
        chan.filter(|_| ctrl.is_some_and(|v| v & RTC_ENABLED != 0))
    });
    let Some(chan) = chan else { return [0, 0, 0] };
    let count = || -> Option<u32> {
        let mut v = 0u32;
        for i in 0..4 {
            v |= (crate::buttons::read(chan, RTC_RDATA0 + i)? as u32) << (8 * i);
        }
        Some(v)
    };
    // (the bytes are read one by one: a count that moved on between them is read again)
    for _ in 0..3 {
        match (count(), count()) {
            (Some(a), Some(b)) if a == b => return [1, a as u64, 0],
            (None, _) | (_, None) => return [0, 0, 0],
            _ => {}
        }
    }
    [0, 0, 0]
}

// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's vibration motor (`proto::input::VIBRATE`), answered by the input task (role 14). The motor is a linear resonant actuator driven by the PMI8998's haptics
//! peripheral (slave 3, peripheral 0xC0, PPID 0x3C0). Its registers are read through the arbiter's observer channels like the keys' (`buttons.rs`); every write goes to the power service
//! (`powerd.rs`, `OP_PMIC_WRITE`), which holds the arbiter's one write channel and refuses any register or value outside what this device needs (the drive voltage is capped at the 2088 mV the
//! phone's own tree allows).
//!
//! The peripheral plays a short built-in waveform from its sample buffer by itself: eight samples of one resonant period each (4255 us, the tree's `qcom,wave-play-rate-us`: about 34 ms for
//! a pass), repeated 1, 2, 4 .. 128 times (`HAP_WF_REPEAT`). So a click is one pass, a buzz several, and nothing here needs a timer to end it; the driver switches the module off after the time
//! it was asked for (`poll`: that also ends it between passes, with the brake). The register map, the play sequence (auto-resonance off, module on, play, auto-resonance on) and the buffer-mode set-up follow the input driver Caleb
//! Connolly posted for Linux in 2021 (`drivers/input/misc/qpnp-haptics.c`, GPL-2.0, for exactly this chip on the OnePlus 6 and 6T) and the phone's own tree (`qcom,haptics@c000`:
//! actuator LRA, buffer mode, 2088 mV, 800 mA, sine, brake pattern 3 3 3 3, auto-resonance "zxd-eop", high-Z "opt1", calibration period 32). Where that driver is wrong (the auto-resonance
//! field is shifted twice, the short-circuit debounce is masked to zero) this one follows the vendor tree's meaning, or leaves the register as the firmware set it.
use crate::buttons::{channel, read};
use crate::powerd::{pmic_write, PPID_HAPTICS};
use metallium_driver_rt::*;

/// The power service's endpoint in the input task's slot table.
const SLOT_POWERD: u64 = 18;

const STATUS_1: u32 = 0x0A;
const BUSY: u8 = 1 << 1;
const SC_FLAG: u8 = 1 << 3;
const EN_CTL: u32 = 0x46;
const EN_CTL2: u32 = 0x48;
const CFG1: u32 = 0x4C;
const CFG2: u32 = 0x4D;
const SEL: u32 = 0x4E;
const LRA_AUTO_RES: u32 = 0x4F;
const VMAX: u32 = 0x51;
const ILIM: u32 = 0x52;
const RATE_CFG1: u32 = 0x54;
const RATE_CFG2: u32 = 0x55;
const BRAKE: u32 = 0x5C;
const WF_REPEAT: u32 = 0x5E;
const WF_S1: u32 = 0x60;
const PLAY: u32 = 0x70;
const SEC_ACCESS: u32 = 0xD0;
const TEST2: u32 = 0xE3;

/// The tree's values: 2088 mV is the most the drive voltage may be; one step of the voltage field is 116 mV.
const VMAX_MV: u32 = 2088;
const VMAX_STEP_MV: u32 = 116;
/// One pass of the buffer: eight samples of the 4255 us period.
const PASS_MS: u32 = 34;
/// The play rate register pair: the resonant period in 5 us steps (4255 / 5 = 851 = 0x353).
const PLAY_RATE: u32 = 851;

struct Haptics {
    chan: usize,
    /// When the module is to be switched off (in ticks of 10 ms), if it is playing.
    until: Option<u64>,
}

static mut STATE: Option<Haptics> = None;

fn state() -> Option<&'static mut Haptics> {
    // SAFETY: the input task is one thread; set once by `init`, used only from that thread.
    unsafe { (*(&raw mut STATE)).as_mut() }
}

fn put(reg: u32, v: u8) -> bool {
    match pmic_write(SLOT_POWERD, PPID_HAPTICS, reg, v) {
        Ok(()) => true,
        Err(e) => {
            println!("[haptics] write {reg:#x} = {v:#x} failed ({e})");
            false
        }
    }
}

impl Haptics {
    fn get(&self, reg: u32) -> Option<u8> {
        read(self.chan, reg)
    }

    /// Change the bits of `mask` in `reg` to `val`'s, leaving the others as the hardware has them.
    fn masked(&self, reg: u32, mask: u8, val: u8) -> bool {
        let Some(cur) = self.get(reg) else {
            println!("[haptics] read {reg:#x} failed");
            return false;
        };
        put(reg, cur & !mask | val & mask)
    }

    /// The same for the registers behind the secure-access unlock (low byte above 0xD0).
    fn masked_secure(&self, reg: u32, mask: u8, val: u8) -> bool {
        put(SEC_ACCESS, 0xA5) && self.masked(reg, mask, val)
    }

    fn idle(&self) -> bool {
        self.get(STATUS_1).is_some_and(|s| s & BUSY == 0)
    }

    /// The drive voltage field for `pct` percent of the allowed range (bits 5:1, 116 mV a step, at least one step).
    fn voltage_field(pct: u32) -> u8 {
        let mv = VMAX_STEP_MV + (VMAX_MV - VMAX_STEP_MV) * pct / 100;
        (((mv + VMAX_STEP_MV / 2) / VMAX_STEP_MV).clamp(1, VMAX_MV / VMAX_STEP_MV) << 1) as u8
    }

    fn configure(&self) -> bool {
        self.masked(CFG1, 0x01, 0x00) // actuator type: linear resonant
            && self.masked(LRA_AUTO_RES, 0x7F, 4 << 4 | 1 << 2 | 3) // auto-resonance "zxd-eop" (4), high-Z "opt1" (1), calibration period 32 = 4 << 3 (code 3)
            && self.masked(SEL, 0x30, 1 << 4) // waveform source: the sample buffer
            && self.masked(VMAX, 0x7E, Self::voltage_field(100))
            && self.masked(ILIM, 0x01, 1) // 800 mA
            && self.masked(CFG2, 0x01, 0x00) // sine
            && put(RATE_CFG1, (PLAY_RATE & 0xFF) as u8)
            && self.masked(RATE_CFG2, 0x0F, (PLAY_RATE >> 8) as u8)
            && self.masked(EN_CTL2, 0x01, 0x01) // brake on
            && put(BRAKE, 0xFF) // pattern 3 3 3 3
            && self.masked(WF_REPEAT, 0x73, 0x00) // one pass, each sample once
            && (0..8).all(|i| put(WF_S1 + i, 0x3E)) // full amplitude, positive
    }

    fn stop(&mut self) {
        let _ = put(PLAY, 0);
        let _ = put(EN_CTL, 0);
        self.until = None;
    }
}

/// After `buttons::init` has mapped the arbiter: find the haptics peripheral, check what it is and set it up. Without it (a machine that is not the 6T, no write channel from the kernel)
/// `VIBRATE` answers "none".
pub fn init() {
    let Some(chan) = channel(PPID_HAPTICS) else {
        println!("[haptics] no PMIC channel for the haptics peripheral");
        return;
    };
    let (ty, sub) = (read(chan, 0x04), read(chan, 0x05));
    if ty != Some(0x15) {
        println!("[haptics] peripheral 0x3c0 reads type {ty:?}, not the haptics block: left alone");
        return;
    }
    let mut h = Haptics { chan, until: None };
    println!("[haptics] PMI8998 haptics, subtype {sub:?}; status {:?}, auto-resonance {:?}, play source {:?}", h.get(STATUS_1), h.get(LRA_AUTO_RES), h.get(SEL));
    // a write that is refused (the arbiter's owner table, or the power service has no window) ends it here, before anything half-configured is left on
    if !h.masked(EN_CTL, 0x80, 0) || !h.configure() {
        println!("[haptics] could not be configured: no vibration");
        return;
    }
    println!("[haptics] set up: voltage {:?}, current limit {:?}, rate {:?}/{:?}, repeat {:?}", h.get(VMAX), h.get(ILIM), h.get(RATE_CFG1), h.get(RATE_CFG2), h.get(WF_REPEAT));
    // SAFETY: set once, here, before any `poll` or `vibrate`; one thread.
    unsafe { *(&raw mut STATE) = Some(h) };
    // (debug builds: FAJITA_HAPTIC_TEST=1 plays a strong buzz, a weak one and a click, and says what the peripheral reports)
    if option_env!("FAJITA_HAPTIC_TEST").is_some() {
        for (ms, pct) in [(300, 100), (300, 30), (34, 100)] {
            println!("[haptics] test: {ms} ms at {pct} %: {:?}", vibrate(ms, pct));
            sleep_us(150_000);
            let busy = state().and_then(|h| h.get(STATUS_1));
            println!("[haptics] test: status 0x0a {busy:x?} while playing");
            sleep_us(900_000);
            poll(ticks());
            println!("[haptics] test: status 0x0a {:x?} afterwards", state().and_then(|h| h.get(STATUS_1)));
        }
    }
}

/// `VIBRATE` (`proto::input::VIBRATE`): `[status, played_ms, 0]`.
pub fn vibrate(ms: u64, pct: u64) -> [u64; 3] {
    let Some(h) = state() else { return [1, 0, 0] };
    if ms == 0 {
        h.stop();
        return [0, 0, 0];
    }
    if !(1..=100).contains(&pct) || ms > 60_000 {
        return [3, 0, 0];
    }
    // the repeat count is a power of two (1..=128): the smallest that plays as long as asked, or the most
    let n = (0..=7u32).find(|&n| PASS_MS << n >= ms as u32).unwrap_or(7);
    let played = PASS_MS << n;
    // a run in progress ends first (a play that is still set does not start again), then the strength and length, then the play sequence of the vendor driver
    let _ = put(PLAY, 0);
    let ok = h.masked(VMAX, 0x7E, Haptics::voltage_field(pct as u32))
        && h.masked(WF_REPEAT, 0x70, (n << 4) as u8)
        && h.masked_secure(TEST2, 0x80, 0) // auto-resonance off while starting
        && put(EN_CTL, 0x80)
        && put(PLAY, 0x80)
        && h.masked_secure(TEST2, 0x80, 0x80); // and on, to hold the resonance
    if !ok {
        h.stop();
        return [1, 0, 0];
    }
    if h.get(STATUS_1).is_some_and(|s| s & SC_FLAG != 0) {
        println!("[haptics] the peripheral reports a short circuit");
    }
    // the run ends when asked (the brake pattern stops the motor), not at the end of the pass: `poll` stops it after `ms`, in ticks of 10 ms
    let run = (ms as u32).min(played);
    h.until = Some(ticks() + (run as u64).div_ceil(10));
    [0, run as u64, 0]
}

/// Called with the input driver's other devices: switch the module off when the run it started is over.
pub fn poll(now: u64) {
    let Some(h) = state() else { return };
    if h.until.is_some_and(|t| now >= t) {
        h.stop();
    }
}

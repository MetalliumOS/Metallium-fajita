// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's hardware keys as key events of the input driver (role 14): volume up, volume down and power. All three are wired to the
//! PM8998 power-management chip, which the SoC reaches over SPMI through its PMIC arbiter. The kernel hands this task the arbiter's register page
//! with the channel table (slot 16) and the "observer" channels of execution environment 0 (slot 17). An observer channel can only read, so
//! nothing here can change the PMIC: a command written to a channel's command register starts a one-byte read (`spmi.rs` in the kernel does the
//! same before the input task starts, to look at volume-down for the self-test chord).
//!
//! * Volume down and up are PM8998 GPIO 5 and 6 (peripherals 0xC4 and 0xC5), inputs with pull-ups: pressed = RT_STS bit 0 clear. From the phone's
//!   own device tree (`gpio_keys`) and `sdm845-oneplus-common.dtsi`; the register layout from Linux `drivers/pinctrl/qcom/pinctrl-spmi-gpio.c`.
//! * Power is the PON block's KPDPWR input (peripheral 0x08): RT_STS (0x10) bit 0, or bit 7 on the "GEN3 HLOS" subtype 0x09 (SUBTYPE at 0x05):
//!   Linux `drivers/input/misc/pm8941-pwrkey.c`. Pressed = bit set. (Holding it for about 10 s makes the PMIC reset the phone by itself: that is the
//!   hardware's `qcom,pon_3` reset line in the device tree, not something this driver does.)
//! * The arbiter (v5, which the 6T reads as 0x5000_0000): the channel table at core + 0x900, 4 bytes an APID, bits 19:8 = the peripheral's PPID
//!   (slave id << 8 | peripheral); the observer channel of an APID at `0x10000 * ee + 0x80 * apid`; command = opcode << 27 | register << 4 |
//!   (bytes - 1), opcode 1 is "extended read long"; STATUS (+8) bit 0 done, bits 3:1 failure; the data in RDATA0 (+0x18):
//!   Linux `drivers/spmi/spmi-pmic-arb.c`.
//!
//! The keys are polled once a tick (10 ms) and a change counts when two samples in a row agree (the device tree debounces for 15 ms). They come out
//! as the Linux key numbers the rest of the input stack speaks: KEY_POWER 116, KEY_VOLUMEUP 115, KEY_VOLUMEDOWN 114 (value 1 pressed, 0 released).
use crate::xhci::Sink;
use metallium_driver_rt::*;

/// Mapping handles inside the driver runtime's window (0x8020_0000..0x8040_0000; touch.rs uses 0x8030_0000 and 0x8031_0000).
const CORE_H: usize = 0x8032_0000;
const OBS_H: usize = 0x8034_0000;
// (the driver runtime may map a handle somewhere else: `va(handle)` is where it really is, as in touch.rs)
const SLOT_CORE: u64 = 16;
const SLOT_OBS: u64 = 17;

const APID_MAP_V5: usize = 0x900;
/// Channels the table can hold between 0x900 and the end of the two mapped pages (0x1100 would be the end of the table).
const APIDS: usize = (0x1100 - APID_MAP_V5) / 4;
const OBS_STRIDE_V5: usize = 0x80;
const CMD: usize = 0x00;
const STATUS: usize = 0x08;
const RDATA0: usize = 0x18;
const OP_EXT_READL: u32 = 1;

const KEY_VOLUMEDOWN: u16 = 114;
const KEY_VOLUMEUP: u16 = 115;
const KEY_POWER: u16 = 116;

fn r32(va: usize) -> u32 {
    // SAFETY: `va` is a register inside the two mappings made by `init` (the arbiter's channel table, an observer channel); aligned volatile read.
    unsafe { core::ptr::read_volatile(va as *const u32) }
}

/// One byte of a peripheral register through its observer channel; `None` if the arbiter reports a failure or never finishes.
pub(crate) fn read(chan: usize, reg: u32) -> Option<u8> {
    // SAFETY: the command register of an observer channel (a read-only channel: a command only starts a read); aligned volatile write.
    unsafe { core::ptr::write_volatile((chan + CMD) as *mut u32, OP_EXT_READL << 27 | (reg & 0xFF) << 4) };
    for _ in 0..20_000 {
        let st = r32(chan + STATUS);
        if st & 0b1110 != 0 {
            return None;
        }
        if st & 1 != 0 {
            return Some(r32(chan + RDATA0) as u8);
        }
    }
    None
}

struct Key {
    name: &'static str,
    code: u16,
    /// The peripheral's observer channel, the status register (RT_STS), the bit that is set while the key is held or clear while it is (`pressed_when_set`).
    chan: usize,
    mask: u8,
    pressed_when_set: bool,
    /// The state reported so far, and a different one seen once (it counts when the next sample agrees).
    state: bool,
    candidate: Option<bool>,
}

impl Key {
    fn sample(&self) -> Option<bool> {
        let v = read(self.chan, 0x10)?;
        Some((v & self.mask != 0) == self.pressed_when_set)
    }
}

struct Buttons {
    keys: [Option<Key>; 3],
    next: u64,
    survey: Option<Survey>,
}

static mut STATE: Option<Buttons> = None;

fn state() -> Option<&'static mut Buttons> {
    // SAFETY: the input task is one thread; `STATE` is written once by `init` before any `poll` and used only from that thread.
    unsafe { (*(&raw mut STATE)).as_mut() }
}

/// The observer channel of the peripheral `ppid` (slave id << 8 | peripheral number).
pub(crate) fn channel(ppid: u32) -> Option<usize> {
    (0..APIDS).find(|&apid| {
        let v = r32(va(CORE_H) + APID_MAP_V5 + 4 * apid);
        v != 0 && (v >> 8) & 0xFFF == ppid
    })
    .map(|apid| va(OBS_H) + OBS_STRIDE_V5 * apid)
}

/// Called once by the input driver: find the three keys' channels and read their first state. Without the arbiter's pages (a machine that is not
/// the 6T, a kernel that did not map them) there are simply no buttons.
pub fn init() {
    crate::gauge::init();
    if mem_map(SLOT_CORE, CORE_H, false) != 0 || mem_map(SLOT_OBS, OBS_H, true) != 0 {
        return;
    }
    let version = r32(va(CORE_H));
    if !(0x5000_0000..0x7000_0000).contains(&version) {
        println!("[buttons] PMIC arbiter version {version:#x}: not the layout this driver knows, no buttons");
        return;
    }
    let mut keys: [Option<Key>; 3] = [None, None, None];
    // GPIO n is peripheral 0xC0 + n - 1 (PM8998, slave 0): TYPE (0x04) must read 0x10 (a GPIO), EN_CTL (0x46) bit 7 says the firmware enabled the pin.
    for (i, (name, code, gpio)) in [("volume down", KEY_VOLUMEDOWN, 5u32), ("volume up", KEY_VOLUMEUP, 6)].into_iter().enumerate() {
        let Some(chan) = channel(0xC0 + gpio - 1) else {
            println!("[buttons] {name}: no PMIC channel for GPIO {gpio}");
            continue;
        };
        let (ty, en) = (read(chan, 0x04), read(chan, 0x46));
        if ty != Some(0x10) {
            println!("[buttons] {name}: GPIO {gpio} reads type {ty:?}, not a GPIO peripheral: left alone");
            continue;
        }
        let mut k = Key { name, code, chan, mask: 1, pressed_when_set: false, state: false, candidate: None };
        k.state = k.sample().unwrap_or(false);
        println!("[buttons] {name}: PM8998 GPIO {gpio}, enabled {}, now {}", en.is_some_and(|e| e & 0x80 != 0), if k.state { "held" } else { "up" });
        keys[i] = Some(k);
    }
    // the PON block (peripheral 0x08): GEN3 HLOS parts report KPDPWR in bit 7 instead of bit 0
    match channel(0x08) {
        Some(chan) => {
            let subtype = read(chan, 0x05);
            let mask = if subtype == Some(0x09) { 0x80 } else { 0x01 };
            let mut k = Key { name: "power", code: KEY_POWER, chan, mask, pressed_when_set: true, state: false, candidate: None };
            match k.sample() {
                Some(s) => {
                    k.state = s;
                    println!("[buttons] power: PON subtype {subtype:?}, KPDPWR bit {mask:#x}, now {}", if s { "held" } else { "up" });
                    keys[2] = Some(k);
                }
                None => println!("[buttons] power: the PON status register did not answer: no power key"),
            }
        }
        None => println!("[buttons] power: no PMIC channel for the PON block"),
    }
    crate::power::init();
    crate::haptics::init();
    // SAFETY: see `state`: set once, here, before any `poll`.
    unsafe { *(&raw mut STATE) = Some(Buttons { keys, next: 0, survey: option_env!("FAJITA_PMIC_SURVEY").map(|_| Survey::new()) }) };
}

/// Called with the input driver's other devices: report the keys that changed. At most once a tick.
pub fn poll<S: Sink>(s: &mut S) {
    let Some(b) = state() else { return };
    let now = ticks();
    crate::gauge::poll(now);
    crate::power::poll(now);
    crate::haptics::poll(now);
    if let Some(sv) = b.survey.as_mut() {
        sv.poll(now);
    }
    if now < b.next {
        return;
    }
    b.next = now + 1;
    for k in b.keys.iter_mut().flatten() {
        let Some(v) = k.sample() else { continue };
        if v == k.state {
            k.candidate = None;
        } else if k.candidate == Some(v) {
            k.state = v;
            k.candidate = None;
            println!("[buttons] {} {}", k.name, if v { "pressed" } else { "released" });
            s.key(k.code, v as u32);
        } else {
            k.candidate = Some(v);
        }
    }
}

// ---- survey (FAJITA_PMIC_SURVEY=1, debug builds): what the power-management chips hold, read only ----

/// Peripherals to look at (slave id << 8 | peripheral number) and their names: the PMI8998's charger blocks (slave 2: the SMB2 charger at 0x10..0x16),
/// its fuel gauge (0x40, 0x41, 0x44), its haptics driver (slave 3, 0xC0), and the PM8998's PON block.
const SURVEY: [(u32, &str); 11] = [
    (0x210, "charger"),
    (0x211, "otg"),
    (0x212, "battery interface"),
    (0x213, "usb input"),
    (0x214, "dc input"),
    (0x215, "misc"),
    (0x240, "fuel gauge: soc"),
    (0x241, "fuel gauge: battery info"),
    (0x244, "fuel gauge: memif"),
    (0x3C0, "haptics"),
    (0x008, "pon"),
];
const SURVEY_BYTES: usize = 0x40;

struct Survey {
    last: [[u8; SURVEY_BYTES]; SURVEY.len()],
    seen: [bool; SURVEY.len()],
    next: u64,
    first: bool,
}

impl Survey {
    fn new() -> Survey {
        Survey { last: [[0; SURVEY_BYTES]; SURVEY.len()], seen: [false; SURVEY.len()], next: 0, first: true }
    }

    /// The first time: every peripheral's first 64 registers, 16 a line. After that every 2 s: only the registers that changed (the fuel gauge's and
    /// the charger's change when the cable goes in or out).
    fn poll(&mut self, now: u64) {
        if now < self.next {
            return;
        }
        self.next = now + 200;
        for (i, &(ppid, name)) in SURVEY.iter().enumerate() {
            let Some(chan) = channel(ppid) else {
                if self.first {
                    println!("[survey] {name} ({ppid:#05x}): no channel");
                }
                continue;
            };
            let mut cur = [0u8; SURVEY_BYTES];
            let mut ok = true;
            for (r, b) in cur.iter_mut().enumerate() {
                match read(chan, r as u32) {
                    Some(v) => *b = v,
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok {
                if self.first {
                    println!("[survey] {name} ({ppid:#05x}): a read failed");
                }
                continue;
            }
            if !self.seen[i] {
                println!("[survey] {name} ({ppid:#05x}):");
                for line in 0..SURVEY_BYTES / 16 {
                    let l = &cur[16 * line..16 * line + 16];
                    println!(
                        "[survey]   {:02x}: {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x} {:02x}",
                        16 * line, l[0], l[1], l[2], l[3], l[4], l[5], l[6], l[7], l[8], l[9], l[10], l[11], l[12], l[13], l[14], l[15]
                    );
                }
                self.seen[i] = true;
            } else {
                for r in 0..SURVEY_BYTES {
                    if cur[r] != self.last[i][r] {
                        println!("[survey] {name} {r:#04x}: {:02x} -> {:02x}", self.last[i][r], cur[r]);
                    }
                }
            }
            self.last[i] = cur;
        }
        self.first = false;
    }
}

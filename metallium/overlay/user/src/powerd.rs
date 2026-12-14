// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's power service (role 24): the clocks and pins that a device's driver task needs set before it can talk to the device. The kernel gives it only the register
//! windows it needs (clock controller pages, pin pages), nothing else on the chip; each client is checked by its role against a table of what it may ask for. Requests are
//! `call(EP_POWERD, [op, arg, 0])`, replies `[status, value, 0]`: status 0 done, 1 refused (not that task's), 2 the hardware did not answer, 3 unknown.
//! Clients: the audio service (role 20): the clock of serial engine 4 (the loudspeaker amplifier's I2C master) and the pins of that bus and of the quaternary MI2S port; the
//! input task (role 14): the clocks of engines 10 (the battery gauge) and 12 (the touchscreen) and the pins of their buses and of the touchscreen's interrupt.
//! Linux `drivers/clk/qcom/gcc-sdm845.c` (`gcc_qupv3_wrap0_*` branches, `gcc_qupv3_wrap0_s4_clk` root), `drivers/pinctrl/qcom/pinctrl-sdm845.c`, `pinctrl-msm.c`
//! (pin n's CFG at its tile + 0x1000 * n: bits 1:0 pull, 5:2 function, 8:6 drive = mA/2 - 1, 9 output enable).
use crate::*;
use core::ptr::{read_volatile, write_volatile};

// ---- the protocol (shared with the clients) ----
/// Clock a serial engine (arg: its number: 4 the amplifier's, 10 the gauge's, 12 the touchscreen's) at 19.2 MHz; the value is the DFS level its SE_GENI_CLK_SEL register wants.
pub const OP_ENGINE_CLOCK: u64 = 1;
/// Set a pin group's function (arg: `GROUP_*`).
pub const OP_PIN_GROUP: u64 = 2;
pub const GROUP_AMP_I2C: u64 = 1;
pub const GROUP_QUAT_MI2S: u64 = 2;
pub const GROUP_GAUGE_I2C: u64 = 3;
pub const GROUP_TOUCH_I2C: u64 = 4;
pub const GROUP_TOUCH_IRQ: u64 = 5;
pub const ENGINE_AMP: u64 = 4;
pub const ENGINE_GAUGE: u64 = 10;
pub const ENGINE_TOUCH: u64 = 12;

/// One request to the service through the client's endpoint slot: `Ok(value)` or the status.
pub fn ask(slot: u64, op: u64, arg: u64) -> Result<u64, u64> {
    let (st, r) = call(slot, [op, arg, 0]);
    if st != 0 {
        return Err(10 + st.unsigned_abs());
    }
    if r[0] == 0 {
        Ok(r[1])
    } else {
        Err(r[0])
    }
}

// ---- the service ----
const SVC_EP: u64 = 0;
const SVC_GCC_SE4: u64 = 1;
const SVC_GCC_VOTE: u64 = 2;
const SVC_PINS_NORTH: u64 = 3;
const SVC_PINS_I2C: u64 = 4;
const SVC_GCC_QUP1: u64 = 5;
const SVC_PIN_99: u64 = 7;
const SVC_PIN_125: u64 = 8;
const GCC_SE4_VA: usize = 0x8020_0000;
const GCC_VOTE_VA: usize = 0x8021_0000;
const PINS_NORTH_VA: usize = 0x8022_0000; // 13 pages (pins 49..=61)
const PINS_I2C_VA: usize = 0x8030_0000;
const GCC_QUP1_VA: usize = 0x8031_0000;
const PIN_99_VA: usize = 0x8032_0000;
const PIN_125_VA: usize = 0x8033_0000;
const NORTH_FIRST: usize = 49;

const ROLE_INPUT: u64 = 14;
const ROLE_AUDIO: u64 = 20;
/// The branch vote register (0x5200C in the vote page) is at this offset.
const VOTE_OFF: usize = 0xC;

/// A serial engine's clocks: the window page it lives in, its vote bits, its branch status registers (bit 31: off) and its clock root, offsets in that page.
struct Engine {
    qup1: bool,
    vote: u32,
    branches: [usize; 3],
    root: usize,
}

fn engine(n: u64) -> Option<Engine> {
    match n {
        // wrapper 0 master AHB 0x17004 (bit 6), slave AHB 0x17008 (bit 7), serial engine 4 0x174F0 (bit 14), root 0x174F4
        ENGINE_AMP => Some(Engine { qup1: false, vote: 1 << 6 | 1 << 7 | 1 << 14, branches: [0x004, 0x008, 0x4F0], root: 0x4F4 }),
        // wrapper 1 master AHB 0x1800C (bit 20), slave AHB 0x18010 (bit 21), serial engine 2 (the gauge's engine 10) 0x18274 (bit 24), root 0x18278
        ENGINE_GAUGE => Some(Engine { qup1: true, vote: 1 << 20 | 1 << 21 | 1 << 24, branches: [0x00C, 0x010, 0x274], root: 0x278 }),
        // wrapper 1 and serial engine 4 of it (the touchscreen's engine 12) 0x184D4 (bit 26), root 0x184D8
        ENGINE_TOUCH => Some(Engine { qup1: true, vote: 1 << 20 | 1 << 21 | 1 << 26, branches: [0x00C, 0x010, 0x4D4], root: 0x4D8 }),
        _ => None,
    }
}

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: a register inside one of the windows mapped in `powerd` (device memory); `off` is below the window's size; aligned.
    unsafe { read_volatile((base + off) as *const u32) }
}

fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`, for a write: the vote register, the engines' clock roots, and the CFG register of the pins of the groups.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

fn engine_clock(w: &Windows, n: u64) -> Result<u64, u64> {
    let e = engine(n).ok_or(3u64)?;
    let gcc = if e.qup1 { w.gcc_qup1 } else { w.gcc_se4 };
    wr(w.vote, VOTE_OFF, rd(w.vote, VOTE_OFF) | e.vote);
    for b in e.branches {
        if !(0..1_000_000).any(|_| rd(gcc, b) & 1 << 31 == 0) {
            return Err(2);
        }
    }
    // the clock root: 19.2 MHz from the crystal (CFG 0x1: source 0, divider 1), unless the boot firmware left it in DFS mode (then the engine picks its rate itself, from
    // SE_GENI_CLK_SEL: the level whose entry is the crystal with divider field 1, no M/N)
    let c = e.root;
    let level = if rd(gcc, c + 0x14) & 1 == 0 {
        wr(gcc, c + 4, 0x1);
        wr(gcc, c, rd(gcc, c) | 1);
        if !(0..1_000_000).any(|_| rd(gcc, c) & 1 == 0) {
            return Err(2);
        }
        0
    } else {
        (0..8)
            .find(|&l| {
                let v = rd(gcc, c + 0x1C + 4 * l);
                v & 0x1F == 1 && (v >> 8) & 7 == 0 && (v >> 12) & 3 == 0
            })
            .ok_or(2u64)? as u64
    };
    Ok(level)
}

struct Windows {
    gcc_se4: usize,
    gcc_qup1: usize,
    vote: usize,
    north: usize,
    i2c: usize,
    pin99: usize,
    pin125: usize,
}

impl Windows {
    fn north_pin(&self, n: usize, cfg: u32) {
        wr(self.north, 0x1000 * (n - NORTH_FIRST), cfg);
    }

    fn pin_group(&self, g: u64) -> Result<(), u64> {
        match g {
            GROUP_AMP_I2C => {
                // GPIO 89 and 90 (SOUTH tile, the window's two pages): function qup4 (2 and 3), 2 mA, no pull (the board has the pull-ups)
                wr(self.i2c, 0, 2 << 2);
                wr(self.i2c, 0x1000, 3 << 2);
            }
            GROUP_QUAT_MI2S => {
                // GPIO 58 bit clock, 59 word select, 60 and 61 data (NORTH tile): function qua_mi2s (1), 8 mA, no pull (`sdm845.dtsi` quat_mi2s_active)
                for n in 58..=61 {
                    self.north_pin(n, 1 << 2 | 3 << 6);
                }
            }
            GROUP_GAUGE_I2C => {
                for n in [55, 56] {
                    self.north_pin(n, 1 << 2); // function qup10, 2 mA, no pull (the board has the pull-ups)
                }
            }
            GROUP_TOUCH_I2C => {
                for n in [49, 50] {
                    self.north_pin(n, 1 << 2); // function qup12, 2 mA, no pull
                }
            }
            GROUP_TOUCH_IRQ => {
                // GPIO 99 (NORTH) and 125 (EAST): inputs with pull-up, 16 mA
                wr(self.pin99, 0, 7 << 6 | 3);
                wr(self.pin125, 0, 7 << 6 | 3);
            }
            _ => return Err(3),
        }
        Ok(())
    }
}

/// What a role may ask for: engines and pin groups.
fn allowed(role: u64, op: u64, arg: u64) -> bool {
    match (role, op) {
        (ROLE_AUDIO, OP_ENGINE_CLOCK) => arg == ENGINE_AMP,
        (ROLE_AUDIO, OP_PIN_GROUP) => matches!(arg, GROUP_AMP_I2C | GROUP_QUAT_MI2S),
        (ROLE_INPUT, OP_ENGINE_CLOCK) => matches!(arg, ENGINE_GAUGE | ENGINE_TOUCH),
        (ROLE_INPUT, OP_PIN_GROUP) => matches!(arg, GROUP_GAUGE_I2C | GROUP_TOUCH_I2C | GROUP_TOUCH_IRQ),
        _ => false,
    }
}

pub fn powerd() -> ! {
    println!("[powerd] service starting");
    let maps = [(SVC_GCC_SE4, GCC_SE4_VA), (SVC_GCC_VOTE, GCC_VOTE_VA), (SVC_PINS_NORTH, PINS_NORTH_VA), (SVC_PINS_I2C, PINS_I2C_VA), (SVC_GCC_QUP1, GCC_QUP1_VA), (SVC_PIN_99, PIN_99_VA), (SVC_PIN_125, PIN_125_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[powerd] mapping failed");
        exit(1)
    }
    let w = Windows { gcc_se4: va(GCC_SE4_VA), gcc_qup1: va(GCC_QUP1_VA), vote: va(GCC_VOTE_VA), north: va(PINS_NORTH_VA), i2c: va(PINS_I2C_VA), pin99: va(PIN_99_VA), pin125: va(PIN_125_VA) };
    loop {
        let m = recv(SVC_EP);
        if !m.is_call {
            continue;
        }
        let role = sysinfo_at(3, m.sender)[5];
        let r = if !matches!(m.w[0], OP_ENGINE_CLOCK | OP_PIN_GROUP) {
            Err(3)
        } else if !allowed(role, m.w[0], m.w[1]) {
            Err(1)
        } else if m.w[0] == OP_ENGINE_CLOCK {
            engine_clock(&w, m.w[1])
        } else {
            w.pin_group(m.w[1]).map(|()| 0)
        };
        match r {
            Ok(v) => reply([0, v, 0]),
            Err(e) => reply([e, 0, 0]),
        };
    }
}

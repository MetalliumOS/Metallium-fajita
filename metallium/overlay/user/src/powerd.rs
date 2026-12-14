// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's power service (role 24): the clocks and pins that a device's driver task needs set before it can talk to the device. The kernel gives it only the register
//! windows it needs (clock controller pages, pin pages), nothing else on the chip; each client is checked by its role against a table of what it may ask for. Requests are
//! `call(EP_POWERD, [op, arg, 0])`, replies `[status, value, 0]`: status 0 done, 1 refused (not that task's), 2 the hardware did not answer, 3 unknown.
//! First client: the audio service (role 20): the clock of serial engine 4 (the loudspeaker amplifier's I2C master) and the pins of that bus and of the quaternary MI2S port.
//! Linux `drivers/clk/qcom/gcc-sdm845.c` (`gcc_qupv3_wrap0_*` branches, `gcc_qupv3_wrap0_s4_clk` root), `drivers/pinctrl/qcom/pinctrl-sdm845.c`, `pinctrl-msm.c`
//! (pin n's CFG at its tile + 0x1000 * n: bits 1:0 pull, 5:2 function, 8:6 drive = mA/2 - 1, 9 output enable).
use crate::*;
use core::ptr::{read_volatile, write_volatile};

// ---- the protocol (shared with the clients) ----
pub const SLOT_CLIENT: u64 = 6;
/// Clock a serial engine (arg: its number, 4 = the amplifier's) at 19.2 MHz; the value is the DFS level its SE_GENI_CLK_SEL register wants.
pub const OP_ENGINE_CLOCK: u64 = 1;
/// Set a pin group's function (arg: `GROUP_*`).
pub const OP_PIN_GROUP: u64 = 2;
pub const GROUP_AMP_I2C: u64 = 1;
pub const GROUP_QUAT_MI2S: u64 = 2;
pub const ENGINE_AMP: u64 = 4;

/// One request to the service: `Ok(value)` or the status.
pub fn ask(op: u64, arg: u64) -> Result<u64, u64> {
    let (st, r) = call(SLOT_CLIENT, [op, arg, 0]);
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
const SVC_PINS_MI2S: u64 = 3;
const SVC_PINS_I2C: u64 = 4;
const GCC_SE4_VA: usize = 0x8020_0000;
const GCC_VOTE_VA: usize = 0x8021_0000;
const PINS_MI2S_VA: usize = 0x8022_0000;
const PINS_I2C_VA: usize = 0x8024_0000;

const ROLE_AUDIO: u64 = 20;
/// The branch vote register's bits for wrapper 0's master and slave AHB clocks and serial engine 4's clock, their status registers (bit 31: off) and the engine's clock root.
const VOTE_OFF: usize = 0xC; // 0x5200C in the vote page
const VOTE_BITS: u32 = 1 << 6 | 1 << 7 | 1 << 14;
const BRANCH_REGS: [usize; 3] = [0x004, 0x008, 0x4F0]; // 0x17004, 0x17008, 0x174F0 in the SE4 page
const CMD_RCGR: usize = 0x4F4;

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: a register inside one of the windows mapped in `powerd` (device memory); `off` is below the window's size; aligned.
    unsafe { read_volatile((base + off) as *const u32) }
}

fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`, for a write: the vote register, the engine's clock root, and the CFG register of pins 58..61, 89, 90.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

fn engine_clock(gcc: usize, vote: usize, engine: u64) -> Result<u64, u64> {
    if engine != ENGINE_AMP {
        return Err(3);
    }
    wr(vote, VOTE_OFF, rd(vote, VOTE_OFF) | VOTE_BITS);
    for b in BRANCH_REGS {
        if !(0..1_000_000).any(|_| rd(gcc, b) & 1 << 31 == 0) {
            return Err(2);
        }
    }
    // the clock root: 19.2 MHz from the crystal (CFG 0x1: source 0, divider 1), unless the boot firmware left it in DFS mode (then the engine picks its rate itself, from
    // SE_GENI_CLK_SEL: the level whose entry is the crystal with divider field 1, no M/N)
    let level = if rd(gcc, CMD_RCGR + 0x14) & 1 == 0 {
        wr(gcc, CMD_RCGR + 4, 0x1);
        wr(gcc, CMD_RCGR, rd(gcc, CMD_RCGR) | 1);
        if !(0..1_000_000).any(|_| rd(gcc, CMD_RCGR) & 1 == 0) {
            return Err(2);
        }
        0
    } else {
        (0..8)
            .find(|&l| {
                let c = rd(gcc, CMD_RCGR + 0x1C + 4 * l);
                c & 0x1F == 1 && (c >> 8) & 7 == 0 && (c >> 12) & 3 == 0
            })
            .ok_or(2u64)? as u64
    };
    Ok(level)
}

pub fn powerd() -> ! {
    println!("[powerd] service starting");
    if mem_map(SVC_GCC_SE4, GCC_SE4_VA, true) != 0 || mem_map(SVC_GCC_VOTE, GCC_VOTE_VA, true) != 0 || mem_map(SVC_PINS_MI2S, PINS_MI2S_VA, true) != 0 || mem_map(SVC_PINS_I2C, PINS_I2C_VA, true) != 0 {
        println!("[powerd] mapping failed");
        exit(1)
    }
    let (gcc, vote, mi2s, i2c) = (va(GCC_SE4_VA), va(GCC_VOTE_VA), va(PINS_MI2S_VA), va(PINS_I2C_VA));
    loop {
        let m = recv(SVC_EP);
        if !m.is_call {
            continue;
        }
        let role = sysinfo_at(3, m.sender)[5];
        let r = match (m.w[0], role) {
            (OP_ENGINE_CLOCK, ROLE_AUDIO) => engine_clock(gcc, vote, m.w[1]),
            (OP_PIN_GROUP, ROLE_AUDIO) => match m.w[1] {
                GROUP_AMP_I2C => {
                    // GPIO 89 and 90 (SOUTH tile, the pages are the window's first two): function qup4 (2 and 3), 2 mA, no pull (the board has the pull-ups)
                    wr(i2c, 0, 2 << 2);
                    wr(i2c, 0x1000, 3 << 2);
                    Ok(0)
                }
                GROUP_QUAT_MI2S => {
                    // GPIO 58 bit clock, 59 word select, 60 and 61 data (NORTH tile): function qua_mi2s (1), 8 mA, no pull (`sdm845.dtsi` quat_mi2s_active)
                    for i in 0..4 {
                        wr(mi2s, 0x1000 * i, 1 << 2 | 3 << 6);
                    }
                    Ok(0)
                }
                _ => Err(3),
            },
            (OP_ENGINE_CLOCK | OP_PIN_GROUP, _) => Err(1),
            _ => Err(3),
        };
        match r {
            Ok(v) => reply([0, v, 0]),
            Err(e) => reply([e, 0, 0]),
        };
    }
}

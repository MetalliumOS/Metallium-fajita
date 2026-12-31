// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's power service (role 24): the clocks and pins that a device's driver task needs set before it can talk to the device. The kernel gives it only the register
//! windows it needs (clock controller pages, pin pages), nothing else on the chip; each client is checked by its role against a table of what it may ask for. Requests are
//! `call(EP_POWERD, [op, arg, 0])`, replies `[status, value, 0]`: status 0 done, 1 refused (not that task's), 2 the hardware did not answer, 3 unknown.
//! It is also the one owner of the apps RSC's active TCS (RPMh: how a core asks the always-on processor to switch a PMIC regulator on).
//! Clients: the input task (role 14) also writes the haptics peripheral's registers through the PMIC arbiter (`OP_PMIC_WRITE`); the display driver (role 12): the GPU's CX side (clock branches, power domain, the GMU's clocks); the audio service (role 20): the clock of serial engine 4 (the loudspeaker amplifier's I2C master) and the pins of that bus and of the quaternary MI2S port; the
//! input task (role 14): the clocks of engines 10 (the battery gauge) and 12 (the touchscreen) and the pins of their buses and of the touchscreen's interrupt; the USB driver (role 30): the port's
//! power domain, clocks and PHY.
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
/// Switch a supply on (arg: `SUPPLY_*`); returns when the chip behind it has had its start-up time.
pub const OP_SUPPLY: u64 = 3;
pub const SUPPLY_TOUCH: u64 = 1;
/// Power the GPU's CX side (arg `GPU_CX`): the clock controller's GPU branches and PLL votes, the CX power domain, the GMU's clocks (from the 19.2 MHz crystal). Only the display
/// driver (role 12, which runs the GPU's bring-up) may.
pub const OP_GPU_POWER: u64 = 4;
pub const GPU_CX: u64 = 1;
/// A voltage level list from the RPMh command database (arg: list `LIST_*` | chunk << 8, four entries a chunk): the reply's value packs four 16-bit entries, and the list's length is
/// the second word. The GPU's bring-up builds its power-level votes from them.
pub const OP_LEVELS: u64 = 5;
pub const LIST_GFX: u64 = 1;
pub const LIST_CX: u64 = 2;
pub const LIST_MX: u64 = 3;
pub const LIST_GMXC: u64 = 4;
/// Write one register of a PMIC peripheral through the PMIC arbiter (arg: `ppid << 8 | register`, the value in the request's third word). Only registers a client's device
/// needs, and only values inside the hardware's limits (the vibration motor's drive voltage), are written: the service holds the one write channel and checks each write.
pub const OP_PMIC_WRITE: u64 = 6;
/// The PMI8998's haptics peripheral (slave 3, peripheral 0xC0).
pub const PPID_HAPTICS: u32 = 0x3C0;
/// Power the modem subsystem's clocks and rails (arg 1 on, 0 off): the crystal, the CX, MX and MSS rails at their highest levels, the MSS bus branches, the PRNG and boot ROM
/// branches and the 19.2 MHz-derived GPLL0 branch the modem's boot wants (`qcom_q6v5_mss.c`, `sdm845_mss`). Only the modem task (role 25) may.
pub const OP_MODEM_POWER: u64 = 7;
/// The IPA's core clock (arg 1 on, 0 off): the "IP0" bus-clock-manager resource of the command database, voted as `clk-rpmh.c` does for an enabled BCM clock (valid, vote 1, committed).
/// Linux's IPA driver has it on long before the IPA's firmware is released or the modem boots; the secure monitor touches the IPA's registers when it releases that firmware. Modem task only.
pub const OP_IPA_CLOCK: u64 = 8;
/// The WCN3990 WLAN chip's supplies and reference clock (arg 1 on, 0 off), as sdm845-oneplus-common.dtsi gives them to its power unit (`wcn3990-pmu`) and to the WLAN node: PM8998 LDO 5
/// (0.8 V, vdd-0.8-cx-mx), LDO 7 (1.8 V, xo), LDO 17 (1.304 V, rf), LDO 25 (3.3 V, ch0) and LDO 23 (3.3 V, ch1), each in high-power mode, then the RF clock 2 (`rfclka2`, a VRM clock:
/// enable at its address + 4, `clk-rpmh.c`). The modem task (role 25) asks, for the WLAN firmware the modem hosts.
pub const OP_WLAN_POWER: u64 = 9;
/// The camera sensors' 1.8 V I/O rail (arg 1 on, 0 off): the RPMh resource `vsa1` (the vendor tree's `pm8998_lvs1`), 1800 mV. Only the camera service (role 28) may.
pub const OP_CAMERA_RAIL: u64 = 10;
/// CPU speed: argument 1 raises both clusters to their fastest all-core state, 0 returns them to the state the boot loader left (little 1612.8 MHz, big 825.6 MHz). Camera service only, for now.
pub const OP_CPU_PERF: u64 = 11;
/// The microphone codec's power (arg 1 on, 0 off; only the audio service, role 20): the WCD9340's 1.8 V supply (RPMh `smpa4`, PM8998 S4) and its 9.6 MHz master clock (the RPMh
/// clock `lnbclka2`, Linux `RPMH_LN_BB_CLK2`; a VRM clock: enable at its address + 4). The reset pin (GPIO 64) is the audio service's own.
pub const OP_CODEC_POWER: u64 = 12;
/// The USB-C port as a USB device (arg 1; only the USB driver, role 30): the controller's power domain and clocks, then its USB 2 PHY, which the boot loader powers down. The driver
/// must have this before it touches a register of the controller: one of an unpowered block hangs the chip.
pub const OP_USB_DEVICE: u64 = 13;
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

/// `OP_PMIC_WRITE`: write `value` to register `reg` of peripheral `ppid`.
pub fn pmic_write(slot: u64, ppid: u32, reg: u32, value: u8) -> Result<(), u64> {
    let (st, r) = call(slot, [OP_PMIC_WRITE, (ppid as u64) << 8 | reg as u64, value as u64]);
    if st != 0 {
        return Err(10 + st.unsigned_abs());
    }
    if r[0] == 0 {
        Ok(())
    } else {
        Err(r[0])
    }
}

/// Like `ask`, with the reply's second value too (`OP_LEVELS`).
pub fn ask2(slot: u64, op: u64, arg: u64) -> Result<(u64, u64), u64> {
    let (st, r) = call(slot, [op, arg, 0]);
    if st != 0 {
        return Err(10 + st.unsigned_abs());
    }
    if r[0] == 0 {
        Ok((r[1], r[2]))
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
const SVC_RPMH: u64 = 9;
const SVC_CMDDB: u64 = 10;
const SVC_PIN_88: u64 = 11;
const GCC_SE4_VA: usize = 0x8020_0000;
const GCC_VOTE_VA: usize = 0x8021_0000;
const PINS_NORTH_VA: usize = 0x8022_0000; // 13 pages (pins 49..=61)
const PINS_I2C_VA: usize = 0x8030_0000;
const GCC_QUP1_VA: usize = 0x8031_0000;
const PIN_99_VA: usize = 0x8032_0000;
const PIN_125_VA: usize = 0x8033_0000;
const RPMH_VA: usize = 0x8034_0000;
const CMDDB_VA: usize = 0xB200_0000; // 32 pages: a big handle
const PIN_88_VA: usize = 0x8038_0000;
const SVC_GCC_G44: u64 = 12;
const SVC_GCC_G52: u64 = 13;
const SVC_GCC_G71: u64 = 14;
const SVC_GCC_G8C: u64 = 21; // (slot 15 is every task's console)
const SVC_GPUCC: u64 = 16;
const SVC_PMIC: u64 = 17;
const SVC_GCC_G8A: u64 = 18;
const SVC_GCC_G34: u64 = 19;
const SVC_GCC_G38: u64 = 20;
const GCC_G8A_VA: usize = 0x8035_0000;
const GCC_G34_VA: usize = 0x8037_0000;
const GCC_G38_VA: usize = 0x8039_0000;
const ROLE_MODEM: u64 = 25;
const ROLE_CAMERA: u64 = 28;
const ROLE_USB: u64 = 30;
/// The USB windows (slots 24..=29): the clock controller's pages 0x0F (power domain and controller clocks), 0x05, 0x82 and 0x6A (one bus clock each), 0x12 (the PHY's reset),
/// and the PHY itself.
const SVC_USB: [u64; 6] = [24, 25, 26, 27, 28, 29];
const USB_VA: [usize; 6] = [0xA000_0000, 0xA001_0000, 0xA002_0000, 0xA003_0000, 0xA004_0000, 0xA005_0000]; // (in the big window, `BIG_SHM_LO..`: the small one is full)
const PMIC_VA: usize = 0xB230_0000;
const GCC_G44_VA: usize = 0x8036_0000;
const GCC_G52_VA: usize = 0x803A_0000;
const SVC_CPUFREQ: [u64; 2] = [22, 23]; // (the CPU frequency controller's two domains: little, big)
const CPUFREQ_VA: [usize; 2] = [0x803B_0000, 0x803C_0000];
// Linux `drivers/cpufreq/qcom-cpufreq-hw.c`, the SDM845's `qcom_soc_data`: enable 0x0, frequency table at 0x110 (a row every 32 bytes, 40 rows; source in bits 31:30, the multiplier `lval` in 7:0, cores in 18:16), voltage table at 0x114, the current vote 0x704, the performance state (a table index) 0x920. Domain 0 at 0x17D4_3000, domain 1 at 0x17D4_5800.
const CPUF_ENABLE: usize = 0x0;
const CPUF_DCVS: usize = 0xBC;
const CPUF_FREQ_LUT: usize = 0x110;
const CPUF_VOLT_LUT: usize = 0x114;
const CPUF_VOTE: usize = 0x704;
const CPUF_PERF_STATE: usize = 0x920;
const GCC_G71_VA: usize = 0x803C_0000;
const GCC_G8C_VA: usize = 0x803E_0000;
const GPUCC_VA: usize = 0xB210_0000; // 2 pages: a big handle
const NORTH_FIRST: usize = 49;

const ROLE_INPUT: u64 = 14;
const ROLE_AUDIO: u64 = 20;
const ROLE_GPU: u64 = 12;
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
    rpmh: usize,
    cmddb: usize,
    pin88: usize,
    g44: usize,
    g52: usize,
    g71: usize,
    g8c: usize,
    gpucc: usize,
    /// The arbiter's write channel of the haptics peripheral (0: the kernel gave none).
    pmic: usize,
    /// The modem's clock windows (0: the kernel gave none).
    g8a: usize,
    g34: usize,
    g38: usize,
    /// The USB windows, in the order of `SVC_USB` (all 0: the kernel gave none).
    usb: [usize; 6],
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

// ---- RPMh (Linux `drivers/soc/qcom/rpmh-rsc.c` for the register offsets of RSC v2.7 and v3.0, chosen from the RSC's id register; `cmd-db.c` for the command database;
// `drivers/regulator/qcom-rpmh-regulator.c` for a regulator's registers: +0 voltage in mV, +4 enable, +8 mode; PMIC4 LDO high-power mode = 7). Only active TCS 0 is used, and each
// request waits for the always-on processor's completion.
const CMD_DB_MAGIC: [u8; 4] = [0xDB, 0x30, 0x03, 0x0C];
const CMD_DB_SIZE: usize = 0x2_0000;
const TCS_BASE: usize = 0xD00;
const TCS_STRIDE: usize = 672;
const IRQ_ENABLE: usize = 0x00;
const IRQ_STATUS: usize = 0x04;
const IRQ_CLEAR: usize = 0x08;
const AMC_MODE_ENABLE: u32 = 1 << 16;
const AMC_MODE_TRIGGER: u32 = 1 << 24;
/// MSGID: a write of 4 bytes that wants a response (`CMD_MSGID_LEN` 8 | `RESP_REQ` | `WRITE`).
const MSGID_WRITE_RESP: u32 = 8 | 1 << 8 | 1 << 16;
struct Layout {
    cmd_stride: usize,
    control: usize,
    cmd_enable: usize,
    msgid: usize,
    addr: usize,
    data: usize,
}
const V2_7: Layout = Layout { cmd_stride: 20, control: 0x14, cmd_enable: 0x1C, msgid: 0x30, addr: 0x34, data: 0x38 };
const V3_0: Layout = Layout { cmd_stride: 24, control: 0x24, cmd_enable: 0x2C, msgid: 0x34, addr: 0x38, data: 0x3C };

fn micros() -> u64 {
    svc(CLOCK, 0, 0, 0, 0, 0)[0] / 1000
}

impl Windows {
    fn byte(&self, off: usize) -> u8 {
        // SAFETY: inside the command database's 128 KiB window (callers check), device memory; one byte.
        unsafe { read_volatile((self.cmddb + off) as *const u8) }
    }

    fn le(&self, off: usize, n: usize) -> u64 {
        (0..n).fold(0, |v, i| v | (self.byte(off + i) as u64) << (8 * i))
    }

    /// Debug: print the names of the command database's regulator-like resources (those starting with `prefix`).
    fn list(&self, prefix: &[u8]) {
        let data = 0x90;
        for i in 0..8usize {
            let h = 8 + 16 * i;
            if self.le(h, 2) == 0 {
                break;
            }
            let (first, cnt) = (data + self.le(h + 2, 2) as usize, self.le(h + 6, 2) as usize);
            for k in 0..cnt {
                let e = first + 24 * k;
                if e + 24 > CMD_DB_SIZE || !(0..prefix.len()).all(|j| self.byte(e + j) == prefix[j]) {
                    continue;
                }
                let mut name = [0u8; 8];
                for j in 0..8 {
                    name[j] = self.byte(e + j);
                }
                let n = name.iter().position(|&c| c == 0).unwrap_or(8);
                println!("[powerd] cmd-db: {} at {:#x}", core::str::from_utf8(&name[..n]).unwrap_or("?"), self.le(e + 16, 4));
            }
        }
    }

    /// The command database's entry for resource `name` (at most 8 characters): the offset of its 24-byte header, and the offset of its data section.
    fn find(&self, name: &[u8]) -> Option<(usize, usize)> {
        if name.len() > 8 || (0..4).any(|i| self.byte(4 + i) != CMD_DB_MAGIC[i]) {
            return None;
        }
        let data = 0x90;
        for i in 0..8usize {
            let h = 8 + 16 * i; // rsc_hdr: slv_id, header_offset, data_offset, cnt
            if self.le(h, 2) == 0 {
                break;
            }
            let (first, cnt, data_off) = (data + self.le(h + 2, 2) as usize, self.le(h + 6, 2) as usize, self.le(h + 4, 2) as usize);
            for k in 0..cnt {
                let e = first + 24 * k; // entry_header: id[8], priority[2], addr, len, offset
                if e + 24 > CMD_DB_SIZE {
                    return None;
                }
                if (0..8).all(|j| self.byte(e + j) == name.get(j).copied().unwrap_or(0)) {
                    return Some((e, data + data_off));
                }
            }
        }
        None
    }

    /// The RPMh address of resource `name` from the command database.
    fn address(&self, name: &[u8]) -> Option<u32> {
        self.find(name).map(|(e, _)| self.le(e + 16, 4) as u32)
    }

    /// The auxiliary data of resource `name` (`cmd_db_read_aux_data`): little-endian 16-bit words (the ARC level lists "cx.lvl", "gfx.lvl", "mx.lvl", "gmxc.lvl"). Returns how many.
    fn aux_u16(&self, name: &[u8], out: &mut [u16]) -> usize {
        let Some((e, data)) = self.find(name) else { return 0 };
        let (len, off) = (self.le(e + 20, 2) as usize, self.le(e + 22, 2) as usize);
        if data + off + len > CMD_DB_SIZE {
            return 0;
        }
        for (n, o) in out.iter_mut().enumerate().take(len / 2) {
            *o = self.le(data + off + 2 * n, 2) as u16;
        }
        len / 2
    }

    /// Four entries of a level list, for `OP_LEVELS`: (the four 16-bit words packed, how many the list holds).
    fn levels(&self, list: u64, chunk: u64) -> Result<(u64, u64), u64> {
        let name: &[u8] = match list {
            LIST_GFX => b"gfx.lvl",
            LIST_CX => b"cx.lvl",
            LIST_MX => b"mx.lvl",
            LIST_GMXC => b"gmxc.lvl",
            _ => return Err(3),
        };
        let mut all = [0u16; 16];
        let n = self.aux_u16(name, &mut all).min(16);
        let c = chunk as usize * 4;
        let packed = (0..4).fold(0u64, |v, k| v | (all.get(c + k).copied().unwrap_or(0) as u64) << (16 * k));
        Ok((packed, n as u64))
    }

    /// Send `cmds` (address, data) as one request through TCS 0 and wait (at most 50 ms) for the always-on processor's completion.
    fn rpmh_write(&self, cmds: &[(u32, u32)]) -> Result<(), u64> {
        if cmds.is_empty() || cmds.len() > 16 {
            return Err(3);
        }
        let d = self.rpmh;
        let l = if (rd(d, 0) >> 16) & 0xFF >= 3 { &V3_0 } else { &V2_7 };
        let tcs = TCS_BASE;
        let _ = TCS_STRIDE;
        if rd(d, tcs + l.control) & AMC_MODE_TRIGGER != 0 || rd(d, tcs + l.cmd_enable) != 0 {
            return Err(2); // TCS 0 is busy
        }
        wr(d, TCS_BASE + IRQ_CLEAR, 1);
        wr(d, TCS_BASE + IRQ_ENABLE, rd(d, TCS_BASE + IRQ_ENABLE) | 1);
        let mut enable = 0;
        for (j, &(addr, data)) in cmds.iter().enumerate() {
            let c = tcs + l.cmd_stride * j;
            wr(d, c + l.msgid, MSGID_WRITE_RESP);
            wr(d, c + l.addr, addr);
            wr(d, c + l.data, data);
            enable |= 1 << j;
        }
        wr(d, tcs + l.cmd_enable, enable);
        // the trigger as Linux sets it: clear TRIGGER, clear ENABLE, set ENABLE, then ENABLE | TRIGGER
        let ctl = rd(d, tcs + l.control) & !(AMC_MODE_TRIGGER | AMC_MODE_ENABLE);
        wr(d, tcs + l.control, ctl);
        wr(d, tcs + l.control, ctl | AMC_MODE_ENABLE);
        wr(d, tcs + l.control, ctl | AMC_MODE_ENABLE | AMC_MODE_TRIGGER);
        let start = micros();
        let done = loop {
            if rd(d, TCS_BASE + IRQ_STATUS) & 1 != 0 {
                break true;
            }
            if micros() - start > 50_000 {
                break false;
            }
        };
        // release the TCS either way
        wr(d, tcs + l.control, rd(d, tcs + l.control) & !(AMC_MODE_TRIGGER | AMC_MODE_ENABLE));
        wr(d, tcs + l.cmd_enable, 0);
        wr(d, TCS_BASE + IRQ_CLEAR, 1);
        if done {
            Ok(())
        } else {
            Err(2)
        }
    }

    /// The touchscreen's supplies: vdd from PM8998 LDO 28 (an RPMh resource, 2.856 V, the bottom of its range in the tree: voltage, mode, then enable in one request, what Linux
    /// sends), vio 1.8 V from a switch enabled by TLMM GPIO 88 (EAST tile); then the 200 ms before the chip answers (`syna,startup-delay-ms`).
    fn touch_supply(&self) -> Result<(), u64> {
        let a = self.address(b"ldoa28").ok_or(2u64)?;
        self.rpmh_write(&[(a, 2856), (a + 8, 7), (a + 4, 1)])?;
        wr(self.pin88, 4, 1 << 1);
        wr(self.pin88, 0, 1 << 9); // function gpio, 2 mA, output
        sleep_us(200_000);
        Ok(())
    }
}

// ---- the GPU's CX side (Linux `drivers/clk/qcom/gcc-sdm845.c` and `gpucc-sdm845.c`; `gdsc.c` for the power domain's registers) ----
const CBCR_ENABLE: u32 = 1;
const CBCR_OFF: u32 = 1 << 31;
/// GCC's PLL vote register (page 0x52): bit 15 gpu_gpll0, bit 16 gpu_gpll0_div (parents of the GMU's clock source).
const GCC_PLL_VOTE: usize = 0x004;
const GPUCC_CX_GDSCR: usize = 0x106C;
const GPUCC_CX_GDSC_HW_CTRL: usize = 0x1540;
const GPUCC_CX_GMU_CBCR: usize = 0x1098;
const GPUCC_CXO_CBCR: usize = 0x109C;
const GPUCC_GMU_RCG: usize = 0x1120;
const GDSC_PWR_ON: u32 = 1 << 31;
const GDSC_SW_COLLAPSE: u32 = 1;

fn spin(mut done: impl FnMut() -> bool) -> bool {
    (0..2_000_000).any(|_| done())
}

impl Windows {
    /// A clock branch: enable it and (unless its status bit is a vote) wait for it to run.
    fn branch(&self, base: usize, off: usize, voted: bool) -> bool {
        wr(base, off, rd(base, off) | CBCR_ENABLE);
        voted || spin(|| rd(base, off) & CBCR_OFF == 0)
    }

    fn gpu_cx(&self) -> Result<(), u64> {
        // gcc_ddrss_gpu_axi (a vote), gcc_gpu_cfg_ahb, gcc_gpu_iref, gcc_gpu_memnoc_gfx (a vote); gcc_gpu_snoc_dvm_gfx feeds the GPU's own memory path and stays "off" until the GX
        // side is up, which the CX side does not need
        for (base, off, voted) in [(self.g44, 0x38, true), (self.g71, 0x004, false), (self.g8c, 0x010, false), (self.g71, 0x00C, true)] {
            if !self.branch(base, off, voted) {
                return Err(2);
            }
        }
        let _ = self.branch(self.g71, 0x018, false);
        wr(self.g52, GCC_PLL_VOTE, rd(self.g52, GCC_PLL_VOTE) | 3 << 15);
        // the CX domain (`VOTABLE`, status polled at `gds_hw_ctrl`): wait times as `gdsc_init` sets them, hardware control and software override off, then the collapse bit
        // cleared in GDSCR itself (`gdsc_update_collapse_bit`)
        let g = rd(self.gpucc, GPUCC_CX_GDSCR);
        let keep = g & !(0xFFF << 12 | 1 << 2 | 1 << 1);
        wr(self.gpucc, GPUCC_CX_GDSCR, keep | 2 << 20 | 2 << 16 | 8 << 12);
        wr(self.gpucc, GPUCC_CX_GDSCR, (keep | 2 << 20 | 2 << 16 | 8 << 12) & !GDSC_SW_COLLAPSE);
        if !spin(|| rd(self.gpucc, GPUCC_CX_GDSC_HW_CTRL) & GDSC_PWR_ON != 0) {
            println!("[powerd] the GPU CX domain did not come on: GDSCR {:#x}, status {:#x}", rd(self.gpucc, GPUCC_CX_GDSCR), rd(self.gpucc, GPUCC_CX_GDSC_HW_CTRL));
            return Err(2);
        }
        // the GMU's clock source: the crystal (source 0), through the RCG's update handshake
        let cfg = rd(self.gpucc, GPUCC_GMU_RCG + 4);
        wr(self.gpucc, GPUCC_GMU_RCG + 4, cfg & !(7 << 8 | 0x1F));
        wr(self.gpucc, GPUCC_GMU_RCG, rd(self.gpucc, GPUCC_GMU_RCG) | 1);
        if !spin(|| rd(self.gpucc, GPUCC_GMU_RCG) & 1 == 0) {
            return Err(2);
        }
        if !self.branch(self.gpucc, GPUCC_CXO_CBCR, false) || !self.branch(self.gpucc, GPUCC_CX_GMU_CBCR, false) {
            return Err(2);
        }
        println!("[powerd] GPU CX side on (GDSCR {:#x})", rd(self.gpucc, GPUCC_CX_GDSCR));
        Ok(())
    }
}

// ---- the PMIC arbiter (Linux `drivers/spmi/spmi-pmic-arb.c`, v5: a channel's command register at +0, status at +8, write data at +0x10; command = opcode << 27 | register << 4 |
// (bytes - 1), opcode 0 is "extended write long"; status bit 0 done, bits 3:1 failure) ----
const PMIC_CMD: usize = 0x00;
const PMIC_STATUS: usize = 0x08;
const PMIC_WDATA0: usize = 0x10;
const OP_EXT_WRITEL: u32 = 0;
/// The haptics registers a client may write (`qpnp-haptics`: Linux's input driver by Caleb Connolly, posted 2021, and the phone's own vendor tree) and what each may hold.
/// 0x46 module enable, 0x48 brake enable, 0x4C actuator type, 0x4D wave shape, 0x4E play source, 0x4F auto-resonance, 0x51 drive voltage, 0x52 current limit, 0x54 and 0x55 the play rate,
/// 0x59 short-circuit clear, 0x5C brake pattern, 0x5E repeat counts, 0x60..=0x67 the wave samples, 0x70 play, 0xD0 the secure-access unlock, 0xE3 the test register with the
/// auto-resonance enable (behind that unlock).
fn haptics_write_ok(reg: u32, v: u8) -> bool {
    match reg {
        0x46 | 0x48 | 0x4C | 0x4D | 0x4E | 0x4F | 0x52 | 0x54 | 0x55 | 0x59 | 0x5C | 0x5E | 0x60..=0x67 | 0x70 | 0xE3 => true,
        0xD0 => v == 0xA5,
        // the drive voltage: bits 5:1 are millivolts / 116, and the phone's tree allows 2088 mV (18); the override bit stays off
        0x51 => v & 0x40 == 0 && (v >> 1) & 0x1F <= 18,
        _ => false,
    }
}

impl Windows {
    fn pmic_write(&self, ppid: u32, reg: u32, v: u8) -> Result<(), u64> {
        if self.pmic == 0 || ppid != PPID_HAPTICS || !haptics_write_ok(reg, v) {
            return Err(1);
        }
        wr(self.pmic, PMIC_WDATA0, v as u32);
        wr(self.pmic, PMIC_CMD, OP_EXT_WRITEL << 27 | (reg & 0xFF) << 4);
        for _ in 0..200_000 {
            let st = rd(self.pmic, PMIC_STATUS);
            if st & 0b1110 != 0 {
                return Err(2);
            }
            if st & 1 != 0 {
                return Ok(());
            }
        }
        Err(2)
    }
}

// ---- the USB-C port as a device --------------------------------------------------------------------------------------------------------------
const USB_BCR: usize = 0x000; // (page 0x0F: GCC_USB30_PRIM_BCR, the controller block's reset)
const USB_GDSCR: usize = 0x004; // (page 0x0F: USB30_PRIM's power domain; master, sleep and mock UTMI clocks follow)
const USB_PAGE_CLOCKS: [(usize, usize); 6] = [(0, 0x00C), (0, 0x010), (0, 0x014), (1, 0x02C), (2, 0x01C), (3, 0x004)];

impl Windows {
    /// Log the port's power domain, reset, clock branches and clock roots (all in the clock controller, which always answers: nothing of the USB block itself is read).
    fn usb_survey(&self, when: &str) {
        let port = self.usb[0];
        if port == 0 {
            return;
        }
        // (the port's whole register group 0x00..0x5C, the PHYs' reference clock switch, the PHY configuration bus and the PHY's power and PLL state: compared between a start the boot
        // loader left the port on for and one it did not)
        let group: [u32; 24] = core::array::from_fn(|i| rd(port, 4 * i));
        println!("[powerd] usb {when}: group {group:x?}");
        let phy = |off: usize| {
            // SAFETY: a byte register of the QUSB2 PHY in its one-page window; read only while the configuration bus's clock (the last of `USB_PAGE_CLOCKS`) runs, below.
            unsafe { read_volatile((self.usb[5] + off) as *const u8) }
        };
        let bus = rd(self.usb[3], 0x004);
        if bus & (CBCR_ENABLE | CBCR_OFF) == CBCR_ENABLE {
            println!("[powerd] usb {when}: clkref {:#x}, PHY POWERDOWN {:#x}, PLL_STATUS {:#x}", rd(self.g8c, 0x008), phy(0x210), phy(0x1A0));
        }
        let c = USB_PAGE_CLOCKS.map(|(page, off)| rd(self.usb[page], off));
        println!("[powerd] usb {when}: BCR {:#x}, GDSCR {:#x} {:#x} {:#x}, PHY BCR {:#x}", rd(port, USB_BCR), rd(port, USB_GDSCR), rd(port, 0x008), rd(port, 0x058), rd(self.usb[4], 0));
        println!("[powerd] usb {when}: master {:#x}, sleep {:#x}, utmi {:#x}, cfg_noc {:#x}, aggre {:#x}, ahb2phy {:#x}", c[0], c[1], c[2], c[3], c[4], c[5]);
        println!("[powerd] usb {when}: master root {:#x} {:#x}, utmi root {:#x} {:#x}", rd(port, 0x018), rd(port, 0x01C), rd(port, 0x030), rd(port, 0x034));
    }

    /// The controller's power domain and clocks on, then `qusb2_phy_init` of Linux's `drivers/phy/qualcomm/phy-qcom-qusb2.c` for `qcom,sdm845-qusb2-phy`: reset the PHY, set its
    /// power-down bits, write the init table, power it up and check that its PLL locks. (Not done: the supply regulators, left as the boot loader has them; the per-chip fuse trim
    /// of TUNE1/TUNE2 and the board's tuning overrides: the table's defaults are used.)
    fn usb_device(&self) -> Result<(), u64> {
        let port = self.usb[0];
        if port == 0 {
            return Err(2);
        }
        self.usb_survey("before");
        // What Linux holds while the port is in use: the crystal, CX and MX (as the modem's vote), and the buses to the controller's registers (CN0, SN3) and from it to memory (SN11).
        for name in [&b"xo.lvl"[..], b"cx.lvl", b"mx.lvl", b"CN0", b"SN3", b"SN11"] {
            let shown = core::str::from_utf8(name).unwrap_or("?");
            let Some(a) = self.address(name) else {
                println!("[powerd] usb: {shown} is not in the command database");
                continue;
            };
            let v = if name == b"xo.lvl" {
                3
            } else if name.ends_with(b".lvl") {
                // (a rail's vote is the level's place in its list, as Linux's `rpmhpd_send_corner` sends it; the list is padded with zeros)
                let mut all = [0u16; 16];
                let n = self.aux_u16(name, &mut all).min(16);
                all[..n].iter().rposition(|&l| l != 0).unwrap_or(0) as u32
            } else {
                1 << 30 | 1 << 29 | 0x3FFF << 14 | 0x3FFF // (a bus vote, `BCM_TCS_CMD`: commit, valid, average and peak at the most, as Linux has them while it boots)
            };
            println!("[powerd] usb: vote {shown} ({a:#x}) = {v:#x}: {:?}", self.rpmh_write(&[(a, v)]));
        }
        // The SuperSpeed PHY's clocks (aux, common aux, pipe), as Linux has them, although that PHY is not used. The pipe clock comes from the PHY, which is not running, so it is
        // enabled without waiting for it (Linux: `BRANCH_HALT_SKIP`).
        let ss = (self.branch(port, 0x04C, false), self.branch(port, 0x050, false), self.branch(port, 0x054, true));
        println!("[powerd] usb: SuperSpeed PHY clocks (aux, common aux, pipe enabled): {ss:?}");
        // A full power cycle, whatever the boot loader left: clocks off, block in reset, domain off and on, out of reset, clocks on. (Every clock of `USB_PAGE_CLOCKS` must really run
        // before the driver's first access, or that access never returns and freezes the phone.)
        for (page, off) in USB_PAGE_CLOCKS.into_iter().take(5) {
            wr(self.usb[page], off, rd(self.usb[page], off) & !CBCR_ENABLE);
        }
        sleep_us(20);
        wr(port, USB_BCR, 1);
        wr(port, USB_GDSCR, rd(port, USB_GDSCR) | GDSC_SW_COLLAPSE);
        let off = spin(|| rd(port, USB_GDSCR) & GDSC_PWR_ON == 0);
        sleep_us(250);
        wr(port, USB_GDSCR, rd(port, USB_GDSCR) & !GDSC_SW_COLLAPSE);
        if !spin(|| rd(port, USB_GDSCR) & GDSC_PWR_ON != 0) {
            println!("[powerd] usb: the USB30_PRIM power domain did not come on");
            return Err(2);
        }
        sleep_us(50);
        // the controller's clock from the crystal for the first accesses, and neither root under hardware control (bit 20, which the boot loader leaves set)
        let roots = (self.usb_root(0x018, 0), self.usb_root(0x030, rd(port, 0x034) & !(1 << 20)));
        println!("[powerd] usb: roots set (master, utmi): {roots:?}");
        wr(port, USB_BCR, 0);
        sleep_us(250);
        for (page, off) in USB_PAGE_CLOCKS {
            if !self.branch(self.usb[page], off, false) {
                println!("[powerd] usb: the clock at page {page} + {off:#x} did not start");
                return Err(2);
            }
        }
        println!("[powerd] usb: power domain cycled (went off: {off})");
        self.usb_survey("after");
        Ok(())
    }

    /// Set a clock root of the port (its command register at `cmd`, the configuration after it) and have it taken. `false`: it was not (say because its branches are off).
    fn usb_root(&self, cmd: usize, cfg: u32) -> bool {
        let port = self.usb[0];
        wr(port, cmd + 4, cfg);
        wr(port, cmd, rd(port, cmd) | 1);
        spin(|| rd(port, cmd) & 1 == 0)
    }

    /// The second half, after the driver has reached the controller's wrapper: the controller's clock at 200 MHz (GPLL0 / 3) and the USB 2 PHY.
    fn usb_phy(&self) -> Result<(), u64> {
        let [port, _, _, _, bcr, phy] = self.usb;
        if port == 0 {
            return Err(2);
        }
        println!("[powerd] usb: master root at 200 MHz: {}", self.usb_root(0x018, 0x105));
        // (byte-wide: the PHY's registers are bytes)
        // SAFETY (both): a register of the QUSB2 PHY inside its one-page window, its clock on (above).
        let pb = |off: usize| unsafe { read_volatile((phy + off) as *const u8) };
        let pw = |off: usize, v: u8| unsafe { write_volatile((phy + off) as *mut u8, v) };
        // reset it for 100 us
        wr(bcr, 0, 1);
        sleep_us(150);
        wr(bcr, 0, 0);
        sleep_us(50);
        // disable it (PWR_CTRL1 VREF_SUPPLY_TRIM | CLAMP_N_EN | POWER_DOWN), then the init table
        pw(0x210, pb(0x210) | 1 << 5 | 1 << 1 | 1);
        const TABLE: [(usize, u8); 16] = [
            (0x004, 0x03), // PLL_ANALOG_CONTROLS_TWO
            (0x18C, 0x7C), // PLL_CLOCK_INVERTERS
            (0x02C, 0x80), // PLL_CMODE
            (0x184, 0x0A), // PLL_LOCK_DELAY
            (0x0B4, 0x19), // PLL_DIGITAL_TIMERS_TWO
            (0x194, 0x40), // PLL_BIAS_CONTROL_1
            (0x198, 0x20), // PLL_BIAS_CONTROL_2
            (0x214, 0x21), // PWR_CTRL2
            (0x220, 0x00), // IMP_CTRL1
            (0x224, 0x58), // IMP_CTRL2
            (0x240, 0x30), // PORT_TUNE1
            (0x244, 0x29), // PORT_TUNE2
            (0x248, 0xCA), // PORT_TUNE3
            (0x24C, 0x04), // PORT_TUNE4
            (0x250, 0x03), // PORT_TUNE5
            (0x23C, 0x00), // CHG_CTRL2
        ];
        for (off, v) in TABLE {
            pw(off, v);
        }
        // power it up and give the PLL time to lock
        pw(0x210, pb(0x210) & !1);
        sleep_us(260);
        let st = pb(0x1A0);
        println!("[powerd] usb: port powered, PHY POWERDOWN {:#x}, PLL_STATUS {st:#x}", pb(0x210));
        if st & 1 == 0 {
            return Err(2);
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
        (ROLE_INPUT, OP_SUPPLY) => arg == SUPPLY_TOUCH,
        (ROLE_GPU, OP_GPU_POWER) => arg == GPU_CX,
        (ROLE_MODEM, OP_MODEM_POWER) => arg <= 1,
        (ROLE_MODEM, OP_IPA_CLOCK) => arg <= 1,
        (ROLE_MODEM, OP_WLAN_POWER) => arg <= 1,
        (ROLE_CAMERA, OP_CAMERA_RAIL) => arg <= 3,
        (ROLE_CAMERA, OP_CPU_PERF) => arg <= 1,
        (ROLE_AUDIO, OP_CODEC_POWER) => arg <= 1,
        (ROLE_USB, OP_USB_DEVICE) => arg <= 2, // (0: log the registers and say whether the power domain is on; 1: power and clocks; 2: the PHY)
        (ROLE_INPUT, OP_PMIC_WRITE) => arg >> 8 == PPID_HAPTICS as u64,
        (ROLE_GPU, OP_LEVELS) => matches!(arg & 0xFF, LIST_GFX | LIST_CX | LIST_MX | LIST_GMXC),
        (ROLE_INPUT, OP_PIN_GROUP) => matches!(arg, GROUP_GAUGE_I2C | GROUP_TOUCH_I2C | GROUP_TOUCH_IRQ),
        _ => false,
    }
}

// ---- the modem subsystem's clocks and rails (Linux `drivers/clk/qcom/gcc-sdm845.c`, `drivers/remoteproc/qcom_q6v5_mss.c` `sdm845_mss`, `drivers/soc/qcom/rpmhpd.c` for the ARC level
// votes: the resource's cmd-db address, the level as data, highest = INT_MAX; `clk-rpmh.c` for the crystal's "xo.lvl" = 3) ----
/// The MSS block of GCC (page 0x8A): cfg_ahb (the "iface" clock), mfab_axis ("mnoc_axi"), snoc_axi, memnoc ("bus").
const MSS_CFG_AHB: usize = 0x000;
const MSS_MFAB_AXIS: usize = 0x004;
const MSS_SNOC_AXI: usize = 0x150;
const MSS_MEMNOC_AXI: usize = 0x154;
/// Branch votes in the clock vote register (page 0x52, +4): bit 17 gcc_mss_gpll0_div ("gpll0_mss"), bit 13 prng_ahb, bit 10 boot_rom_ahb ("mem").
const VOTE_MODEM: u32 = 1 << 17 | 1 << 13 | 1 << 10;
const PRNG_AHB: usize = 0x004;
const BOOT_ROM_AHB: usize = 0x004;

impl Windows {
    fn arc_level(&self, list: &[u8]) -> Option<u32> {
        let mut all = [0u16; 16];
        let n = self.aux_u16(list, &mut all).min(16);
        all[..n].iter().copied().max().map(|l| l as u32)
    }

    fn ipa_clock(&self, on: bool) -> Result<(), u64> {
        let Some(addr) = self.address(b"IP0") else {
            println!("[powerd] ipa: no \"IP0\" resource in the command database");
            return Err(2);
        };
        // BCM_TCS_CMD(commit 1, valid on, vote_x 0, vote_y 1); off: committed, not valid
        let data: u32 = 1 << 30 | if on { 1 << 29 | 1 } else { 0 };
        let r = self.rpmh_write(&[(addr, data)]);
        println!("[powerd] ipa: clock {} (IP0 at {addr:#x}, data {data:#x}): {:?}", if on { "on" } else { "off" }, r);
        r
    }

    fn wlan_power(&self, on: bool) -> Result<(), u64> {
        const RAILS: [(&[u8], u32); 5] = [(b"ldoa5", 800), (b"ldoa7", 1800), (b"ldoa17", 1304), (b"ldoa25", 3300), (b"ldoa23", 3300)];
        let Some(clk) = self.address(b"rfclka2") else {
            println!("[powerd] wlan: no \"rfclka2\" in the command database");
            return Err(2);
        };
        if on {
            for (name, mv) in RAILS {
                let a = self.address(name).ok_or(2u64)?;
                let r = self.rpmh_write(&[(a, mv), (a + 8, 7), (a + 4, 1)]);
                println!("[powerd] wlan: {} at {a:#x}: {mv} mV, high power, on: {r:?}", core::str::from_utf8(name).unwrap_or("?"));
                r?;
            }
            let r = self.rpmh_write(&[(clk + 4, 1)]);
            println!("[powerd] wlan: RF clock 2 at {clk:#x} on: {r:?}");
            r
        } else {
            let r = self.rpmh_write(&[(clk + 4, 0)]);
            for (name, _) in RAILS.iter().rev() {
                let a = self.address(name).ok_or(2u64)?;
                self.rpmh_write(&[(a + 4, 0)])?;
            }
            println!("[powerd] wlan: off ({r:?})");
            r
        }
    }

    /// The camera sensors' I/O rail: RPMh `vsa1`, 1800 mV (a VRM resource: voltage at +0, enable at +4), with its settling time.
    /// The CSI PHY's supplies (mainline fajita `vdda-phy` = ldo1 at 875 mV, `vdda-pll` = ldo26 at 1200 mV): this master's vote, high power mode.
    fn camera_phy_rails(&self, on: bool) -> Result<(), u64> {
        for (name, mv) in [(&b"ldoa1"[..], 875), (&b"ldoa26"[..], 1200)] {
            let a = self.address(name).ok_or(2u64)?;
            let r = if on { self.rpmh_write(&[(a, mv), (a + 8, 7), (a + 4, 1)]) } else { self.rpmh_write(&[(a + 4, 0)]) };
            println!("[powerd] camera: PHY supply {} at {a:#x} {}: {r:?}", core::str::from_utf8(name).unwrap_or("?"), if on { "on" } else { "vote off" });
            r?;
        }
        Ok(())
    }

    /// The microphone codec's supply and master clock (see `OP_CODEC_POWER`). A resource missing from the command database lists the ones that start alike and fails.
    fn codec_power(&self, on: bool) -> Result<(), u64> {
        let (Some(s4), Some(clk)) = (self.address(b"smpa4"), self.address(b"lnbclka2")) else {
            println!("[powerd] codec: \"smpa4\" or \"lnbclka2\" is not in the command database; the names near them:");
            self.list(b"smpa");
            self.list(b"ln");
            return Err(2);
        };
        if on {
            self.rpmh_write(&[(s4, 1800), (s4 + 4, 1)])?;
            let r = self.rpmh_write(&[(clk + 4, 1)]);
            println!("[powerd] codec: S4 at {s4:#x} 1800 mV on, master clock at {clk:#x} on: {r:?}");
            r?;
            sleep_us(5_000);
            Ok(())
        } else {
            let r = self.rpmh_write(&[(clk + 4, 0)]);
            println!("[powerd] codec: master clock vote off: {r:?}");
            r
        }
    }

    fn camera_rail(&self, on: bool) -> Result<(), u64> {
        let a = self.address(b"vsa1").ok_or(2u64)?;
        if on {
            self.rpmh_write(&[(a, 1800), (a + 4, 1)])?;
            sleep_us(2_000);
            Ok(())
        } else {
            self.rpmh_write(&[(a + 4, 0)])
        }
    }

    fn modem_power(&self, on: bool) -> Result<(), u64> {
        if self.g8a == 0 || self.g34 == 0 || self.g38 == 0 {
            return Err(2);
        }
        let (cx, mx, mss, xo) = (self.address(b"cx.lvl"), self.address(b"mx.lvl"), self.address(b"mss.lvl"), self.address(b"xo.lvl"));
        let (Some(cx), Some(mx), Some(mss), Some(xo)) = (cx, mx, mss, xo) else {
            println!("[powerd] modem: a rail is missing from the command database (cx {cx:?} mx {mx:?} mss {mss:?} xo {xo:?})");
            return Err(2);
        };
        let level = |n: &[u8]| if on { self.arc_level(n).unwrap_or(0) } else { 0 };
        if on {
            self.rpmh_write(&[(xo, 3), (cx, level(b"cx.lvl")), (mx, level(b"mx.lvl")), (mss, level(b"mss.lvl"))])?;
            println!("[powerd] modem: rails voted (cx {}, mx {}, mss {})", level(b"cx.lvl"), level(b"mx.lvl"), level(b"mss.lvl"));
            // the vote bits first (the shared vote register), then the MSS-local branches in the driver's order: iface, snoc_axi, bus, mnoc_axi
            wr(self.g52, GCC_PLL_VOTE, rd(self.g52, GCC_PLL_VOTE) | VOTE_MODEM);
            let ok = spin(|| rd(self.g34, PRNG_AHB) & CBCR_OFF == 0)
                && spin(|| rd(self.g38, BOOT_ROM_AHB) & CBCR_OFF == 0)
                && self.branch(self.g8a, MSS_CFG_AHB, false)
                && self.branch(self.g8a, MSS_SNOC_AXI, false)
                && self.branch(self.g8a, MSS_MEMNOC_AXI, true)
                && self.branch(self.g8a, MSS_MFAB_AXIS, true);
            println!(
                "[powerd] modem: clocks {}: cfg_ahb {:#x} snoc_axi {:#x} memnoc {:#x} mfab_axis {:#x} prng {:#x} bootrom {:#x}",
                if ok { "on" } else { "DID NOT START" },
                rd(self.g8a, MSS_CFG_AHB),
                rd(self.g8a, MSS_SNOC_AXI),
                rd(self.g8a, MSS_MEMNOC_AXI),
                rd(self.g8a, MSS_MFAB_AXIS),
                rd(self.g34, PRNG_AHB),
                rd(self.g38, BOOT_ROM_AHB)
            );
            if !ok {
                return Err(2);
            }
        } else {
            for off in [MSS_MFAB_AXIS, MSS_MEMNOC_AXI, MSS_SNOC_AXI, MSS_CFG_AHB] {
                wr(self.g8a, off, rd(self.g8a, off) & !CBCR_ENABLE);
            }
            wr(self.g52, GCC_PLL_VOTE, rd(self.g52, GCC_PLL_VOTE) & !VOTE_MODEM);
            self.rpmh_write(&[(mss, 0), (mx, 0), (cx, 0)])?;
            println!("[powerd] modem: clocks and rails released");
        }
        Ok(())
    }
}

/// Read-only look at the CPU frequency controller (`FAJITA_CPUFREQ_PROBE=1`): both domains' enable, current vote and performance state, and the whole frequency table. Nothing is written.
fn cpufreq_survey(dom: [usize; 2]) {
    for (d, base) in dom.iter().enumerate() {
        if *base == 0 {
            println!("[powerd] cpufreq domain {d}: no window");
            continue;
        }
        println!(
            "[powerd] cpufreq domain {d} ({}): enable {:#x}, dcvs {:#x}, vote {:#x}, perf state {:#x}",
            if d == 0 { "little" } else { "big" },
            rd(*base, CPUF_ENABLE),
            rd(*base, CPUF_DCVS),
            rd(*base, CPUF_VOTE),
            rd(*base, CPUF_PERF_STATE)
        );
        let mut prev = 0u32;
        for i in 0..40usize {
            let f = rd(*base, CPUF_FREQ_LUT + i * 32);
            let v = rd(*base, CPUF_VOLT_LUT + i * 32);
            let (src, lval, cores) = (f >> 30, f & 0xFF, f >> 16 & 7);
            // (the source is the crystal's 19.2 MHz times lval, or the 300 MHz alternate (GPLL0 / 2) when it is 0)
            let khz = if src != 0 { 19_200 * lval } else { 300_000 };
            println!("[powerd] cpufreq domain {d} row {i}: {khz} kHz (src {src}, lval {lval}, cores {cores}), volt {:#x}", v & 0xFFF);
            if i > 0 && khz == prev {
                break;
            }
            prev = khz;
        }
    }
}

/// Set both CPU clusters' performance state: `fast` the highest row that serves all four cores (little 17 = 1766.4 MHz, big 22 = 2649.6 MHz; the rows above are single-core turbo), else the boot state (little 15, big 0).
/// A row is written only if its table entry is an all-core row with a frequency (a table that is not what the survey found changes nothing).
fn cpu_perf(dom: [usize; 2], fast: bool) -> Result<(), u64> {
    const STATES: [(usize, usize); 2] = [(15, 17), (0, 22)]; // (normal, fast) per domain
    if dom.contains(&0) {
        return Err(2);
    }
    for (d, base) in dom.iter().enumerate() {
        let row = if fast { STATES[d].1 } else { STATES[d].0 };
        let f = rd(*base, CPUF_FREQ_LUT + row * 32);
        if f >> 16 & 7 != 4 || f & 0xFF == 0 {
            return Err(4);
        }
        wr(*base, CPUF_PERF_STATE, row as u32);
    }
    println!("[powerd] cpufreq: {} (little vote {:#x} state {:#x}, big vote {:#x} state {:#x})", if fast { "fast" } else { "normal" }, rd(dom[0], CPUF_VOTE), rd(dom[0], CPUF_PERF_STATE), rd(dom[1], CPUF_VOTE), rd(dom[1], CPUF_PERF_STATE));
    Ok(())
}

pub fn powerd() -> ! {
    println!("[powerd] service starting");
    let maps = [(SVC_GCC_SE4, GCC_SE4_VA), (SVC_GCC_VOTE, GCC_VOTE_VA), (SVC_PINS_NORTH, PINS_NORTH_VA), (SVC_PINS_I2C, PINS_I2C_VA), (SVC_GCC_QUP1, GCC_QUP1_VA), (SVC_PIN_99, PIN_99_VA), (SVC_PIN_125, PIN_125_VA), (SVC_RPMH, RPMH_VA), (SVC_CMDDB, CMDDB_VA), (SVC_PIN_88, PIN_88_VA), (SVC_GCC_G44, GCC_G44_VA), (SVC_GCC_G52, GCC_G52_VA), (SVC_GCC_G71, GCC_G71_VA), (SVC_GCC_G8C, GCC_G8C_VA), (SVC_GPUCC, GPUCC_VA)];
    if maps.iter().any(|&(slot, h)| mem_map(slot, h, true) != 0) {
        println!("[powerd] mapping failed");
        exit(1)
    }
    // the PMIC arbiter's write channel of the haptics (optional: a kernel that found none grants nothing, and there is no vibration)
    let pmic = if cap_info(SVC_PMIC).0 >= 0 && mem_map(SVC_PMIC, PMIC_VA, true) == 0 { va(PMIC_VA) } else { 0 };
    let w = Windows { usb: [0; 6], gcc_se4: va(GCC_SE4_VA), gcc_qup1: va(GCC_QUP1_VA), vote: va(GCC_VOTE_VA), north: va(PINS_NORTH_VA), i2c: va(PINS_I2C_VA), pin99: va(PIN_99_VA), pin125: va(PIN_125_VA), rpmh: va(RPMH_VA), cmddb: va(CMDDB_VA), pin88: va(PIN_88_VA), g44: va(GCC_G44_VA), g52: va(GCC_G52_VA), g71: va(GCC_G71_VA), g8c: va(GCC_G8C_VA), gpucc: va(GPUCC_VA), pmic, g8a: if cap_info(SVC_GCC_G8A).0 >= 0 && mem_map(SVC_GCC_G8A, GCC_G8A_VA, true) == 0 { va(GCC_G8A_VA) } else { 0 }, g34: if cap_info(SVC_GCC_G34).0 >= 0 && mem_map(SVC_GCC_G34, GCC_G34_VA, true) == 0 { va(GCC_G34_VA) } else { 0 }, g38: if cap_info(SVC_GCC_G38).0 >= 0 && mem_map(SVC_GCC_G38, GCC_G38_VA, true) == 0 { va(GCC_G38_VA) } else { 0 } };
    let mut usb = core::array::from_fn(|i| if cap_info(SVC_USB[i]).0 >= 0 && mem_map(SVC_USB[i], USB_VA[i], true) == 0 { va(USB_VA[i]) } else { 0 });
    if usb.contains(&0) {
        println!("[powerd] usb: a window is missing or did not map ({usb:x?}): the port cannot be powered");
        usb = [0; 6];
    }
    let w = Windows { usb, ..w };
    let cpu: [usize; 2] = core::array::from_fn(|i| if cap_info(SVC_CPUFREQ[i]).0 >= 0 && mem_map(SVC_CPUFREQ[i], CPUFREQ_VA[i], true) == 0 { va(CPUFREQ_VA[i]) + if i == 1 { 0x800 } else { 0 } } else { 0 });
    if option_env!("FAJITA_CPUFREQ_PROBE").is_some() {
        cpufreq_survey(cpu);
    }
    loop {
        let m = recv(SVC_EP);
        if !m.is_call {
            continue;
        }
        let role = sysinfo_at(3, m.sender)[5];
        let r = if !matches!(m.w[0], OP_ENGINE_CLOCK | OP_PIN_GROUP | OP_SUPPLY | OP_GPU_POWER | OP_LEVELS | OP_PMIC_WRITE | OP_MODEM_POWER | OP_IPA_CLOCK | OP_WLAN_POWER | OP_CAMERA_RAIL | OP_CPU_PERF | OP_CODEC_POWER | OP_USB_DEVICE) {
            Err(3)
        } else if !allowed(role, m.w[0], m.w[1]) {
            Err(1)
        } else if m.w[0] == OP_ENGINE_CLOCK {
            engine_clock(&w, m.w[1])
        } else if m.w[0] == OP_USB_DEVICE {
            if m.w[1] == 0 {
                w.usb_survey("at boot");
                Ok((w.usb[0] != 0 && rd(w.usb[0], USB_GDSCR) & GDSC_PWR_ON != 0) as u64)
            } else if m.w[1] == 2 {
                w.usb_phy().map(|()| 0)
            } else {
                w.usb_device().map(|()| 0)
            }
        } else if m.w[0] == OP_SUPPLY {
            w.touch_supply().map(|()| 0)
        } else if m.w[0] == OP_PMIC_WRITE {
            w.pmic_write((m.w[1] >> 8) as u32, (m.w[1] & 0xFF) as u32, m.w[2] as u8).map(|()| 0)
        } else if m.w[0] == OP_LEVELS {
            match w.levels(m.w[1] & 0xFF, m.w[1] >> 8) {
                Ok((v, n)) => {
                    reply([0, v, n]);
                    continue;
                }
                Err(e) => Err(e),
            }
        } else if m.w[0] == OP_MODEM_POWER {
            w.modem_power(m.w[1] == 1).map(|()| 0)
        } else if m.w[0] == OP_IPA_CLOCK {
            w.ipa_clock(m.w[1] == 1).map(|()| 0)
        } else if m.w[0] == OP_WLAN_POWER {
            w.wlan_power(m.w[1] == 1).map(|()| 0)
        } else if m.w[0] == OP_CAMERA_RAIL {
            if m.w[1] >= 2 { w.camera_phy_rails(m.w[1] == 2) } else { w.camera_rail(m.w[1] == 1) }.map(|()| 0)
        } else if m.w[0] == OP_CODEC_POWER {
            w.codec_power(m.w[1] == 1).map(|()| 0)
        } else if m.w[0] == OP_CPU_PERF {
            cpu_perf(cpu, m.w[1] == 1).map(|()| 0)
        } else if m.w[0] == OP_GPU_POWER {
            w.gpu_cx().map(|()| 0)
        } else {
            w.pin_group(m.w[1]).map(|()| 0)
        };
        match r {
            Ok(v) => reply([0, v, 0]),
            Err(e) => reply([e, 0, 0]),
        };
    }
}

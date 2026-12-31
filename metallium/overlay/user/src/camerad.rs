// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's camera service (role 28): the camera clock controller, the CCI (the sensors' I2C master), the sensors' pins, their power-up and the sensor probe. The kernel gives it only the
//! camera's register windows (its own task: the power service has no capability slots left); the one thing it asks the power service for is the sensors' 1.8 V I/O rail (RPMh resource
//! `vsa1`, `OP_CAMERA_RAIL`: the power service owns the RPMh channel). Debug builds run what `FAJITA_CAMERA_PROBE` names: `1` the clock controller only, `cci` also the CCI clock and pins,
//! `sensor` also each sensor's power-up and I2C scan (read only; everything is switched off again). Linux `gcc-sdm845.c`, `camcc-sdm845.c`, `i2c-qcom-cci.c`, `pinctrl-sdm845.c` and the
//! vendor tree's `fajita.dtsi` (see `HARDWARE-NOTES.md`, *Camera*).
use crate::powerd::{ask, OP_CAMERA_RAIL, OP_CPU_PERF};
use crate::*;
use core::ptr::{read_volatile, write_volatile};

include!("camerad_tables.rs");
include!("camerad_tuning.rs");

/// Capability slots (granted by the platform) and where each window is mapped; the big ones (more than 16 pages) use big handles.
const SLOT_POWERD: u64 = 0;
const SVC_CAMCC: u64 = 1;
const SVC_GCC_G0B: u64 = 2;
const SVC_CCI: u64 = 3;
const SVC_PINS_CAM: u64 = 4;
const SVC_PINS_CAME: u64 = 5;
const SVC_PIN_CAM1: [u64; 6] = [6, 7, 8, 9, 10, 14];
const SVC_CSID0: u64 = 11;
const SVC_CSIPHY0: u64 = 12;
const SVC_VFE0: u64 = 13;
const SVC_POOL: u64 = 19; // the capture pool (OBJ_CAM_POOL, 512 pages)
const POOL_VA: usize = 0xB260_0000; // big handle
const POOL_PAGES: usize = 4096; // 16 MiB: three 1280-line frames in the first 4 MiB, and room for one still from 4 MiB
const CANARY: u8 = 0xA5;
/// The camera service's protocol (shared with `Metallium-kernel`'s SDK client, `programs/src/camera.rs`): op in `w[0]`, one argument in `w[1]`; the reply is [status, a, b].
const CAM_EP: u64 = 20; // camerad's slot for EP_CAMERA (receive)
const CAM_OPEN: u64 = 1;
const CAM_CLOSE: u64 = 2;
const CAM_NEXT: u64 = 3;
const CAM_RELEASE: u64 = 4;
/// Exposure (lines, `w[1]`) and analogue gain (the sensor's code 0..=960, `w[2]`) for the real sensor; accepted and ignored on the test pattern.
const CAM_SET: u64 = 5;
const CAM_STILL: u64 = 6;
/// Move the main camera's lens: word 1 is the position 0..=2047 (the LC898217XC's DAC; Linux `lc898217xc.c`, address 0x72 on the rear 0 bus in `sdm845-oneplus-common.dtsi`).
const CAM_FOCUS: u64 = 7;
/// The viewfinder's frame is at least this many lines long (1776 lines of the photo mode: the sensor reads 1748 rows binned, so this is as short as a frame goes).
const VF_FRAME_MIN: u32 = 0x6F0;
/// What the last 16 bytes of a capture buffer hold until the frame's data lands there.
const CAPTURE_MARK: [u8; 16] = [0x6B, 0x94, 0x2D, 0xD2, 0xA7, 0x58, 0x13, 0xEC, 0x9E, 0x61, 0x35, 0xCA, 0x4F, 0xB0, 0x7A, 0x85];
const LENS_ADDR: u32 = 0x72;
/// The still picture's place in the pool, and its geometry: the 2328x1748 binned mode cropped to 2304x1728, RAW10 packed, 2880 bytes a row: a row of a multiple of 16 bytes (the video write master
/// leaves a 16-byte gap after every row of any other length: the 2910 bytes of the whole 2328 gave a frame the rows of which did not line up).
const STILL_OFF: usize = 0x40_0000;
const STILL_W: usize = 2304;
const STILL_H: usize = 1728;
const STILL_ROW: usize = STILL_W * 5 / 4;
/// The sensor's code for an analogue gain (256 is 1x): gain = 1024 / (1024 - code), codes up to 960 (16x).
fn gain_code(gain_q8: u64) -> u32 {
    (1024 - 1024 * 256 / gain_q8.clamp(256, 4096) as u32).min(960)
}

const CAM_BUSY: u64 = 1; // another program is streaming
const CAM_BAD: u64 = 2;
const CAM_NO_BUFFER: u64 = 3; // all buffers are held by the client
const CAM_HARDWARE: u64 = 4;
const CAM_NOT_OPEN: u64 = 5;
const CAM_BUFS: usize = 3;
/// Frames from the real sensor (build with `FAJITA_CAMERA_SENSOR=1 FAJITA_CAMERA_LANES=3 FAJITA_CAMERA_CPHY=1`): 1280x720 packed RAW10 (1600 bytes a row) instead of the receiver's 720x1280 test pattern.
const SENSOR_LIVE: bool = option_env!("FAJITA_CAMERA_SENSOR").is_some();
const FRAME_W: usize = if SENSOR_LIVE { 1152 } else { 720 };
const FRAME_H: usize = if SENSOR_LIVE { 864 } else { 1280 };
const FRAME_ROW: usize = FRAME_W * 5 / 4;
const CAM_BUF_PITCH: usize = 0x13_0000; // buffer k starts at k * pitch in the pool
const SVC_CSIPHY_N: u64 = 16; // CSI PHYs 1..3 at slots 16..18 (slot 15 is every task's console)
const CSID0_VA: usize = 0x8028_0000;
const CSIPHY0_VA: usize = 0x8029_0000;
const VFE0_VA: usize = 0x802A_0000; // 4 pages
const CSIPHY_N_VA: usize = 0x802F_0000; // CSI PHYs 1..3, one page each, 0x10000 apart
const CAMCC_VA: usize = 0xB240_0000; // 16 pages: a big handle
const PINS_CAME_VA: usize = 0xB250_0000; // 21 pages: a big handle
const GCC_G0B_VA: usize = 0x8020_0000;
const CCI_VA: usize = 0x8021_0000; // 4 pages
const PINS_CAM_VA: usize = 0x8022_0000; // 8 pages
const PIN_LENS_VA: usize = 0x8032_0000; // GPIO 31 (the lens motor's supply), after the CSI PHYs' windows
const PIN_CAM1_VA: usize = 0x8023_0000; // five single pages, 0x10000 apart (small windows live below 0x8040_0000)

const CBCR_ENABLE: u32 = 1;
const CBCR_OFF: u32 = 1 << 31;
const GDSC_PWR_ON: u32 = 1 << 31;
const GDSC_SW_COLLAPSE: u32 = 1;

fn rd(base: usize, off: usize) -> u32 {
    // SAFETY: `base` is the address of a device window mapped by `camerad` (or 0 for a missing one, which no caller reads), `off` inside it; volatile because it is device memory.
    unsafe { read_volatile((base + off) as *const u32) }
}

fn wr(base: usize, off: usize, v: u32) {
    // SAFETY: as `rd`.
    unsafe { write_volatile((base + off) as *mut u32, v) }
}

/// The virtual counter in microseconds (19.2 MHz).
fn counter_us() -> u64 {
    let c: u64;
    // SAFETY: reads the virtual counter; no side effects.
    unsafe { core::arch::asm!("isb", "mrs {}, cntvct_el0", out(reg) c) };
    c * 10 / 192
}

fn spin(mut done: impl FnMut() -> bool) -> bool {
    (0..2_000_000).any(|_| done())
}

/// The camera's windows (0: the kernel gave none).
struct Cam {
    camcc: usize,
    g0b: usize,
    cci: usize,
    /// GPIO 13..=20 (SOUTH tile): the sensors' master clocks and the two CCI buses.
    pins_cam: usize,
    /// GPIO 8..=28 (EAST tile): the sensors' reset and supply enables.
    pins_came: usize,
    /// GPIO 23, 78, 79, 104, 117 (single pages): the other two sensors' reset and supply enables.
    pin_cam1: [usize; 6],
    /// The first receive chain: CSID 0, CSI PHY 0, VFE 0.
    csid0: usize,
    csiphy0: usize,
    /// CSI PHYs 1..3.
    csiphy_n: [usize; 3],
    vfe0: usize,
    /// The capture pool (0: none).
    pool: usize,
}

impl Cam {
    /// A clock branch: enable it and (unless its status bit is a vote) wait for it to run.
    fn branch(&self, base: usize, off: usize, voted: bool) -> bool {
        wr(base, off, rd(base, off) | CBCR_ENABLE);
        voted || spin(|| rd(base, off) & CBCR_OFF == 0)
    }
}

// ---- the camera's clock side (Linux `gcc-sdm845.c`: gcc_camera_ahb 0xB008, gcc_camera_axi 0xB020 (voted), gcc_camera_xo 0xB02C; `camcc-sdm845.c`: titan_top GDSC 0xB134, IFE0 0x9004,
// IFE1 0xA004, PLL0 at 0x0 (Fabia)) ----
const CAMCC_TITAN_GDSCR: usize = 0xB134;
const CAMCC_IFE0_GDSCR: usize = 0x9004;
const CAMCC_IFE1_GDSCR: usize = 0xA004;

impl Cam {
    /// Read-only look at the camera clock controller: the three GCC branches it needs, then a few of its registers (nothing in camcc is written).
    fn camera_probe(&self) {
        if self.camcc == 0 || self.g0b == 0 {
            println!("[camerad] camera probe: no windows");
            return;
        }
        for (off, voted) in [(0x008, false), (0x02C, false), (0x020, true)] {
            let ok = self.branch(self.g0b, off, voted);
            println!("[camerad] camera: GCC branch {:#x} {} (CBCR {:#x})", 0xB000 + off, if ok { "on" } else { "did not start" }, rd(self.g0b, off));
        }
        for (name, off) in [("PLL0 mode", 0x0), ("titan_top GDSCR", CAMCC_TITAN_GDSCR), ("IFE0 GDSCR", CAMCC_IFE0_GDSCR), ("IFE1 GDSCR", CAMCC_IFE1_GDSCR)] {
            println!("[camerad] camera: camcc {name} = {:#x}", rd(self.camcc, off));
        }
    }
}

/// The GCC's camera branches off again: the AHB and crystal branches (enable bit cleared) and the voted AXI branch (its vote withdrawn).
fn gate_gcc(g0b: usize) {
    for off in [0x008, 0x02C, 0x020] {
        wr(g0b, off, rd(g0b, off) & !CBCR_ENABLE);
    }
}

const CAMCC_CCI_CBCR: usize = 0xB0F0;
const CAMCC_CCI_RCG: usize = 0xB0D8;
const CAMCC_BRANCHES: [(&str, usize); 3] = [("camnoc_axi", 0xB124), ("soc_ahb", 0xB13C), ("cpas_ahb", 0xB11C)];
/// The camera control interface's registers: hardware version at +0.
const CCI_HW_VERSION: usize = 0x0;

impl Cam {
    /// The CCI's two buses: GPIO 17 and 18 (bus 0), 19 and 20 (bus 1), function `cci_i2c` (1), pull-up, 2 mA (`sdm845.dtsi` cci0/cci1 default states; `pinctrl-sdm845.c`).
    fn camera_cci_pins(&self) {
        if self.pins_cam == 0 {
            println!("[camerad] camera: no pin window");
            return;
        }
        for n in 17..=20 {
            wr(self.pins_cam, 0x1000 * (n - 13), 1 << 2 | 3);
        }
        println!("[camerad] camera: CCI pins set (GPIO 17 CFG {:#x}, 20 CFG {:#x})", rd(self.pins_cam, 0x1000 * 4), rd(self.pins_cam, 0x1000 * 7));
    }

    /// The camera's top power domain and the CCI's clock (from the crystal: the RCG's reset source, divider 1), then the CCI's version register.
    fn camera_cci(&self) -> bool {
        if self.cci == 0 {
            println!("[camerad] camera: no CCI window");
            return false;
        }
        // titan_top (`POLL_CFG_GDSCR`: the status is GDSCR bit 31): wait times as `gdsc_init`, then the collapse bit cleared
        let g = rd(self.camcc, CAMCC_TITAN_GDSCR);
        let keep = g & !(0xFFF << 12 | 1 << 2 | 1 << 1);
        wr(self.camcc, CAMCC_TITAN_GDSCR, keep | 2 << 20 | 2 << 16 | 8 << 12);
        wr(self.camcc, CAMCC_TITAN_GDSCR, (keep | 2 << 20 | 2 << 16 | 8 << 12) & !GDSC_SW_COLLAPSE);
        let on = spin(|| rd(self.camcc, CAMCC_TITAN_GDSCR) & GDSC_PWR_ON != 0);
        println!("[camerad] camera: titan_top {} (GDSCR {:#x})", if on { "on" } else { "did not come on" }, rd(self.camcc, CAMCC_TITAN_GDSCR));
        if !on {
            return false;
        }
        let mut all = true;
        for (name, off) in CAMCC_BRANCHES {
            let ok = self.branch(self.camcc, off, false);
            all &= ok;
            println!("[camerad] camera: camcc {name} {} (CBCR {:#x})", if ok { "on" } else { "did not start" }, rd(self.camcc, off));
        }
        // the CCI's source: crystal (source 0), no divider, through the update handshake
        wr(self.camcc, CAMCC_CCI_RCG + 4, 0);
        wr(self.camcc, CAMCC_CCI_RCG, rd(self.camcc, CAMCC_CCI_RCG) | 1);
        let upd = spin(|| rd(self.camcc, CAMCC_CCI_RCG) & 1 == 0);
        let ok = upd && self.branch(self.camcc, CAMCC_CCI_CBCR, false);
        println!("[camerad] camera: CCI clock {} (CBCR {:#x})", if ok { "on" } else { "did not start" }, rd(self.camcc, CAMCC_CCI_CBCR));
        all &= ok;
        if ok {
            println!("[camerad] camera: CCI hardware version {:#x}", rd(self.cci, CCI_HW_VERSION));
            self.camera_cci_pins();
        }
        all
    }
}

// ---- the CCI masters and the three sensors (Linux `drivers/i2c/busses/i2c-qcom-cci.c`; `camcc-sdm845.c` mclk RCGs and branches; the vendor `fajita.dtsi` for the wiring) ----
const CCI_RESET_CMD: usize = 0x004;
const CCI_QUEUE_START: usize = 0x008;
const CCI_HALT_REQ: usize = 0x034;
const CCI_IRQ_GLOBAL_CLEAR: usize = 0xC00;
const CCI_IRQ_MASK_0: usize = 0xC04;
const CCI_IRQ_CLEAR_0: usize = 0xC08;
const CCI_IRQ_STATUS_0: usize = 0xC0C;


/// One sensor as the vendor tree wires it: CCI master, master clock (camcc RCG and branch offsets, the clock's pin), and the reset and the two supply enables.
struct CamSensor {
    name: &'static str,
    /// 7-bit I2C address on its CCI master.
    addr: u32,
    master: usize,
    mclk_rcg: usize,
    mclk_cbcr: usize,
    mclk_pin: usize,
    reset: usize,
    vana: usize,
    vdig: usize,
}

const CAM_SENSORS: [CamSensor; 3] = [
    CamSensor { name: "rear 0", addr: 0x1A, master: 0, mclk_rcg: 0x4004, mclk_cbcr: 0x401C, mclk_pin: 13, reset: 28, vana: 27, vdig: 8 },
    CamSensor { name: "rear 1", addr: 0x10, master: 1, mclk_rcg: 0x4044, mclk_cbcr: 0x405C, mclk_pin: 15, reset: 23, vana: 78, vdig: 79 },
    CamSensor { name: "front", addr: 0x10, master: 0, mclk_rcg: 0x4024, mclk_cbcr: 0x403C, mclk_pin: 14, reset: 9, vana: 104, vdig: 117 },
];

impl Cam {
    /// The address of GPIO `n`'s CFG register in the camera's windows (0: none; GPIO 13..=20 are SOUTH tile, 23 SOUTH, 8..=28 EAST, 78 EAST, 79/104/117 NORTH).
    fn cam_pin(&self, n: usize) -> usize {
        match n {
            13..=20 if self.pins_cam != 0 => self.pins_cam + 0x1000 * (n - 13),
            23 => self.pin_cam1[0],
            8..=28 if self.pins_came != 0 => self.pins_came + 0x1000 * (n - 8),
            78 => self.pin_cam1[1],
            79 => self.pin_cam1[2],
            104 => self.pin_cam1[3],
            117 => self.pin_cam1[4],
            31 => self.pin_cam1[5],
            _ => 0,
        }
    }

    fn cam_gpio(&self, n: usize, level: bool) {
        let a = self.cam_pin(n);
        if a != 0 {
            wr(a, 4, (level as u32) << 1);
            wr(a, 0, 1 << 9); // function gpio, output, no pull, 2 mA
        }
    }

    fn cci_status_wait(&self, mask: u32) -> Option<u32> {
        let mut st = 0;
        let ok = spin(|| {
            st = rd(self.cci, CCI_IRQ_STATUS_0);
            st & mask != 0
        });
        wr(self.cci, CCI_IRQ_CLEAR_0, st);
        wr(self.cci, CCI_IRQ_GLOBAL_CLEAR, 1);
        ok.then_some(st)
    }

    /// Reset the controller and set both masters' timing for fast mode at the crystal's 19.2 MHz (the driver's table).
    fn cci_init(&self) -> bool {
        wr(self.cci, CCI_IRQ_MASK_0, 0x0011_1111 | 1 << 24 | 3 << 25 | 0x18000ee6 | 0x60ee6000);
        wr(self.cci, CCI_RESET_CMD, 0x0f73f3f7);
        if self.cci_status_wait(1 << 24).is_none() {
            return false;
        }
        for m in 0..2 {
            // thigh 20, tlow 28, tsu_sto 21, tsu_sta 21, thd_dat 13, thd_sta 18, tbuf 32, trdhld 6, tsp 3
            wr(self.cci, 0x100 + 0x100 * m, 20 << 16 | 28);
            wr(self.cci, 0x104 + 0x100 * m, 21 << 16 | 21);
            wr(self.cci, 0x108 + 0x100 * m, 13 << 16 | 18);
            wr(self.cci, 0x10C + 0x100 * m, 32);
            wr(self.cci, 0x110 + 0x100 * m, 1 << 8 | 6 << 4 | 3);
        }
        true
    }

    /// After a NACK or an error: halt master `m`, wait for the acknowledgement and reset it, as the driver does.
    fn cci_recover(&self, m: usize) {
        wr(self.cci, CCI_HALT_REQ, 1 << m);
        let _ = self.cci_status_wait(1 << (25 + m));
        wr(self.cci, CCI_RESET_CMD, if m == 0 { 0x3f1 } else { 0x3f001 });
        let _ = self.cci_status_wait(1 << 24);
    }

    /// One read of `len` (1..=3) bytes from 7-bit `addr` on master `m`, queue 1: a NACK or an error returns None.
    fn cci_read(&self, m: usize, addr: u32, len: u32) -> Option<[u8; 4]> {
        let (q, load) = (1usize, 0x310 + 0x200 * m + 0x100);
        wr(self.cci, load, 1 | (addr & 0x7F) << 4);
        wr(self.cci, load, 10 | len << 4);
        let cur = rd(self.cci, 0x304 + 0x200 * m + 0x100 * q);
        wr(self.cci, 0x300 + 0x200 * m + 0x100 * q, cur);
        wr(self.cci, CCI_QUEUE_START, 1 << (m * 2 + q));
        let (done, err) = (1u32 << (12 * m) | 1 << (12 * m + 8), if m == 0 { 0x18000ee6 } else { 0x60ee6000 });
        let st = self.cci_status_wait(done | err)?;
        if st & err != 0 {
            self.cci_recover(m);
            return None;
        }
        let words = rd(self.cci, 0x11C + 0x100 * m);
        let mut out = [0u8; 4];
        let (mut idx, mut first) = (0, true);
        for _ in 0..words {
            let v = rd(self.cci, 0x118 + 0x100 * m);
            for i in 0..4 {
                if first {
                    first = false; // the first byte of the first word is not data
                    continue;
                }
                if idx < 4 && idx < len as usize {
                    out[idx] = (v >> (i * 8)) as u8;
                    idx += 1;
                }
            }
        }
        Some(out)
    }

    /// One write of `data` (up to 8 bytes) to 7-bit `addr` on master `m`, queue 0: true when acknowledged.
    fn cci_write(&self, m: usize, addr: u32, data: &[u8]) -> bool {
        let load_reg = 0x310 + 0x200 * m;
        let mut load = [0u8; 12];
        load[0] = 9 | (data.len() as u8) << 4;
        load[1..1 + data.len()].copy_from_slice(data);
        wr(self.cci, load_reg, 1 | (addr & 0x7F) << 4);
        for c in load[..1 + data.len()].chunks(4) {
            let mut w = [0u8; 4];
            w[..c.len()].copy_from_slice(c);
            wr(self.cci, load_reg, u32::from_le_bytes(w));
        }
        wr(self.cci, load_reg, 8 | 1 << 8);
        let cur = rd(self.cci, 0x304 + 0x200 * m);
        wr(self.cci, 0x300 + 0x200 * m, cur);
        wr(self.cci, CCI_QUEUE_START, 1 << (m * 2));
        let (done, err) = (1u32 << (12 * m + 4), if m == 0 { 0x18000ee6 } else { 0x60ee6000 });
        match self.cci_status_wait(done | err) {
            Some(st) if st & err == 0 => true,
            _ => {
                self.cci_recover(m);
                false
            }
        }
    }

    /// Power one sensor as the vendor tree wires it (I/O rail `vsa1`, analogue and digital enables, 19.2 MHz master clock, reset released last), read the model id of what answers on its
    /// CCI master, and switch everything off again. The BOB rail is the system's and stays as it is.
    fn camera_sensor(&self, s: &CamSensor) {
        if !self.camera_sensor_on(s, false) {
            return;
        }
        let mut found = 0;
        for addr in 0x08..=0x77u32 {
            if let Some(b) = self.cci_read(s.master, addr, 1) {
                found += 1;
                println!("[camerad] sensor {}: address {addr:#x} answers a read ({:#x})", s.name, b[0]);
                // a Sony sensor's model id is at register 0x0016 (16-bit register address, big-endian value)
                if self.cci_write(s.master, addr, &[0x00, 0x16]) {
                    if let Some(id) = self.cci_read(s.master, addr, 2) {
                        println!("[camerad] sensor {}: address {addr:#x} register 0x0016 = {:#x}", s.name, u16::from_be_bytes([id[0], id[1]]));
                    }
                }
            }
        }
        println!("[camerad] sensor {}: scan done, {found} answered", s.name);
        if s.name == "rear 0" && self.cam_pin(31) != 0 {
            // the lens motor's supply (GPIO 31, 2.8 V): what answers on the bus once it is on is the actuator (and the stabiliser)
            self.cam_gpio(31, true);
            sleep_us(10_000);
            for addr in 0x08..=0x77u32 {
                if addr != 0x1A && addr != 0x50 && addr != 0x51 {
                    if let Some(b) = self.cci_read(s.master, addr, 1) {
                        println!("[camerad] actuator rail on: address {addr:#x} answers a read ({:#x})", b[0]);
                    }
                }
            }
            println!("[camerad] actuator rail scan done");
            self.cam_gpio(31, false);
        }
        self.camera_sensor_off(s);
    }

    fn power_ok(&self, s: &CamSensor) -> bool {
        self.cci != 0 && self.pins_cam != 0 && self.pins_came != 0 && [s.reset, s.vana, s.vdig, s.mclk_pin].iter().all(|&n| self.cam_pin(n) != 0)
    }

    /// Power one sensor (I/O rail, analogue and digital enables, master clock, reset released last); `mclk24` runs the master clock at 24 MHz from PLL2 (the PLLs must be up) instead of the
    /// crystal's 19.2 MHz. The CCI must have been reset (`cci_init`).
    fn camera_sensor_on(&self, s: &CamSensor, mclk24: bool) -> bool {
        println!("[camerad] sensor {}: powering up (CCI master {}, clock pin {})", s.name, s.master, s.mclk_pin);
        if !self.power_ok(s) {
            println!("[camerad] sensor {}: a pin window is missing", s.name);
            return false;
        }
        let upd = if mclk24 { self.rcg_set(s.mclk_rcg, 1, 19, Some((1, 2))) } else { self.rcg_xo(s.mclk_rcg) };
        let mclk = upd && self.branch(self.camcc, s.mclk_cbcr, false);
        println!("[camerad] sensor {}: master clock {} (CBCR {:#x})", s.name, if mclk { "on" } else { "did not start" }, rd(self.camcc, s.mclk_cbcr));
        for n in [s.reset, s.vana, s.vdig] {
            self.cam_gpio(n, false);
        }
        let r = ask(SLOT_POWERD, OP_CAMERA_RAIL, 1);
        println!("[camerad] sensor {}: I/O rail (vsa1) 1800 mV on: {r:?}", s.name);
        sleep_us(2_000);
        self.cam_gpio(s.vana, true);
        sleep_us(2_000);
        self.cam_gpio(s.vdig, true);
        sleep_us(2_000);
        wr(self.cam_pin(s.mclk_pin), 0, 1 << 2); // cam_mclk, no pull, 2 mA
        sleep_us(2_000);
        self.cam_gpio(s.reset, true);
        if s.name == "rear 0" {
            self.cam_gpio(31, true); // the lens motor's 2.8 V supply
        }
        sleep_us(10_000);
        true
    }

    /// Move the main lens to `pos` (0..=2047): register 0x84, 16 bits, big-endian.
    fn lens(&self, pos: u32) -> bool {
        let p = pos.min(2047) as u16;
        self.cci_write(0, LENS_ADDR, &[0x84, (p >> 8) as u8, p as u8])
    }

    fn camera_sensor_off(&self, s: &CamSensor) {
        if s.name == "rear 0" {
            self.cam_gpio(31, false);
        }
        self.cam_gpio(s.reset, false);
        wr(self.cam_pin(s.mclk_pin), 0, 1 << 2 | 1); // pull-down
        self.cam_gpio(s.vdig, false);
        self.cam_gpio(s.vana, false);
        let r = ask(SLOT_POWERD, OP_CAMERA_RAIL, 0);
        wr(self.camcc, s.mclk_cbcr, rd(self.camcc, s.mclk_cbcr) & !CBCR_ENABLE);
        println!("[camerad] sensor {}: off ({r:?})", s.name);
    }

    /// The three sensors one after the other.
    fn camera_sensors(&self) {
        if self.cci == 0 || self.pins_cam == 0 || self.pins_came == 0 {
            println!("[camerad] sensor: windows missing");
            return;
        }
        if !self.cci_init() {
            println!("[camerad] sensor: the CCI did not reset");
            return;
        }
        println!("[camerad] sensor: CCI reset, both masters' timing set");
        for s in &CAM_SENSORS {
            self.camera_sensor(s);
        }
    }
}


// ---- the receive side, first chain (Linux `camcc-sdm845.c`: IFE0 GDSC 0x9004; RCGs cphy_rx 0x9060, ife_0 0x900C, ife_0_csid 0x9038, csi0phytimer 0x5004; branches csiphy0 0x5020,
// csi0phytimer 0x501C, ife_0 0x9024, ife_0_axi 0x907C, ife_0_csid 0x9050, ife_0_cphy_rx 0x9078; `camss.c` `csiphy_res_845` / `csid_res_845` / `vfe_res_845` for which clocks each block takes) ----
impl Cam {
    /// A root clock generator set to the crystal (source 0, divider 1), through the update handshake.
    fn rcg_xo(&self, rcg: usize) -> bool {
        wr(self.camcc, rcg + 4, 0);
        wr(self.camcc, rcg, rd(self.camcc, rcg) | 1);
        spin(|| rd(self.camcc, rcg) & 1 == 0)
    }

    /// Read-only look at the first receive chain: IFE 0's power domain on, its clocks and the PHY's from the crystal, then the first registers of CSID 0, CSI PHY 0 and VFE 0 (nothing in them
    /// is written). The crystal's 19.2 MHz is far below what a real image needs, and enough to make the blocks answer.
    fn camera_csi(&self, fast: bool) -> bool {
        if self.csid0 == 0 || self.csiphy0 == 0 || self.vfe0 == 0 {
            println!("[camerad] csi: windows missing");
            return false;
        }
        let g = rd(self.camcc, CAMCC_IFE0_GDSCR);
        let keep = g & !(0xFFF << 12 | 1 << 2 | 1 << 1);
        wr(self.camcc, CAMCC_IFE0_GDSCR, keep | 2 << 20 | 2 << 16 | 8 << 12);
        wr(self.camcc, CAMCC_IFE0_GDSCR, (keep | 2 << 20 | 2 << 16 | 8 << 12) & !GDSC_SW_COLLAPSE);
        let on = spin(|| rd(self.camcc, CAMCC_IFE0_GDSCR) & GDSC_PWR_ON != 0);
        println!("[camerad] csi: IFE 0 domain {} (GDSCR {:#x})", if on { "on" } else { "did not come on" }, rd(self.camcc, CAMCC_IFE0_GDSCR));
        if !on {
            return false;
        }
        let mut all = true;
        // (source indexes of `cam_cc_parent_map_0`: 0 crystal, 1 PLL2 even, 5 PLL3 even, 6 PLL0 even; divider field = 2 x divider - 1)
        for (name, rcg, src, hid) in [("cphy_rx", 0x9060, 5, 1), ("ife_0", 0x900C, 1, 1), ("ife_0_csid", 0x9038, 5, 1), ("csi0phytimer", 0x5004, 1, 3)] {
            let ok = if fast { self.rcg_set(rcg, src, hid, None) } else { self.rcg_xo(rcg) };
            all &= ok;
            println!("[camerad] csi: {name} source {}", if ok { "set" } else { "did not update" });
        }
        if fast {
            // the slow AHB clock 80 MHz (PLL2 even / 6) and master clock 0 at 24 MHz (PLL2 even / 10 x 1/2)
            println!("[camerad] csi: slow_ahb {} , master clock 0 {}", if self.rcg_set(0x6054, 1, 11, None) { "80 MHz" } else { "did not update" }, if self.rcg_set(0x4004, 1, 19, Some((1, 2))) { "24 MHz" } else { "did not update" });
        }
        for (name, off) in [("csiphy0", 0x5020), ("csi0phytimer", 0x501C), ("ife_0", 0x9024), ("ife_0_axi", 0x907C), ("ife_0_csid", 0x9050), ("ife_0_cphy_rx", 0x9078)] {
            let ok = self.branch(self.camcc, off, false);
            all &= ok;
            println!("[camerad] csi: {name} clock {} (CBCR {:#x})", if ok { "on" } else { "did not start" }, rd(self.camcc, off));
        }
        if !all {
            return false; // (a block behind a dead clock must not be read: that stops the bus)
        }
        for (name, base) in [("CSID 0", self.csid0), ("CSI PHY 0", self.csiphy0), ("VFE 0", self.vfe0)] {
            println!("[camerad] csi: {name}: {:#x} {:#x} {:#x} {:#x}", rd(base, 0), rd(base, 4), rd(base, 8), rd(base, 0xC));
        }
        true
    }
}

// ---- the camera clock controller's PLLs (Linux `clk-alpha-pll.c` Fabia: L +0x04, USER_CTL +0x0C, OPMODE +0x2C, FRAC +0x38; MODE +0x00 bits OUTCTRL 0, RESET_N 2, UPDATE_BYPASS 23, LOCK_DET 31;
// `camcc-sdm845.c` `probe`: PLL0 L 0x1F alpha 0x4000 (600 MHz), PLL1 L 0x2A alpha 0x1556 (808 MHz), PLL2 L 0x32 (960 MHz, "even" output divided by 2 = 480 MHz), PLL3 L 0x14 (384 MHz); the
// "even" output's divider is USER_CTL bits 11:8: 0 divides by 1, 1 by 2) ----
const PLL0: usize = 0x0000;
const PLL1: usize = 0x1000;
const PLL2: usize = 0x2000;
const PLL3: usize = 0x3000;

impl Cam {
    /// Configure and start one Fabia PLL (`clk_fabia_pll_configure`, `alpha_pll_fabia_enable`): true once it reports lock.
    fn pll_on(&self, base: usize, l: u32, alpha: u32, even_div: u32) -> bool {
        let c = self.camcc;
        wr(c, base + 0x04, l);
        wr(c, base + 0x38, alpha);
        wr(c, base + 0x0C, rd(c, base + 0x0C) & !(0xF << 8) | even_div << 8);
        wr(c, base, rd(c, base) | 1 << 23); // UPDATE_BYPASS
        wr(c, base, rd(c, base) | 1 << 2); // RESET_N
        wr(c, base, rd(c, base) & !1); // output off while it starts
        wr(c, base + 0x2C, 0); // standby
        wr(c, base, rd(c, base) | 1 << 2);
        wr(c, base + 0x2C, 1); // run
        let lock = spin(|| rd(c, base) & 1 << 31 != 0);
        if lock {
            wr(c, base + 0x0C, rd(c, base + 0x0C) | 7);
            wr(c, base, rd(c, base) | 1);
        }
        lock
    }

    fn camera_plls(&self) {
        for (name, base, l, alpha, div) in [("PLL0 (600 MHz)", PLL0, 0x1F, 0x4000, 0), ("PLL2 (960 MHz, even 480 MHz)", PLL2, 0x32, 0, 1), ("PLL3 (384 MHz)", PLL3, 0x14, 0, 0)] {
            let ok = self.pll_on(base, l, alpha, div);
            println!("[camerad] pll: {name} {} (MODE {:#x})", if ok { "locked" } else { "did not lock" }, rd(self.camcc, base));
        }
    }

    /// A root clock generator: source index `src`, divider field `hid` (2 x divider - 1), and for a fractional rate M and N (the registers hold M, ~(N - M) and ~N).
    fn rcg_set(&self, rcg: usize, src: u32, hid: u32, mn: Option<(u32, u32)>) -> bool {
        if let Some((m, n)) = mn {
            wr(self.camcc, rcg + 8, m);
            wr(self.camcc, rcg + 0xC, !(n - m) & 0xFF);
            wr(self.camcc, rcg + 0x10, !n & 0xFF);
        }
        wr(self.camcc, rcg + 4, src << 8 | hid | if mn.is_some() { 2 << 12 } else { 0 });
        wr(self.camcc, rcg, rd(self.camcc, rcg) | 1);
        spin(|| rd(self.camcc, rcg) & 1 == 0)
    }
}

// ---- the sensor link: IMX519 (rear 0) -> CSI PHY 0 -> CSID 0, checked through the CSID's interrupt status (no DMA) ----
const CSIPHY_COMMON: usize = 0x800; // the common registers CTRLn at +0x800 + 4 n
const CSID_RST_STROBES: usize = 0x10;
const CSID_RX_IRQ_STATUS: usize = 0x20;
const CSID_RX_IRQ_MASK: usize = 0x24;
const CSID_RX_IRQ_CLEAR: usize = 0x28;
const CSID_TOP_IRQ_STATUS: usize = 0x70;
const CSID_TOP_IRQ_MASK: usize = 0x74;
const CSID_TOP_IRQ_CLEAR: usize = 0x78;
const CSID_IRQ_CMD: usize = 0x80;
const CSID_RX_CFG0: usize = 0x100;
const CSID_RX_CFG1: usize = 0x104;
/// Whether stage 3 insists on reading the pool address back before enabling the write master (it cannot: the register reads 0).
fn std_gate() -> bool {
    option_env!("FAJITA_CAMERA_FORCE").is_none()
}

/// CSID 0 is the full version: RDI n's registers are at 0x300 + 0x100 n and its interrupt registers at 0x40 + 0x10 n.
const fn csid_rdi_cfg0(n: usize) -> usize {
    0x300 + 0x100 * n
}

/// C-PHY (build with `FAJITA_CAMERA_CPHY=1 FAJITA_CAMERA_LANES=3`): the vendor's IMX519 tables write `0x0111 = 3` and `0x0114 = 2` (three lanes), its module data says `laneAssign 0x210`, and
/// the vendor CSI PHY driver has a 3-phase (C-PHY) lane table (`csiphy_3ph_v1_0_reg`, GPL-2.0, LineageOS `android_kernel_oneplus_sdm845`).
const LINK_CPHY: bool = option_env!("FAJITA_CAMERA_CPHY").is_some();

/// The vendor's C-PHY lane table of lane 0 (`csiphy_3ph_v1_0_reg`): (offset, value, kind: 0 plain, 1 settle count low byte, 3 settle count high byte); lane n adds 0x200 n.
const CSIPHY_3PH_LANE: [(u16, u8, u8); 19] = [
    (0x015C, 0x43, 0), (0x0168, 0xA0, 0), (0x016C, 0x25, 0), (0x0104, 0x06, 0), (0x010C, 0x12, 1), (0x0108, 0x00, 3), (0x0114, 0x20, 0), (0x0150, 0x00, 0), (0x0118, 0x3E, 0),
    (0x011C, 0x41, 0), (0x0120, 0x41, 0), (0x0124, 0x7F, 0), (0x0128, 0x00, 0), (0x012C, 0x00, 0), (0x0144, 0x12, 0), (0x0160, 0x02, 0), (0x01CC, 0x41, 0), (0x0164, 0x00, 0), (0x01DC, 0x51, 0),
];

/// Data lanes of the link test (build with `FAJITA_CAMERA_LANES=4`; the default is 2).
const LINK_LANES: u32 = match option_env!("FAJITA_CAMERA_LANES") {
    Some(v) if v.as_bytes()[0] == b'3' => 3, // the vendor module data says laneAssign 0x210 for the IMX519 (three data lanes at PHY positions 0, 1, 2)
    Some(_) => 4,
    None => 2,
};

impl Cam {
    fn sensor_write(&self, s: &CamSensor, reg: u16, val: u8) -> bool {
        self.cci_write(s.master, s.addr, &[(reg >> 8) as u8, reg as u8, val])
    }

    fn sensor_table(&self, s: &CamSensor, t: &[(u16, u8)]) -> usize {
        t.iter().filter(|&&(r, v)| !self.sensor_write(s, r, v)).count()
    }

    fn sensor_read16(&self, s: &CamSensor, reg: u16) -> Option<u16> {
        if !self.cci_write(s.master, s.addr, &[(reg >> 8) as u8, reg as u8]) {
            return None;
        }
        self.cci_read(s.master, s.addr, 2).map(|b| u16::from_be_bytes([b[0], b[1]]))
    }

    /// CSI PHY 0 for two data lanes (`csiphy_lanes_enable`, gen2 lane table, settle count from the 408 MHz link and the 240 MHz timer clock).
    fn csiphy0_on(&self, settle_override: Option<u32>) {
        self.csiphy_on(self.csiphy0, settle_override);
    }

    /// The same for any CSI PHY window.
    fn csiphy_on(&self, p: usize, settle_override: Option<u32>) {
        let ctl = |n: usize| CSIPHY_COMMON + 4 * n;
        // t_hs_settle = 85 ns + 6 UI (UI = half the bit period); settle = t_hs_settle / timer period - 6
        let ui = 1_000_000_000_000u64 / 408_000_000 / 2;
        let settle = settle_override.unwrap_or(((85_000 + 6 * ui) / (1_000_000_000_000u64 / 240_000_000) - 6) as u32);
        // the vendor driver's order (`csiphy_common_reg_1_0`): lane enable, power, mode, then the reset pulse (1 ms), then the lanes' registers
        let mut lanes = 1 << 7; // clock lane, then data lane n at bit 2 n
        for n in 0..(if LINK_LANES == 3 { 3 } else { 4 }) {
            lanes |= 1 << (2 * n);
        }
        if LINK_CPHY {
            lanes = 0x2A; // C-PHY: trio n at bit 2 n + 1 (`cam_csiphy_config_dev`, lane mask 7)
        }
        wr(p, ctl(5), 0);
        wr(p, ctl(6), 0);
        wr(p, ctl(0), 1);
        sleep_us(8_000);
        wr(p, ctl(0), 0);
        wr(p, ctl(5), lanes);
        wr(p, ctl(6), 1);
        wr(p, ctl(7), 2);
        wr(p, ctl(0), 1);
        sleep_us(1_500);
        wr(p, ctl(0), 0);
        if LINK_CPHY {
            for n in 0..3usize {
                for &(reg, val, kind) in &CSIPHY_3PH_LANE {
                    let at = reg as usize + 0x200 * n;
                    match kind {
                        1 => wr(p, at, settle & 0xFF),
                        3 => wr(p, at, (settle >> 8) & 0xFF),
                        _ => wr(p, at, val as u32),
                    }
                }
            }
        }
        for &(reg, val, kind) in if LINK_CPHY { &[][..] } else { CSIPHY_LANE_SDM845 } {
            match kind {
                2 => {}
                1 => wr(p, reg as usize, settle & 0xFF),
                _ => wr(p, reg as usize, val as u32),
            }
        }
        // the interrupt masks as the vendor driver sets them (`csiphy_irq_reg_1_0`, 0x82C..0x854)
        for (i, v) in [0xFFu32, 0xFF, 0xFB, 0xFF, 0x7F, 0xFF, 0xFF, 0xEF, 0xFF, 0xFF, 0xFF].into_iter().enumerate() {
            wr(p, 0x82C + 4 * i, v);
        }
        println!("[camerad] link: CSI PHY 0 lanes on ({LINK_LANES} lanes), settle count {settle}");
    }

    /// CSID 0 (`csid_reset`, `__csid_configure_rx`, `__csid_configure_rdi_stream`): two lanes from PHY 0, RDI 0 taking RAW10 (data type 0x2B) of virtual channel 0, payload only.
    fn csid0_on(&self) {
        let c = self.csid0;
        wr(c, CSID_TOP_IRQ_CLEAR, 1);
        wr(c, CSID_IRQ_CMD, 1);
        wr(c, CSID_TOP_IRQ_MASK, 1);
        wr(c, CSID_IRQ_CMD, 1);
        wr(c, CSID_RST_STROBES, 0x1E);
        let done = spin(|| rd(c, CSID_TOP_IRQ_STATUS) & 1 != 0);
        wr(c, CSID_TOP_IRQ_CLEAR, 1);
        wr(c, CSID_IRQ_CMD, 1);
        if !done {
            println!("[camerad] link: CSID 0 reset did not finish");
        }
        let assign = match LINK_LANES { 4 => 0x3210, 3 => 0x210, _ => 0x10 };
        wr(c, CSID_RX_CFG0, (LINK_LANES - 1) | assign << 4 | (LINK_CPHY as u32) << 24); // active lanes, lane assignment, PHY 0, D-PHY or C-PHY
        wr(c, CSID_RX_CFG1, 1 << 0 | 1 << 6); // ECC correction, MISR
        wr(c, CSID_RX_IRQ_MASK, 0xFFFF_FFFF);
        wr(c, 0x44, 0xFFFF_FFFF); // RDI 0's interrupt mask
        let cfg = 1 << 0 | 1 << 1 | 1 << 2 | 0xF << 12 | 0x2B << 16;
        wr(c, csid_rdi_cfg0(0), cfg);
        wr(c, csid_rdi_cfg0(0) + 4, 2);
        for (off, v) in [(0x0C, 0), (0x10, 1), (0x14, 0), (0x18, 1), (0x24, 0), (0x28, 1), (0x2C, 0), (0x30, 1)] {
            wr(c, csid_rdi_cfg0(0) + off, v);
        }
        wr(c, csid_rdi_cfg0(0) + 8, 0);
        wr(c, csid_rdi_cfg0(0), cfg | 1 << 31);
        wr(c, csid_rdi_cfg0(0) + 8, 1); // resume at a frame boundary
    }

    /// Which CSI PHY is the sensor on? Each PHY in turn: its clocks, its lanes, the CSID reading it (select n and n + 1), the sensor streaming.
    fn camera_phy_search(&self) {
        let s = &CAM_SENSORS[0];
        if self.csid0 == 0 || !self.power_ok(s) || self.csiphy_n.contains(&0) {
            println!("[camerad] phys: windows missing");
            return;
        }
        println!("[camerad] phys: PHY supplies on: {:?}", ask(SLOT_POWERD, OP_CAMERA_RAIL, 2));
        // PHY n's clock and timer clock (camcc: csiphyN at 0x5020 + 0x24 N, csiNphytimer 0x501C + 0x24 N, its RCG 0x5004 + 0x24 N)
        for n in 1..4usize {
            let rcg = 0x5004 + 0x24 * n;
            let ok = self.rcg_set(rcg, 1, 3, None);
            let a = self.branch(self.camcc, 0x501C + 0x24 * n, false);
            let b = self.branch(self.camcc, 0x5020 + 0x24 * n, false);
            println!("[camerad] phys: PHY {n} clocks: timer source {ok}, timer {a}, phy {b}");
        }
        self.camera_sensor_on(s, true);
        if self.sensor_read16(s, 0x0016) == Some(0x0519) {
            self.csid0_on();
            let mut bad = self.sensor_table(s, IMX519_COMMON) + self.sensor_table(s, IMX519_1280X720);
            bad += self.sensor_write(s, 0x0114, 3) as usize ^ 1;
            println!("[camerad] phys: {bad} sensor registers were not acknowledged");
            for n in 0..4usize {
                let base = if n == 0 { self.csiphy0 } else { self.csiphy_n[n - 1] };
                self.csiphy_on(base, None);
            }
            let _ = self.sensor_write(s, 0x0600, 2);
            let _ = self.sensor_write(s, 0x0100, 1);
            let assign = 0x3210u32;
            for n in 0..4u32 {
                for sel in [n, n + 1] {
                    wr(self.csid0, CSID_RX_CFG0, 3 | assign << 4 | sel << 20);
                    let (mut r1, mut r2) = (0u32, 0u32);
                    for _ in 0..8 {
                        sleep_us(5_000);
                        let (a, b) = (rd(self.csid0, CSID_RX_IRQ_STATUS), rd(self.csid0, 0x40));
                        wr(self.csid0, CSID_RX_IRQ_CLEAR, a);
                        wr(self.csid0, 0x48, b);
                        wr(self.csid0, CSID_IRQ_CMD, 1);
                        r1 |= a;
                        r2 |= b;
                    }
                    println!("[camerad] phys: PHY {n}, CSID select {sel}: RX {r1:#x} RDI {r2:#x}");
                }
            }
            let _ = self.sensor_write(s, 0x0100, 0);
            wr(self.csid0, csid_rdi_cfg0(0), 0);
        }
        self.camera_sensor_off(s);
        let _ = ask(SLOT_POWERD, OP_CAMERA_RAIL, 3);
    }

    /// The CSID's own test pattern generator (no PHY, no sensor): does the receiver, its clocks and its status registers work at all?
    /// CSID 0's test pattern: RAW10 720x1280, incrementing payload, one shot (a frame is sent when this is called and started).
    fn tpg_start(&self, lines: u32) {
        let c = self.csid0;
        wr(c, 0x604, 1 << 10); // virtual channel 0, one shot
        wr(c, 0x608, 0x740 | 0x3ff << 12);
        wr(c, 0x60C, 0x1234_5678);
        wr(c, 0x610, 720 | lines << 16);
        wr(c, 0x614, 0x2B);
        wr(c, 0x618, 0 | 0xBE << 4 | 2 << 16); // incrementing payload, 10-bit
        wr(c, 0x640, 0);
        wr(c, 0x644, 0);
        wr(c, 0x600, 1 | 1 << 1 | 1 << 2 | (LINK_LANES - 1) << 4 | 0x64 << 8 | 0xA << 20);
    }

    fn camera_tpg(&self) {
        if self.csid0 == 0 {
            return;
        }
        let c = self.csid0;
        self.csid0_on();
        self.tpg_start(1280);
        let (mut rx, mut rdi, mut top) = (0u32, 0u32, 0u32);
        for _ in 0..60 {
            sleep_us(5_000);
            let (a, b, t) = (rd(c, CSID_RX_IRQ_STATUS), rd(c, 0x40), rd(c, CSID_TOP_IRQ_STATUS));
            wr(c, CSID_RX_IRQ_CLEAR, a);
            wr(c, 0x48, b);
            wr(c, CSID_TOP_IRQ_CLEAR, t);
            wr(c, CSID_IRQ_CMD, 1);
            rx |= a;
            rdi |= b;
            top |= t;
        }
        println!("[camerad] tpg: CSID 0 test pattern status: RX {rx:#x}, RDI 0 {rdi:#x}, top {top:#x}");
        wr(c, 0x600, 0);
        wr(c, csid_rdi_cfg0(0), 0);
    }

    /// Camera stage 2 (`CAMERA-DMA-DESIGN.md`): VFE 0 reset and write master 0 (RDI 0) programmed for a 720x1280 RAW10 frame into the pool, but **not enabled** (WM_CFG bit 0 stays 0): the registers
    /// are read back, the pool's canary checked, nothing can write memory. The VFE's clocks (camera_csi) and the SMMU entries (COPROC_START 8) come first.
    fn camera_vfe_stage2(&self) -> Option<usize> {
        const WM: usize = 0x2200; // write master 0
        let v = self.vfe0;
        let (pa, pages) = match cap_info(SVC_POOL) {
            (st, pa, pages, _) if st >= 0 && self.pool != 0 => (pa, pages),
            _ => {
                println!("[camerad] vfe: no capture pool");
                return None;
            }
        };
        println!("[camerad] vfe: pool {pages} pages at {pa:#x}, VFE version {:#x}", rd(v, 0));
        // global reset: mask everything but the reset ack, strobe, wait for the ack (IRQ status 0 bit 31)
        wr(v, 0x5C, 1 << 31);
        wr(v, 0x64, !0);
        wr(v, 0x58, 1);
        wr(v, 0x18, 0x3FFF & !(1 << 5) & !(1 << 6));
        let acked = spin(|| rd(v, 0x6C) & 1 << 31 != 0);
        wr(v, 0x64, !0);
        wr(v, 0x58, 1);
        println!("[camerad] vfe: global reset {}", if acked { "acknowledged" } else { "NOT acknowledged" });
        if !acked {
            return None;
        }
        let (w, h, stride) = (720u32, 1280u32, 900u32); // RAW10 packed: 720 * 10 / 8 bytes a line
        wr(v, 0x2084, 0x0F0F_0F0F); // WM_ADDR_NO_SYNC default
        wr(v, 0x2080, 0);
        wr(v, 0x200C, 0xFFFFF); // no clock gating at the bus input
        wr(v, WM + 0x5C, 0xF); // burst limit
        wr(v, WM + 0x1C, w * 10 / 8); // buffer width: in bytes (225 here wrote only 225 of the 900 bytes of each line)
        wr(v, WM + 0x20, h);
        wr(v, WM + 0x24, 0); // packer
        wr(v, WM + 0x28, stride);
        wr(v, WM + 0x14, pa as u32); // image address: start of the pool
        wr(v, WM + 0x58, stride * h); // frame increment
        wr(v, WM + 0x08, 1 << 1); // MIPI raw mode, enable bit 0 clear
        println!("[camerad] vfe: WM 0 read back: CFG {:#x} IMAGE_ADDR {:#x} WIDTH {:#x} HEIGHT {:#x} PACKER {:#x} STRIDE {:#x} BURST {:#x} FRAME_INC {:#x}", rd(v, WM + 0x08), rd(v, WM + 0x14), rd(v, WM + 0x1C), rd(v, WM + 0x20), rd(v, WM + 0x24), rd(v, WM + 0x28), rd(v, WM + 0x5C), rd(v, WM + 0x58));
        // the address registers are shadowed: a register update (RDI 0) latches them; the write master is still disabled
        wr(v, 0x5C, 1 << 31 | 1 << 5); // unmask RDI 0's register-update done
        wr(v, 0x4AC, 1 << 1);
        let latched = spin(|| rd(v, 0x6C) & 1 << 5 != 0);
        println!("[camerad] vfe: register update {} (status 0 {:#x}); IMAGE_ADDR now {:#x}, FRAME_INC {:#x}, CFG {:#x}", if latched { "done" } else { "NOT seen" }, rd(v, 0x6C), rd(v, WM + 0x14), rd(v, WM + 0x58), rd(v, WM + 0x08));
        // the pool must still hold only the canary
        let mut bad = 0usize;
        for i in 0..POOL_PAGES * 4096 / 4 {
            // SAFETY: `pool` is the mapped capture pool, POOL_PAGES pages; the index stays inside it.
            let word = unsafe { read_volatile((self.pool + 4 * i) as *const u32) };
            if word != u32::from_ne_bytes([CANARY; 4]) {
                bad += 1;
            }
        }
        println!("[camerad] vfe: {bad} pool words differ from the canary (WM not enabled; expect 0), VFE status 0 {:#x} 1 {:#x} bus 0 {:#x}", rd(v, 0x6C), rd(v, 0x70), rd(v, 0x205C));
        (bad == 0).then_some(pa as usize)
    }

    /// VFE 0 global reset, then write master 0 programmed for `lines` lines of 720-pixel RAW10 at `addr` (still disabled). False if the reset was not acknowledged.
    fn vfe_reset_program(&self, addr: u32, lines: u32) -> bool {
        const WM: usize = 0x2200;
        let v = self.vfe0;
        wr(v, 0x5C, 1 << 31);
        wr(v, 0x64, !0);
        wr(v, 0x58, 1);
        wr(v, 0x18, 0x3FFF & !(1 << 5) & !(1 << 6));
        let acked = spin(|| rd(v, 0x6C) & 1 << 31 != 0);
        wr(v, 0x64, !0);
        wr(v, 0x58, 1);
        if !acked {
            return false;
        }
        wr(v, 0x2084, 0x0F0F_0F0F);
        wr(v, 0x2080, 0);
        wr(v, 0x200C, 0xFFFFF);
        wr(v, WM + 0x5C, 0xF);
        wr(v, WM + 0x1C, 900);
        wr(v, WM + 0x20, lines);
        wr(v, WM + 0x24, 0);
        wr(v, WM + 0x28, 900);
        wr(v, WM + 0x14, addr);
        wr(v, WM + 0x58, 900 * lines);
        wr(v, WM + 0x08, 1 << 1);
        true
    }

    /// The viewfinder mode: the photo mode's whole view (the middle 4608x3456 of the array, binned 2x2 to 2304x1728) scaled by the sensor itself to 1152x864, so that the preview shows exactly what a
    /// photo takes and a frame is still a small 1.2 MB. (The old 1280x720 mode was a 2560x1440 window from the middle, a 1.8 times narrower view than the photo's.) The number of registers not acknowledged.
    fn viewfinder_mode(&self, s: &CamSensor) -> usize {
        self.sensor_table(s, IMX519_2328X1748)
            + self.sensor_table(s, &[(0x0344, 0x00), (0x0345, 0x18), (0x0346, 0x00), (0x0347, 0x14), (0x0348, 0x12), (0x0349, 0x17), (0x034A, 0x0D), (0x034B, 0x93), (0x0401, 0x02), (0x0404, 0x00), (0x0405, 0x20), (0x040C, 0x09), (0x040D, 0x00), (0x040E, 0x06), (0x040F, 0xC0), (0x034C, 0x04), (0x034D, 0x80), (0x034E, 0x03), (0x034F, 0x60)])
            + (self.sensor_write(s, 0x0114, 2) as usize ^ 1)
            + (self.sensor_write(s, 0x0111, 3) as usize ^ 1)
    }

    /// The real sensor for the service (`SENSOR_LIVE`): rear 0 powered, 1280x720, three lanes of C-PHY, streaming; the PHY on. False if it does not answer.
    fn live_on(&self) -> bool {
        let s = &CAM_SENSORS[0];
        if self.csid0 == 0 || self.csiphy0 == 0 || !self.power_ok(s) || !self.cci_init() {
            return false;
        }
        let _ = ask(SLOT_POWERD, OP_CAMERA_RAIL, 2); // the PHY's supplies
        self.camera_sensor_on(s, true);
        if self.sensor_read16(s, 0x0016) != Some(0x0519) {
            self.live_off();
            return false;
        }
        let bad = self.sensor_table(s, IMX519_COMMON) + self.viewfinder_mode(s);
        if bad != 0 {
            println!("[camerad] sensor: {bad} registers were not acknowledged");
        }
        self.csiphy0_on(Some(16));
        if option_env!("FAJITA_CAMERA_BARS").is_some() {
            let _ = self.sensor_write(s, 0x0601, 2); // the sensor's own colour bars (TEST_PATTERN_MODE is 16 bits wide at 0x0600: its low byte) (a check of the picture's geometry and colours)
        }
        let _ = self.sensor_write(s, 0x0100, 1); // stream on
        sleep_us(100_000);
        true
    }

    /// The real sensor off again (stream off, then its supplies and clock).
    fn live_off(&self) {
        let s = &CAM_SENSORS[0];
        let _ = self.sensor_write(s, 0x0100, 0);
        self.camera_sensor_off(s);
    }


    /// One frame of `lines` rows of `row` bytes at byte `off` of the pool (see `capture_into`).
    fn capture_at(&self, off: usize, row: usize, lines: usize) -> bool {
        self.capture_arm(off, row, lines) && self.capture_finish(off, row, lines)
    }

    /// Begin a frame: the VFE reset and programmed for `lines` rows at `off`, the write master armed (it starts with the sensor's next frame), the last bytes of the buffer marked so that their
    /// arrival can be seen. Returns at once; `capture_finish` waits for the frame. (Several of these can be in flight one after the other, with the app developing an earlier frame meanwhile.)
    fn capture_arm(&self, off: usize, row: usize, lines: usize) -> bool {
        const WM: usize = 0x2200;
        let v = self.vfe0;
        let (st, pa, _, _) = cap_info(SVC_POOL);
        if st < 0 || self.pool == 0 || off + row * lines > POOL_PAGES * 4096 {
            return false;
        }
        let last = (self.pool + off + row * lines - 1) as *mut u8;
        if !self.vfe_reset_program((pa as usize + off) as u32, lines as u32) {
            return false;
        }
        if SENSOR_LIVE {
            wr(v, WM + 0x1C, row as u32);
            wr(v, WM + 0x28, row as u32);
            wr(v, WM + 0x58, (row * lines) as u32);
        }
        self.csid0_on();
        // every VFE and bus interrupt unmasked and cleared (the write master stalls without the bus ones)
        for (reg, val) in [(0x5C, !0u32), (0x60, !0), (0x64, !0), (0x68, !0)] {
            wr(v, reg, val);
        }
        wr(v, 0x58, 1);
        for reg in [0x2044, 0x2048, 0x204C, 0x2050] {
            wr(v, reg, !0);
        }
        wr(v, 0x2068, 1);
        // SAFETY: `last` is the last byte of buffer `k` of the mapped capture pool; the 0xE4 the receiver ends a row with is never a 0 (so a 0 there means not arrived).
        unsafe { write_volatile(last, 0) };
        if SENSOR_LIVE {
            // the sensor's last 16 bytes of the frame are not a fixed value: mark them with a pattern a real frame will not carry, and watch it go
            for i in 0..16 {
                // SAFETY: inside the buffer (the frame is far longer than 16 bytes).
                unsafe { write_volatile(last.sub(i), CAPTURE_MARK[i]) };
            }
        }
        wr(v, WM + 0x08, 1 | 1 << 1);
        wr(v, 0x4AC, 1 << 1);
        sleep_us(1_000);
        true
    }

    /// Wait for the frame `capture_arm` began (the buffer's own end bytes showing the frame's data, not the marker), then switch the write master off. False if it did not come in time.
    fn capture_finish(&self, off: usize, row: usize, lines: usize) -> bool {
        const WM: usize = 0x2200;
        let v = self.vfe0;
        let last = (self.pool + off + row * lines - 1) as *mut u8;
        if SENSOR_LIVE {
            // (the sensor streams all the time; the frame is whole when write master 0 reports its buffer done, status bit 9 as the first real frames showed)
            let done = spin(|| rd(v, 0x6C) & 1 << 9 != 0);
            // (the DMA's last bytes trail the status bit: wait until the buffer's end no longer reads as the marker, at most 40 ms as before)
            let mut waited = 0;
            // SAFETY: inside the buffer.
            while waited < 40_000 && (0..16).all(|i| unsafe { read_volatile(last.sub(i)) } == CAPTURE_MARK[i]) {
                sleep_us(500);
                waited += 500;
            }
            wr(v, WM + 0x08, 1 << 1);
            return done;
        }
        self.tpg_start(lines as u32);
        // SAFETY: as above.
        let done = spin(|| unsafe { read_volatile(last) } == 0xE4);
        sleep_us(5_000);
        wr(v, WM + 0x08, 1 << 1);
        wr(self.csid0, 0x600, 0);
        done
    }

    /// A still picture: the sensor to the 2328x1748 mode with `lines` (as 1280x720 mode lines, which are a little shorter) of exposure and gain code `gain`, a few frames for the sensor to settle,
    /// one frame into the pool at `STILL_OFF`, and the viewfinder mode back with its own exposure `back`. False if the frame did not arrive (the viewfinder is back anyway).
    fn still(&self, lines: u32, gain: u32, back: (u32, u32)) -> bool {
        let s = &CAM_SENSORS[0];
        let set = |lines: u32, gain: u32, frame_min: u32| {
            let frame = (lines + 16).max(frame_min);
            let _ = self.sensor_write(s, 0x0104, 1);
            for (reg, v) in [(0x0340u16, frame >> 8), (0x0341, frame), (0x0202, lines >> 8), (0x0203, lines), (0x0204, gain >> 8), (0x0205, gain)] {
                let _ = self.sensor_write(s, reg, v as u8);
            }
            let _ = self.sensor_write(s, 0x0104, 0);
        };
        let _ = self.sensor_write(s, 0x0100, 0);
        sleep_us(40_000);
        let mut bad = self.sensor_table(s, IMX519_2328X1748) + (self.sensor_write(s, 0x0114, 2) as usize ^ 1) + (self.sensor_write(s, 0x0111, 3) as usize ^ 1);
        // the middle 4608x3456 of the 4656x3496 array, binned to 2304x1728 (see STILL_ROW)
        bad += self.sensor_table(s, &[(0x0344, 0x00), (0x0345, 0x18), (0x0346, 0x00), (0x0347, 0x14), (0x0348, 0x12), (0x0349, 0x17), (0x034A, 0x0D), (0x034B, 0x93), (0x040C, 0x09), (0x040D, 0x00), (0x040E, 0x06), (0x040F, 0xC0), (0x034C, 0x09), (0x034D, 0x00), (0x034E, 0x06), (0x034F, 0xC0)]);
        if bad != 0 {
            println!("[camerad] still: {bad} registers were not acknowledged");
        }
        // (the viewfinder has this mode's line time now: the same number of lines)
        let still_lines = lines.clamp(1, 0xF000);
        set(still_lines, gain.min(960), 0x888);
        if option_env!("FAJITA_CAMERA_BARS").is_some() {
            let _ = self.sensor_write(s, 0x0601, 2); // colour bars: the same in every row, so a row that came in shifted shows
        }
        let _ = self.sensor_write(s, 0x0100, 1);
        sleep_us(250_000); // some frames of this mode (33 ms and longer each) for the exposure to take hold
        let ok = self.capture_at(STILL_OFF, STILL_ROW, STILL_H);
        println!("[camerad] still: {STILL_W}x{STILL_H}, {still_lines} lines, gain code {gain}: {}", if ok { "frame done" } else { "NO frame" });
        // the viewfinder mode again
        let _ = self.sensor_write(s, 0x0100, 0);
        sleep_us(40_000);
        let bad = self.viewfinder_mode(s);
        if bad != 0 {
            println!("[camerad] still: back to the viewfinder mode: {bad} registers were not acknowledged");
        }
        set(back.0.clamp(1, 6000), back.1.min(960), VF_FRAME_MIN);
        let _ = self.sensor_write(s, 0x0100, 1);
        sleep_us(100_000);
        ok
    }

    /// Everything `OPEN` switched on, off again, in the reverse order: the receive chain's clocks, IFE 0's power domain, the PLLs, the CCI's clocks, titan_top, and the GCC branches
    /// (nothing in the camera is touched after its clock is gone: a register read of an unclocked block stops the bus). The sensors are never left on (`camera_sensor_off`), so this is all there is.
    fn camera_off(&self) {
        let _ = ask(SLOT_POWERD, OP_CPU_PERF, 0); // (the cores back to the boot loader's speed)
        let c = self.camcc;
        if c == 0 {
            return;
        }
        let gate = |off: usize| wr(c, off, rd(c, off) & !CBCR_ENABLE);
        // (the root clocks back on the crystal while their branches still run, so the update handshake completes: they must not sit on a PLL that is about to stop,
        // or the next power-up finds branches (cpas_ahb) whose parent is dead and never starts)
        for rcg in [0x6054, 0x9060, 0x900C, 0x9038, 0x5004, 0x4004] {
            let _ = self.rcg_xo(rcg);
        }
        for off in [0x5020, 0x501C, 0x9024, 0x907C, 0x9050, 0x9078] {
            gate(off);
        }
        let g = rd(c, CAMCC_IFE0_GDSCR);
        wr(c, CAMCC_IFE0_GDSCR, g | GDSC_SW_COLLAPSE);
        let ife_off = spin(|| rd(c, CAMCC_IFE0_GDSCR) & GDSC_PWR_ON == 0);
        for base in [PLL0, PLL2, PLL3] {
            wr(c, base, rd(c, base) & !1); // output off
            wr(c, base + 0x2C, 0); // standby
            wr(c, base, rd(c, base) & !(1 << 2)); // reset
        }
        gate(CAMCC_CCI_CBCR);
        for (_, off) in CAMCC_BRANCHES {
            gate(off);
        }
        let g = rd(c, CAMCC_TITAN_GDSCR);
        wr(c, CAMCC_TITAN_GDSCR, g | GDSC_SW_COLLAPSE);
        let titan_off = spin(|| rd(c, CAMCC_TITAN_GDSCR) & GDSC_PWR_ON == 0);
        if self.g0b != 0 {
            gate_gcc(self.g0b);
        }
        println!("[camerad] camera off (IFE 0 domain {}, titan_top {})", if ife_off { "off" } else { "still on" }, if titan_off { "off" } else { "still on" });
    }

    /// The sensor module's numbers for the client that develops the pictures (`camerad_tuning.rs`), into the pool where it reads them.
    fn write_tuning(&self) {
        if self.pool == 0 {
            return;
        }
        for (i, &w) in TUNING.iter().enumerate() {
            // SAFETY: `pool` is the mapped capture pool, POOL_PAGES pages; the block lies between the frame buffers and the still, inside it.
            unsafe { write_volatile((self.pool + TUNING_OFFSET + 4 * i) as *mut u32, w as u32) };
        }
    }

    /// The camera service (`Metallium-camera/CAMERA-SERVICE-DESIGN.md`, the direct variant): programs with `permission = camera` call `EP_CAMERA` (slot `SVC_EP`); one at a time may stream.
    /// The source is CSID 0's test pattern until the sensor link works. Frames are raw packed RAW10, 720x1280 (`900` bytes a row), in buffer `k` of the pool at `k * CAM_BUF_PITCH`; the
    /// client maps the pool read-only. The hardware is brought up at the first `OPEN` (clocks, PLLs, the SMMU entries).
    fn serve(&self) -> ! {
        let mut owner: Option<u64> = None;
        let mut up = false;
        let mut sensor_on = false;
        let mut sets = 0u32;
        let mut last_set = (400u32, 0u32);
        let mut busy = [false; CAM_BUFS];
        let mut seq = 0u64;
        // the buffer whose frame is already being captured (started when the previous frame was handed over, so that it runs while the client develops that one)
        let mut armed: Option<usize> = None;
        let alive = |t: u64| !matches!(sysinfo_at(3, t)[3], 0 | 7);
        println!("[camerad] camera service ready");
        loop {
            // (while the hardware is up the wait for a call is polled: a client that died without CLOSE must not leave the camera on)
            let mut checked = counter_us();
            let m = loop {
                if !up {
                    break recv(CAM_EP);
                }
                if let Some(m) = try_recv(CAM_EP) {
                    break m;
                }
                // (the client's liveness is looked at every 100 ms; the wait itself is a short sleep, so that a call that comes while the camera is up is answered at once, not at the end of a long one)
                if counter_us() - checked >= 100_000 {
                    checked = counter_us();
                    if owner.is_some_and(|o| !alive(o)) {
                        println!("[camerad] the camera's user is gone: closing it");
                        owner = None;
                        busy = [false; CAM_BUFS];
                        armed = None;
                        if sensor_on {
                            self.live_off();
                            sensor_on = false;
                        }
                        self.camera_off();
                        up = false;
                        continue;
                    }
                }
                sleep_us(1_000);
            };
            if !m.is_call {
                continue;
            }
            let (op, a) = (m.w[0] & 0xFF, m.w[1]);
            let r = match op {
                CAM_OPEN => match owner {
                    Some(o) if o != m.sender && alive(o) => [CAM_BUSY, 0, 0],
                    _ => {
                        if !up {
                            // (the GCC camera branches first: the power domains below need their clocks; the probe builds had this from `camera_probe`)
                            self.camera_probe();
                            let mut ok = self.camera_cci();
                            self.camera_plls();
                            ok &= self.camera_csi(true);
                            up = ok && coproc_start(8) == 0;
                            if up {
                                // (the camera's pictures are developed on the CPU: the cores run at their fastest while it is open)
                                let _ = ask(SLOT_POWERD, OP_CPU_PERF, 1);
                            }
                            if up && SENSOR_LIVE {
                                sensor_on = self.live_on();
                                if !sensor_on {
                                    println!("[camerad] the sensor did not come up");
                                    up = false;
                                }
                            }
                            if !up {
                                self.camera_off();
                            }
                        }
                        if up {
                            self.write_tuning();
                            owner = Some(m.sender);
                            busy = [false; CAM_BUFS];
                            armed = None;
                            [0, FRAME_W as u64 | (FRAME_H as u64) << 32, (FRAME_ROW * FRAME_H) as u64 | (CAM_BUFS as u64) << 32]
                        } else {
                            [CAM_HARDWARE, 0, 0]
                        }
                    }
                },
                _ if owner != Some(m.sender) => [CAM_NOT_OPEN, 0, 0],
                CAM_CLOSE => {
                    owner = None;
                    busy = [false; CAM_BUFS];
                    armed = None;
                    // (the hardware goes off with the last user: a viewfinder left in the background must not drain the battery; the next OPEN brings it all up again)
                    if sensor_on {
                        self.live_off();
                        sensor_on = false;
                    }
                    if up {
                        self.camera_off();
                        up = false;
                    }
                    [0, 0, 0]
                }
                CAM_NEXT => {
                    // the frame whose capture was started with the last one, else a buffer picked and started now
                    let free = |busy: &[bool; CAM_BUFS], not: Option<usize>, from: u64| (0..CAM_BUFS).map(|i| (from as usize + i) % CAM_BUFS).find(|&k| !busy[k] && Some(k) != not);
                    let cur = match armed.take() {
                        Some(k) => Some(k),
                        None => free(&busy, None, seq).filter(|&k| self.capture_arm(k * CAM_BUF_PITCH, FRAME_ROW, FRAME_H)),
                    };
                    match cur {
                        None => [CAM_NO_BUFFER, 0, 0],
                        Some(k) => {
                            if self.capture_finish(k * CAM_BUF_PITCH, FRAME_ROW, FRAME_H) {
                                busy[k] = true;
                                seq += 1;
                                // the next frame starts coming in now, while the client works on this one (if a buffer is free: the client holds one at a time)
                                if let Some(n) = free(&busy, Some(k), seq) {
                                    if self.capture_arm(n * CAM_BUF_PITCH, FRAME_ROW, FRAME_H) {
                                        armed = Some(n);
                                    }
                                }
                                [0, k as u64, seq]
                            } else {
                                [CAM_HARDWARE, 0, 0]
                            }
                        }
                    }
                }
                CAM_SET => {
                    if sensor_on {
                        let s = &CAM_SENSORS[0];
                        let (lines, gain) = (a.clamp(1, 6000) as u16, gain_code(m.w[2]) as u16);
                        // the exposure cannot be longer than the frame less a margin of 10 lines (the sensor's rule): in the dark the frame is made longer, so fewer frames a second
                        let frame = (lines + 16).max(VF_FRAME_MIN as u16);
                        if sets == 0 {
                            // (the digital gain registers, as the sensor has them before we write any: the vendor driver names them (digitalGlobalGainAddr and one per colour))
                            println!("[camerad] digital gain registers as found: global {:x?}, 0x0210 {:x?}, 0x0212 {:x?}, 0x0214 {:x?}, 0x0216 {:x?}", self.sensor_read16(s, 0x020E), self.sensor_read16(s, 0x0210), self.sensor_read16(s, 0x0212), self.sensor_read16(s, 0x0214), self.sensor_read16(s, 0x0216));
                            // (and the digital gain is set to 1.0, as the Linux driver does for its default)
                            let _ = self.sensor_write(s, 0x020E, 0x01);
                            let _ = self.sensor_write(s, 0x020F, 0x00);
                            println!("[camerad] digital gain after writing 1.0: {:x?}", self.sensor_read16(s, 0x020E));
                        }
                        let _ = self.sensor_write(s, 0x0104, 1); // hold: the registers take effect together at a frame boundary
                        let _ = self.sensor_write(s, 0x0340, (frame >> 8) as u8);
                        let _ = self.sensor_write(s, 0x0341, frame as u8);
                        for (reg, v) in [(0x0202u16, (lines >> 8) as u8), (0x0203, lines as u8), (0x0204, (gain >> 8) as u8), (0x0205, gain as u8)] {
                            let _ = self.sensor_write(s, reg, v);
                        }
                        let _ = self.sensor_write(s, 0x0104, 0);
                        last_set = (lines as u32, gain as u32);
                        sets += 1;
                        if sets <= 3 || sets % 200 == 0 {
                            println!("[camerad] exposure {lines} lines, gain code {gain}: sensor reads {:x?} {:x?}", self.sensor_read16(s, 0x0202), self.sensor_read16(s, 0x0204));
                        }
                    }
                    [0, 0, 0]
                }
                CAM_FOCUS => {
                    if sensor_on && self.lens(a as u32) {
                        [0, 0, 0]
                    } else {
                        [CAM_HARDWARE, 0, 0]
                    }
                }
                CAM_STILL => {
                    if sensor_on {
                        busy = [false; CAM_BUFS]; // (the viewfinder's frames are not kept across the mode change)
                        if armed.take().is_some() {
                            wr(self.vfe0, 0x2200 + 0x08, 1 << 1); // (the capture in flight is dropped: the write master off)
                        }
                        if self.still(a as u32, gain_code(m.w[2]), last_set) {
                            [0, STILL_W as u64 | (STILL_H as u64) << 32, (STILL_OFF as u64) | (STILL_ROW as u64) << 32]
                        } else {
                            [CAM_HARDWARE, 0, 0]
                        }
                    } else {
                        [CAM_HARDWARE, 0, 0]
                    }
                }
                CAM_RELEASE if (a as usize) < CAM_BUFS => {
                    busy[a as usize] = false;
                    [0, 0, 0]
                }
                _ => [CAM_BAD, 0, 0],
            };
            reply(r);
        }
    }

    /// Camera stage 4 (`CAMERA-DMA-DESIGN.md`): `FRAMES` test-pattern frames of 720x1280 RAW10, each into the next of three buffers in the pool (a ring), every one checked against the pattern and the
    /// bytes between the buffers against the canary; the time of each frame (start of the pattern to the done flag) and of the whole run is printed. The VFE is reset before every frame (stage 3).
    fn camera_vfe_stage4(&self) {
        const WM: usize = 0x2200;
        const FRAMES: usize = 9;
        const LINES: usize = 1280; // the frame size stage 3 verified: other heights (4, 400) came out with stretches of data repeated in the wrong place
        const BUF: usize = 0x12_0000; // 1.125 MiB a buffer; a frame is 1,152,000 bytes
        const BUFS: usize = 3;
        let v = self.vfe0;
        let (pa, pages) = match cap_info(SVC_POOL) {
            (st, pa, pages, _) if st >= 0 && self.pool != 0 => (pa as usize, pages),
            _ => {
                println!("[camerad] stage4: no capture pool");
                return;
            }
        };
        let _ = pages;
        let freq = {
            let f: u64;
            // SAFETY: reads the architectural counter frequency; no side effects.
            unsafe { core::arch::asm!("mrs {}, cntfrq_el0", out(reg) f) };
            f
        };
        let now = || {
            let c: u64;
            // SAFETY: reads the virtual counter; no side effects.
            unsafe { core::arch::asm!("isb", "mrs {}, cntvct_el0", out(reg) c) };
            c
        };
        let byte = |i: usize| -> u8 {
            // SAFETY: `pool` is the mapped capture pool; every index used stays inside it.
            unsafe { read_volatile((self.pool + i) as *const u8) }
        };
        for i in 0..POOL_PAGES * 4096 {
            // SAFETY: as `byte`; the canary fill.
            unsafe { write_volatile((self.pool + i) as *mut u8, CANARY) };
        }
        let frame = 900 * LINES;
        let (mut bad_frames, mut timeouts, mut worst) = (0usize, 0usize, 0u64);
        let t_all = now();
        for n in 0..FRAMES {
            let off = (n % BUFS) * BUF;
            for i in 0..frame {
                // SAFETY: inside the pool (BUFS * BUF <= its size); refill so this frame is read on its own.
                unsafe { write_volatile((self.pool + off + i) as *mut u8, CANARY) };
            }
            if !self.vfe_reset_program((pa + off) as u32, LINES as u32) {
                println!("[camerad] stage4: frame {n}: the VFE did not reset: stopping");
                return;
            }
            self.csid0_on();
            // as stage 3 did before its frames that worked: every VFE and bus interrupt unmasked (the write master stalls without the bus ones), all cleared
            wr(v, 0x5C, !0);
            wr(v, 0x60, !0);
            wr(v, 0x64, !0);
            wr(v, 0x68, !0);
            wr(v, 0x58, 1);
            wr(v, 0x2044, !0);
            wr(v, 0x2048, !0);
            wr(v, 0x204C, !0);
            wr(v, 0x2050, !0);
            wr(v, 0x2068, 1);
            wr(v, WM + 0x08, 1 | 1 << 1);
            wr(v, 0x4AC, 1 << 1);
            sleep_us(1_000);
            let t0 = now();
            self.tpg_start(LINES as u32);
            // the VFE's ping-pong flag fires as soon as the write master is armed, before any pixel: done is when the frame's last byte (a 0xE4 low-bits byte, never the canary) has arrived
            let done = spin(|| byte(off + frame - 1) == 0xE4);
            let dt = now() - t0;
            sleep_us(5_000);
            wr(v, WM + 0x08, 1 << 1);
            wr(self.csid0, 0x600, 0);
            if !done {
                timeouts += 1;
            }
            worst = worst.max(dt);
            if n == 0 {
                let (mut ch, mut last) = (0usize, 0usize);
                for i in 0..frame {
                    if byte(off + i) != CANARY {
                        ch += 1;
                        last = i;
                    }
                }
                let mut head = [0u8; 24];
                for (k, b) in head.iter_mut().enumerate() {
                    *b = byte(off + k);
                }
                let mut tail = [0u8; 24];
                for (k, b) in tail.iter_mut().enumerate() {
                    *b = byte(off + last.saturating_sub(23) + k);
                }
                println!("[camerad] stage4: frame 0: {ch} bytes written, last at {last:#x} (line {}), head {head:02x?}, around the end {tail:02x?}, VFE status 0 {:#x} 1 {:#x}, bus {:#x} {:#x}, WM {:#x} {:#x}, CSID RDI {:#x} RX {:#x}", last / 900, rd(v, 0x6C), rd(v, 0x70), rd(v, 0x205C), rd(v, 0x2060), rd(v, WM), rd(v, WM + 4), rd(self.csid0, 0x40), rd(self.csid0, CSID_RX_IRQ_STATUS));
            }
            if n == 0 {
                let mut first = None;
                'scan: for line in 0..LINES {
                    for g in 0..180usize {
                        let at = off + line * 900 + g * 5;
                        let want = ((180 * line + g) & 0xFF) as u8;
                        for k in 0..5 {
                            if byte(at + k) != if k < 4 { want } else { 0xE4 } {
                                first = Some((line, g, k));
                                break 'scan;
                            }
                        }
                    }
                }
                if let Some((line, g, k)) = first {
                    let at = off + line * 900 + g * 5;
                    let mut w = [0u8; 40];
                    for (i, b) in w.iter_mut().enumerate() {
                        *b = byte(at + i - 10 * (at >= off + 10) as usize);
                    }
                    println!("[camerad] stage4: first wrong byte: line {line} group {g} byte {k} (wanted {:#x}); the 40 bytes from 10 before: {w:02x?}", (180 * line + g) & 0xFF);
                }
            }
            let mut wrong = 0usize;
            for line in 0..LINES {
                for g in 0..180usize {
                    let at = off + line * 900 + g * 5;
                    let want = ((180 * line + g) & 0xFF) as u8;
                    for k in 0..5 {
                        if byte(at + k) != if k < 4 { want } else { 0xE4 } {
                            wrong += 1;
                        }
                    }
                }
            }
            let mut stray = 0usize;
            for i in (off + frame)..(off + BUF) {
                if byte(i) != CANARY {
                    stray += 1;
                }
            }
            if wrong != 0 || stray != 0 || !done {
                bad_frames += 1;
            }
            println!("[camerad] stage4: frame {n} (buffer {}): {} in {} us, {wrong} wrong bytes, {stray} bytes written past the frame", n % BUFS, if done { "done" } else { "TIMED OUT" }, dt * 1_000_000 / freq, );
        }
        let total = now() - t_all;
        let tail = (BUFS * BUF..POOL_PAGES * 4096).filter(|&i| byte(i) != CANARY).count();
        println!("[camerad] stage4: {FRAMES} frames, {bad_frames} bad, {timeouts} timed out, slowest {} us, whole run {} ms (with the checks), {tail} bytes changed beyond the three buffers", worst * 1_000_000 / freq, total * 1000 / freq);
    }

    /// Camera stage 3 (`CAMERA-DMA-DESIGN.md`): one test-pattern frame from CSID 0 through RDI 0 into the pool. Phase A runs the frame with the write master **disabled** and reads back whether
    /// the pool address was latched (IMAGE_ADDR); the write master is enabled only if it was. Then the frame is written, the pool is scanned (what was written, and that everything beyond the
    /// frame is still canary), and the write master is switched off again.
    fn camera_vfe_stage3(&self) {
        const WM: usize = 0x2200;
        let v = self.vfe0;
        let Some(pa) = self.camera_vfe_stage2() else { return };
        self.csid0_on();
        // phase A: a frame with the write master off
        wr(v, 0x5C, 1 << 31 | 1 << 5);
        wr(v, 0x4AC, 1 << 1);
        self.tpg_start(1280);
        let latched = spin(|| rd(v, 0x6C) & 1 << 5 != 0) ;
        sleep_us(50_000);
        let addr = rd(v, WM + 0x14);
        println!("[camerad] stage3: phase A (write master off): register update {}, IMAGE_ADDR {addr:#x} (pool {pa:#x}), status0 {:#x}, CSID RDI 0 {:#x}", if latched { "seen" } else { "NOT seen" }, rd(v, 0x6C), rd(self.csid0, 0x40));
        // which of the write master's registers read back what is written? (write master off; IMAGE_ADDR_OFFSET and HEADER_ADDR are not used by a plain RDI write)
        let dump = |tag: &str| {
            let mut w = [0u32; 28];
            for (i, x) in w.iter_mut().enumerate() {
                *x = rd(v, WM + 4 * i);
            }
            println!("[camerad] stage3: WM 0 registers {tag}: {w:x?}");
        };
        dump("after the frame");
        wr(v, WM + 0x18, 0x1234_5000);
        wr(v, WM + 0x0C, 0x1234_6000);
        wr(v, WM + 0x14, pa as u32);
        println!("[camerad] stage3: wrote IMAGE_ADDR_OFFSET 0x12345000, HEADER_ADDR 0x12346000, IMAGE_ADDR {pa:#x}; read back {:#x} {:#x} {:#x}", rd(v, WM + 0x18), rd(v, WM + 0x0C), rd(v, WM + 0x14));
        wr(v, WM + 0x18, 0);
        wr(v, WM + 0x0C, 0);
        wr(self.csid0, 0x600, 0);
        println!("[camerad] stage3: IMAGE_ADDR cannot be read back (0): a 4-line frame is run first, a full one only if that lands in the pool and nowhere else");
        let bytes = POOL_PAGES * 4096;
        let byte = |i: usize| -> u8 {
            // SAFETY: `pool` is the mapped capture pool, `bytes` long; the index stays inside it.
            unsafe { read_volatile((self.pool + i) as *const u8) }
        };
        for lines in [4usize, 1280] {
            let frame = 900 * lines; // bytes
            for i in 0..bytes {
                // SAFETY: as `byte`: inside the mapped pool; refills the canary so this run is read on its own.
                unsafe { write_volatile((self.pool + i) as *mut u8, CANARY) };
            }
            if self.camera_vfe_stage2().is_none() {
                println!("[camerad] stage3: the VFE did not reset: stopping");
                return;
            }
            self.csid0_on();
            wr(v, 0x5C, !0);
            wr(v, 0x60, !0);
            wr(v, 0x64, !0);
            wr(v, 0x68, !0);
            wr(v, 0x58, 1);
            wr(v, 0x2044, !0);
            wr(v, 0x2048, !0);
            wr(v, 0x204C, !0);
            wr(v, 0x2050, !0);
            wr(v, 0x2068, 1);
            wr(v, WM + 0x20, lines as u32); // buffer height
            wr(v, WM + 0x14, pa as u32);
            wr(v, WM + 0x58, frame as u32); // frame increment
            wr(v, WM + 0x08, 1 | 1 << 1); // enable
            wr(v, 0x4AC, 1 << 1);
            sleep_us(2_000);
            self.tpg_start(lines as u32);
            let done = spin(|| rd(v, 0x6C) & (1 << 8 | 1 << 9) != 0); // image master ping-pong done (seen as bit 9 for write master 0 in the first runs)
            sleep_us(30_000);
            let (b0, b1, st0, st1) = (rd(v, 0x205C), rd(v, 0x2060), rd(v, 0x6C), rd(v, 0x70));
            println!("[camerad] stage3: {lines} lines: bus status 2 {:#x}, violation {:#x}, WM status0/1 {:#x} {:#x}", rd(v, 0x2064), rd(v, 0x7C), rd(v, WM), rd(v, WM + 4));
            wr(v, WM + 0x08, 1 << 1); // off again, whatever happened
            wr(self.csid0, 0x600, 0);
            println!("[camerad] stage3: {lines} lines: write master {} (bus status 0 {b0:#x} 1 {b1:#x}, VFE status 0 {st0:#x} 1 {st1:#x}, WM status {:#x} {:#x}), CSID RDI 0 {:#x}", if done { "finished" } else { "timed out" }, rd(v, WM), rd(v, WM + 4), rd(self.csid0, 0x40));
            wr(v, 0x2050, !0);
            wr(v, 0x2068, 1);
            let (mut first, mut last, mut changed, mut outside) = (usize::MAX, 0usize, 0usize, 0usize);
            for i in 0..bytes {
                if byte(i) != CANARY {
                    if first == usize::MAX {
                        first = i;
                    }
                    last = i;
                    changed += 1;
                    if i >= frame {
                        outside += 1;
                    }
                }
            }
            println!("[camerad] stage3: {lines} lines: {changed} bytes differ from the canary, first at {first:#x}, last at {last:#x}, {outside} beyond the frame's {frame:#x} bytes");
            let mut head = [0u8; 48];
            for (k, b) in head.iter_mut().enumerate() {
                *b = byte(k);
            }
            println!("[camerad] stage3: {lines} lines: first 48 bytes {head:02x?}");
            for line in [0usize, 1, 2, lines / 2, lines - 1] {
                let mut row = [0u8; 16];
                for (k, b) in row.iter_mut().enumerate() {
                    *b = byte(line * 900 + k);
                }
                println!("[camerad] stage3: line {line}: {row:02x?}");
            }
            // the test pattern as RAW10 packed: four bytes of the pixel values' top bits (the same for four pixels, +1 a group), then the low bits (0xe4); the count carries on from line to line (180 groups a line)
            let mut wrong = 0usize;
            for line in 0..lines {
                for g in 0..180usize {
                    let at = line * 900 + g * 5;
                    let want = ((180 * line + g) & 0xFF) as u8;
                    for k in 0..5 {
                        if byte(at + k) != if k < 4 { want } else { 0xE4 } {
                            wrong += 1;
                        }
                    }
                }
            }
            println!("[camerad] stage3: {lines} lines: {wrong} of {frame} bytes differ from the expected packed RAW10 test pattern");
            if changed == 0 || first != 0 || outside != 0 {
                println!("[camerad] stage3: the {lines}-line frame did not land cleanly in the pool: stopping");
                return;
            }
        }
        println!("[camerad] stage3: both frames landed in the pool and nowhere else");
    }

    /// The first real frames (`FAJITA_CAMERA_PROBE=real`, with `FAJITA_CAMERA_CPHY=1 FAJITA_CAMERA_LANES=3`): the sensor on (1280x720, its own colour bars), the C-PHY link, CSID 0 and RDI 0, the VFE's write
    /// master 0 for 720 lines of 1600 bytes (1280 pixels of packed RAW10) into the pool; one frame per settle count, then what landed is looked at.
    fn camera_real(&self) {
        const WM: usize = 0x2200;
        let s = &CAM_SENSORS[0];
        let v = self.vfe0;
        let (st, pa, _, _) = cap_info(SVC_POOL);
        if self.csid0 == 0 || self.csiphy0 == 0 || !self.power_ok(s) || st < 0 || self.pool == 0 {
            println!("[camerad] real: windows or pool missing");
            return;
        }
        println!("[camerad] real: PHY supplies on: {:?}", ask(SLOT_POWERD, OP_CAMERA_RAIL, 2));
        self.camera_sensor_on(s, true);
        if self.sensor_read16(s, 0x0016) != Some(0x0519) {
            println!("[camerad] real: no IMX519");
            return;
        }
        let bad = self.sensor_table(s, IMX519_COMMON) + self.sensor_table(s, IMX519_1280X720) + (self.sensor_write(s, 0x0114, 2) as usize ^ 1) + (self.sensor_write(s, 0x0111, 3) as usize ^ 1);
        println!("[camerad] real: {bad} sensor registers were not acknowledged");
        let _ = self.sensor_write(s, 0x0601, 2); // colour bars (TEST_PATTERN_MODE is 16 bits wide at 0x0600)
        let _ = self.sensor_write(s, 0x0100, 1); // stream on
        sleep_us(100_000);
        let (w, lines, row) = (1280usize, 720usize, 1600usize);
        let frame = row * lines;
        let byte = |i: usize| -> u8 {
            // SAFETY: `pool` is the mapped capture pool; the index stays inside the frame.
            unsafe { read_volatile((self.pool + i) as *const u8) }
        };
        for settle in [16u32] {
            for i in 0..frame {
                // SAFETY: inside the mapped pool (4 MiB, the frame is 1.1 MB).
                unsafe { write_volatile((self.pool + i) as *mut u8, CANARY) };
            }
            self.csiphy0_on(Some(settle));
            if !self.vfe_reset_program(pa as u32, lines as u32) {
                println!("[camerad] real: the VFE did not reset");
                break;
            }
            wr(v, WM + 0x1C, row as u32);
            wr(v, WM + 0x28, row as u32);
            wr(v, WM + 0x58, frame as u32);
            self.csid0_on();
            // the receiver's picture size for RDI 0 is the frame the sensor sends (RAW10: 1280 pixels a line)
            for (reg, val) in [(0x5C, !0u32), (0x60, !0), (0x64, !0), (0x68, !0)] {
                wr(v, reg, val);
            }
            wr(v, 0x58, 1);
            for reg in [0x2044, 0x2048, 0x204C, 0x2050] {
                wr(v, reg, !0);
            }
            wr(v, 0x2068, 1);
            wr(v, WM + 0x08, 1 | 1 << 1);
            wr(v, 0x4AC, 1 << 1);
            let _ = rd(self.csid0, CSID_RX_IRQ_STATUS);
            let a0 = rd(self.csid0, CSID_RX_IRQ_STATUS);
            wr(self.csid0, CSID_RX_IRQ_CLEAR, a0);
            wr(self.csid0, CSID_IRQ_CMD, 1);
            sleep_us(150_000);
            let (a, b) = (rd(self.csid0, CSID_RX_IRQ_STATUS), rd(self.csid0, 0x40));
            let (b0, st0, st1) = (rd(v, 0x205C), rd(v, 0x6C), rd(v, 0x70));
            wr(v, WM + 0x08, 1 << 1);
            let (mut changed, mut first, mut last) = (0usize, usize::MAX, 0usize);
            for i in 0..frame {
                if byte(i) != CANARY {
                    changed += 1;
                    if first == usize::MAX {
                        first = i;
                    }
                    last = i;
                }
            }
            println!("[camerad] real: settle {settle}: CSID RX {a:#x} RDI {b:#x}, bus {b0:#x}, VFE {st0:#x} {st1:#x}: {changed} of {frame} bytes written, first {first:#x} last {last:#x}");
            if changed > 0 {
                // where a row's pixels change (the 8-bit top part of every pixel: bytes 0..3 of each 5): (pixel, value) runs of rows 0 and 1
                for line in [0usize, 1, 2, 3] {
                    let mut runs = [(0usize, 0u8); 24];
                    let (mut n, mut prev) = (0usize, 0x100u32);
                    for px in 0..1280usize {
                        let val = byte(line * row + px / 4 * 5 + px % 4);
                        if val as u32 != prev && n < 24 {
                            runs[n] = (px, val);
                            n += 1;
                            prev = val as u32;
                        }
                    }
                    println!("[camerad] real: row {line} runs (pixel, top byte): {:?}", &runs[..n]);
                }
                let mut head = [0u8; 32];
                for (k, x) in head.iter_mut().enumerate() {
                    *x = byte(k);
                }
                println!("[camerad] real: settle {settle}: first 32 bytes {head:02x?}");
                for line in [0usize, 1, 100, 360, lines - 1] {
                    let mut r = [0u8; 20];
                    for (k, x) in r.iter_mut().enumerate() {
                        *x = byte(line * row + k * 80);
                    }
                    println!("[camerad] real: line {line} every 40th byte {r:02x?}");
                }
            }
        }
        let _ = self.sensor_write(s, 0x0100, 0);
        let _ = w;
        println!("[camerad] real: done");
    }

    /// The link test: rear 0 powered, programmed for 1280x720 with the colour-bar pattern, streaming for 300 ms; the CSID's raw status registers are read and cleared along the way.
    fn camera_link(&self) {
        let s = &CAM_SENSORS[0];
        if self.csid0 == 0 || self.csiphy0 == 0 || !self.power_ok(s) {
            println!("[camerad] link: windows missing");
            return;
        }
        println!("[camerad] link: PHY supplies on: {:?}", ask(SLOT_POWERD, OP_CAMERA_RAIL, 2));
        self.camera_sensor_on(s, true);
        let id = self.sensor_read16(s, 0x0016);
        println!("[camerad] link: sensor model id {id:x?}");
        if id == Some(0x0519) {
            self.csiphy0_on(None);
            self.csid0_on();
            let mut bad = self.sensor_table(s, IMX519_COMMON) + self.sensor_table(s, IMX519_1280X720);
            if LINK_LANES >= 3 {
                // CSI_LANE_MODE: four lanes (3), or three (2: what the vendor's mode table writes for this sensor, with its laneAssign 0x210)
                bad += self.sensor_write(s, 0x0114, if LINK_LANES == 3 { 2 } else { 3 }) as usize ^ 1;
                if LINK_CPHY {
                    bad += self.sensor_write(s, 0x0111, 3) as usize ^ 1; // C-PHY (the vendor tables)
                }
            }
            println!("[camerad] link: {bad} sensor registers were not acknowledged");
            let phy_status = |this: &Self| {
                let mut v = [0u32; 11];
                for (i, x) in v.iter_mut().enumerate() {
                    *x = rd(this.csiphy0, CSIPHY_COMMON + 0xB0 + 4 * i);
                }
                v
            };
            println!("[camerad] link: PHY status before streaming {:x?}, sensor 0x0114 {:x?} 0x0808 {:x?} 0x0136 {:x?}", phy_status(self), self.sensor_read16(s, 0x0114), self.sensor_read16(s, 0x0808), self.sensor_read16(s, 0x0136));
            if let Some(div) = option_env!("FAJITA_CAMERA_SLOW") {
                // slow the output PLL (0x030E/0x030F, 0x0110 in the tables) and the requested bit rate (0x0820..0x0821) by `div`
                let div: u32 = div.parse().unwrap_or(1);
                let (pll, rate) = (0x0110 / div, 0x0A20 / div);
                for (r, v) in [(0x030E, (pll >> 8) as u8), (0x030F, pll as u8), (0x0820, (rate >> 8) as u8), (0x0821, rate as u8)] {
                    let _ = self.sensor_write(s, r, v);
                }
                println!("[camerad] link: sensor output slowed by {div}: PLL {pll:#x}, rate {rate:#x}");
            }
            let _ = self.sensor_write(s, 0x0600, 2); // test pattern: colour bars
            let _ = self.sensor_write(s, 0x0100, 1); // stream on
            let (mut rx, mut rdi, mut top) = (0u32, 0u32, 0u32);
            // sweep the settle count while watching the PHY's own status (cleared as Linux's `csiphy_isr` does, then read again 20 ms later)
            for settle in (0..64u32).step_by(2) {
                self.csiphy0_on(Some(settle));
                for i in 0..11 {
                    wr(self.csiphy0, CSIPHY_COMMON + 4 * (22 + i), rd(self.csiphy0, CSIPHY_COMMON + 0xB0 + 4 * i));
                }
                wr(self.csiphy0, CSIPHY_COMMON + 4 * 10, 1);
                wr(self.csiphy0, CSIPHY_COMMON + 4 * 10, 0);
                for i in 22..33 {
                    wr(self.csiphy0, CSIPHY_COMMON + 4 * i, 0);
                }
                sleep_us(20_000);
                let st = phy_status(self);
                let (a, b) = (rd(self.csid0, CSID_RX_IRQ_STATUS), rd(self.csid0, 0x40));
                wr(self.csid0, CSID_RX_IRQ_CLEAR, a);
                wr(self.csid0, 0x48, b);
                wr(self.csid0, CSID_IRQ_CMD, 1);
                println!("[camerad] link: settle {settle}: PHY {st:x?} CSID RX {a:#x} RDI {b:#x}");
                rx |= a;
                rdi |= b;
            }
            println!("[camerad] link: PHY readback ctl5 {:#x} ctl6 {:#x} ctl7 {:#x} 0x410 {:#x} 0x438 {:#x} 0x604 {:#x} 0x700 {:#x} 0x704 {:#x} version {:#x}", rd(self.csiphy0, CSIPHY_COMMON + 20), rd(self.csiphy0, CSIPHY_COMMON + 24), rd(self.csiphy0, CSIPHY_COMMON + 28), rd(self.csiphy0, 0x410), rd(self.csiphy0, 0x438), rd(self.csiphy0, 0x604), rd(self.csiphy0, 0x700), rd(self.csiphy0, 0x704), rd(self.csiphy0, 0));
            let mut ph = [0u32; 11];
            for (i, v) in ph.iter_mut().enumerate() {
                *v = rd(self.csiphy0, CSIPHY_COMMON + 0xB0 + 4 * i);
            }
            println!("[camerad] link: CSI PHY 0 status {ph:x?}");
            println!("[camerad] link: CSID 0 cfg {:#x} {:#x} rdi cfg {:#x} ctrl {:#x}, camcc csi0 CBCRs ife_0_csid {:#x} cphy_rx {:#x} csiphy0 {:#x}", rd(self.csid0, CSID_RX_CFG0), rd(self.csid0, CSID_RX_CFG1), rd(self.csid0, csid_rdi_cfg0(0)), rd(self.csid0, csid_rdi_cfg0(0) + 8), rd(self.camcc, 0x9050), rd(self.camcc, 0x9078), rd(self.camcc, 0x5020));
            println!("[camerad] link: CSID 0 status seen while streaming: RX {rx:#x}, RDI 0 {rdi:#x}, top {top:#x}");
            let fc: [Option<u16>; 3] = [self.sensor_read16(s, 0x0004), self.sensor_read16(s, 0x0100), self.sensor_read16(s, 0x0005)];
            println!("[camerad] link: sensor registers 0x0004 {:x?} 0x0100 {:x?} 0x0005 (frame counter, high byte) {:x?}", fc[0], fc[1], fc[2]);
            let _ = self.sensor_write(s, 0x0100, 0); // stream off
            wr(self.csid0, csid_rdi_cfg0(0), 0);
            wr(self.csiphy0, CSIPHY_COMMON + 4 * 5, 0);
            wr(self.csiphy0, CSIPHY_COMMON + 4 * 6, 0);
        }
        self.camera_sensor_off(s);
        let _ = ask(SLOT_POWERD, OP_CAMERA_RAIL, 3);
    }
}

pub fn camerad() -> ! {
    println!("[camerad] service starting");
    let map = |slot: u64, at: usize| if cap_info(slot).0 >= 0 && mem_map(slot, at, true) == 0 { va(at) } else { 0 };
    let c = Cam {
        camcc: map(SVC_CAMCC, CAMCC_VA),
        g0b: map(SVC_GCC_G0B, GCC_G0B_VA),
        cci: map(SVC_CCI, CCI_VA),
        pins_cam: map(SVC_PINS_CAM, PINS_CAM_VA),
        pins_came: map(SVC_PINS_CAME, PINS_CAME_VA),
        pin_cam1: core::array::from_fn(|i| map(SVC_PIN_CAM1[i], if i < 5 { PIN_CAM1_VA + 0x10000 * i } else { PIN_LENS_VA })),
        csid0: map(SVC_CSID0, CSID0_VA),
        csiphy0: map(SVC_CSIPHY0, CSIPHY0_VA),
        csiphy_n: [map(SVC_CSIPHY_N, CSIPHY_N_VA), map(SVC_CSIPHY_N + 1, CSIPHY_N_VA + 0x1_0000), map(SVC_CSIPHY_N + 2, CSIPHY_N_VA + 0x2_0000)],
        vfe0: map(SVC_VFE0, VFE0_VA),
        pool: map(SVC_POOL, POOL_VA),
    };
    // (debug builds only; see the module comment)
    if let Some(mode) = option_env!("FAJITA_CAMERA_PROBE") {
        c.camera_probe();
        if matches!(mode, "cci" | "sensor") {
            c.camera_cci();
        }
        if matches!(mode, "csi") {
            c.camera_cci();
            c.camera_csi(false);
        }
        if mode == "smmu" {
            // stage 0 of CAMERA-DMA-DESIGN.md: the kernel prints what the apps SMMU does with the camera's streams; nothing is written
            sleep_us(8_000_000); // let the host open the log port first
            println!("[camerad] smmu: report (COPROC_START 7): {}", coproc_start(7));
            if option_env!("FAJITA_CAMERA_SMMU_SETUP").is_some() {
                println!("[camerad] smmu: setup (COPROC_START 8): {}", coproc_start(8));
                println!("[camerad] smmu: report after setup (COPROC_START 7): {}", coproc_start(7));
            }
        }
        if mode == "phys" {
            sleep_us(8_000_000); // let the host open the log port first
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
            if c.cci_init() {
                c.camera_phy_search();
            }
        }
        if mode == "vfe" {
            // stage 2 of CAMERA-DMA-DESIGN.md: needs the VFE's clocks, the SMMU entries, and the pool; the write master is programmed but not enabled
            sleep_us(8_000_000); // let the host open the log port first
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
            println!("[camerad] vfe: SMMU setup (COPROC_START 8): {}", coproc_start(8));
            if option_env!("FAJITA_CAMERA_FRAMES").is_some() {
                c.camera_vfe_stage4();
            } else if option_env!("FAJITA_CAMERA_CAPTURE").is_some() {
                c.camera_vfe_stage3();
            } else {
                let _ = c.camera_vfe_stage2();
            }
        }
        if mode == "real" {
            sleep_us(8_000_000); // let the host open the log port first
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
            println!("[camerad] real: SMMU setup (COPROC_START 8): {}", coproc_start(8));
            if c.cci_init() {
                c.camera_real();
            }
        }
        if mode == "tpg" {
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
            c.camera_tpg();
        }
        if mode == "link" {
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
            if c.cci_init() {
                c.camera_link();
            }
        }
        if mode == "pll" {
            c.camera_cci();
            c.camera_plls();
            c.camera_csi(true);
        }
        if mode == "sensor" {
            c.camera_sensors();
        }
    }
    if option_env!("FAJITA_CAMERA_PROBE").is_none() {
        c.serve();
    }
    loop {
        sleep(60_000);
    }
}

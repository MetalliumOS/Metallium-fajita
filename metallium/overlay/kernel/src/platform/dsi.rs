// SPDX-License-Identifier: GPL-2.0-only
//! The display's DSI host (survey): the 6T's panel hangs off DSI controller 0 (0x0AE9_4000, 0x400 bytes of registers in the phone's tree:
//! `qcom,mdss_dsi_ctrl0@ae94000`); the boot firmware leaves it running, and the display driver only changes where the display processor reads
//! from. Registers (names and offsets) from Linux's `drivers/gpu/drm/msm/registers/display/dsi.xml`. Nothing is written here: with
//! `FAJITA_DSI_SURVEY=1` the first 0x200 bytes are printed once, 16 bytes a line, a line announcing it before the first read (a controller whose
//! clock is off would hang the bus, so the log shows where a hang stopped).
use core::ptr::read_volatile;

const DSI0: usize = 0x0AE9_4000;

fn r(off: usize) -> u32 {
    // SAFETY: a register of DSI controller 0, in the low device block `map_devices` maps; aligned volatile read (the controller is clocked: the boot
    // firmware's display is on).
    unsafe { read_volatile((DSI0 + off) as *const u32) }
}

pub fn survey() {
    crate::kprintln!("[dsi] reading DSI controller 0 (read only)");
    let v = r(0x1F0);
    crate::kprintln!("[dsi] VERSION {v:#010x}, CTRL {:#010x}, STATUS0 {:#010x}, CLK_CTRL {:#010x}, CLK_STATUS {:#010x}", r(0x00), r(0x04), r(0x118), r(0x11C));
    for line in 0..0x200 / 16 {
        let o = line * 16;
        crate::kprintln!("[dsi] {o:03x}: {:08x} {:08x} {:08x} {:08x}", r(o), r(o + 4), r(o + 8), r(o + 12));
    }
}

// SPDX-License-Identifier: GPL-2.0-only
//! The 6T's USB-C port as a USB **host**, so a keyboard on an OTG adapter can type into Metallium-OS.
//!
//! The SDM845's primary USB controller is a Synopsys DWC3 (0x0A60_0000) in a Qualcomm wrapper (0x0A6F_8800). In host mode a DWC3 is a standard
//! xHCI controller from its first register, so the general tree's xHCI driver (`user/src/xhci.rs`, run by the input task, role 14) drives it
//! unchanged: this file only makes it reachable and switches it from device to host mode, then hands the kernel objects the registry expects
//! (`OBJ_USB_MMIO`, `OBJ_USB_DMA`, `OBJ_USB_PCICFG`, `IRQ_USB`).
//!
//! Bring-up, in order (stopping at the first thing that is not as expected, so a surprise leaves the port alone):
//! 1. the USB30_PRIM power domain (GDSC at GCC + 0xF004) on, and the controller's clocks (GCC branch registers, `gcc-sdm845.c`) on;
//! 2. the DWC3's id register (GSNPSID, 0xC120) must read "U3";
//! 3. stop the device-mode controller ABL left running for fastboot (DCTL.RunStop = 0, wait for DSTS.DevCtrlHlt), soft-reset the core;
//! 4. GCTL.PrtCapDir = host; clear the wrapper's "VBUS valid" overrides that device mode uses (`dwc3-qcom.c`).
//!
//! Not done here, and what can still keep a keyboard from working (see PORT-PLAN.md): the phone does not power the port (VBUS: the PMI8998's OTG
//! boost is not switched on), so the keyboard needs an OTG adapter or hub with its own power; the USB 2 PHY (QUSB2) is used as ABL left it; and
//! the controller's DMA passes the SMMU (stream 0x740), whose state ABL leaves is only *reported* (`smmu_report`), not changed.
use core::ptr::{read_volatile, write_volatile};

pub(super) const GCC: usize = 0x0010_0000;
const USB30_PRIM_GDSCR: usize = 0xF004;
/// (name, branch register): master, sleep, mock UTMI, NoC AXI, aggregate AXI, PHY config AHB.
const CLOCKS: [(&str, usize); 6] = [
    ("usb30_prim_master", 0xF00C),
    ("usb30_prim_sleep", 0xF010),
    ("usb30_prim_mock_utmi", 0xF014),
    ("cfg_noc_usb3_prim_axi", 0x502C),
    ("aggre_usb3_prim_axi", 0x8201C),
    ("usb_phy_cfg_ahb2phy", 0x6A004),
];
const CBCR_ENABLE: u32 = 1 << 0;
const CBCR_OFF: u32 = 1 << 31;
const GDSC_SW_COLLAPSE: u32 = 1 << 0;
const GDSC_PWR_ON: u32 = 1 << 31;

/// The DWC3 core: xHCI registers from 0, the DWC3 global and device registers from 0xC100. 0xCD00 bytes: 13 pages.
pub const DWC3: usize = 0x0A60_0000;
pub const DWC3_PAGES: usize = 13;
const GSNPSID: usize = 0xC120;
pub(super) const GCTL: usize = 0xC110;
pub(super) const DCTL: usize = 0xC704;
pub(super) const DSTS: usize = 0xC70C;
pub(super) const DCTL_RUN_STOP: u32 = 1 << 31;
pub(super) const DCTL_CSFTRST: u32 = 1 << 30;
pub(super) const DSTS_DEVCTRLHLT: u32 = 1 << 22;
pub(super) const GCTL_PRTCAPDIR_MASK: u32 = 3 << 12;
const GCTL_PRTCAP_HOST: u32 = 1 << 12;
/// The Qualcomm wrapper ("QSCRATCH"): the VBUS-valid overrides device mode sets.
pub(super) const QSCRATCH: usize = 0x0A6F_8800;
pub(super) const HS_PHY_CTRL: usize = 0x10;
pub(super) const SS_PHY_CTRL: usize = 0x30;
pub(super) const UTMI_OTG_VBUS_VALID: u32 = 1 << 20;
pub(super) const SW_SESSVLD_SEL: u32 = 1 << 28;
pub(super) const LANE0_PWR_PRESENT: u32 = 1 << 24;
/// The controller's interrupt: SPI 133 (the DWC3 core's line).
pub const IRQ_ID: u32 = 32 + 133;

pub(super) fn r(pa: usize) -> u32 {
    // SAFETY: callers pass a register of the GCC, the DWC3 or its wrapper, all in the device block `map_devices` maps; the DWC3's are read only
    // after its power domain and clocks are on (`prepare`). Aligned volatile read.
    unsafe { read_volatile(pa as *const u32) }
}

pub(super) fn w(pa: usize, v: u32) {
    // SAFETY: as `r`, for a write.
    unsafe { write_volatile(pa as *mut u32, v) }
}

pub(super) fn wait(mut done: impl FnMut() -> bool) -> bool {
    (0..2_000_000).any(|_| done())
}

/// Power and clock the controller and check that a DWC3 answers; returns its id register. (Shared by host mode here and the device mode in `usbdev.rs`.)
pub(super) fn power_on() -> Result<u32, &'static str> {
    let g = r(GCC + USB30_PRIM_GDSCR);
    if g & GDSC_PWR_ON == 0 {
        w(GCC + USB30_PRIM_GDSCR, g & !GDSC_SW_COLLAPSE);
        if !wait(|| r(GCC + USB30_PRIM_GDSCR) & GDSC_PWR_ON != 0) {
            return Err("the USB30_PRIM power domain did not come on");
        }
        crate::kprintln!("[usb] USB30_PRIM power domain switched on");
    }
    for (name, off) in CLOCKS {
        let c = r(GCC + off);
        if c & CBCR_OFF != 0 {
            w(GCC + off, c | CBCR_ENABLE);
            if !wait(|| r(GCC + off) & CBCR_OFF == 0) {
                crate::kprintln!("[usb] clock {name} did not start");
                return Err("a controller clock did not start");
            }
        }
    }
    let id = r(DWC3 + GSNPSID);
    if id >> 16 != 0x5533 {
        crate::kprintln!("[usb] GSNPSID reads {id:#x}");
        return Err("no DWC3 answers at 0x0A60_0000");
    }
    Ok(id)
}

/// Power and clock the controller and make it a host. `Err` says which step failed (nothing after it was touched).
pub fn prepare() -> Result<u32, &'static str> {
    let id = power_on()?;
    // device mode off (ABL's fastboot gadget), then a core soft reset, then host mode
    if r(DWC3 + DCTL) & DCTL_RUN_STOP != 0 {
        w(DWC3 + DCTL, r(DWC3 + DCTL) & !DCTL_RUN_STOP);
        if !wait(|| r(DWC3 + DSTS) & DSTS_DEVCTRLHLT != 0) {
            return Err("the device-mode controller did not halt");
        }
    }
    w(DWC3 + DCTL, DCTL_CSFTRST);
    if !wait(|| r(DWC3 + DCTL) & DCTL_CSFTRST == 0) {
        return Err("the core soft reset did not finish");
    }
    w(DWC3 + GCTL, (r(DWC3 + GCTL) & !GCTL_PRTCAPDIR_MASK) | GCTL_PRTCAP_HOST);
    w(QSCRATCH + HS_PHY_CTRL, r(QSCRATCH + HS_PHY_CTRL) & !(UTMI_OTG_VBUS_VALID | SW_SESSVLD_SEL));
    w(QSCRATCH + SS_PHY_CTRL, r(QSCRATCH + SS_PHY_CTRL) & !LANE0_PWR_PRESENT);
    Ok(id)
}

/// Report (read only) how the application SMMU (0x1500_0000) treats the controller's stream 0x740: which stream-match entries cover it and what
/// they point at. ABL drove the controller with DMA for fastboot, so some entry should; if none does, DMA from the xHCI driver will fault.
pub fn smmu_report() -> bool {
    const SMMU: usize = 0x1500_0000;
    const SID: u32 = 0x740;
    let idr0 = r(SMMU + 0x20);
    let n = (idr0 & 0xFF) as usize;
    let mut any = false;
    for i in 0..n {
        let smr = r(SMMU + 0x800 + 4 * i);
        if smr & 1 << 31 == 0 {
            continue;
        }
        let (id, mask) = (smr & 0x7FFF, smr >> 16 & 0x7FFF);
        if id & !mask == SID & !mask {
            let s2cr = r(SMMU + 0xC00 + 4 * i);
            crate::kprintln!("[usb] SMMU stream-match {i}: SMR {smr:#x} covers stream {SID:#x}; S2CR {s2cr:#x} (type {}, context bank {})", s2cr >> 16 & 3, s2cr & 0xFF);
            any = true;
        }
    }
    if !any {
        crate::kprintln!("[usb] SMMU: none of {n} stream-match entries covers stream {SID:#x} (sCR0 {:#x}): controller DMA would fault", r(SMMU));
    }
    any
}

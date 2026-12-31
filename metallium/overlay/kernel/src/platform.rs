// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T ("fajita": Qualcomm SDM845, 4 Kryo 385 Silver + 4 Gold cores, 6/8/10 GB of LPDDR4X, a 1080x2340 command-mode AMOLED panel).
//!
//! This file replaces the general tree's `kernel/src/platform.rs` selector (the board build lays it over a copy of the tree) and supplies every
//! name that file lists. The boot loader is Qualcomm's ABL (UEFI "LinuxLoader"): it loads the kernel from a boot image (`fastboot boot`), patches
//! the device tree appended to it (DRAM banks, initrd, `kaslr-seed`) and enters it at **EL1** (a hypervisor, QHEE, keeps EL2) with the MMU off
//! and x0 = the tree. The facts used here come from the phone's own device tree (pulled with `scripts/pull-device-info.sh`), the mainline Linux
//! device trees `sdm845.dtsi` / `sdm845-oneplus-common.dtsi` / `sdm845-oneplus-fajita.dts`, and the drivers named in each module; see
//! HARDWARE-NOTES.md and PROVENANCE-FAJITA.md.
//!
//! **Memory layout.** DRAM is 0x8000_0000..0x1_4000_0000 and 0x1_4000_0000..(end), but everything the firmware reserves (hypervisor, TZ, the
//! modem and DSP carve-outs, the splash framebuffer, pstore) lies below 0xB200_0000, and the kernel's user windows take the 0x8000_0000..
//! 0xC000_0000 virtual GiB. So the kernel manages RAM from `RAM_BASE` = 0xC000_0000 (its identity-mapped GiB is then the fourth one, which
//! every address space shares) to the end of DRAM, and leaves the first GiB of DRAM alone. That GiB is reached, as device memory and only by
//! the kernel, through the window `LOW_WINDOW_VA`: the tree, the initrd, the splash framebuffer and the pstore area live there.
pub mod gpu_sec;
pub mod scm;
pub mod fbcon;
pub mod fdt;
pub mod font5x9; // (copied from the general tree's libs/metallium-gfx/src/font.rs by scripts/build-metallium.sh)
pub mod audio;
pub mod geni;
pub mod mdp;
pub mod ramlog;
pub mod spmi;
pub mod prng;
pub mod timertest;
pub mod usb;
pub mod usbdev;
pub mod wdog;
/// The general tree's GICv3 driver (distributor, redistributors, system-register CPU interface), used as it is: the SDM845 has a GIC-600.
#[path = "platform/qemu_virt/gicv3.rs"]
pub(crate) mod gicv3;

use crate::cap::{Kind, Rights, R_GRANT, R_INFO, R_MAP, R_RECV, R_SEND, R_WRITE};
use crate::kprintln;
use crate::obj::*;
use crate::{irq, mem};
use core::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::Relaxed};

// ---- the early devices (see hal.rs) -------------------------------------------------------------------------------------------------------

/// The console: the pstore log (always), the screen (until the display driver takes it), the debug UART (only if `geni::ENABLED`).
pub struct PhoneConsole;

impl crate::hal::Console for PhoneConsole {
    fn putc(b: u8) {
        ramlog::putc(b);
        fbcon::putc(b);
        geni::putc(b);
    }
}

pub type Uart = PhoneConsole;
pub type Intc = gicv3::GicV3;
#[allow(dead_code)] // (named for completeness: the general kernel calls the hooks below instead)
pub type Power = Psci;
#[allow(dead_code)]
pub type Clock = NoRtc;

/// PSCI 1.1 through the secure monitor (`/psci` `method = "smc"`; TZ answers it).
pub struct Psci;

/// An SMCCC call: the callee may change x0..x17; it may touch memory (a reset does not return), so no `nomem`.
fn smc(func: u64, a1: u64, a2: u64, a3: u64) -> i64 {
    let r: i64;
    // SAFETY: a PSCI call through SMC; the clobber list covers x0..x17 (SMCCC) and memory is not excluded.
    unsafe { core::arch::asm!("smc #0", inout("x0") func => r, inout("x1") a1 => _, inout("x2") a2 => _, inout("x3") a3 => _, lateout("x4") _, lateout("x5") _, lateout("x6") _, lateout("x7") _, lateout("x8") _, lateout("x9") _, lateout("x10") _, lateout("x11") _, lateout("x12") _, lateout("x13") _, lateout("x14") _, lateout("x15") _, lateout("x16") _, lateout("x17") _, options(nostack)) };
    r
}

impl crate::hal::PowerControl for Psci {
    fn power(reset: bool) {
        smc(if reset { 0x8400_0009 } else { 0x8400_0008 }, 0, 0, 0); // SYSTEM_RESET / SYSTEM_OFF
    }

    /// # Safety
    /// As `PowerControl::cpu_on`: `entry` must be the secondary core's entry point.
    unsafe fn cpu_on(core: usize, entry: u64, context: u64) -> i64 {
        smc(0xC400_0003, cpu_mpidr(core), entry, context)
    }
}

/// The PM8998 has a real-time counter, but on Qualcomm phones it is not wall time (Android keeps the offset in user space), so there is no clock.
#[allow(dead_code)]
pub struct NoRtc;

impl crate::hal::Rtc for NoRtc {
    fn seconds() -> Option<u64> {
        None
    }
}

pub fn rtc_seconds() -> Option<u64> {
    None
}

// ---- memory -------------------------------------------------------------------------------------------------------------------------------

/// Where the RAM the kernel manages starts, and the kernel's link address (scripts/build-metallium.sh patches `boot.S` and `linker.ld` to it).
pub const RAM_BASE: usize = 0xC000_0000;
pub const LINK_BASE: usize = 0xC008_0000;
pub const RAM_UNMAPPED_BELOW: usize = 0;
/// The first GiB of DRAM, mapped for the kernel only, as device memory, at this virtual address (first-level slot 1, which the general MMU code
/// leaves empty when RAM is elsewhere and copies into every address space).
pub const LOW_WINDOW_PA: usize = 0x8000_0000;
pub const LOW_WINDOW_VA: usize = 0x4000_0000;
/// The GPU's memory is one run of over 256 MiB below 4 GiB (`gpu3d`), taken from here: the kernel's random address stays out of it. (In the middle of it, it left two runs that were each too
/// small, and that boot drew on the CPU.)
pub fn kaslr_keep_clear() -> Option<(usize, usize)> {
    Some((0xD000_0000, 0x2800_0000))
}
/// The devices with DMA (USB) get buffers below 4 GiB.
pub const DMA_LIMIT: usize = 0x1_0000_0000;

/// The usable part of DRAM bank `i`: cut to start at `RAM_BASE`, 2 MiB aligned.
fn usable_bank(i: usize) -> Option<(u64, u64)> {
    let mut seen = 0;
    for b in 0.. {
        let (start, end) = fdt::memory_bank(b)?;
        let start = start.max(RAM_BASE as u64).next_multiple_of(2 << 20);
        let end = end & !((2 << 20) - 1);
        if end > start {
            if seen == i {
                return Some((start, end));
            }
            seen += 1;
        }
    }
    None
}

/// From `RAM_BASE` to the end of the last bank. Without a tree, 1 GiB (all 6T models have at least 6 GB: the GiB from 0xC000_0000 exists).
pub fn ram_size() -> Option<u64> {
    let last = (0..fdt::MAX_BANKS).map_while(usable_bank).last();
    Some(last.map_or(1 << 30, |(_, end)| end - RAM_BASE as u64))
}

/// Ranges inside the RAM span that the allocator must not use: gaps between banks, and any reserved range, the tree or the initrd that falls
/// inside the span (none does on the 6T with LineageOS's boot loader, but a different ABL could place them there). Read with the MMU off.
pub fn ram_hole(i: usize) -> Option<(usize, usize)> {
    let span = (RAM_BASE as u64, RAM_BASE as u64 + ram_size()?);
    let inside = |(s, e): (u64, u64)| {
        let (s, e) = (s.max(span.0) & !0xFFF, e.min(span.1).next_multiple_of(0x1000));
        (e > s).then_some((s as usize, e as usize))
    };
    let gaps = (0..fdt::MAX_BANKS).map_while(|b| Some((usable_bank(b)?.1, usable_bank(b + 1)?.0))).filter_map(inside);
    let reserved = (0..fdt::MAX_RESERVED).map_while(fdt::reserved).filter_map(inside);
    let loaded = [fdt::blob().map(|(d, n)| (d, d + n)), fdt::initrd()].into_iter().flatten().filter_map(inside);
    // (FAJITA_MODEM_RMTFS: the modem's remote-filesystem memory, which the 6T's board file for Linux hard-codes because "this address is where the modem firmware expects it to be"
    //  (sdm845-oneplus-common.dtsi: rmtfs-region@f5b00000, 0x202000 bytes, owned by the modem's side). The boot loader's tree has no fixed entry for it.)
    let rmtfs = option_env!("FAJITA_MODEM_RMTFS").into_iter().filter_map(|_| inside((RMTFS_PA as u64, RMTFS_PA as u64 + RMTFS_BYTES as u64)));
    let msa = option_env!("FAJITA_WLAN").into_iter().filter_map(|_| inside((WLAN_MSA_PA as u64, WLAN_MSA_PA as u64 + WLAN_MSA_BYTES as u64)));
    gaps.chain(reserved).chain(loaded).chain(rmtfs).chain(msa).nth(i)
}

/// (The general platform's hook: the tree is read here, with the MMU off, each time the kernel is entered.)
pub fn set_dtb(addr: usize) {
    fdt::parse(addr);
}

pub fn dtb_addr() -> usize {
    fdt::blob().map_or(0, |(d, _)| d as usize)
}

/// The tree lies below the managed RAM on this phone; only if it does not is it something to keep clear of.
pub fn dtb_span() -> Option<(usize, usize)> {
    fdt::blob().filter(|&(d, _)| d >= RAM_BASE as u64).map(|(d, n)| (d as usize, n as usize))
}

// ---- cores --------------------------------------------------------------------------------------------------------------------------------

/// Eight cores, MPIDR Aff1 = the core number (0x000..0x700); 0..3 are the Silver (little) cores, 4..7 the Gold ones. The kernel's core 0 is the
/// one ABL started it on; the others follow in hardware order.
const NCORES: usize = 8;
static MPIDRS: [AtomicU64; NCORES] = [const { AtomicU64::new(0) }; NCORES];

pub fn cpu_count() -> Option<usize> {
    Some(NCORES)
}

pub fn cpu_mpidr(core: usize) -> u64 {
    MPIDRS.get(core).map_or(u64::MAX, |m| m.load(Relaxed))
}

pub fn core_is_little(core: usize) -> Option<bool> {
    Some((cpu_mpidr(core) >> 8 & 0xFF) < 4)
}

pub fn set_cpu_count_if_unknown(_n: usize) {}

pub fn psci_core_exists(core: usize) -> bool {
    core < NCORES && smc(0xC400_0004, cpu_mpidr(core), 0, 0) >= 0 // AFFINITY_INFO
}

pub fn intc_name() -> &'static str {
    "GICv3 (GIC-600)"
}

/// The machine, once the MMU is on: the cores, the interrupt controller, the logs (pstore and screen), and the watchdog off.
pub fn init_machine() {
    let boot: u64;
    // SAFETY: reads MPIDR_EL1, a read-only register; no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, mpidr_el1", out(reg) boot, options(nomem, nostack)) };
    let boot = boot & 0xFF_FFFF;
    MPIDRS[0].store(boot, Relaxed);
    let mut n = 1;
    for c in 0..NCORES as u64 {
        if c << 8 != boot && n < NCORES {
            MPIDRS[n].store(c << 8, Relaxed);
            n += 1;
        }
    }
    retire_loaded_image();
    gicv3::GICD.store(0x17A0_0000, Relaxed);
    gicv3::GICR.store(0x17A6_0000, Relaxed);
    gicv3::GICR_SIZE.store(0x10_0000, Relaxed); // (8 redistributors, 0x20000 apart)
    ramlog::init();
    let (was, bite) = wdog::disable();
    kprintln!("[fajita] watchdog: {} (bite time {bite} sleep-clock ticks); now off", if was { "was running" } else { "was off" });
    // (debug builds: FAJITA_WATCHDOG=<seconds> restarts the phone after that time, keeping RAM, so the log can be read from LineageOS)
    if let Some(secs) = option_env!("FAJITA_WATCHDOG").and_then(|s| s.parse::<u32>().ok()) {
        wdog::arm(secs);
        WATCHDOG_ARMED.store(true, Relaxed);
        kprintln!("[fajita] debug build: the watchdog restarts the phone in {secs} s");
    }
    match mdp::probe() {
        Some(s) => {
            fbcon::init(s);
            kprintln!("[fajita] screen: the boot loader's splash buffer at {:#x}, {}x{}, {} bytes a row", s.pa, s.width, s.height, s.stride);
        }
        None => kprintln!("[fajita] screen: no display pipe reads the splash buffer; the log goes to pstore only"),
    }
    match fdt::blob() {
        Some((d, n)) => kprintln!("[fajita] device tree at {d:#x} ({n} bytes)"),
        None => kprintln!("[fajita] no device tree in x0"),
    }
    for b in (0..fdt::MAX_BANKS).map_while(fdt::memory_bank) {
        kprintln!("[fajita] DRAM bank {:#x}..{:#x} ({} MiB)", b.0, b.1, (b.1 - b.0) >> 20);
    }
    kprintln!("[fajita] the kernel manages {:#x}..{:#x}", RAM_BASE, RAM_BASE as u64 + ram_size().unwrap_or(0));
}

extern "C" {
    /// boot.S: where the image was before KASLR moved it (0: it did not move).
    static mut kaslr_old_base: u64;
    static __kernel_start: u8;
    static __kernel_end: u8;
}

/// ABL loads the image at 0x8008_0000, in the first GiB of DRAM, which the kernel does not manage; KASLR then copies it into managed RAM. The
/// general kernel would clear "the old image" at its physical address, which is not mapped here (first boot on the phone: data abort at
/// 0x8008_0000). So the copy left behind is cleared here, through the low window, and the kernel is told there is nothing left to clear.
/// (Boot core, MMU on, before `kmain` reads `kaslr::report`.)
fn retire_loaded_image() {
    // SAFETY: `kaslr_old_base` is a u64 in boot.S's .data; only the boot core runs and nothing else reads or writes it now. The linker
    // symbols' addresses are taken, never their contents.
    let (old, size) = unsafe {
        let p = &raw mut kaslr_old_base;
        (core::ptr::read_volatile(p) as usize, &raw const __kernel_end as usize - &raw const __kernel_start as usize)
    };
    if old == 0 || old >= RAM_BASE {
        return; // (did not move, or moved within managed RAM: the general code handles it)
    }
    if (LOW_WINDOW_PA..LOW_WINDOW_PA + (1 << 30)).contains(&old) && old + size <= LOW_WINDOW_PA + (1 << 30) {
        let va = fdt::low_ptr(old as u64);
        for off in (0..size & !7).step_by(8) {
            // SAFETY: `old..old+size` is the copy ABL loaded, in the first DRAM GiB, reached through the low device window; nothing uses it
            // any more (the kernel runs from its moved copy). Aligned 8-byte volatile stores.
            unsafe { core::ptr::write_volatile((va + off) as *mut u64, 0) };
        }
    }
    // SAFETY: as above; a plain store (no read-modify-write).
    unsafe { core::ptr::write_volatile(&raw mut kaslr_old_base, 0) };
}

// ---- parameters ---------------------------------------------------------------------------------------------------------------------------

pub const BANNER_SUFFIX: &str = " on OnePlus 6T (SDM845)";
pub const SEED_SOURCE: &str = "ABL kaslr-seed ";
/// The SDM845's application SMMU belongs to the hypervisor's set-up; the kernel does not drive it.
pub const HAS_SMMU: bool = false;
/// A FAJITA_USB_PUSH build may replace the console's code while the phone runs (`ROLE_IMAGE`; scripts/phone-push.sh window-service).
pub const DEV_ROLE_IMAGES: bool = option_env!("FAJITA_USB_PUSH").is_some();
/// The compressed swap store: 256 MiB (5% of the phone's 5 GiB; it holds about three times as many pages as it takes), 200,000 pages at most.
pub const SWAP_POOL_BYTES: usize = 256 * 1024 * 1024;
pub const SWAP_SLOTS: usize = 200_000;
pub const CONSOLE_HEAP_PAGES: usize = 40000; // (a full-screen window's two buffers are 4936 pages of the console's own memory)

pub fn device_secret() -> Option<[u8; 32]> {
    None // (no chip-unique key is read yet: data volumes stay plain)
}

pub fn gpu_name() -> &'static str {
    "SDM845 MDP"
}

pub fn storage_name() -> &'static str {
    "initrd RAM disk"
}

pub fn iommu_note() -> &'static str {
    "SMMU left as ABL set it"
}

/// No test harness on a phone: every switch is off.
pub fn flag(_name: &[u8]) -> bool {
    false
}

pub fn number(_name: &[u8]) -> Option<u64> {
    None
}

/// Interactive (the console) unless volume-down is held while the kernel starts: then the self-test suite runs and its results go to the
/// screen and the pstore log.
/// (A build with FAJITA_SELFTEST=1 runs the suite on every boot: it ends by restarting the phone, so its log survives without anyone holding
/// a key; a long press of the power key resets the phone too hard for pstore to keep the log.)
static INTERACTIVE: AtomicBool = AtomicBool::new(option_env!("FAJITA_SELFTEST").is_none());

pub fn init_flags() {
    let (down, up) = (spmi::volume_down(), spmi::volume_up());
    kprintln!("[fajita] PMIC arbiter version {:#x}; volume keys: down {down:?}, up {up:?}", spmi::version());
    if down == Some(true) {
        kprintln!("[fajita] volume-down held: running the self-test suite instead of the console");
        INTERACTIVE.store(false, Relaxed);
    }
}

pub fn interactive() -> bool {
    INTERACTIVE.load(Relaxed)
}

pub fn map_log() -> bool {
    false
}

/// Which part of the conductor's work a machine runs (QEMU's `opt/metallium/only`): the phone runs everything, except in a FAJITA_TTY_TEST build, which runs
/// the ttys and flip test (15: `make tty-test`'s) with the buffers it needs.
static ONLY: AtomicU64 = AtomicU64::new(if option_env!("FAJITA_TTY_TEST").is_some() { 15 } else { parse_only(option_env!("FAJITA_ONLY")) });

/// `FAJITA_ONLY=<n>` at build time: QEMU's `opt/metallium/only` (the conductor runs one group of its work: 17 the disk benchmark, 18 the canvas benchmark, ...).
const fn parse_only(s: Option<&str>) -> u64 {
    let Some(s) = s else { return 0 };
    let b = s.as_bytes();
    let mut i = 0;
    let mut n = 0u64;
    while i < b.len() {
        n = n * 10 + (b[i] - b'0') as u64;
        i += 1;
    }
    n
}
static ZERO: AtomicU64 = AtomicU64::new(0);

pub fn only() -> u64 {
    ONLY.load(Relaxed)
}

pub fn fuzz_seed() -> u64 {
    ZERO.load(Relaxed)
}

pub fn chaos_seed() -> u64 {
    ZERO.load(Relaxed)
}

fn counter() -> u64 {
    let c: u64;
    // SAFETY: reads CNTPCT_EL0, the system counter; no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntpct_el0", out(reg) c, options(nomem, nostack)) };
    c
}

/// The entropy seed (`opt/metallium/seed`, the only harness file that matters on hardware): the `kaslr-seed` ABL puts in the tree (from the
/// SoC's random generator), mixed with the counter. Called with the MMU off by KASLR: no locks, no read-modify-write atomics.
pub fn bytes(name: &[u8], out: &mut [u8]) -> usize {
    if name != b"opt/metallium/seed" || out.len() < 32 {
        return 0;
    }
    let abl = fdt::kaslr_seed();
    let mut hw = [0u64; 4];
    let got = soc_prng(&mut hw);
    // the build's own seed is only the fallback for a generator that did not answer
    let built = if got == 4 { None } else { build_seed() };
    if abl.is_none() && got < 4 && built.is_none() {
        return 0;
    }
    let mut rng = metallium_rand::Rng::from_seed([0u8; 32]);
    rng.mix(&abl.unwrap_or(0).to_le_bytes());
    if let Some(b) = built {
        rng.mix(&b);
    }
    for w in &hw[..got] {
        rng.mix(&w.to_le_bytes());
    }
    rng.mix(&counter().to_le_bytes());
    rng.mix(b"metallium-os sdm845 abl kaslr-seed");
    for c in out[..32].chunks_mut(8) {
        c.copy_from_slice(&rng.next_u64().to_le_bytes());
    }
    32
}

/// The 32 random bytes the build script drew on the build computer (`FAJITA_BUILD_SEED`, 64 hex digits).
fn build_seed() -> Option<[u8; 32]> {
    let h = option_env!("FAJITA_BUILD_SEED")?.as_bytes();
    if h.len() != 64 {
        return None;
    }
    let mut o = [0u8; 32];
    for (i, b) in o.iter_mut().enumerate() {
        let d = |c: u8| (c as char).to_digit(16);
        *b = (d(h[2 * i])? * 16 + d(h[2 * i + 1])?) as u8;
    }
    Some(o)
}

/// The SoC's random generator (`prng.rs`): up to 4 words; 0 if it did not answer (or `FAJITA_NO_PRNG=1` leaves it alone).
fn soc_prng(out: &mut [u64; 4]) -> usize {
    if option_env!("FAJITA_NO_PRNG").is_some() {
        return 0;
    }
    let n = prng::read(out);
    if n == 4 { 4 } else { 0 }
}

pub fn entropy_report() {
    match fdt::kaslr_seed() {
        Some(_) => kprintln!("[fajita] entropy: 64-bit kaslr-seed from the boot loader, the SoC's random generator, the counter"),
        None => kprintln!("[fajita] entropy: the SoC's random generator (prng.rs) and the counter; the build's own seed only if it does not answer"),
    }
}

// ---- the machine's hooks ------------------------------------------------------------------------------------------------------------------

/// The device windows: the SoC's peripherals (all below 1 GiB: GIC, GCC, MDSS, USB, SPMI, UART), identity-mapped; and the first GiB of DRAM
/// at `LOW_WINDOW_VA` (device memory: never cached, never read speculatively, so the firmware's protected carve-outs in it are safe to map).
pub fn map_devices(l1: &mut [u64; 512]) {
    l1[0] = crate::mmu::DEVICE_BLOCK;
    l1[LOW_WINDOW_VA >> 30] = LOW_WINDOW_PA as u64 | crate::mmu::DEVICE_BLOCK;
}

/// The secure monitor's firmware loads share one buffer (`scm::SCM_BUF`) that the secure side locks while it checks an image's metadata: two loads at once (the audio DSP's and the
/// GPU's zap shader, asked by two tasks on two cores) would write into the locked buffer, which the secure side answers with a fault. One load at a time.
static PAS_BUSY: AtomicBool = AtomicBool::new(false);

/// `COPROC_START`: the audio DSP is coprocessor 1 (`audio.rs`, the audio service's to start), the GPU's zap shader 2 (`gpu_sec.rs`, the display driver's).
/// The "USB control" switch (`POWER` op 3): whether the computer on the cable is listened to and sent the log. Off at every start (the session service restores a remembered "on").
pub fn usb_control(arg: u64) -> i64 {
    usbdev::control(arg)
}

pub fn coproc_start(role: u8, id: u64) -> i64 {
    // (none of these is secure-monitor work, so they are not behind `PAS_BUSY`)
    match (role, id) {
        (29, 9) => {
            usbdev::mtp_kick(); // the file-transfer service filled or emptied a buffer
            return 0;
        }
        // the computer on the cable asked (`usbd`, only while "USB control" is on)
        (30, 1) => warm_reset(),
        (30, 2) => reboot_bootloader(),
        _ => {}
    }
    let load = match (role, id) {
        (20, 1) => audio::coproc_start as fn(u64) -> i64,
        (20, 2) => |_| slim_smmu_setup(),
        (25, 3) => audio::ipa_coproc_start,
        (25, 6) if option_env!("FAJITA_WLAN").is_some() => |_| wlan_smmu_setup(),
        (28, 7) if option_env!("FAJITA_CAMERA").is_some() => |_| camera_smmu_report(),
        (28, 8) if option_env!("FAJITA_CAMERA").is_some() => |_| camera_smmu_setup(),
        (12, 2) if GPU3D_UP.load(Relaxed) => |_| gpu_sec::coproc_zap(),
        (20, _) | (12, _) | (25, _) => return crate::syscall::E_NOSYS,
        _ => return crate::syscall::E_PERM,
    };
    while PAS_BUSY.swap(true, core::sync::atomic::Ordering::Acquire) {
        core::hint::spin_loop();
    }
    let r = load(id);
    PAS_BUSY.store(false, core::sync::atomic::Ordering::Release);
    r
}

/// `MEM_ASSIGN`: the secure monitor's memory-assignment call (`qcom_scm_assign_mem`) for a range the syscall has already checked against the caller's capability. Only the environments
/// the modem's loader and its WLAN firmware use are allowed: the apps (VMID 3), the modem's boot memory (VMID 0xF), the WLAN firmware (0x18) and its copy engines (0x19), with read-write or
/// read-write-execute permission; each list may name several (the range is shared while the apps fill it and the modem's loader checks it; the WLAN firmware's memory goes to the
/// modem, the WLAN firmware and its copy engines at once, as ath10k gives it).
pub fn mem_assign(pa: u64, len: u64, srcs: [u32; 2], dests: [(u32, u32); 3]) -> i64 {
    let known = |v: u32| v == scm::VMID_HLOS || v == scm::VMID_MSS_MSA || v == scm::VMID_WLAN || v == scm::VMID_WLAN_CE;
    let ns = if srcs[1] == 0 { 1 } else { 2 };
    let nd = if dests[1].0 == 0 { 1 } else if dests[2].0 == 0 { 2 } else { 3 };
    let ok = srcs[..ns].iter().all(|&v| known(v))
        && dests[..nd].iter().all(|&(v, p)| known(v) && (p == scm::PERM_RW || p == scm::PERM_RWX))
        && (ns == 1 || srcs[0] != srcs[1])
        && (0..nd).all(|i| (i + 1..nd).all(|j| dests[i].0 != dests[j].0));
    if !ok {
        return crate::syscall::E_PERM;
    }
    let (e, r) = scm::assign_mem(pa, len, &srcs[..ns], &dests[..nd]);
    kprintln!("[fajita] memory {pa:#x}+{len:#x} from {:x?} to {:x?}: secure monitor error {e}, result {r:#x}", &srcs[..ns], &dests[..nd]);
    if e != 0 || r != 0 {
        crate::syscall::E_FULL
    } else {
        0
    }
}

/// `IOMMU_SETUP` (display driver only, which the syscall checks): the GPU's SMMU (`gpu_sec.rs`).
pub fn iommu_setup(device: u64, op: u64) -> i64 {
    gpu_sec::iommu_setup(device, op)
}

/// The machine's restart (`reset`) or switch-off (`POWER` ops 1 and 0). A restart is the warm one: after Settings' "Restart" made a plain SYSTEM_RESET the phone ended in crash dump
/// mode, the saved log being of a boot that stopped at the IPA firmware's start (2026-12-31); the warm reset (the USB `reboot` command's) comes back.
pub fn psci_power(reset: bool) {
    if reset {
        warm_reset();
    }
    audio::ipa_stop();
    if !reset {
        // (about 200 us by the generic timer: more than the three cycles of the 32 kHz sleep clock the PMIC needs between these writes)
        let armed = spmi::arm_power_off(|| {
            let (mut now, freq): (u64, u64);
            // SAFETY: reading the generic timer's frequency and count.
            unsafe { core::arch::asm!("mrs {0}, cntfrq_el0", "mrs {1}, cntpct_el0", out(reg) freq, out(reg) now) };
            let end = now + freq / 5000;
            while now < end {
                // SAFETY: as above.
                unsafe { core::arch::asm!("mrs {0}, cntpct_el0", out(reg) now) };
            }
        });
        kprintln!("[fajita] power off: PMIC set to switch off: {armed}; state {:x?}", spmi::power_on_state());
    }
    <Psci as crate::hal::PowerControl>::power(reset)
}

/// Restart keeping RAM: PSCI 1.1 SYSTEM_RESET2 with the architectural warm-reset type (0), if the firmware has it (PSCI_FEATURES), else the
/// plain SYSTEM_RESET. A plain reset on this phone is a cold one: RAM decays during it (a probe line in pstore came back with about one byte
/// in four changed), and the pstore log is then thrown away by Linux; Linux itself restarts warm, which is why its pstore survives.
pub fn warm_reset() {
    const SYSTEM_RESET2: u64 = 0xC400_0012;
    audio::ipa_stop();
    if smc(0x8400_000A, SYSTEM_RESET2, 0, 0) >= 0 {
        smc(SYSTEM_RESET2, 0, 0, 0);
    }
    <Psci as crate::hal::PowerControl>::power(true);
}

/// "Restart into the boot loader" (the shell's Boot loader button, POWER op 2, and the USB `bootloader` command). The 6T's firmware does not take a software request for fastboot from here:
/// the restart-reason cell in IMEM (0x146BF65C = 0x77665500) is ignored, PSCI SYSTEM_RESET2 has no vendor "bootloader" type (returns -1), and a write to the power chip's PON restart-reason
/// register is blocked by the hardware (it crashes the phone into Qualcomm crash dump mode; tried 2026-12-08). What works is the state the boot loader itself ends in when no slot will start:
/// the block driver (which owns the flash) is asked, by a message from the kernel, to mark boot_a and boot_b unbootable in the partition table (`ufsd::slots_to_fastboot`); after 3 s (the
/// write is a few milliseconds) the phone restarts and the boot loader, finding no slot to start, enters fastboot. `fastboot set_active a` (scripts/boot-ram.sh) undoes it.
/// With no flash storage in the image (or `FAJITA_UFS_MARK` unset) the slots stay as they are and the restart is a normal one: then hold Vol Up + Power (see scripts/to-bootloader.sh).
pub fn reboot_bootloader() {
    const BLK_BOOTLOADER: u64 = 0xB007_0001;
    let m = crate::ipc::Msg { sender: 0xFFFF, call: false, tag: 0, w: [BLK_BOOTLOADER, 0, 0], ctl: false, mic: false };
    let sent = crate::ipc::send(0, crate::ipc::EP_BLK, m).is_ok();
    crate::uart::panic_print(format_args!("[fajita] boot loader requested: block driver {}, restarting in 3 s", if sent { "asked to mark the slots" } else { "did not take the request" }));
    fbcon::flush();
    let start = counter();
    while counter().wrapping_sub(start) < 3 * 19_200_000 {
        core::hint::spin_loop();
    }
    psci_power(true);
}

/// # Safety
/// `entry` must be the secondary core's entry point; `context` arrives in its x0.
pub unsafe fn psci_cpu_on(core: usize, entry: u64, context: u64) -> i64 {
    // SAFETY: the caller's contract is exactly `cpu_on`'s.
    unsafe { <Psci as crate::hal::PowerControl>::cpu_on(core, entry, context) }
}

/// The end of a run (the self-tests finished, or a panic): leave the last lines on the screen for 15 s, then restart the phone with PSCI
/// SYSTEM_RESET, a warm reset, so the pstore log survives for LineageOS to show (`scripts/read-log.sh`).
pub fn exit_machine(code: u32) {
    // (no lock: this is also the panic path, and the panicking core may hold the console lock)
    crate::uart::panic_print(format_args!("[fajita] stopped (code {code}); restarting in 15 s (the log will be in /sys/fs/pstore/console-ramoops-0)"));
    fbcon::flush();
    let start = counter();
    while counter().wrapping_sub(start) < 15 * 19_200_000 {
        core::hint::spin_loop();
    }
    warm_reset();
}

pub fn early_boot() {}

pub fn init_devices() {
    if option_env!("FAJITA_PRNG_TEST").is_some() {
        prng::test();
        crate::kprintln!("[prng] done; stopping on purpose (the host reads this log from crash dump mode)");
        timertest::crash_on_purpose();
    }
    if option_env!("FAJITA_TIMER_TEST").is_some() {
        timertest::run();
    }
    if WATCHDOG_ARMED.load(Relaxed) {
        crate::gic::configure_spi(wdog::BARK_IRQ);
        crate::gic::set_edge(wdog::BARK_IRQ);
        crate::gic::enable(wdog::BARK_IRQ);
    }
    // The controller's DMA must pass the apps SMMU. Its stream (0x740) must be covered by an entry ABL left, or the first transfer is an
    // unidentified-stream fault, which on this phone goes to the firmware and ends in Qualcomm's crash-dump mode (second boot on the phone,
    // 2026-11-24). Without one the port is left alone.
    // The loudspeaker (FAJITA_ADSP_START=1 at build time; FAJITA_ADSP_FW=<directory> has the DSP's firmware): its clocks and pins here, the rest is the audio service (role 20)
    if option_env!("FAJITA_ADSP_START").is_some() {
        AUDIO_UP.store(true, Relaxed);
    }
    // The USB-C port is a device by default: a serial port to the build computer that streams the kernel log (the driver is `user/src/usbd.rs`; the power service powers the port up). FAJITA_USB_HOST=1 makes it a host instead (for a keyboard
    // on an OTG adapter, below).
    if option_env!("FAJITA_USB_HOST").is_none() {
        if let Err(e) = usbdev::start() {
            kprintln!("[usbdev] not started: {e}");
        }
        return;
    }
    if !usb::smmu_report() {
        kprintln!("[usb] left alone: its DMA is not mapped by the SMMU (no USB keyboard until the SMMU is programmed for stream 0x740)");
        return;
    }
    match usb::prepare() {
        Ok(id) => {
            USB_READY.store(true, Relaxed);
            kprintln!("[usb] DWC3 {id:#x} is a host now (the xHCI driver takes it from here; power the keyboard through the OTG adapter)");
        }
        Err(e) => kprintln!("[usb] left alone: {e}"),
    }
}

static USB_READY: AtomicBool = AtomicBool::new(false);

/// FAJITA_IPA_SMMU builds: let the packet-processing block's streams (0x720 and 0x722) through the apps SMMU untranslated, as Linux's Qualcomm SMMU driver does for
/// streams that bypass it (`arm-smmu-qcom.c` `qcom_smmu_cfg_probe` / `qcom_smmu_write_s2cr`), touching nothing in use. Found on the 6T (2026-12-18):
/// - the hypervisor turns an S2CR BYPASS into FAULT (Linux's "bypass quirk"); the firmware's own bypass bank is the last one (44: CBAR stage 1 with stage-2
///   bypass, translation off), which its USB entry (stream 0x740) already translates through;
/// - it refuses a valid SMR with a mask (`valid | mask 2 | 0x720` read back 0) but takes one stream per entry with mask 0, as Linux's device tree lists them.
/// So each stream gets a free entry: S2CR first (translate through the bypass bank, or BYPASS where that holds), the SMR (valid, mask 0) last, so the stream
/// never matches a half-written entry; then a global TLB sync. Untranslated means the IPA reaches all memory by physical address, as Lineage runs it
/// (`s1_bypass` in its log): debug builds only for now.
pub(crate) fn ipa_smmu_setup() -> Result<(), &'static str> {
    smmu_pass("ipa", &[0x720, 0x722])
}

/// The WLAN chip's streams (`iommus = <&apps_smmu 0x0040 0x1>` of the wifi node: 0x40 and 0x41) through the SMMU untranslated, as the IPA's (`smmu_pass`): its copy engines then
/// reach the rings and buffers at their physical addresses. `COPROC_START` 6 from the modem task (FAJITA_WLAN builds), before the rings are set up.
pub(crate) fn wlan_smmu_setup() -> i64 {
    match smmu_pass("wlan", &[0x40, 0x41]) {
        Ok(()) => 0,
        Err(e) => {
            kprintln!("[wlan] SMMU: {e}");
            crate::syscall::E_FULL
        }
    }
}

/// The SLIMbus message block's BAM stream (`iommus = <&apps_smmu 0x1806 0x0>` of the slim-ngd node) through the SMMU untranslated, as the WLAN's (`smmu_pass`): its descriptors and message
/// buffers are then at their physical addresses. `COPROC_START` 2 from the audio service (always), before the first BAM pipe is started.
pub(crate) fn slim_smmu_setup() -> i64 {
    match smmu_pass("slim", &[0x1806]) {
        Ok(()) => 0,
        Err(e) => {
            kprintln!("[slim] SMMU: {e}");
            crate::syscall::E_FULL
        }
    }
}

/// A stream-match entry (mask 0: a masked one is dropped by the hypervisor) per stream of `sids`, each routed past translation: S2CR bypass if the hypervisor keeps it, else the
/// firmware's own bypass bank (the last context bank, translation off), shared, or that bank set up so when unused. Streams that already have an entry are left as they are.
fn smmu_pass(tag: &str, sids: &[u32]) -> Result<(), &'static str> {
    const SMMU: usize = 0x1500_0000;
    const SMR_VALID: u32 = 1 << 31;
    const S2CR_BYPASS: u32 = 1 << 16;
    const S2CR_TYPE: u32 = 3 << 16;
    let (r, w) = (usb::r, usb::w);
    let smr = |i: usize| SMMU + 0x800 + 4 * i;
    let s2cr = |i: usize| SMMU + 0xC00 + 4 * i;
    let id1 = r(SMMU + 0x24);
    let groups = ((r(SMMU + 0x20) & 0xFF) as usize).min(128);
    let n_cb = (id1 & 0xFF) as usize;
    let pgshift = if id1 & 1 << 31 != 0 { 16 } else { 12 };
    let numpage = 1usize << (((id1 >> 28) & 7) + 1);
    let gr1 = SMMU + (1 << pgshift);
    let cb = |n: usize| SMMU + ((numpage + n) << pgshift);
    let matches = |i: usize, sid: u32| {
        let v = r(smr(i));
        let mask = v >> 16 & 0x7FFF;
        v & SMR_VALID != 0 && (v & 0x7FFF) & !mask == sid & !mask
    };
    let mut route: Option<u32> = None; // the S2CR value that lets a stream through untranslated
    for &sid in sids {
        if let Some(i) = (0..groups).find(|&i| matches(i, sid)) {
            kprintln!("[{tag}] SMMU: stream {sid:#x}: entry {i} already (S2CR {:#x})", r(s2cr(i)));
            continue;
        }
        let Some(i) = (0..groups).find(|&i| r(smr(i)) & SMR_VALID == 0) else { return Err("no free stream-match entry") };
        let value = match route {
            Some(v) => v,
            None => {
                w(s2cr(i), S2CR_BYPASS | 0xFF);
                let back = r(s2cr(i));
                let v = if back & S2CR_TYPE == S2CR_BYPASS {
                    back
                } else {
                    // the bypass quirk: the last context bank, with translation off; shared if it is already that (the firmware's), else only if unused
                    let last = n_cb.checked_sub(1).ok_or("no context banks")?;
                    let used = (0..groups).any(|j| r(smr(j)) & SMR_VALID != 0 && r(s2cr(j)) & S2CR_TYPE == 0 && (r(s2cr(j)) & 0xFF) as usize == last);
                    let (cbar, sctlr) = (r(gr1 + 4 * last), r(cb(last)));
                    let bypass_bank = (cbar >> 16) & 3 == 1 && sctlr & 1 == 0;
                    kprintln!("[{tag}] SMMU: BYPASS reads back as {back:#x}; context bank {last}: CBAR {cbar:#x}, SCTLR {sctlr:#x}, in use {used}");
                    if used && !bypass_bank {
                        w(s2cr(i), back);
                        return Err("the last context bank is in use");
                    }
                    if !used {
                        w(cb(last), 0); // SCTLR: translation off
                        w(gr1 + 4 * last, 1 << 16); // CBAR: stage 1 translation, stage 2 bypass
                    }
                    last as u32 // S2CR: translate (type 0) through that bank
                };
                route = Some(v);
                v
            }
        };
        w(s2cr(i), value);
        w(smr(i), SMR_VALID | sid);
        kprintln!("[{tag}] SMMU: stream {sid:#x}: entry {i}: SMR {:#x}, S2CR {:#x}", r(smr(i)), r(s2cr(i)));
    }
    // global TLB sync (sTLBGSYNC 0x70; sTLBGSTATUS 0x74 bit 0 while active)
    w(SMMU + 0x70, 0);
    if !usb::wait(|| r(SMMU + 0x74) & 1 == 0) {
        return Err("TLB sync did not finish");
    }
    Ok(())
}

/// Whether the apps SMMU has stream-match entries for the packet-processing block's streams (0x720, 0x722: `iommus` of the IPA node). Reads only: a DMA from a stream
/// no entry covers is an unidentified-stream fault, which on this phone ends in the firmware's crash-dump mode (the USB controller, 2026-11-24), so the IPA's own DMA
/// waits for this answer. Printed when the modem task starts the IPA's firmware (the boot log before the USB console is up is not kept).
pub(crate) fn ipa_smmu_report() {
    const SMMU: usize = 0x1500_0000;
    let n = (usb::r(SMMU + 0x20) & 0xFF) as usize;
    for sid in [0x720u32, 0x722] {
        let mut any = false;
        for i in 0..n {
            let smr = usb::r(SMMU + 0x800 + 4 * i);
            if smr & 1 << 31 == 0 {
                continue;
            }
            let (id, mask) = (smr & 0x7FFF, smr >> 16 & 0x7FFF);
            if id & !mask == sid & !mask {
                let s2cr = usb::r(SMMU + 0xC00 + 4 * i);
                kprintln!("[ipa] SMMU stream-match {i}: SMR {smr:#x} covers stream {sid:#x}; S2CR {s2cr:#x} (type {}, context bank {})", s2cr >> 16 & 3, s2cr & 0xFF);
                any = true;
            }
        }
        if !any {
            kprintln!("[ipa] SMMU: none of {n} stream-match entries covers stream {sid:#x} (sCR0 {:#x}): the IPA's DMA would fault", usb::r(SMMU));
        }
    }
}

/// Camera stage 0 (`CAMERA-DMA-DESIGN.md`): what the apps SMMU does with the IFE's streams (mainline `iommus = <&apps_smmu 0x808 0x0>, <0x810 0x8>, <0xc08 0x0>, <0xc10 0x8>`, so 0x808, 0x810,
/// 0x818, 0xC08, 0xC10, 0xC18) and what is free. **Reads only**: nothing is written, so no camera DMA is possible after it. `COPROC_START` 7 from the camera service (role 28).
pub(crate) fn camera_smmu_report() -> i64 {
    camera_smmu_scan();
    0
}

/// Prints the report and returns how many of the six camera streams no entry covers.
fn camera_smmu_scan() -> usize {
    let mut uncovered = 0;
    const SMMU: usize = 0x1500_0000;
    let (id0, id1) = (usb::r(SMMU + 0x20), usb::r(SMMU + 0x24));
    let n = (id0 & 0xFF) as usize;
    let n_cb = (id1 & 0xFF) as usize;
    let pgshift = if id1 & 1 << 31 != 0 { 16 } else { 12 };
    let numpage = 1usize << (((id1 >> 28) & 7) + 1);
    kprintln!("[camera] SMMU: sCR0 {:#x}, {n} stream-match entries, {n_cb} context banks (page {:#x}, {numpage} global pages), sGFSR {:#x}", usb::r(SMMU), 1usize << pgshift, usb::r(SMMU + 0x48));
    let mut free = 0;
    for i in 0..n {
        if usb::r(SMMU + 0x800 + 4 * i) & 1 << 31 == 0 {
            free += 1;
        }
    }
    kprintln!("[camera] SMMU: {free} of {n} stream-match entries are free");
    for sid in [0x808u32, 0x810, 0x818, 0xC08, 0xC10, 0xC18] {
        let mut any = false;
        for i in 0..n {
            let smr = usb::r(SMMU + 0x800 + 4 * i);
            if smr & 1 << 31 == 0 {
                continue;
            }
            let (id, mask) = (smr & 0x7FFF, smr >> 16 & 0x7FFF);
            if id & !mask == sid & !mask {
                let s2cr = usb::r(SMMU + 0xC00 + 4 * i);
                kprintln!("[camera] SMMU stream {sid:#x}: entry {i}: SMR {smr:#x}, S2CR {s2cr:#x} (type {}, context bank {})", s2cr >> 16 & 3, s2cr & 0xFF);
                any = true;
            }
        }
        if !any {
            kprintln!("[camera] SMMU stream {sid:#x}: no entry covers it (a DMA from it would fault)");
            uncovered += 1;
        }
    }
    if let Some(last) = n_cb.checked_sub(1) {
        let cb = SMMU + ((numpage + last) << pgshift);
        let cbar = usb::r(SMMU + (1 << pgshift) + 4 * last);
        kprintln!("[camera] SMMU: last context bank {last}: CBAR {cbar:#x}, SCTLR {:#x} (the bank the bypass entries of USB, IPA and Wi-Fi use)", usb::r(cb));
    }
    uncovered
}

/// Camera stage 1 (`CAMERA-DMA-DESIGN.md`): entries for the IFE's six streams, routed through the firmware's bypass bank like USB's, the IPA's and Wi-Fi's (`smmu_pass`), then read back
/// (`camera_smmu_scan`): 0 only if every stream is covered. Nothing in the camera is programmed to DMA yet. `COPROC_START` 8 from the camera service (role 28).
pub(crate) fn camera_smmu_setup() -> i64 {
    if let Err(e) = smmu_pass("camera", &[0x808, 0x810, 0x818, 0xC08, 0xC10, 0xC18]) {
        kprintln!("[camera] SMMU: {e}");
        return crate::syscall::E_FULL;
    }
    if camera_smmu_scan() != 0 {
        kprintln!("[camera] SMMU: the readback does not show every stream covered");
        return crate::syscall::E_FULL;
    }
    kprintln!("[camera] SMMU: all six streams covered (read back)");
    0
}

/// Debug builds (FAJITA_WATCHDOG): the watchdog's bark is taken here and turned into a clean restart.
static WATCHDOG_ARMED: AtomicBool = AtomicBool::new(false);

pub fn irq(id: u32) -> bool {
    if id == wdog::BARK_IRQ && WATCHDOG_ARMED.load(Relaxed) {
        // (debug builds: FAJITA_CRASH_DUMP=<seconds> keeps the run going that long (the watchdog is re-armed at each bark), then stops the phone in
        // Qualcomm crash dump mode, where the host reads the whole log: scripts/read-dump-log.sh)
        if let Some(total) = option_env!("FAJITA_CRASH_DUMP").and_then(|s| s.parse::<u64>().ok()) {
            if crate::timer::now_ns() / 1_000_000_000 < total {
                wdog::arm(20);
                return true;
            }
            crate::uart::panic_print(format_args!("[fajita] debug build: time is up, stopping in crash dump mode"));
            timertest::crash_on_purpose();
        }
        crate::uart::panic_print(format_args!("[fajita] debug watchdog: time is up, restarting (the log will be in /sys/fs/pstore/console-ramoops-0)"));
        fbcon::flush();
        warm_reset();
        return true;
    }
    false
}

/// The platform's own kernel objects (52..=63 are the platform's): the touchscreen's I2C engine and its interrupt pin's register page.
/// The serial engines 10, 11 and 12 (QUP wrapper 1: the gauge's, unused, the touchscreen's; 4 pages each, 0x00A8_8000..0x00A9_4000), and the touchscreen's interrupt pin 125's register
/// page (the EAST tile at 0x0350_0000, one page a pin). Their clocks, pins and supplies are the power service's.
pub const I2C_SE: usize = 0x00A8_8000;
pub const IRQ_PIN_PAGE: usize = 0x0350_0000 + 0x1000 * 125;
pub const OBJ_TOUCH_I2C: u16 = 52;
pub const OBJ_TOUCH_PIN: u16 = 53;

/// The input task (role 14) gets the touchscreen: the I2C engine in slot 12, the interrupt pin's page in slot 13 (`user/src/touch.rs`).
/// The GPU's memory (ring, scratch, surface, microcode, the GMU's tables: `gpu_sec.rs` has the layout) and its register windows, for the display driver (role 12), which brings the GPU up
/// and owns its command queue (`user/src/gpu.rs`, `gpu/adreno.rs`). Slots 14 (the page with the CP's read and write pointers) and 30 (the memory) of its table (15 is the console's); the
/// memory's address and the layout are in its command page at `GPU3D_INFO`.
pub const OBJ_GPU3D_REGS: u16 = 54;
pub const OBJ_GPU3D_RING: u16 = 55;
/// The GPU's register blocks: the GPU's own (0x0500_0000, 64 pages: slot 12), the GMU's and its RSC (0x0506_A000.., slot 13), the GPU's two PDC blocks (slots 24 and 25). The GPU's SMMU
/// (0x0504_0000) is not among them: the kernel programs it (`IOMMU_SETUP`).
pub const OBJ_GPU3D_RBBM: u16 = 56;
pub const OBJ_GPU_GMU: u16 = PLATFORM_EXT_FIRST + 16;
pub const OBJ_GPU_PDC: u16 = PLATFORM_EXT_FIRST + 17;
pub const OBJ_GPU_PDCSEQ: u16 = PLATFORM_EXT_FIRST + 18;
pub const GPU_PAGES: usize = 0x40;
pub const GMU_BASE: usize = 0x0506_A000;
pub const GMU_PAGES: usize = 0x26;
/// The power service's windows for the GPU's CX side (slots 12..=16): four single clock-controller pages (0x44, 0x52, 0x71, 0x8C of 0x1000) and the GPU clock controller (2 pages).
pub const OBJ_PWR_GCC_G44: u16 = PLATFORM_EXT_FIRST + 19;
pub const OBJ_PWR_GCC_G52: u16 = PLATFORM_EXT_FIRST + 20;
pub const OBJ_PWR_GCC_G71: u16 = PLATFORM_EXT_FIRST + 21;
pub const OBJ_PWR_GCC_G8C: u16 = PLATFORM_EXT_FIRST + 22;
pub const OBJ_PWR_GPUCC: u16 = PLATFORM_EXT_FIRST + 23;
/// The power service's window on the PMIC arbiter's write channel of the haptics peripheral (slot 17): the channel's own 64 KiB (the first page is the registers).
pub const OBJ_PWR_PMIC: u16 = PLATFORM_EXT_FIRST + 24;
/// The modem's clock branches in the clock controller: the MSS block (page 0x8A) and the PRNG and boot ROM bus branches (pages 0x34, 0x38), for the power service.
pub const OBJ_PWR_GCC_G8A: u16 = PLATFORM_EXT_FIRST + 25;
pub const OBJ_PWR_GCC_G34: u16 = PLATFORM_EXT_FIRST + 26;
pub const OBJ_PWR_GCC_G38: u16 = PLATFORM_EXT_FIRST + 27;
/// The modem task's windows (role 25): the Q6 core's registers, the boot-loader mailbox (RMB), the always-on block's modem restart word and the PDC's modem sync reset (their pages).
pub const OBJ_MSS_Q6: u16 = PLATFORM_EXT_FIRST + 28;
pub const OBJ_MSS_RMB: u16 = PLATFORM_EXT_FIRST + 29;
pub const OBJ_MSS_AOSS: u16 = PLATFORM_EXT_FIRST + 30;
pub const OBJ_MSS_PDC: u16 = PLATFORM_EXT_FIRST + 31;
/// The modem's halt registers (three pages of TCSR: Q6, modem, NoC ports) and the MBA's memory (the phone's `mba_region`, 2 MiB). The modem task is handed these as capabilities; what it
/// does with the memory (`MEM_ASSIGN`) is its own business.
pub const OBJ_MSS_HALT: u16 = PLATFORM_EXT_FIRST + 32;
pub const OBJ_MSS_MBA: u16 = PLATFORM_EXT_FIRST + 33;
/// Where the modem image's metadata (ELF headers and hash segment) is put for the MBA to authenticate: 16 KiB of the unmanaged DRAM (`scm::SCM_BUF` + 64 KiB;
/// the first page of `SCM_BUF` holds the argument lists of the memory-assignment call).
pub const OBJ_MSS_META: u16 = PLATFORM_EXT_FIRST + 34;
pub const META_REGION: u64 = 0x9801_0000;
pub const META_REGION_SIZE: u64 = 0x4000;
/// The modem's own memory (the phone's `modem_region@0x8e000000`, 120 MiB): where the modem image's segments are loaded.
pub const OBJ_MSS_REGION: u16 = PLATFORM_EXT_FIRST + 35;
/// The firmware archive the boot image carries after the RAM disk (see `ram_disk`): signed images of this phone's own (modem boot image, ...), never part of the kernel. Only the firmware
/// store (role 26) holds a capability on it, read-only; every other task asks the store (`user/src/fwd.rs`).
pub const OBJ_FW_ARCHIVE: u16 = PLATFORM_EXT_FIRST + 36;
/// Where the USB serial port's `load` command puts what the host sends (FAJITA_MODEM_LOAD and FAJITA_USB_PUSH builds): a page of header (see `usbdev.rs`), then the data. Read by the
/// modem task (FAJITA_MODEM_LOAD) and, read-only, by the conductor (FAJITA_USB_PUSH: slot [`PUSH_SLOT`], packages the host pushes, `scripts/phone-push.sh`).
pub const OBJ_MSS_STAGE: u16 = PLATFORM_EXT_FIRST + 37;
/// A page the USB `touch` command (`usbdev.rs`) writes fingers into and the input task (role 14, slot 19) reads: debugging from the host (`scripts/phone-ctl.py`), only in FAJITA_TOUCH_INJECT
/// builds (anyone with the cable can touch the screen then: never in a build that is shared). Word 0 counts the entries
/// written; entry `n` is the four words at 4 + 4 * (n % 60): [kind (0 down, 1 move, 2 up), x, y (pixels), n].
pub const OBJ_INJECT: u16 = PLATFORM_EXT_FIRST + 47;
pub static INJECT_AT: AtomicUsize = AtomicUsize::new(0);
/// The modem's staging buffer (FAJITA_MODEM_LOAD): the modem image's 57.5 MiB of segments, rounded up, and the header page.
pub const STAGE_PAGES: usize = 15360 + 1;
/// The buffer of the USB `load` command in FAJITA_USB_PUSH builds (packages and drivers): 16 MiB and the header page. Its own memory, so a push never overwrites the modem
/// image, which a restarted modem driver reads again.
pub const PUSH_PAGES: usize = 4096 + 1;
pub const OBJ_PUSH_STAGE: u16 = PLATFORM_EXT_FIRST + 95;
/// The buffers between the USB controller and the file-transfer service (role 29, `user/src/mtpd.rs`): a page of counters, [`MTP_BUF_PAGES`] from the computer, as many to it.
pub const OBJ_MTP: u16 = PLATFORM_EXT_FIRST + 96;
/// The USB device driver's (role 30) windows: the controller, the wrapper's page, the DMA page, the kernel log's ring and the switches' page (`usbdev.rs`).
pub const OBJ_USBD_REGS: u16 = PLATFORM_EXT_FIRST + 84;
pub const OBJ_USBD_WRAPPER: u16 = PLATFORM_EXT_FIRST + 85;
pub const OBJ_USBD_DMA: u16 = PLATFORM_EXT_FIRST + 86;
pub const OBJ_USBD_LOG: u16 = PLATFORM_EXT_FIRST + 87;
pub const OBJ_USBD_CTL: u16 = PLATFORM_EXT_FIRST + 88;
/// The power service's USB windows (its slots 24..=29): the clock controller's pages 0x0F, 0x05, 0x82, 0x6A and 0x12, and the USB 2 PHY.
pub const OBJ_PWR_USB: [u16; 6] = [PLATFORM_EXT_FIRST + 89, PLATFORM_EXT_FIRST + 90, PLATFORM_EXT_FIRST + 91, PLATFORM_EXT_FIRST + 92, PLATFORM_EXT_FIRST + 93, PLATFORM_EXT_FIRST + 94];
pub const MTP_BUF_PAGES: usize = 16;
pub static MTP_AT: AtomicUsize = AtomicUsize::new(0);
/// Physical address of the modem's staging buffer (0: none).
pub static MODEM_STAGE_AT: AtomicUsize = AtomicUsize::new(0);
/// The conductor's slot for the staging buffer in FAJITA_USB_PUSH builds (the contract is the general tree's `user/src/programs.rs`, `dev_push`: a program package the host
/// sent, installed for the session and restarted without a new boot). Debugging only: anyone with the cable can replace a program then (it must still be signed with a key
/// the image trusts), so such a build is never shared.
pub const PUSH_SLOT: usize = 31;
pub static STAGE_AT: AtomicUsize = AtomicUsize::new(0);
/// The whole shared-memory region (2 MiB at 0x8600_0000), read-only for the modem task in FAJITA_MODEM_LOAD builds: where the modem publishes its SMP2P entry once it runs.
pub const OBJ_SMEM_ALL: u16 = PLATFORM_EXT_FIRST + 38;
/// The apps' mailbox page and the shared memory's hardware lock page, for the modem task's SMP2P handshake (the audio ones exist only in audio builds).
pub const OBJ_MSS_MBOX: u16 = PLATFORM_EXT_FIRST + 39;
pub const OBJ_MSS_MUTEX: u16 = PLATFORM_EXT_FIRST + 40;
/// The modem's remote-filesystem memory (see `ram_hole`): where it expects it, kept out of the allocator, the modem task may hand it to the modem's side.
pub const OBJ_MSS_RMTFS: u16 = PLATFORM_EXT_FIRST + 41;
/// The always-on processor's message RAM (`aoss_qmp`, one page at 0x0C30_0000): where the modem task tells it the modem image is loaded (QMP, as `qcom_q6v5_prepare` does).
pub const OBJ_MSS_QMP: u16 = PLATFORM_EXT_FIRST + 42;
/// The packet-processing block (FAJITA_IPA_START builds, modem task only): its registers and its own memory (`ipa-reg` 0x01E4_0000 + 0x7000 and `ipa-shared` 0x01E4_7000 +
/// 0x2000 of sdm845.dtsi, one window), and its DMA engine's registers (`gsi`, 0x01E0_4000 + 0x2C000).
pub const OBJ_IPA_REGS: u16 = PLATFORM_EXT_FIRST + 48;
pub const OBJ_IPA_GSI: u16 = PLATFORM_EXT_FIRST + 49;
pub const IPA_REGS_PA: usize = 0x01E4_0000;
pub const IPA_GSI_PA: usize = 0x01E0_4000;
/// The packet-processing block's DMA memory (FAJITA_IPA_SETUP builds): kernel-owned contiguous RAM, zeroed, mapped write-combining (normal, not cached) by modemd, which
/// lays out the GSI rings, the immediate-command payloads, the routing/filter tables and the receive buffers in it and learns its address with `cap_info`.
static IPA_DMA_UP: AtomicBool = AtomicBool::new(false);
pub const OBJ_IPA_DMA: u16 = PLATFORM_EXT_FIRST + 50;
/// The WLAN firmware's memory (FAJITA_WLAN builds, modem task only): `wlan_msa_mem` of sdm845.dtsi, 1 MiB at 0x8DF0_0000, kept out of the allocator (`ram_hole`); the modem task
/// tells the WLAN firmware where it is and hands it to the modem, the WLAN firmware and its copy engines (`MEM_ASSIGN`), as ath10k does.
pub const OBJ_WLAN_MSA: u16 = PLATFORM_EXT_FIRST + 51;
pub const WLAN_MSA_PA: usize = 0x8DF0_0000;
pub const WLAN_MSA_BYTES: usize = 0x10_0000;
/// The WLAN block's copy engines (FAJITA_WLAN builds, modem task only, for now): CE 0..11 and their wrapper (`membase` 0x1880_0000 of the wifi node + 0x24_0000, 13 pages), the
/// shadow write-index registers (+ 0x3_2000, one page), and DMA memory for the rings and buffers (kernel-owned, contiguous, zeroed, write-combining, as the IPA's).
pub const OBJ_WLAN_CE: u16 = PLATFORM_EXT_FIRST + 52;
pub const OBJ_WLAN_SHADOW: u16 = PLATFORM_EXT_FIRST + 53;
pub const OBJ_WLAN_DMA: u16 = PLATFORM_EXT_FIRST + 54;
pub const WLAN_MEMBASE: usize = 0x1880_0000;
pub const WLAN_DMA_PAGES: usize = 256;
static WLAN_DMA_UP: AtomicBool = AtomicBool::new(false);
/// The Wi-Fi driver's two pages for the Settings app (FAJITA_WLAN builds; Metallium-networking `metallium_wifi::page`): its status page (the driver writes, Settings reads) and
/// the command page (Settings writes, the driver reads). The modem task (the driver, for now) maps both; the screen task holds them only to give them to Settings
/// (window service `op::WIFI`), slots 27 and 28.
pub const OBJ_WIFI_STATUS: u16 = PLATFORM_EXT_FIRST + 55;
pub const OBJ_WIFI_CMD: u16 = PLATFORM_EXT_FIRST + 56;
/// Both pages as one object (status, then commands), for the modem task: its capability table has no two slots to spare. The frame exchange follows them
/// (`metallium_wifi::page::frames`, 9 pages: Ethernet frames between modemd and the network driver), in the same object for modemd and as `OBJ_WIFI_FRAMES`
/// for the network driver (role 18, `wlan-net`), which serves `netd` as a virtio-net driver would.
pub const OBJ_WIFI_BOTH: u16 = PLATFORM_EXT_FIRST + 57;
pub const OBJ_WIFI_FRAMES: u16 = PLATFORM_EXT_FIRST + 58;
const WIFI_FRAME_PAGES: usize = 9;
static WIFI_PAGES_UP: AtomicBool = AtomicBool::new(false);
pub const IPA_DMA_PAGES: usize = 64;
/// The storage controller task's windows (role 27, `FAJITA_UFS`): the clock controller's UFS page (0x77: the UFS clocks' and power domain's status words), the host controller (3 pages at
/// 0x01D8_4000) and its PHY (one page at 0x01D8_7000). Read-only recon first: the boot loader has the controller running when it hands over, and a read of a gated block hangs the bus.
pub const OBJ_UFS_GCC: u16 = PLATFORM_EXT_FIRST + 43;
pub const OBJ_UFS_HC: u16 = PLATFORM_EXT_FIRST + 44;
pub const OBJ_UFS_PHY: u16 = PLATFORM_EXT_FIRST + 45;
/// The storage task's DMA memory (32 pages of unmanaged DRAM at 0x9900_0000, device-mapped so the controller and the task see the same bytes): the transfer request list, the command and
/// response frames and the data buffer. The controller's addresses are physical (the survey found its list in DRAM at 0x9BAA_A000, and the boot loader left no translation in front of it).
pub const OBJ_UFS_DMA: u16 = PLATFORM_EXT_FIRST + 46;
pub const UFS_DMA_PA: usize = 0x9900_0000;
pub const RMTFS_PA: usize = 0xF5B0_0000;
pub const RMTFS_BYTES: usize = 0x20_2000;
/// Set when the boot image carried an archive: the store runs and its clients get a send right.
static FW_UP: AtomicBool = AtomicBool::new(false);
/// Where the archive lies in the kernel's memory (physical address, bytes), for the two images the kernel itself hands to the secure monitor (`fw_image`).
static FW_AT: (AtomicUsize, AtomicUsize) = (AtomicUsize::new(0), AtomicUsize::new(0));
/// The archive's image numbers the kernel loads: the audio DSP's firmware (`audio.rs`) and the GPU's zap shader (`gpu_sec.rs`). The other images are the firmware store's to give out.
pub const FW_ADSP: u32 = 4;
pub const FW_ZAP: u32 = 5;
pub const FW_IPA: u32 = 9;
/// The modem image's segments (FAJITA_MODEM_BUNDLE), unpacked at boot into the modem's staging buffer ([`OBJ_MSS_STAGE`]).
pub const FW_MODEM: u32 = 14;

/// What the packer's blocks need as scratch in the decoder (`scripts/mkfwarchive.py`, `BLOCK`), in pages.
const FW_SCRATCH_PAGES: usize = 8;

/// Image `id` of the archive: the stored bytes and the real length.
fn fw_find(id: u32) -> Option<(&'static [u8], usize)> {
    let (pa, len) = (FW_AT.0.load(Relaxed), FW_AT.1.load(Relaxed));
    if pa == 0 || len < 8 {
        return None;
    }
    // SAFETY: `ram_disk` allocated `len` bytes at `pa` for the archive, filled them, and keeps them for the kernel's life; nothing but the store maps it, read-only.
    let a = unsafe { core::slice::from_raw_parts(crate::frame::phys::va(pa) as *const u8, len) };
    let le = |at: usize| a.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    if &a[..4] != b"MFW2" {
        return None;
    }
    for i in 0..le(4)?.min(64) {
        let e = 8 + 16 * i;
        if le(e)? != id as usize {
            continue;
        }
        let (off, stored, raw) = (le(e + 4)?, le(e + 8)?, le(e + 12)?);
        return (stored <= raw && raw <= 64 << 20).then_some((a.get(off..off.checked_add(stored)?)?, raw));
    }
    None
}

/// Unpack image `id` into the start of `out` (no second copy of a large image): its length, or `None` when there is none, it does not fit or does not unpack.
fn fw_into(id: u32, out: &mut [u8]) -> Option<usize> {
    let (packed, raw) = fw_find(id)?;
    let out = out.get_mut(..raw)?;
    if packed.len() == raw {
        out.copy_from_slice(packed);
        return Some(raw);
    }
    let at = mem::alloc_contig(FW_SCRATCH_PAGES, mem::OWNER_KERNEL)?;
    // SAFETY: the run just allocated, ours alone until freed below.
    let scratch = unsafe { core::slice::from_raw_parts_mut(crate::frame::phys::va(at) as *mut u8, FW_SCRATCH_PAGES * mem::PAGE) };
    let r = metallium_zstd::lite::decompress_with(packed, out, scratch);
    for p in 0..FW_SCRATCH_PAGES {
        mem::free(at + p * mem::PAGE);
    }
    (r == Ok(raw)).then_some(raw)
}

/// Call `f` with image `id` of the firmware archive. The archive's table (see `user/src/fwd.rs`) is checked against the archive's size, so a bad table gives `None`. An image stored packed
/// (a Zstandard frame) is unpacked first into frames taken for the purpose and given back after `f`; `None` too when there is no memory for them or the frame is bad. The kernel only passes
/// these bytes to the secure monitor, which decides whether they are genuine; no task can write the archive (the store maps it read-only).
pub fn fw_with<R>(id: u32, f: impl FnOnce(&[u8]) -> R) -> Option<R> {
    let (packed, raw) = fw_find(id)?;
    if packed.len() == raw {
        return Some(f(packed));
    }
    let pages = raw.div_ceil(mem::PAGE);
    let Some(at) = mem::alloc_contig(pages + FW_SCRATCH_PAGES, mem::OWNER_KERNEL) else {
        kprintln!("[fw] no contiguous memory to unpack image {id} ({raw} bytes)");
        return None;
    };
    // SAFETY: the run just allocated is `pages` pages for the image and `FW_SCRATCH_PAGES` for the decoder, both ours alone until freed below.
    let (out, scratch) = unsafe {
        (
            core::slice::from_raw_parts_mut(crate::frame::phys::va(at) as *mut u8, raw),
            core::slice::from_raw_parts_mut(crate::frame::phys::va(at + pages * mem::PAGE) as *mut u8, FW_SCRATCH_PAGES * mem::PAGE),
        )
    };
    let r = match metallium_zstd::lite::decompress_with(packed, out, scratch) {
        Ok(n) if n == raw => Some(f(out)),
        _ => {
            kprintln!("[fw] image {id}: the stored frame does not unpack to {raw} bytes");
            None
        }
    };
    for p in 0..pages + FW_SCRATCH_PAGES {
        mem::free(at + p * mem::PAGE);
    }
    r
}
/// The last 16 bytes of the initrd when it carries an archive: this magic, then the archive's length in bytes. The archive (a multiple of 8 bytes) lies right before them, after the disk image
/// (padded to whole pages by `scripts/build-metallium.sh`).
const FW_TRAILER_MAGIC: u64 = 0x5452_4157_4657_4D46;
/// Where the modem's boot image (MBA) is loaded: the phone's `mba_region@0x96600000`.
pub const MBA_REGION: u64 = 0x9660_0000;
pub const MBA_REGION_SIZE: u64 = 0x20_0000;
/// The haptics peripheral of the PMI8998: slave 3, peripheral 0xC0.
const HAPTICS_PPID: u32 = 0x3C0;
/// The display flip: the second scanned-out buffer (slot 27, inside the splash region, 10 MiB after the first) and the display pipe's register block (slot 26); the kernel's
/// words for them are in the command page at `HANDOVER_INFO` + 32 (the CTL_FLUSH bits of the pipe, the second buffer's address, the first one's).
pub const OBJ_FRONT2: u16 = 60;
pub const OBJ_MDP_PIPE: u16 = 61;
/// The PMIC arbiter's channel table (2 pages, slot 16) and its observer channels of execution environment 0 (16 pages, slot 17), for the input task's hardware keys (`user/src/buttons.rs`).
pub const OBJ_SPMI_CORE: u16 = 62;
pub const OBJ_SPMI_OBS: u16 = 63;
/// The display driver's (role 12) windows for the panel's brightness command: DSI controller 0's registers (slot 18) and the page of the splash region where the command packet is built
/// (slot 19; 32 MiB into the region, far behind the scanned-out buffers). From the platform's extension range of object numbers (`PLATFORM_EXT_FIRST`..).
pub const OBJ_DSI: u16 = PLATFORM_EXT_FIRST + 0;
/// The platform power service's (role 24) windows, from the platform's extension range: the clock controller's page with serial engine 4's branches and clock root (slot 1),
/// its page with the branch vote register (slot 2), pins 49..=61 of the north tile (slot 3: the touchscreen's, the gauge's and the quaternary MI2S port's), the two pins of the amplifier's
/// I2C bus (slot 4), the clock controller's page with wrapper 1's branches and serial engines 2 and 4's clock roots (slot 5), pin 99 (slot 7) and the touchscreen's interrupt pin 125
/// (slot 8, `OBJ_TOUCH_PIN`); the endpoint is slot 0.
pub const OBJ_PWR_GCC_SE4: u16 = PLATFORM_EXT_FIRST + 2;
pub const OBJ_PWR_GCC_VOTE: u16 = PLATFORM_EXT_FIRST + 3;
pub const OBJ_PWR_PINS_NORTH: u16 = PLATFORM_EXT_FIRST + 4;
pub const OBJ_PWR_PINS_I2C: u16 = PLATFORM_EXT_FIRST + 5;
pub const OBJ_PWR_GCC_QUP1: u16 = PLATFORM_EXT_FIRST + 6;
pub const OBJ_PWR_PIN99: u16 = PLATFORM_EXT_FIRST + 7;
/// The RPMh window (the apps RSC's DRV 2, its first page: the id register and TCS 0), the command database the boot firmware left (32 pages) and pin 88 (the touchscreen's 1.8 V
/// switch; EAST tile): slots 9, 10 and 11.
pub const OBJ_PWR_RPMH: u16 = PLATFORM_EXT_FIRST + 8;
pub const OBJ_PWR_CMDDB: u16 = PLATFORM_EXT_FIRST + 9;
pub const OBJ_PWR_PIN88: u16 = PLATFORM_EXT_FIRST + 10;
/// The camera clock controller (SDM845 camcc, 16 pages) and GCC's camera page (0xB), for the power service (`user/src/powerd.rs`, camera power).
pub const OBJ_PWR_CAMCC: u16 = PLATFORM_EXT_FIRST + 59;
pub const OBJ_PWR_GCC_G0B: u16 = PLATFORM_EXT_FIRST + 60;
/// The camera control interface (CCI, the sensors' I2C master), 4 pages at 0x0AC4_A000.
pub const OBJ_PWR_CCI: u16 = PLATFORM_EXT_FIRST + 61;
/// The SOUTH tile's pin registers of GPIO 13..=20 (master clocks 0..3 and the two CCI buses), 8 pages.
pub const OBJ_PWR_PINS_CAM: u16 = PLATFORM_EXT_FIRST + 62;
/// The EAST tile's pin registers of GPIO 8..=28 (21 pages; only the pins that tile has answer): the sensors' reset and supply enables.
pub const OBJ_PWR_PINS_CAME: u16 = PLATFORM_EXT_FIRST + 63;
/// Single pins of the other two sensors (vendor wiring): GPIO 23 (SOUTH: rear 1's reset), 78 (EAST: its analogue enable), 79 (NORTH: its digital enable), 104 and 117 (NORTH: the front sensor's).
pub const OBJ_PWR_PIN_S23: u16 = PLATFORM_EXT_FIRST + 64;
pub const OBJ_PWR_PIN_E78: u16 = PLATFORM_EXT_FIRST + 65;
pub const OBJ_PWR_PIN_N79: u16 = PLATFORM_EXT_FIRST + 66;
pub const OBJ_PWR_PIN_N104: u16 = PLATFORM_EXT_FIRST + 67;
pub const OBJ_PWR_PIN_N117: u16 = PLATFORM_EXT_FIRST + 68;
/// The camera's receive side, first chain: CSID 0 (1 page at 0x0ACB_3000), CSI PHY 0 (1 page at 0x0AC6_5000) and VFE 0 (4 pages at 0x0ACA_F000).
pub const OBJ_PWR_PIN_N31: u16 = PLATFORM_EXT_FIRST + 76; // GPIO 31, the main camera's lens motor supply enable
pub const OBJ_PWR_CPUFREQ0: u16 = PLATFORM_EXT_FIRST + 77; // the CPU frequency controller, little cluster domain (0x17D4_3000, 0x1400 bytes)
pub const OBJ_PWR_CPUFREQ1: u16 = PLATFORM_EXT_FIRST + 78; // and the big cluster's (0x17D4_5800: the window starts on the page before)
pub const OBJ_CAM_CSID0: u16 = PLATFORM_EXT_FIRST + 69;
pub const OBJ_CAM_CSIPHY0: u16 = PLATFORM_EXT_FIRST + 70;
pub const OBJ_CAM_VFE0: u16 = PLATFORM_EXT_FIRST + 71;
pub const OBJ_CAM_CSIPHY1: u16 = PLATFORM_EXT_FIRST + 72;
pub const OBJ_CAM_CSIPHY2: u16 = PLATFORM_EXT_FIRST + 73;
pub const OBJ_CAM_CSIPHY3: u16 = PLATFORM_EXT_FIRST + 74;
/// Camera stage 2 (`CAMERA-DMA-DESIGN.md`): the capture pool, 4 MiB of contiguous kernel-owned memory below 4 GiB (the VFE's address registers are 32 bits), filled with the canary
/// byte so a capture can show that nothing outside its frame was written. Camera builds only; the camera service's slot 19.
pub const OBJ_CAM_POOL: u16 = crate::obj::OBJ_CAMERA_POOL; // (PLATFORM_EXT_FIRST + 75: the generic kernel hands programs with the camera permission a read-only copy)
pub const CAM_POOL_PAGES: usize = 4096; // 16 MiB: three 1280-line RAW10 frames (1,152,000 bytes each) in the first 4 MiB, a 2328x1748 still (5,086,680 bytes) from 4 MiB
pub const CAM_CANARY: u8 = 0xA5;
pub const OBJ_DSI_PKT: u16 = PLATFORM_EXT_FIRST + 1;
pub const DSI0: usize = 0x0AE9_4000;
pub const DSI_PKT_OFF: usize = 0x200_0000;
/// The audio service's (role 20) objects: the amplifier's I2C engine (slot 1), the shared-memory partition with the audio DSP (2),
/// the mailbox page that raises its interrupt (3), the shared memory's hardware mutex (4), and the sample ring shared with the shell (5; the client side is the general tree's).
pub const OBJ_AUDIO_SE: u16 = PLATFORM_EXT_FIRST + 11;
pub const OBJ_AUDIO_SMEM: u16 = PLATFORM_EXT_FIRST + 12;
pub const OBJ_AUDIO_MAILBOX: u16 = PLATFORM_EXT_FIRST + 13;
pub const OBJ_AUDIO_MUTEX: u16 = PLATFORM_EXT_FIRST + 14;
pub const OBJ_AUDIO_RING: u16 = PLATFORM_EXT_FIRST + 15;
pub const AUDIO_RING_PAGES: usize = 65;
/// The SLIMbus (microphone path, `docs/mic-oneplus6t-wiring.md`): the bus's BAM (slot 8), the apps-side NGD block (slot 9) and one DMA page for the BAM's descriptors and message buffers (slot 10).
pub const OBJ_AUDIO_SLIMBAM: u16 = PLATFORM_EXT_FIRST + 79;
pub const OBJ_AUDIO_SLIMNGD: u16 = PLATFORM_EXT_FIRST + 81;
pub const OBJ_AUDIO_SLIMDMA: u16 = PLATFORM_EXT_FIRST + 82;
/// The microphone codec's reset pin: GPIO 64's pin registers (NORTH tile, `pinctrl-sdm845.c`), one page, audio slot 11.
pub const OBJ_AUDIO_PIN64: u16 = PLATFORM_EXT_FIRST + 83;
/// The message queues' memory, write-combined: the receive pipe's descriptor FIFO (32 KiB, as Linux gives a pipe), the transmit pipe's, and a page of message buffers.
pub const SLIM_DMA_PAGES: usize = 17;
static AUDIO_UP: AtomicBool = AtomicBool::new(false);
static FLIP_UP: AtomicBool = AtomicBool::new(false);
/// The screen snapshot for the window service's capture (`GPU_SNAPSHOT`): a quarter of the screen each way, 32 bits a pixel, in cached memory. The display driver (role 12) fills it from
/// the scanned-out buffer, which it maps cached (slot 28); the window service (role 13) reads it (slot 20), where the CPU's reads of the write-combining buffers are far too slow.
pub const OBJ_SNAPSHOT: u16 = PLATFORM_EXT_FIRST + 80;
pub const SNAPSHOT_PAGES: usize = 155;
static SNAP_UP: AtomicBool = AtomicBool::new(false);
/// The two scanned-out buffers as one region (physical address, bytes), for the GPU to copy into (`gpu3d`); 0 when there is only one.
static FRONTS: [AtomicUsize; 2] = [AtomicUsize::new(0), AtomicUsize::new(0)];
pub const GPU3D_INFO: usize = 0x140;
pub const GPU3D_MAGIC: u32 = 0x4433_5047;

pub fn boot_caps(role: u8, grant: &mut dyn FnMut(usize, Kind, u16, Rights)) {
    if role == 12 && GPU3D_UP.load(Relaxed) {
        grant(14, Kind::Memory, OBJ_GPU3D_REGS, R_MAP | R_WRITE | R_INFO);
        grant(30, Kind::Memory, OBJ_GPU3D_RING, R_MAP | R_WRITE | R_INFO);
        grant(12, Kind::Memory, OBJ_GPU3D_RBBM, R_MAP | R_WRITE | R_INFO);
        grant(13, Kind::Memory, OBJ_GPU_GMU, R_MAP | R_WRITE | R_INFO);
        grant(24, Kind::Memory, OBJ_GPU_PDC, R_MAP | R_WRITE | R_INFO);
        grant(25, Kind::Memory, OBJ_GPU_PDCSEQ, R_MAP | R_WRITE | R_INFO);
        grant(20, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service: the GPU's CX side, the voltage levels
    }
    if role == 12 && FW_UP.load(Relaxed) {
        grant(21, Kind::Endpoint, crate::ipc::EP_FWD, R_SEND); // the firmware store: the GPU's GMU firmware and CP microcode
    }
    if role == 12 {
        grant(18, Kind::Memory, OBJ_DSI, R_MAP | R_WRITE | R_INFO);
        grant(19, Kind::Memory, OBJ_DSI_PKT, R_MAP | R_WRITE | R_INFO);
    }
    if role == 12 && SNAP_UP.load(Relaxed) {
        grant(28, Kind::Memory, OBJ_SNAPSHOT, R_MAP | R_WRITE | R_INFO);
    }
    if role == 13 && SNAP_UP.load(Relaxed) {
        grant(20, Kind::Memory, OBJ_SNAPSHOT, R_MAP | R_WRITE | R_INFO); // (mapped writable only so that the CPU's cache lines of it can be dropped before a read; it never writes)
    }
    if role == 12 && FLIP_UP.load(Relaxed) {
        grant(26, Kind::Memory, OBJ_MDP_PIPE, R_MAP | R_WRITE | R_INFO);
        grant(27, Kind::Memory, OBJ_FRONT2, R_MAP | R_WRITE | R_INFO);
    }
    if role == 18 && WIFI_PAGES_UP.load(Relaxed) {
        // the network driver for the Wi-Fi (`wlan-net`): netd's endpoint, its packet buffers, its ring, its kick, and the frames modemd exchanges (the slots
        // of the virtio-net driver, which this machine does not have)
        grant(0, Kind::Endpoint, crate::ipc::EP_NET, R_SEND);
        grant(4, Kind::Memory, OBJ_NET_BUFS, R_MAP | R_WRITE);
        grant(5, Kind::Memory, OBJ_NET_RING, R_MAP | R_WRITE);
        grant(6, Kind::Irq, IRQ_NET, R_RECV);
        grant(7, Kind::Memory, OBJ_WIFI_FRAMES, R_MAP | R_WRITE);
    }
    if role == 13 && WIFI_PAGES_UP.load(Relaxed) {
        grant(27, Kind::Memory, OBJ_WIFI_STATUS, R_MAP | R_GRANT); // (only to give on, read only, to the Settings app)
        grant(28, Kind::Memory, OBJ_WIFI_CMD, R_MAP | R_WRITE | R_GRANT);
    }
    if role == 13 && AUDIO_UP.load(Relaxed) {
        grant(10, Kind::Endpoint, crate::ipc::EP_AUDIO, R_SEND); // `play`
        grant(11, Kind::Memory, OBJ_AUDIO_RING, R_MAP | R_WRITE);
    }
    if role == 24 {
        grant(0, Kind::Endpoint, crate::ipc::EP_POWERD, R_RECV);
        grant(1, Kind::Memory, OBJ_PWR_GCC_SE4, R_MAP | R_WRITE | R_INFO);
        grant(2, Kind::Memory, OBJ_PWR_GCC_VOTE, R_MAP | R_WRITE | R_INFO);
        grant(3, Kind::Memory, OBJ_PWR_PINS_NORTH, R_MAP | R_WRITE | R_INFO);
        grant(4, Kind::Memory, OBJ_PWR_PINS_I2C, R_MAP | R_WRITE | R_INFO);
        grant(5, Kind::Memory, OBJ_PWR_GCC_QUP1, R_MAP | R_WRITE | R_INFO);
        grant(7, Kind::Memory, OBJ_PWR_PIN99, R_MAP | R_WRITE | R_INFO);
        grant(8, Kind::Memory, OBJ_TOUCH_PIN, R_MAP | R_WRITE | R_INFO);
        grant(9, Kind::Memory, OBJ_PWR_RPMH, R_MAP | R_WRITE | R_INFO);
        grant(10, Kind::Memory, OBJ_PWR_CMDDB, R_MAP | R_WRITE | R_INFO); // (a device window is always mapped writable: the service only reads it)
        grant(11, Kind::Memory, OBJ_PWR_PIN88, R_MAP | R_WRITE | R_INFO);
        grant(12, Kind::Memory, OBJ_PWR_GCC_G44, R_MAP | R_WRITE | R_INFO);
        grant(13, Kind::Memory, OBJ_PWR_GCC_G52, R_MAP | R_WRITE | R_INFO);
        grant(14, Kind::Memory, OBJ_PWR_GCC_G71, R_MAP | R_WRITE | R_INFO);
        grant(21, Kind::Memory, OBJ_PWR_GCC_G8C, R_MAP | R_WRITE | R_INFO);
        grant(16, Kind::Memory, OBJ_PWR_GPUCC, R_MAP | R_WRITE | R_INFO);
        grant(17, Kind::Memory, OBJ_PWR_PMIC, R_MAP | R_WRITE | R_INFO);
        grant(18, Kind::Memory, OBJ_PWR_GCC_G8A, R_MAP | R_WRITE | R_INFO);
        grant(19, Kind::Memory, OBJ_PWR_GCC_G34, R_MAP | R_WRITE | R_INFO);
        grant(20, Kind::Memory, OBJ_PWR_GCC_G38, R_MAP | R_WRITE | R_INFO);
        grant(22, Kind::Memory, OBJ_PWR_CPUFREQ0, R_MAP | R_WRITE | R_INFO);
        grant(23, Kind::Memory, OBJ_PWR_CPUFREQ1, R_MAP | R_WRITE | R_INFO);
        if usbdev::CTL_AT.load(Relaxed) != 0 {
            for (slot, obj) in (24..).zip(OBJ_PWR_USB) {
                grant(slot, Kind::Memory, obj, R_MAP | R_WRITE | R_INFO);
            }
        }
    }
    if role == 4 && option_env!("FAJITA_UFS").is_some() {
        grant(8, Kind::Memory, OBJ_UFS_GCC, R_MAP | R_WRITE | R_INFO);
        grant(9, Kind::Memory, OBJ_UFS_HC, R_MAP | R_WRITE | R_INFO);
        grant(10, Kind::Memory, OBJ_UFS_PHY, R_MAP | R_WRITE | R_INFO);
        grant(11, Kind::Memory, OBJ_UFS_DMA, R_MAP | R_WRITE | R_INFO);
    }
    if role == 27 {
        grant(1, Kind::Memory, OBJ_UFS_GCC, R_MAP | R_WRITE | R_INFO);
        grant(2, Kind::Memory, OBJ_UFS_HC, R_MAP | R_WRITE | R_INFO);
        grant(3, Kind::Memory, OBJ_UFS_PHY, R_MAP | R_WRITE | R_INFO);
        grant(4, Kind::Memory, OBJ_UFS_DMA, R_MAP | R_WRITE | R_INFO);
    }
    if role == 28 {
        grant(0, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service: the sensors' I/O rail
        for (slot, obj) in [(1, OBJ_PWR_CAMCC), (2, OBJ_PWR_GCC_G0B), (3, OBJ_PWR_CCI), (4, OBJ_PWR_PINS_CAM), (5, OBJ_PWR_PINS_CAME), (6, OBJ_PWR_PIN_S23), (7, OBJ_PWR_PIN_E78), (8, OBJ_PWR_PIN_N79), (9, OBJ_PWR_PIN_N104), (10, OBJ_PWR_PIN_N117), (14, OBJ_PWR_PIN_N31), (11, OBJ_CAM_CSID0), (12, OBJ_CAM_CSIPHY0), (13, OBJ_CAM_VFE0), (16, OBJ_CAM_CSIPHY1), (17, OBJ_CAM_CSIPHY2), (18, OBJ_CAM_CSIPHY3)] {
            grant(slot, Kind::Memory, obj, R_MAP | R_WRITE | R_INFO);
        }
        if option_env!("FAJITA_CAMERA").is_some() {
            grant(19, Kind::Memory, OBJ_CAM_POOL, R_MAP | R_WRITE | R_INFO); // the capture pool (slot 15 is the console)
            grant(20, Kind::Endpoint, crate::ipc::EP_CAMERA, R_RECV); // the camera service's endpoint: programs with the camera permission call it
        }
    }
    if role == 26 && FW_UP.load(Relaxed) {
        grant(0, Kind::Endpoint, crate::ipc::EP_FWD, R_RECV);
        grant(1, Kind::Memory, OBJ_FW_ARCHIVE, R_MAP | R_INFO); // read-only: the store never writes it
    }
    if role == 30 && usbdev::CTL_AT.load(Relaxed) != 0 {
        // the USB device driver: the controller and its wrapper, its interrupt, its DMA page, the log ring (read only), the switches' page, the buffers
        grant(0, Kind::Memory, OBJ_USBD_REGS, R_MAP | R_WRITE);
        grant(1, Kind::Memory, OBJ_USBD_WRAPPER, R_MAP | R_WRITE);
        grant(2, Kind::Irq, IRQ_USB, R_RECV);
        grant(9, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service: the port's power and PHY
        grant(3, Kind::Memory, OBJ_USBD_DMA, R_MAP | R_WRITE | R_INFO);
        grant(4, Kind::Memory, OBJ_USBD_LOG, R_MAP);
        grant(5, Kind::Memory, OBJ_USBD_CTL, R_MAP | R_WRITE);
        if MTP_AT.load(Relaxed) != 0 {
            grant(6, Kind::Memory, OBJ_MTP, R_MAP | R_WRITE | R_INFO);
        }
        let stage = STAGE_AT.load(Relaxed);
        if stage != 0 {
            let obj = if stage == MODEM_STAGE_AT.load(Relaxed) { OBJ_MSS_STAGE } else { OBJ_PUSH_STAGE };
            grant(7, Kind::Memory, obj, R_MAP | R_WRITE | R_INFO);
        }
        if option_env!("FAJITA_TOUCH_INJECT").is_some() {
            grant(8, Kind::Memory, OBJ_INJECT, R_MAP | R_WRITE | R_INFO);
        }
    }
    if role == 29 && MTP_AT.load(Relaxed) != 0 {
        grant(7, Kind::Memory, OBJ_MTP, R_MAP | R_WRITE);
    }
    if role == 31 && usbdev::CTL_AT.load(Relaxed) != 0 {
        grant(7, Kind::Memory, OBJ_USBD_LOG, R_MAP | R_INFO); // the log keeper: the log ring, read only (and its size)
    }
    if role == 0 && option_env!("FAJITA_USB_PUSH").is_some() && STAGE_AT.load(Relaxed) != 0 {
        grant(PUSH_SLOT, Kind::Memory, OBJ_PUSH_STAGE, R_MAP); // read-only: what the host pushed
    }
    if role == 25 {
        if FW_UP.load(Relaxed) {
            grant(9, Kind::Endpoint, crate::ipc::EP_FWD, R_SEND); // the firmware store: the modem boot image and its metadata
        }
        grant(0, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service: the clocks and rails
        if option_env!("FAJITA_UFS").is_some() {
            grant(12, Kind::Endpoint, crate::ipc::EP_BLK, R_SEND); // the block driver: RAM copies of the radio partitions for the modem's files (blk.rs BLK_RADIO, read only)
        }
        grant(1, Kind::Memory, OBJ_MSS_Q6, R_MAP | R_WRITE | R_INFO);
        grant(2, Kind::Memory, OBJ_MSS_RMB, R_MAP | R_WRITE | R_INFO);
        grant(3, Kind::Memory, OBJ_MSS_AOSS, R_MAP | R_WRITE | R_INFO);
        grant(4, Kind::Memory, OBJ_MSS_PDC, R_MAP | R_WRITE | R_INFO);
        grant(5, Kind::Memory, OBJ_MSS_HALT, R_MAP | R_WRITE | R_INFO);
        grant(6, Kind::Memory, OBJ_MSS_MBA, R_MAP | R_WRITE | R_INFO);
        grant(7, Kind::Memory, OBJ_MSS_META, R_MAP | R_WRITE | R_INFO);
        grant(8, Kind::Memory, OBJ_MSS_REGION, R_MAP | R_WRITE | R_INFO);
        if MODEM_STAGE_AT.load(Relaxed) != 0 {
            grant(10, Kind::Memory, OBJ_MSS_STAGE, R_MAP | R_INFO); // the modem image's segments: from the boot image, or sent over the USB port
            grant(11, Kind::Memory, OBJ_SMEM_ALL, R_MAP | R_WRITE | R_INFO); // the shared memory, to see whether the modem's firmware runs
            grant(16, Kind::Memory, OBJ_MSS_MBOX, R_MAP | R_WRITE | R_INFO); // the apps' mailbox to the other processors' interrupts (the SMP2P handshake's kick)
            grant(17, Kind::Memory, OBJ_MSS_MUTEX, R_MAP | R_WRITE | R_INFO); // the shared memory's hardware lock
            grant(18, Kind::Memory, OBJ_MSS_RMTFS, R_MAP | R_WRITE | R_INFO); // the modem's remote-filesystem memory
            grant(19, Kind::Memory, OBJ_MSS_QMP, R_MAP | R_WRITE | R_INFO); // the always-on processor's message RAM
            if option_env!("FAJITA_IPA_START").is_some() {
                grant(20, Kind::Memory, OBJ_IPA_REGS, R_MAP | R_WRITE | R_INFO); // the packet-processing block's registers and memory
                grant(21, Kind::Memory, OBJ_IPA_GSI, R_MAP | R_WRITE | R_INFO); // its DMA engine's registers
                if IPA_DMA_UP.load(Relaxed) {
                    grant(22, Kind::Memory, OBJ_IPA_DMA, R_MAP | R_WRITE | R_INFO); // its rings, tables and buffers
                }
            }
            if option_env!("FAJITA_WLAN").is_some() {
                grant(23, Kind::Memory, OBJ_WLAN_MSA, R_MAP | R_WRITE | R_INFO); // the WLAN firmware's memory (given away, never mapped)
                grant(24, Kind::Memory, OBJ_WLAN_CE, R_MAP | R_WRITE | R_INFO); // the copy engines' registers
                grant(25, Kind::Memory, OBJ_WLAN_SHADOW, R_MAP | R_WRITE | R_INFO); // their shadow write indexes
                if WLAN_DMA_UP.load(Relaxed) {
                    grant(26, Kind::Memory, OBJ_WLAN_DMA, R_MAP | R_WRITE | R_INFO); // the rings and buffers
                }
                if WIFI_PAGES_UP.load(Relaxed) {
                    grant(30, Kind::Memory, OBJ_WIFI_BOTH, R_MAP | R_WRITE); // what Settings is told, then what it asks for (one slot: the firmware store's images need the rest)
                }
            }
        }
    }
    if role == 20 {
        if FW_UP.load(Relaxed) {
            grant(7, Kind::Endpoint, crate::ipc::EP_FWD, R_SEND); // the firmware store: the amplifier's container
        }
        grant(6, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service
        grant(0, Kind::Endpoint, crate::ipc::EP_AUDIO, R_RECV);
        grant(1, Kind::Memory, OBJ_AUDIO_SE, R_MAP | R_WRITE | R_INFO);
        grant(2, Kind::Memory, OBJ_AUDIO_SMEM, R_MAP | R_WRITE | R_INFO);
        grant(3, Kind::Memory, OBJ_AUDIO_MAILBOX, R_MAP | R_WRITE | R_INFO);
        grant(4, Kind::Memory, OBJ_AUDIO_MUTEX, R_MAP | R_WRITE | R_INFO);
        grant(5, Kind::Memory, OBJ_AUDIO_RING, R_MAP | R_WRITE | R_INFO);
        grant(8, Kind::Memory, OBJ_AUDIO_SLIMBAM, R_MAP | R_WRITE | R_INFO);
        grant(9, Kind::Memory, OBJ_AUDIO_SLIMNGD, R_MAP | R_WRITE | R_INFO);
        grant(10, Kind::Memory, OBJ_AUDIO_SLIMDMA, R_MAP | R_WRITE | R_INFO);
        grant(11, Kind::Memory, OBJ_AUDIO_PIN64, R_MAP | R_WRITE | R_INFO);
    }
    if role == 14 {
        grant(18, Kind::Endpoint, crate::ipc::EP_POWERD, R_SEND); // the power service
        grant(12, Kind::Memory, OBJ_TOUCH_I2C, R_MAP | R_WRITE | R_INFO);
        grant(13, Kind::Memory, OBJ_TOUCH_PIN, R_MAP | R_WRITE | R_INFO);
        if option_env!("FAJITA_TOUCH_INJECT").is_some() {
            grant(19, Kind::Memory, OBJ_INJECT, R_MAP | R_WRITE | R_INFO);
        }
        grant(16, Kind::Memory, OBJ_SPMI_CORE, R_MAP | R_WRITE | R_INFO);
        grant(17, Kind::Memory, OBJ_SPMI_OBS, R_MAP | R_WRITE | R_INFO);
    }
}

pub fn spawn_extra_tasks() {
    crate::task::spawn(24, "powerd", metallium_sched::Class::Interactive, true);
    // the kernel log kept in files (`/data/logs`)
    if usbdev::CTL_AT.load(Relaxed) != 0 {
        crate::task::spawn(31, "logd", metallium_sched::Class::Interactive, true);
    }
    // file transfer to a computer on the cable (MTP)
    if MTP_AT.load(Relaxed) != 0 {
        crate::task::spawn(29, "mtpd", metallium_sched::Class::Interactive, true);
    }
    // the camera's task (FAJITA_CAMERA=1 at build time): only debug builds run it for now
    if option_env!("FAJITA_CAMERA").is_some() {
        crate::task::spawn(28, "camerad", metallium_sched::Class::Interactive, true);
    }
    // the modem's task (FAJITA_MODEM=1 at build time): until it has a purpose in every image it starts only where asked
    if option_env!("FAJITA_MODEM").is_some() {
        let tid = crate::task::spawn(25, "modemd", metallium_sched::Class::Interactive, true);
        // the modem's remote-filesystem server keeps what the modem writes to its files in RAM (up to 12 MiB, never written to the flash): more than the 2 MiB a task may hold by default
        crate::task::set_limits(tid, 4096, crate::task::info(tid).budget);
    }
    if option_env!("FAJITA_UFS_SURVEY").is_some() {
        crate::task::spawn(27, "ufsd", metallium_sched::Class::Interactive, false);
    }
    if FW_UP.load(Relaxed) {
        crate::task::spawn(26, "fwd", metallium_sched::Class::Interactive, true);
    }
    if AUDIO_UP.load(Relaxed) {
        crate::task::spawn(20, "audiod", metallium_sched::Class::Interactive, true);
    }
    if WIFI_PAGES_UP.load(Relaxed) {
        // the network: the Wi-Fi's network driver and the network service (DHCP, TCP/IP) behind it
        crate::task::spawn(18, "wlan-net", metallium_sched::Class::Interactive, true);
        crate::task::spawn(19, "netd", metallium_sched::Class::Interactive, true);
    }
    // the USB port's driver (last: the tasks above keep their ids; the log it sends is kept by the kernel from the start of the boot)
    if usbdev::CTL_AT.load(Relaxed) != 0 {
        crate::task::spawn(30, "usbd", metallium_sched::Class::Interactive, true);
    }
}

/// The display driver's view of the screen, written by the kernel into its command page at `HANDOVER_INFO` (u32 words): magic "FJTA",
/// width, height, stride, bytes per pixel, CTL index, CTL_FLUSH bits, pipe format.
pub const HANDOVER_INFO: usize = 0x100;
pub const INFO_MAGIC: u32 = 0x4154_4A46;
/// The screen size the display driver is built for (`user/src/gpu.rs` W and H).
const SCREEN: (usize, usize) = (1080, 2340);

static BACK_PAGES: AtomicUsize = AtomicUsize::new(0);

static GPU3D_UP: AtomicBool = AtomicBool::new(false);
static CMD_PAGE: AtomicUsize = AtomicUsize::new(0);
/// The display's back buffers (tty 0's two): where the GPU may draw (`gpu3d`), 0 when there is none.
static FB0_PA: AtomicUsize = AtomicUsize::new(0);
static FB_TWIN_PA: AtomicUsize = AtomicUsize::new(0);

/// A build with `FAJITA_GPU3D=1`: set the Adreno 630's memory aside and give the display driver its windows (`gpu_sec.rs`); the driver brings the GPU up (`user/src/gpu/adreno.rs`).
fn gpu3d() {
    let cmd = CMD_PAGE.load(Relaxed);
    if option_env!("FAJITA_GPU3D").is_none() || cmd == 0 {
        return;
    }
    let len = BACK_PAGES.load(Relaxed) * mem::PAGE;
    let (fb0, twin) = (FB0_PA.load(Relaxed), FB_TWIN_PA.load(Relaxed));
    let mut regions = [(0usize, 0usize); 3];
    let mut n = 0;
    for pa in [fb0, twin] {
        if pa != 0 {
            regions[n] = (pa, len);
            n += 1;
        }
    }
    if FRONTS[0].load(Relaxed) != 0 {
        regions[n] = (FRONTS[0].load(Relaxed), FRONTS[1].load(Relaxed));
        n += 1;
    }
    let Some(pa) = gpu_sec::prepare(&regions[..n]) else {
        kprintln!("[gpu3d] no memory for the GPU: needs {} pages in one run below 4 GiB; the largest free run is {} pages, {} free runs, {} frames free", gpu_sec::TOTAL_PAGES, mem::largest_free_run(), mem::free_runs(), mem::free_frames());
        // (where the memory went: the free runs, lowest first, as address+pages)
        let mut runs = [(0usize, 0usize); 8];
        let n = mem::free_run_list(&mut runs);
        for (at, pages) in runs.iter().take(n.min(8)) {
            kprintln!("[gpu3d]   free run at {at:#x}: {pages} pages");
        }
        return;
    };
    set(OBJ_GPU3D_REGS, ObjKind::Mmio, 0x0500_2000, 1, 0);
    set(OBJ_GPU3D_RBBM, ObjKind::Mmio, 0x0500_0000, GPU_PAGES, 0);
    set(OBJ_GPU_GMU, ObjKind::Mmio, GMU_BASE, GMU_PAGES, 0);
    set(OBJ_GPU_PDC, ObjKind::Mmio, 0x0B28_0000, 6, 0);
    set(OBJ_GPU_PDCSEQ, ObjKind::Mmio, 0x0B48_0000, 1, 0);
    set(OBJ_GPU3D_RING, ObjKind::Dma, pa, gpu_sec::TOTAL_PAGES, 0);
    // the second picture pool (only the GPU uses it: no object, no mapping for the driver)
    let pic2 = match gpu_sec::prepare_pictures() {
        Some(p) => {
            kprintln!("[gpu3d] a second picture pool of {} MiB at {p:#x}, the GPU sees it at {:#x}", gpu_sec::PIC2_PAGES / 256, gpu_sec::PIC2_IOVA);
            (gpu_sec::PIC2_IOVA as u32, (gpu_sec::PIC2_PAGES * 4096) as u32)
        }
        None => {
            kprintln!("[gpu3d] no memory for a second picture pool");
            (0, 0)
        }
    };
    use gpu_sec::*;
    let words = [GPU3D_MAGIC, pa as u32, 0, (RING_BYTES / 4) as u32, fb0 as u32, twin as u32, (UCODE_AT * 4096) as u32, (UCODE_PAGES * 4096) as u32, (GMU_AT * 4096) as u32, (DEBUG_AT * 4096) as u32, (IMAGE_AT * 4096) as u32, (IMAGE_PAGES * 4096) as u32, pic2.0, pic2.1];
    for (i, v) in words.iter().enumerate() {
        // SAFETY: the display driver's command page (a RAM frame the kernel allocated in `display`); the words lie at `GPU3D_INFO`.. inside it.
        unsafe { core::ptr::write_volatile((crate::frame::phys::va(cmd) + GPU3D_INFO + 4 * i) as *mut u32, *v) };
    }
    GPU3D_UP.store(true, Relaxed);
    kprintln!("[gpu3d] the GPU's memory is set aside at {pa:#x}; the display driver brings it up");
}

/// Fill the modem's staging buffer at `pa`: from the boot image's firmware archive (FAJITA_MODEM_BUNDLE), else it is left for the USB `load` command.
fn modem_stage(pa: usize) {
    // SAFETY: the header page of kernel owned memory just allocated: no stale header is read as a load.
    unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, mem::PAGE) };
    crate::cache::clean(pa, mem::PAGE);
    // SAFETY: the data pages after the header page of the same run, ours alone until a task is given the object.
    let data = unsafe { core::slice::from_raw_parts_mut(crate::frame::phys::va(pa + mem::PAGE) as *mut u8, (STAGE_PAGES - 1) * mem::PAGE) };
    if let Some(n) = fw_into(FW_MODEM, data) {
        usbdev::publish_loaded(pa, n);
        kprintln!("[dev] modem image: {n} bytes unpacked from the boot image");
    } else if option_env!("FAJITA_USB_PUSH").is_none() {
        STAGE_AT.store(pa, Relaxed);
        kprintln!("[dev] modem image: not in the boot image; send it over USB (scripts/usb-load.py)");
    } else {
        kprintln!("[dev] modem image: not in the boot image (build with FAJITA_MODEM_BUNDLE)");
    }
}

pub fn probe_devices() {
    ram_disk();
    // (the display's buffers and the GPU's 256 MiB, before the other buffers: the GPU needs one run below 4 GiB, and each allocation after the first ones may cut the low memory up)
    display();
    gpu3d();
    if usbdev::CTL_AT.load(Relaxed) != 0 {
        set(OBJ_USBD_REGS, ObjKind::Mmio, usb::DWC3, usb::DWC3_PAGES, 0);
        set(OBJ_USBD_WRAPPER, ObjKind::Mmio, usb::QSCRATCH & !0xFFF, 1, 0);
        for (obj, pa) in OBJ_PWR_USB.into_iter().zip([0x0010_F000, 0x0010_5000, 0x0018_2000, 0x0016_A000, 0x0011_2000, 0x088E_2000]) {
            set(obj, ObjKind::Mmio, pa, 1, 0);
        }
        set(OBJ_USBD_DMA, ObjKind::Dma, usbdev::DMA_AT.load(Relaxed), 1, crate::obj::AUX_WRITE_COMBINE);
        set(OBJ_USBD_LOG, ObjKind::Dma, ramlog::ZONE_PA, ramlog::ZONE_PAGES, crate::obj::AUX_WRITE_COMBINE);
        set(OBJ_USBD_CTL, ObjKind::Ram, usbdev::CTL_AT.load(Relaxed), 1, 0);
        irq::register(IRQ_USB as usize, usb::IRQ_ID);
    }
    match mem::alloc_contig(1 + 2 * MTP_BUF_PAGES, mem::OWNER_KERNEL) {
        Some(pa) => {
            let bytes = (1 + 2 * MTP_BUF_PAGES) * mem::PAGE;
            // SAFETY: the pages just allocated, kernel owned, in the direct map.
            unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, bytes) };
            crate::cache::clean(pa, bytes);
            set(OBJ_MTP, ObjKind::Dma, pa, 1 + 2 * MTP_BUF_PAGES, 0);
            MTP_AT.store(pa, Relaxed);
        }
        None => kprintln!("[usbdev] no memory for file transfer (MTP)"),
    }
    if option_env!("FAJITA_USB_PUSH").is_some() {
        match mem::alloc_contig(PUSH_PAGES, mem::OWNER_KERNEL) {
            Some(pa) => {
                // SAFETY: the header page of kernel owned memory just allocated, in the direct map: no stale header is read as a package.
                unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, 4096) };
                crate::cache::clean(pa, 4096);
                set(OBJ_PUSH_STAGE, ObjKind::Dma, pa, PUSH_PAGES, 0);
                STAGE_AT.store(pa, Relaxed);
                kprintln!("[dev] staging buffer for packages pushed over USB (`load`): {} MiB at {pa:#x}", PUSH_PAGES * mem::PAGE >> 20);
            }
            None => kprintln!("[dev] no contiguous memory for the {} MiB push buffer", PUSH_PAGES * mem::PAGE >> 20),
        }
    }
    if option_env!("FAJITA_MODEM_LOAD").is_some() {
        set(OBJ_SMEM_ALL, ObjKind::Mmio, 0x8600_0000, 0x20_0000 / 4096, 0);
        set(OBJ_MSS_MBOX, ObjKind::Mmio, audio::MAILBOX_PAGE, 1, 0);
        set(OBJ_MSS_MUTEX, ObjKind::Mmio, audio::MUTEX_PAGE, 1, 0);
        set(OBJ_MSS_RMTFS, ObjKind::Mmio, RMTFS_PA, RMTFS_BYTES / 4096, 0);
        set(OBJ_MSS_QMP, ObjKind::Mmio, 0x0C30_0000, 1, 0);
        if option_env!("FAJITA_WLAN").is_some() {
            set(OBJ_WLAN_MSA, ObjKind::Mmio, WLAN_MSA_PA, WLAN_MSA_BYTES / 4096, 0);
            set(OBJ_WLAN_CE, ObjKind::Mmio, WLAN_MEMBASE + 0x24_0000, 13, 0);
            set(OBJ_WLAN_SHADOW, ObjKind::Mmio, WLAN_MEMBASE + 0x3_2000, 1, 0);
            match mem::alloc_contig(WLAN_DMA_PAGES, mem::OWNER_KERNEL) {
                Some(pa) => {
                    // SAFETY: kernel-owned memory just allocated, in the direct map; zeroed and written back so the chip and the uncached mapping read zeros.
                    unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, WLAN_DMA_PAGES * mem::PAGE) };
                    crate::cache::clean(pa, WLAN_DMA_PAGES * mem::PAGE);
                    set(OBJ_WLAN_DMA, ObjKind::Dma, pa, WLAN_DMA_PAGES, crate::obj::AUX_WRITE_COMBINE);
                    WLAN_DMA_UP.store(true, Relaxed);
                }
                None => kprintln!("[wlan] no contiguous memory for the copy engines' rings"),
            }
            let pages = 2 + WIFI_FRAME_PAGES;
            let net = (mem::alloc_contig(NET_BUF_PAGES, mem::OWNER_KERNEL), mem::alloc(mem::OWNER_KERNEL));
            match (mem::alloc_contig(pages, mem::OWNER_KERNEL), net) {
                (Some(pa), (Some(bufs), Some(ring))) => {
                    // SAFETY: kernel-owned pages just allocated, in the direct map
                    unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, pages * mem::PAGE) };
                    crate::cache::clean(pa, pages * mem::PAGE);
                    set(OBJ_WIFI_STATUS, ObjKind::Dma, pa, 1, 0);
                    set(OBJ_WIFI_CMD, ObjKind::Dma, pa + mem::PAGE, 1, 0);
                    set(OBJ_WIFI_BOTH, ObjKind::Dma, pa, pages, 0);
                    set(OBJ_WIFI_FRAMES, ObjKind::Dma, pa + 2 * mem::PAGE, WIFI_FRAME_PAGES, 0);
                    // the network service's ring and packet buffers (as a virtio-net device's: `devices::setup_net`), and the programs' network sessions
                    set(OBJ_NET_BUFS, ObjKind::Dma, bufs, NET_BUF_PAGES, 0);
                    set(OBJ_NET_RING, ObjKind::Ram, ring, 1, 0);
                    crate::obj::make_sessions(OBJ_SHM_NET_REGION, OBJ_SHM_NET_PROG0, 1);
                    WIFI_PAGES_UP.store(true, Relaxed);
                }
                _ => kprintln!("[wlan] no pages for the Wi-Fi status, commands, frames and the network service"),
            }
        }
        if option_env!("FAJITA_IPA_START").is_some() {
            set(OBJ_IPA_REGS, ObjKind::Mmio, IPA_REGS_PA, 9, 0);
            set(OBJ_IPA_GSI, ObjKind::Mmio, IPA_GSI_PA, 0x2C, 0);
            if option_env!("FAJITA_IPA_SETUP").is_some() {
                match mem::alloc_contig(IPA_DMA_PAGES, mem::OWNER_KERNEL) {
                    Some(pa) => {
                        // SAFETY: kernel-owned memory just allocated, in the direct map; zeroed and written back so the device and the uncached mapping read zeros.
                        unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, IPA_DMA_PAGES * mem::PAGE) };
                        crate::cache::clean(pa, IPA_DMA_PAGES * mem::PAGE);
                        set(OBJ_IPA_DMA, ObjKind::Dma, pa, IPA_DMA_PAGES, crate::obj::AUX_WRITE_COMBINE);
                        IPA_DMA_UP.store(true, Relaxed);
                        kprintln!("[ipa] DMA memory: {} KiB at {pa:#x}", IPA_DMA_PAGES * mem::PAGE >> 10);
                    }
                    None => kprintln!("[ipa] no contiguous memory for the IPA's rings"),
                }
            }
        }
        match mem::alloc_contig(STAGE_PAGES, mem::OWNER_KERNEL) {
            Some(pa) => {
                set(OBJ_MSS_STAGE, ObjKind::Dma, pa, STAGE_PAGES, 0);
                MODEM_STAGE_AT.store(pa, Relaxed);
                modem_stage(pa);
            }
            None => kprintln!("[dev] no contiguous memory for the {} MiB modem staging buffer", STAGE_PAGES * mem::PAGE >> 20),
        }
    }
    // The input task: the general registry starts it for a keyboard device, so the keyboard's objects exist (as empty pages: the virtio
    // keyboard it looks for first is not there), and the touchscreen's are added. It must run even when no input device answers: the
    // login screen asks it whether there is a touch screen before it draws anything (the first login screen on the phone waited for ever).
    set(OBJ_KBD_MMIO, ObjKind::Ram, dummy_page(), 1, 0);
    set(OBJ_KBD_QUEUE, ObjKind::Dma, dummy_page(), 1, 0);
    set(OBJ_KBD_PCICFG, ObjKind::Ram, dummy_page(), 1, 0);
    // (one object for the serial engines 10 (the battery gauge, `gauge.rs`), 11 (unused) and 12 (the touchscreen): 0xA88000..0xA94000, the touchscreen's 0x8000 above the start)
    set(OBJ_TOUCH_I2C, ObjKind::Mmio, I2C_SE, 12, 0);
    set(OBJ_TOUCH_PIN, ObjKind::Mmio, IRQ_PIN_PAGE, 1, 0);
    match mem::alloc_contig(1, mem::OWNER_KERNEL).filter(|_| option_env!("FAJITA_TOUCH_INJECT").is_some()) {
        Some(pa) => {
            // SAFETY: a page of kernel owned memory in the direct map.
            unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, 4096) };
            crate::cache::clean(pa, 4096);
            set(OBJ_INJECT, ObjKind::Dma, pa, 1, 0);
            INJECT_AT.store(pa, Relaxed);
        }
        None if option_env!("FAJITA_TOUCH_INJECT").is_some() => kprintln!("[dev] no page for the USB `touch` command"),
        None => {}
    }
    if AUDIO_UP.load(Relaxed) {
        set(OBJ_AUDIO_SE, ObjKind::Mmio, audio::SE4, audio::SE4_PAGES, 0);
        set(OBJ_AUDIO_SMEM, ObjKind::Mmio, audio::SMEM_PART, audio::SMEM_PART_PAGES, 0);
        set(OBJ_AUDIO_MAILBOX, ObjKind::Mmio, audio::MAILBOX_PAGE, 1, 0);
        set(OBJ_AUDIO_MUTEX, ObjKind::Mmio, audio::MUTEX_PAGE, 1, 0);
        set(OBJ_AUDIO_SLIMBAM, ObjKind::Mmio, 0x1718_4000, 0x2A, 0);
        set(OBJ_AUDIO_SLIMNGD, ObjKind::Mmio, 0x171C_0000, 0x2C, 0);
        set(OBJ_AUDIO_PIN64, ObjKind::Mmio, 0x0340_0000 + 0x0050_0000 + 0x1000 * 64, 1, 0);
        if let Some(pa) = mem::alloc_contig(SLIM_DMA_PAGES, mem::OWNER_KERNEL) {
            // SAFETY: pages of kernel owned memory in the direct map.
            unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, 0, SLIM_DMA_PAGES * 4096) };
            crate::cache::clean(pa, SLIM_DMA_PAGES * 4096);
            set(OBJ_AUDIO_SLIMDMA, ObjKind::Dma, pa, SLIM_DMA_PAGES, crate::obj::AUX_WRITE_COMBINE);
        }
        match mem::alloc_contig(AUDIO_RING_PAGES, mem::OWNER_KERNEL) {
            Some(ring) => set(OBJ_AUDIO_RING, ObjKind::Dma, ring, AUDIO_RING_PAGES, 0),
            None => {
                AUDIO_UP.store(false, Relaxed);
                kprintln!("[audio] no memory for the sample ring");
            }
        }
    }
    set(OBJ_PWR_GCC_SE4, ObjKind::Mmio, 0x0010_0000 + 0x17000, 1, 0);
    set(OBJ_PWR_GCC_VOTE, ObjKind::Mmio, 0x0010_0000 + 0x52000, 1, 0);
    set(OBJ_PWR_PINS_NORTH, ObjKind::Mmio, 0x0390_0000 + 0x1000 * 49, 13, 0);
    set(OBJ_PWR_GCC_QUP1, ObjKind::Mmio, 0x0010_0000 + 0x18000, 1, 0);
    set(OBJ_PWR_PIN99, ObjKind::Mmio, 0x0390_0000 + 0x1000 * 99, 1, 0);
    set(OBJ_PWR_RPMH, ObjKind::Mmio, 0x179E_0000, 1, 0);
    set(OBJ_PWR_CMDDB, ObjKind::Mmio, 0x85FE_0000, 32, 0);
    set(OBJ_PWR_PIN88, ObjKind::Mmio, 0x0350_0000 + 0x1000 * 88, 1, 0);
    for (id, page) in [(OBJ_PWR_GCC_G44, 0x44), (OBJ_PWR_GCC_G52, 0x52), (OBJ_PWR_GCC_G71, 0x71), (OBJ_PWR_GCC_G8C, 0x8C), (OBJ_PWR_GCC_G8A, 0x8A), (OBJ_PWR_GCC_G34, 0x34), (OBJ_PWR_GCC_G38, 0x38)] {
        set(id, ObjKind::Mmio, 0x0010_0000 + 0x1000 * page, 1, 0);
    }
    set(OBJ_PWR_GPUCC, ObjKind::Mmio, 0x0509_0000, 2, 0);
    set(OBJ_PWR_CAMCC, ObjKind::Mmio, 0x0AD0_0000, 16, 0);
    set(OBJ_PWR_GCC_G0B, ObjKind::Mmio, 0x0010_0000 + 0x1000 * 0x0B, 1, 0);
    set(OBJ_PWR_CCI, ObjKind::Mmio, 0x0AC4_A000, 4, 0);
    set(OBJ_PWR_PINS_CAM, ObjKind::Mmio, 0x0340_0000 + 0x0090_0000 + 0x1000 * 13, 8, 0);
    set(OBJ_PWR_PINS_CAME, ObjKind::Mmio, 0x0340_0000 + 0x0010_0000 + 0x1000 * 8, 21, 0);
    set(OBJ_PWR_PIN_S23, ObjKind::Mmio, 0x0340_0000 + 0x0090_0000 + 0x1000 * 23, 1, 0);
    set(OBJ_PWR_PIN_E78, ObjKind::Mmio, 0x0340_0000 + 0x0010_0000 + 0x1000 * 78, 1, 0);
    set(OBJ_PWR_PIN_N79, ObjKind::Mmio, 0x0340_0000 + 0x0050_0000 + 0x1000 * 79, 1, 0);
    set(OBJ_PWR_PIN_N104, ObjKind::Mmio, 0x0340_0000 + 0x0050_0000 + 0x1000 * 104, 1, 0);
    set(OBJ_CAM_CSID0, ObjKind::Mmio, 0x0ACB_3000, 1, 0);
    set(OBJ_CAM_CSIPHY0, ObjKind::Mmio, 0x0AC6_5000, 1, 0);
    set(OBJ_CAM_VFE0, ObjKind::Mmio, 0x0ACA_F000, 4, 0);
    set(OBJ_CAM_CSIPHY1, ObjKind::Mmio, 0x0AC6_6000, 1, 0);
    set(OBJ_CAM_CSIPHY2, ObjKind::Mmio, 0x0AC6_7000, 1, 0);
    set(OBJ_CAM_CSIPHY3, ObjKind::Mmio, 0x0AC6_8000, 1, 0);
    if option_env!("FAJITA_CAMERA").is_some() {
        match mem::alloc_contig(CAM_POOL_PAGES, mem::OWNER_KERNEL) {
            Some(pa) if pa + CAM_POOL_PAGES * mem::PAGE <= 1 << 32 => {
                // SAFETY: kernel-owned memory just allocated, in the direct map; filled with the canary and written back so the device's writes and the task's uncached mapping start from it.
                unsafe { core::ptr::write_bytes(crate::frame::phys::va(pa) as *mut u8, CAM_CANARY, CAM_POOL_PAGES * mem::PAGE) };
                crate::cache::clean(pa, CAM_POOL_PAGES * mem::PAGE);
                set(OBJ_CAM_POOL, ObjKind::Dma, pa, CAM_POOL_PAGES, crate::obj::AUX_WRITE_COMBINE);
                kprintln!("[camera] capture pool: {} KiB at {pa:#x}", CAM_POOL_PAGES * mem::PAGE >> 10);
            }
            Some(pa) => kprintln!("[camera] the capture pool at {pa:#x} is above 4 GiB: not used"),
            None => kprintln!("[camera] no contiguous memory for the capture pool"),
        }
    }
    set(OBJ_PWR_PIN_N117, ObjKind::Mmio, 0x0340_0000 + 0x0050_0000 + 0x1000 * 117, 1, 0);
    set(OBJ_PWR_CPUFREQ0, ObjKind::Mmio, 0x17D4_3000, 2, 0);
    set(OBJ_PWR_CPUFREQ1, ObjKind::Mmio, 0x17D4_5000, 2, 0);
    set(OBJ_PWR_PIN_N31, ObjKind::Mmio, 0x0340_0000 + 0x0050_0000 + 0x1000 * 31, 1, 0);
    set(OBJ_UFS_GCC, ObjKind::Mmio, 0x0010_0000 + 0x77000, 1, 0);
    set(OBJ_UFS_HC, ObjKind::Mmio, 0x01D8_4000, 3, 0);
    set(OBJ_UFS_PHY, ObjKind::Mmio, 0x01D8_7000, 1, 0);
    set(OBJ_UFS_DMA, ObjKind::Mmio, UFS_DMA_PA, 32, 0);
    set(OBJ_MSS_Q6, ObjKind::Mmio, 0x0408_0000, 1, 0);
    set(OBJ_MSS_RMB, ObjKind::Mmio, 0x0418_0000, 1, 0);
    set(OBJ_MSS_AOSS, ObjKind::Mmio, 0x0C2B_0000, 1, 0);
    set(OBJ_MSS_PDC, ObjKind::Mmio, 0x0B2E_0000, 1, 0);
    set(OBJ_MSS_HALT, ObjKind::Mmio, 0x01F6_3000, 3, 0);
    set(OBJ_MSS_MBA, ObjKind::Mmio, MBA_REGION as usize, (MBA_REGION_SIZE / 4096) as usize, 0);
    set(OBJ_MSS_META, ObjKind::Mmio, META_REGION as usize, (META_REGION_SIZE / 4096) as usize, 0);
    set(OBJ_MSS_REGION, ObjKind::Mmio, 0x8E00_0000, 0x780_0000 / 4096, 0);
    kprintln!("[fajita] haptics: looking for the PMIC write channel (APID table, ownership table)");
    match spmi::write_channel(HAPTICS_PPID) {
        Some(ch) => {
            kprintln!("[fajita] haptics: write channel at {ch:#x}");
            set(OBJ_PWR_PMIC, ObjKind::Mmio, ch, 1, 0)
        }
        None => kprintln!("[fajita] no PMIC write channel for the haptics: no vibration"),
    }
    set(OBJ_PWR_PINS_I2C, ObjKind::Mmio, 0x03D0_0000 + 0x1000 * 89, 2, 0);
    set(OBJ_DSI, ObjKind::Mmio, DSI0, 1, 0);
    set(OBJ_DSI_PKT, ObjKind::Mmio, mdp::SPLASH_PA + DSI_PKT_OFF, 1, 0);
    set(OBJ_SPMI_CORE, ObjKind::Mmio, spmi::CORE, 2, 0);
    set(OBJ_SPMI_OBS, ObjKind::Mmio, spmi::OBSRVR, 16, 0);
    if USB_READY.load(Relaxed) {
        set(OBJ_USB_MMIO, ObjKind::Mmio, usb::DWC3, usb::DWC3_PAGES, 0);
        set(OBJ_USB_PCICFG, ObjKind::Ram, dummy_page(), 1, 0);
        match mem::alloc_contig(USB_DMA_PAGES, mem::OWNER_KERNEL) {
            Some(pa) => {
                set(OBJ_USB_DMA, ObjKind::Dma, pa, USB_DMA_PAGES, 0);
                irq::register(IRQ_USB as usize, usb::IRQ_ID);
            }
            None => {
                set(OBJ_USB_MMIO, ObjKind::Unused, 0, 0, 0);
                kprintln!("[dev] no memory for the USB controller");
            }
        }
    }
}

/// The disk: the initrd of the boot image (a Metallium-OS disk image, see scripts/build-metallium.sh), copied into managed RAM.
fn ram_disk() {
    let Some((start, end)) = fdt::initrd() else {
        kprintln!("[dev] no initrd from the boot loader: no disk");
        return;
    };
    let total = (end - start) as usize;
    // an archive of firmware images after the disk: split it off, so that the block driver never sees it
    let mut trailer = [0u64; 2];
    if total >= 32 && end % 8 == 0 {
        fdt::copy_low(end - 16, trailer.as_mut_ptr() as usize, 16);
    }
    let fw_len = trailer[1] as usize;
    let (len, fw_len) = if trailer[0] == FW_TRAILER_MAGIC && fw_len % 8 == 0 && fw_len > 0 && fw_len < total - 16 && (total - 16 - fw_len) % mem::PAGE == 0 {
        (total - 16 - fw_len, fw_len)
    } else {
        (total, 0)
    };
    let pages = len.div_ceil(mem::PAGE);
    if fw_len > 0 {
        match mem::alloc_contig(fw_len.div_ceil(mem::PAGE), mem::OWNER_KERNEL) {
            Some(fw_pa) => {
                fdt::copy_low(start + len as u64, crate::frame::phys::va(fw_pa), fw_len);
                set(OBJ_FW_ARCHIVE, ObjKind::Dma, fw_pa, fw_len.div_ceil(mem::PAGE), 0);
                FW_AT.0.store(fw_pa, Relaxed);
                FW_AT.1.store(fw_len, Relaxed);
                FW_UP.store(true, Relaxed);
                kprintln!("[dev] firmware archive: {} KiB after the RAM disk, at {fw_pa:#x}", fw_len / 1024);
            }
            None => kprintln!("[dev] no contiguous memory for the {} KiB firmware archive", fw_len / 1024),
        }
    }
    let Some(pa) = mem::alloc_contig(pages, mem::OWNER_KERNEL) else {
        kprintln!("[dev] no contiguous memory for the {} KiB RAM disk", len / 1024);
        return;
    };
    fdt::copy_low(start, crate::frame::phys::va(pa), len);
    set(OBJ_BLK_MMIO, ObjKind::Dma, pa, pages, 0); // (the RAM disk itself, where the virtio-blk BAR was)
    set(OBJ_BLK_PCICFG, ObjKind::Ram, dummy_page(), 1, 0);
    set(OBJ_BLK_RING, ObjKind::Dma, dummy_page(), 1, 0);
    // one object per client: `BLK_BUF_PAGES` pages of data, then the page of the client's request rings (as the general tree's `setup_blk`)
    for o in [OBJ_BLK_BUF_ROFS, OBJ_BLK_BUF_LFS, OBJ_BLK_BUF_CLIENT] {
        set(o, ObjKind::Dma, mem::alloc_contig(BLK_BUF_PAGES + 1, mem::OWNER_KERNEL).expect("dma buf"), BLK_BUF_PAGES + 1, 0);
    }
    for o in [OBJ_SHM_ROFS, OBJ_SHM_LFS, OBJ_SHM_VFS_CLIENT, OBJ_SHM_VFS_PROGRAM, OBJ_SHM_BENCH, OBJ_SHM_VFS_SHELL, OBJ_SHM_SPIN] {
        set(o, ObjKind::Ram, mem::alloc(mem::OWNER_KERNEL).expect("shm page"), 1, 0);
    }
    set(OBJ_SHM_ROFS_VFS, ObjKind::Ram, mem::alloc_contig(ROFS_VFS_PAGES, mem::OWNER_KERNEL).expect("rofs-vfs shm"), ROFS_VFS_PAGES, 0);
    set(OBJ_SHM_LFS_VFS, ObjKind::Ram, mem::alloc_contig(LFS_VFS_PAGES, mem::OWNER_KERNEL).expect("lfs-vfs shm"), LFS_VFS_PAGES, 0);
    crate::obj::make_sessions(OBJ_SHM_VFS_REGION, OBJ_SHM_VFS_PROG0, FS_SESSION_PAGES); // (the pages per program slot: the count follows the task slots)
    kprintln!("[dev] RAM disk: {} KiB from the boot loader's initrd at {start:#x}, copied to {pa:#x}", len / 1024);
}

/// The display: the splash framebuffer (scanned out) as the "queue" object, a back buffer in RAM the console draws into, the CTL registers.
fn display() {
    let Some(s) = mdp::screen() else { return };
    let Some((ctl, bits)) = mdp::ctl() else { return };
    if (s.width, s.height) != SCREEN {
        kprintln!("[dev] display: the boot loader's screen is {}x{}, the display driver is built for {}x{}: not started", s.width, s.height, SCREEN.0, SCREEN.1);
        return;
    }
    let back_pages = (SCREEN.0 * SCREEN.1 * 4).div_ceil(mem::PAGE);
    BACK_PAGES.store(back_pages, Relaxed);
    let front_pages = (s.stride * s.height).div_ceil(mem::PAGE);
    let (Some(back), Some(cmd)) = (mem::alloc_contig(back_pages, mem::OWNER_KERNEL), mem::alloc(mem::OWNER_KERNEL)) else {
        kprintln!("[dev] no memory for the display's buffers");
        return;
    };
    // (flush bits 0: autorefresh is on, the driver must not kick)
    // a second scanned-out buffer, where the splash region has room for one and a single pipe reads the screen: the driver draws into the hidden one and flips
    const FRONT2_OFF: usize = 0xA0_0000;
    let front2 = (mdp::pipe_block().is_some() && s.pa == mdp::SPLASH_PA && FRONT2_OFF >= s.stride * s.height && FRONT2_OFF + s.stride * s.height <= mdp::SPLASH_BYTES).then_some(s.pa + FRONT2_OFF);
    let info = [INFO_MAGIC, s.width as u32, s.height as u32, s.stride as u32, s.bpp as u32, ctl as u32, if mdp::autorefresh() { 0 } else { bits }, mdp::format(), bits, front2.unwrap_or(0) as u32, s.pa as u32];
    for (i, v) in info.iter().enumerate() {
        // SAFETY: `cmd` is a RAM frame just allocated for the display driver's command page; the words lie at 0x100.. inside it.
        unsafe { core::ptr::write_volatile((crate::frame::phys::va(cmd) + HANDOVER_INFO + 4 * i) as *mut u32, *v) };
    }
    set(OBJ_GPU_MMIO, ObjKind::Mmio, mdp::CTL_PAGE, 1, 0); // CTL_0..4: the driver kicks the same path the kernel does
    set(OBJ_GPU_PCICFG, ObjKind::Ram, dummy_page(), 1, 0);
    if let (Some(f2), Some(pipe)) = (front2, mdp::pipe_block()) {
        set(OBJ_FRONT2, ObjKind::Dma, f2, front_pages, 0);
        set(OBJ_MDP_PIPE, ObjKind::Mmio, pipe, 1, 0);
        FLIP_UP.store(true, Relaxed);
        FRONTS[0].store(s.pa, Relaxed);
        FRONTS[1].store(FRONT2_OFF + s.stride * s.height, Relaxed);
    }
    set(OBJ_GPU_QUEUE, ObjKind::Dma, s.pa, front_pages, 0); // the splash buffer the panel is fed from: mapped cached (normal memory), the driver cleans what it writes
    set(OBJ_GPU_CMD, ObjKind::Dma, cmd, 1, 0);
    if let Some(snap) = mem::alloc_contig(SNAPSHOT_PAGES, mem::OWNER_KERNEL) {
        crate::cache::clean(snap, SNAPSHOT_PAGES * mem::PAGE);
        crate::cache::invalidate(snap, SNAPSHOT_PAGES * mem::PAGE);
        set(OBJ_SNAPSHOT, ObjKind::Dma, snap, SNAPSHOT_PAGES, 0);
        SNAP_UP.store(true, Relaxed);
        kprintln!("[dev] screen snapshot memory at {snap:#x}, {SNAPSHOT_PAGES} pages");
    } else {
        kprintln!("[dev] no memory for the screen snapshot");
    }
    // what the console draws into, and the window service's first buffer: write-combining for programs (the GPU draws into it and reads it; cached, every draw had to
    // clean and drop the CPU's caches over its area first and after, most of its time). The kernel's console writes it through the direct map and cleans what it writes.
    crate::cache::clean(back, back_pages * mem::PAGE);
    crate::cache::invalidate(back, back_pages * mem::PAGE);
    set(OBJ_GPU_FB, ObjKind::Dma, back, back_pages, crate::obj::AUX_WRITE_COMBINE);
    fbcon::set_handover_page(cmd);
    CMD_PAGE.store(cmd, Relaxed);
    FB0_PA.store(back, Relaxed);
    if interactive() || only() == 15 {
        // the other ttys' buffers (Ctrl+Alt+F2..F4)
        for t in 1..tty_buffers() {
            match mem::alloc_contig(back_pages, mem::OWNER_KERNEL) {
                Some(fb) => set(fb_obj(t), ObjKind::Dma, fb, back_pages, 0),
                None => break,
            }
        }
        // the compositor's second buffer for tty 0 (stage 7c; the screen task is given it where it exists)
        match mem::alloc_contig(back_pages, mem::OWNER_KERNEL) {
            Some(fb) => {
                    FB_TWIN_PA.store(fb, Relaxed);
                    // (write-combining, as the first)
                    crate::cache::clean(fb, back_pages * mem::PAGE);
                    crate::cache::invalidate(fb, back_pages * mem::PAGE);
                    set(OBJ_GPU_FB_BACK, ObjKind::Dma, fb, back_pages, crate::obj::AUX_WRITE_COMBINE)
                }
            None => kprintln!("[dev] no memory for the second scanout buffer"),
        }
    }
    kprintln!("[dev] display: {}x{}, back buffer {back:#x}, scanout {:#x} (CTL_{ctl})", s.width, s.height, s.pa);
}

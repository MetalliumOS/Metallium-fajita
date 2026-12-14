// SPDX-License-Identifier: GPL-2.0-only
//! The kernel's share of the loudspeaker: what only the highest privilege level (or the clock and pin set-up that has no service yet) can do. The audio driver itself,
//! the DSP's shared-memory and GLINK/APR protocols, the audio front end and the amplifier, is the audio service (`user/src/audiod.rs`, role 20), as in every
//! other driver of this system; it asks for two things here:
//!  * `power_on()` at boot, like `touch.rs` and `gauge.rs`: serial engine 4 (the amplifier's I2C bus) clocked, its two pins and the four pins of the quaternary
//!    MI2S port (`qua_mi2s`) set. (Interim: a clock/pin service replaces this, see PLACEMENT-AUDIT.md.)
//!  * `coproc_start(1)` (`COPROC_START`): load the audio DSP's firmware and have the secure monitor release it, as Linux's `drivers/remoteproc/qcom_q6v5_pas.c`
//!    (`adsp_start`) and `drivers/soc/qcom/mdt_loader.c` (`qcom_mdt_pas_init`, `qcom_mdt_load_no_init`) do, with the same secure-monitor calls the zap shader uses
//!    (`adreno.rs`): PAS_INIT_IMAGE (the ELF header, program headers and hash segment) for PAS id 1, PAS_MEM_SETUP for the 26 MiB carve-out the phone's tree gives it
//!    (`adsp@8c500000`), the loadable segments copied in, PAS_AUTH_AND_RESET. The firmware is the phone's own (`/vendor/firmware_mnt/image/adsp.mdt` and `adsp.bNN`,
//!    joined into one ELF by `scripts/build-metallium.sh` from `FAJITA_ADSP_FW=<directory>`); it is never committed. (Interim: it sits in the kernel image; a
//!    firmware store replaces that.)
//! Linux `gcc-sdm845.c`, `pinctrl-sdm845.c` for the clocks and pins.
use super::adreno::{scm, SCM_BUF, SVC_PIL};
use super::fdt::low_ptr;
use super::touch::{pin, r, w, GCC, GCC_BRANCH_VOTE_1, TLMM_NORTH};

/// Serial engine 4 (four pages: the amplifier's I2C master) and the other registers the audio service is handed (`platform.rs`).
pub const SE4: usize = 0x0089_0000;
pub const SE4_PAGES: usize = 4;
/// The shared-memory partition with the audio DSP (the apps' private one, host 2): 0x30000 bytes at 0x8600_0000 + 0x1AF000.
pub const SMEM_PART: usize = 0x8600_0000 + 0x1AF000;
pub const SMEM_PART_PAGES: usize = 0x30;
/// The mailbox the audio DSP's interrupt is raised with (one page of the APCS block) and the hardware mutex page of the shared memory.
pub const MAILBOX_PAGE: usize = 0x1799_0000;
pub const MUTEX_PAGE: usize = 0x01F4_3000;
const TLMM_SOUTH: usize = 0x0340_0000 + 0x0090_0000;
const BRANCH: usize = 0x174F0;
const CMD_RCGR: usize = 0x174F4;

/// Clock serial engine 4 and set the pins of the amplifier's bus and of the quaternary MI2S port.
pub fn power_on() -> Result<(), &'static str> {
    w(GCC + GCC_BRANCH_VOTE_1, r(GCC + GCC_BRANCH_VOTE_1) | 1 << 6 | 1 << 7 | 1 << 14);
    for branch in [0x17004, 0x17008, BRANCH] {
        if !(0..1_000_000).any(|_| r(GCC + branch) & 1 << 31 == 0) {
            return Err("a serial-engine clock did not start");
        }
    }
    let level = if r(GCC + CMD_RCGR + 0x14) & 1 == 0 {
        w(GCC + CMD_RCGR + 4, 0x1);
        w(GCC + CMD_RCGR, r(GCC + CMD_RCGR) | 1);
        if !(0..1_000_000).any(|_| r(GCC + CMD_RCGR) & 1 == 0) {
            return Err("the serial engine's clock root did not update");
        }
        0
    } else {
        (0..8)
            .find(|&l| {
                let c = r(GCC + CMD_RCGR + 0x1C + 4 * l);
                c & 0x1F == 1 && (c >> 8) & 7 == 0 && (c >> 12) & 3 == 0
            })
            .ok_or("no 19.2 MHz level in the serial engine's clock table")?
    };
    // SE_GENI_CLK_SEL of engine 4 (the engine is clocked now)
    // SAFETY: engine 4's register in the low device block (identity mapped), clocked just above; aligned.
    unsafe { core::ptr::write_volatile((SE4 + 0x7C) as *mut u32, level as u32) };
    // function numbers count the names in `pinctrl-sdm845.c`'s PINGROUP lines (1 is the first): gpio89 = tsif1_clk, qup4 (2); gpio90 = tsif1_en, mdp_vsync0, qup4 (3)
    w(pin(TLMM_SOUTH, 89), 2 << 2); // function qup4, 2 mA, no pull (the board has the pull-ups)
    w(pin(TLMM_SOUTH, 90), 3 << 2);
    // the port's four pins (GPIO 58 bit clock, 59 word select, 60 and 61 data, NORTH tile, function 1 = qua_mi2s, 8 mA, no pull; `sdm845.dtsi` quat_mi2s_active)
    for n in 58..=61 {
        w(pin(TLMM_NORTH, n), 1 << 2 | 3 << 6);
    }
    crate::kprintln!("[audio] serial engine 4 clocked (DFS level {level}), I2C pins 89/90 and MI2S pins 58..61 set");
    Ok(())
}

static ADSP_FW: &[u8] = include_bytes!("adsp.elf");

const PAS_ID_ADSP: u64 = 1;
const ADSP_REGION: u64 = 0x8C50_0000;
const ADSP_REGION_SIZE: u64 = 0x01A0_0000;

fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// Copy `src` to the physical address `pa` through the device window (uncached: eight bytes at a time where `pa` is aligned, the long copies of the firmware would
/// take seconds a byte at a time, longer than the watchdog allows).
fn write_bytes(pa: u64, src: &[u8]) {
    let dst = low_ptr(pa);
    let mut i = 0;
    if dst % 8 == 0 {
        while i + 8 <= src.len() {
            let v = u64::from_le_bytes([src[i], src[i + 1], src[i + 2], src[i + 3], src[i + 4], src[i + 5], src[i + 6], src[i + 7]]);
            // SAFETY: callers pass ranges inside the DSP's carve-out or the unmanaged buffer (checked against the memory map), mapped through the device window; aligned.
            unsafe { core::ptr::write_volatile((dst + i) as *mut u64, v) };
            i += 8;
        }
    }
    while i < src.len() {
        // SAFETY: as above.
        unsafe { core::ptr::write_volatile((dst + i) as *mut u8, src[i]) };
        i += 1;
    }
}

fn zero(pa: u64, len: u64) {
    let dst = low_ptr(pa);
    let len = len as usize;
    let mut i = 0;
    if dst % 8 == 0 {
        while i + 8 <= len {
            // SAFETY: as `write_bytes`.
            unsafe { core::ptr::write_volatile((dst + i) as *mut u64, 0) };
            i += 8;
        }
    }
    while i < len {
        // SAFETY: as `write_bytes`.
        unsafe { core::ptr::write_volatile((dst + i) as *mut u8, 0) };
        i += 1;
    }
}

/// How far `start` goes (debug, `FAJITA_ADSP_STAGE=1..4`: 1 the metadata, 2 and the memory setup, 3 and the segments, 4 and the release; default 4), to find out which step a
/// phone that restarts at once dislikes.
fn stage() -> u32 {
    match option_env!("FAJITA_ADSP_STAGE") {
        Some("0") => 0,
        Some("1") => 1,
        Some("2") => 2,
        Some("3") => 3,
        _ => 4,
    }
}

fn adsp_start() -> Result<(), &'static str> {
    let fw = ADSP_FW;
    if fw.len() < 52 + 32 || &fw[..4] != b"\x7fELF" {
        return Err("no audio DSP firmware in this build (FAJITA_ADSP_FW)");
    }
    let (phoff, phentsize, phnum) = (le32(fw, 0x1C) as usize, u16::from_le_bytes([fw[0x2A], fw[0x2B]]) as usize, u16::from_le_bytes([fw[0x2C], fw[0x2D]]) as usize);
    let ph = |i: usize| -> [u32; 8] {
        let mut v = [0u32; 8];
        for (k, x) in v.iter_mut().enumerate() {
            *x = le32(fw, phoff + i * phentsize + 4 * k); // type, offset, vaddr, paddr, filesz, memsz, flags, align
        }
        v
    };
    let mut hash = None;
    for i in 0..phnum {
        let p = ph(i);
        if p[6] & 0x0700_0000 == 0x0200_0000 {
            hash = Some(p); // the hash segment (QCOM_MDT_TYPE_HASH)
        }
    }
    let hash = hash.ok_or("no hash segment in the audio DSP firmware")?;
    let head = ph(0)[4] as usize;
    let meta_len = head + hash[4] as usize;
    if hash[1] as usize + hash[4] as usize > fw.len() || meta_len > 0x10_0000 {
        return Err("a malformed audio DSP image");
    }
    crate::kprintln!("[adsp] firmware {} bytes, {phnum} segments, metadata {meta_len:#x} bytes", fw.len());
    if stage() < 1 {
        return Err("stopped before the metadata (FAJITA_ADSP_STAGE)");
    }
    // the metadata into the unmanaged DRAM the secure side protects while it checks it
    write_bytes(SCM_BUF, &fw[..head]);
    write_bytes(SCM_BUF + head as u64, &fw[hash[1] as usize..hash[1] as usize + hash[4] as usize]);
    let (e, res) = scm(SVC_PIL, 0x01, 0x82, [PAS_ID_ADSP, SCM_BUF, 0, 0]); // PAS_INIT_IMAGE
    crate::kprintln!("[adsp] SCM PAS_INIT_IMAGE: error {e:#x}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the audio DSP's metadata");
    }
    if stage() < 2 {
        return Err("stopped after the metadata (FAJITA_ADSP_STAGE)");
    }
    let (e, res) = scm(SVC_PIL, 0x02, 0x3, [PAS_ID_ADSP, ADSP_REGION, ADSP_REGION_SIZE, 0]); // PAS_MEM_SETUP
    crate::kprintln!("[adsp] SCM PAS_MEM_SETUP: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor refused the audio DSP's memory");
    }
    if stage() < 3 {
        return Err("stopped after the memory setup (FAJITA_ADSP_STAGE)");
    }
    for i in 0..phnum {
        let p = ph(i);
        if p[0] != 1 || p[5] == 0 {
            continue; // not loadable
        }
        let (pa, off, filesz, memsz) = (p[3] as u64, p[1] as usize, p[4] as usize, p[5] as u64);
        if pa < ADSP_REGION || pa + memsz > ADSP_REGION + ADSP_REGION_SIZE || (filesz > 0 && off + filesz > fw.len()) || filesz as u64 > memsz {
            return Err("an audio DSP segment lies outside its memory");
        }
        if filesz > 0 {
            write_bytes(pa, &fw[off..off + filesz]);
        }
        zero(pa + filesz as u64, memsz - filesz as u64);
    }
    crate::kprintln!("[adsp] segments loaded");
    if stage() < 4 {
        return Err("stopped before the release (FAJITA_ADSP_STAGE)");
    }
    let (e, res) = scm(SVC_PIL, 0x05, 0x1, [PAS_ID_ADSP, 0, 0, 0]); // PAS_AUTH_AND_RESET
    crate::kprintln!("[adsp] SCM PAS_AUTH_AND_RESET: error {e}, result {:x?}", res);
    if e != 0 || res[0] != 0 {
        return Err("the secure monitor did not release the audio DSP");
    }
    crate::kprintln!("[adsp] released");
    Ok(())
}

/// `COPROC_START`: coprocessor 1 is the audio DSP; a build without its firmware or without `FAJITA_ADSP_START` has none.
pub fn coproc_start(id: u64) -> i64 {
    if id != 1 || option_env!("FAJITA_ADSP_START").is_none() {
        return crate::syscall::E_NOSYS;
    }
    match adsp_start() {
        Ok(()) => 0,
        Err(e) => {
            crate::kprintln!("[adsp] not started: {e}");
            crate::syscall::E_NOSYS
        }
    }
}

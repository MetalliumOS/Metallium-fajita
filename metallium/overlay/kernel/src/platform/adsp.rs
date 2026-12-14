// SPDX-License-Identifier: GPL-2.0-only
//! Starting the audio DSP (Qualcomm "ADSP", a Hexagon core in the LPASS block). Nothing runs on it at boot (the shared-memory survey shows its partition
//! empty): the kernel loads its firmware and has the secure monitor release it, as Linux's `drivers/remoteproc/qcom_q6v5_pas.c` (`adsp_start`) and
//! `drivers/soc/qcom/mdt_loader.c` (`qcom_mdt_pas_init`, `qcom_mdt_load_no_init`) do, with the same secure-monitor calls the zap shader uses (`adreno.rs`):
//! PAS_INIT_IMAGE (the ELF header, program headers and hash segment) for PAS id 1, PAS_MEM_SETUP for the 26 MiB carve-out the phone's tree gives it
//! (`adsp@8c500000`), the loadable segments copied in, PAS_AUTH_AND_RESET. The firmware is the phone's own (`/vendor/firmware_mnt/image/adsp.mdt` and
//! `adsp.bNN`, joined into one ELF by `scripts/build-metallium.sh` from `FAJITA_ADSP_FW=<directory>`); it is never committed. With `FAJITA_ADSP_START=1`
//! the kernel starts the DSP at boot and then watches its shared-memory partition for the entries it publishes.
use super::adreno::{scm, SCM_BUF, SVC_PIL};
use super::fdt::low_ptr;

static ADSP_FW: &[u8] = include_bytes!("adsp.elf");

const PAS_ID_ADSP: u64 = 1;
const ADSP_REGION: u64 = 0x8C50_0000;
const ADSP_REGION_SIZE: u64 = 0x01A0_0000;
/// The apps' private shared-memory partition with the audio DSP (host 2), see `smem::survey`.
const SMEM_PART_ADSP: usize = 0x1AF000;

fn micros() -> u64 {
    let c: u64;
    // SAFETY: reads the generic counter (19.2 MHz); no memory is accessed.
    unsafe { core::arch::asm!("mrs {}, cntvct_el0", out(reg) c, options(nomem, nostack)) };
    c / 19
}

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

pub fn start() -> Result<(), &'static str> {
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

/// Start the DSP, then for 10 s watch its shared-memory partition (read only) for the entries it publishes.
pub fn start_and_watch() {
    if let Err(e) = start() {
        crate::kprintln!("[adsp] not started: {e}");
        return;
    }
    let mut last = 0;
    for s in 0..40 {
        let free = super::smem::free_uncached(SMEM_PART_ADSP);
        if free != last {
            crate::kprintln!("[adsp] {} ms: shared-memory partition in use {free:#x}", s * 250);
            last = free;
        }
        let t = micros();
        while micros() - t < 250_000 {}
    }
    super::smem::items(SMEM_PART_ADSP, 0x30000, last as usize);
}

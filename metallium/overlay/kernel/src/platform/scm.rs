// SPDX-License-Identifier: GPL-2.0-only
//! The secure monitor's calling convention (SMCCC, how Qualcomm's `qcom_scm_call` reaches the TrustZone): what the two remote-processor loads here share (the audio DSP's, `audio.rs`,
//! and the GPU's zap shader, `gpu_sec.rs`). Linux `drivers/firmware/qcom/qcom_scm-smc.c`, `qcom_scm.c` (the PAS calls).
/// A secure-monitor call, standard convention (`qcom_scm_call`, ARM64 SMCCC): function id from service and command, `arginfo` in x1, up to 4 arguments
/// in x2..x5. Returns (error, results 1..3); a call the monitor interrupted (error 1) is repeated.
pub(super) fn scm(svc: u64, cmd: u64, arginfo: u64, args: [u64; 4]) -> (i64, [u64; 3]) {
    scm_with(0x4200_0000, svc, cmd, arginfo, args) // standard call, SMC64, owner SIP
}

fn scm_with(base: u64, svc: u64, cmd: u64, arginfo: u64, args: [u64; 4]) -> (i64, [u64; 3]) {
    let mut fid = base | svc << 8 | cmd;
    loop {
        let (mut a0, mut a1, mut a2, mut a3) = (fid, arginfo, args[0], args[1]);
        let (mut a4, mut a5) = (args[2], args[3]);
        // SAFETY: an SMC to the secure monitor with the SMCCC register convention: x0..x5 in, x0..x3 out; the clobber list covers x6..x17.
        unsafe {
            core::arch::asm!("smc #0", inout("x0") a0, inout("x1") a1, inout("x2") a2, inout("x3") a3, inout("x4") a4, inout("x5") a5,
                lateout("x6") _, lateout("x7") _, lateout("x8") _, lateout("x9") _, lateout("x10") _, lateout("x11") _, lateout("x12") _,
                lateout("x13") _, lateout("x14") _, lateout("x15") _, lateout("x16") _, lateout("x17") _, options(nostack));
        }
        let _ = (a4, a5);
        if a0 as i64 == 1 {
            fid = a0; // QCOM_SCM_INTERRUPTED: call again with x0 = 1 (`__scm_smc_do_quirk`)
            continue;
        }
        return (a0 as i64, [a1, a2, a3]);
    }
}

pub(super) const SVC_PIL: u64 = 2;
/// DRAM the kernel does not manage and the firmware has not reserved (0x97D0_0000..0x9D40_0000 is free), reached through the device-mapped window
/// (so nothing caches or speculates into it): the buffer the secure side protects while it checks the image's metadata.
pub(super) const SCM_BUF: u64 = 0x9800_0000;

/// The memory-protection service (`QCOM_SCM_SVC_MP`): `assign_mem` hands a range of memory from one set of execution environments (VMIDs) to another (`qcom_scm_assign_mem`:
/// command 0x16, seven arguments: the memory list, its size, the source VMID list, its size, the destination list, its size, 0). Arguments past the third go in a buffer whose address
/// is the fourth register (`qcom_scm_smc.c`, `N_REGISTER_ARGS`); the lists themselves go in the same unmanaged buffer as the PAS metadata, `SCM_BUF`.
pub(super) const VMID_HLOS: u32 = 0x3;
pub(super) const VMID_MSS_MSA: u32 = 0xF;
/// The WLAN firmware and its copy engines (`QCOM_SCM_VMID_WLAN`, `QCOM_SCM_VMID_WLAN_CE`).
pub(super) const VMID_WLAN: u32 = 0x18;
pub(super) const VMID_WLAN_CE: u32 = 0x19;
pub(super) const PERM_RW: u32 = 0x6;
pub(super) const PERM_RWX: u32 = 0x7;

/// Hand `[pa, pa + size)` from the environments `srcs` (its current owners; one or two) to `dests` (id, permission; one to three). Returns the secure monitor's (error, result).
pub(super) fn assign_mem(pa: u64, size: u64, srcs: &[u32], dests: &[(u32, u32)]) -> (i64, u64) {
    // layout in SCM_BUF (64-byte aligned pieces as Linux allocates them): +0x00 the memory list {addr u64, size u64}; +0x40 the source VMIDs (u32 each); +0x80 the destinations
    // {vmid u32, perm u32, ctx u64, ctx_size u32, unused u32} (24 bytes each, up to three); +0x100 the arguments past the third (u64 each)
    let b = SCM_BUF;
    let w64 = |off: u64, v: u64| {
        // SAFETY: SCM_BUF is unmanaged DRAM reached through the device window (see its definition); 8-aligned offsets inside its first page.
        unsafe { core::ptr::write_volatile(super::fdt::low_ptr(b + off) as *mut u64, v) }
    };
    for i in 0..40 {
        w64(8 * i, 0);
    }
    w64(0x00, pa);
    w64(0x08, size);
    w64(0x40, srcs[0] as u64 | (srcs.get(1).copied().unwrap_or(0) as u64) << 32);
    for (i, (vm, perm)) in dests.iter().take(3).enumerate() {
        w64(0x80 + 24 * i as u64, *vm as u64 | (*perm as u64) << 32);
    }
    // arguments 3..6: the source list's size, the destination list, its size, 0
    w64(0x100, 4 * srcs.len().min(2) as u64);
    w64(0x108, b + 0x80);
    w64(0x110, 24 * dests.len().min(3) as u64);
    w64(0x118, 0);
    // arginfo QCOM_SCM_ARGS(7, RO, VAL, RO, VAL, RO, VAL, VAL); registers: arguments 0..2, then the address of arguments 3..6
    let arginfo = 7 | 1 << 4 | 1 << 8 | 1 << 12;
    let (e, r) = scm(0x0C, 0x16, arginfo, [b, 16, b + 0x40, b + 0x100]);
    (e, r[0])
}

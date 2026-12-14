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

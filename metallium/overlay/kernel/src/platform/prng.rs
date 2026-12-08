// SPDX-License-Identifier: GPL-2.0-only
//! The SoC's hardware random generator ("qrng", device tree node `qrng@793000`, `qcom,msm-rng`, `qcom,no-qrng-config`).
//!
//! Reading its page with its clock off crashes the phone into Qualcomm crash dump mode (first tries, 2026-12-07). Linux (`gcc-sdm845.c`,
//! `gcc_prng_ahb_clk`) switches the clock on with a vote: bit 13 of the GCC's `APCS_CLOCK_BRANCH_ENA_VOTE` (0x52004), and the branch's status
//! register (0x34004, bit 31 = CLK_OFF) says when it runs. `no-qrng-config` means the secure side has already configured the block: this driver
//! never writes its registers, it only reads `STATUS` (0x4, bit 0 = a word is ready) and `DATA_OUT` (0x0).
use core::ptr::{read_volatile, write_volatile};

const GCC: usize = 0x0010_0000;
const VOTE: usize = 0x52004;
const PRNG_BIT: u32 = 1 << 13;
const HALT: usize = 0x34004;
const PRNG: usize = 0x0079_3000;

fn r(addr: usize) -> u32 {
    // SAFETY: the GCC and the PRNG's page are in the low device block `map_devices` maps (identity-mapped; physical with the MMU off);
    // aligned 32-bit volatile read.
    unsafe { read_volatile(addr as *const u32) }
}

/// Vote the PRNG's bus clock on and wait until it runs. `false` if it did not (nothing else was touched).
pub fn clock_on() -> bool {
    // SAFETY: sets only the PRNG's bit in the GCC's branch-vote register (a shared vote word: other bits are kept); aligned volatile write.
    unsafe { write_volatile((GCC + VOTE) as *mut u32, r(GCC + VOTE) | PRNG_BIT) };
    (0..1_000_000).any(|_| r(GCC + HALT) & 1 << 31 == 0)
}

/// One 32-bit word from the generator, if it has one within a bounded wait.
fn word() -> Option<u32> {
    (0..200_000).find(|_| r(PRNG + 4) & 1 != 0)?;
    Some(r(PRNG))
}

/// Fill `out` with generator words; returns how many 64-bit words it got (stops at the first failure). Words that are all zeros or all ones
/// are refused (a dead or stuck block), as is a run where every word is the same.
pub fn read(out: &mut [u64]) -> usize {
    if !clock_on() {
        return 0;
    }
    let mut n = 0;
    let mut first = None;
    let mut same = true;
    for o in out.iter_mut() {
        let (Some(a), Some(b)) = (word(), word()) else { return 0 };
        let v = (b as u64) << 32 | a as u64;
        if v == 0 || v == !0 {
            return 0;
        }
        same &= *first.get_or_insert(v) == v;
        *o = v;
        n += 1;
    }
    if n > 1 && same {
        return 0;
    }
    n
}

/// Debug build (`FAJITA_PRNG_TEST=1`): log every step before it is taken, so a crash shows where, then print what came out.
pub fn test() {
    crate::kprintln!("[prng] GCC vote word {:#x}, halt {:#x}", r(GCC + VOTE), r(GCC + HALT));
    crate::kprintln!("[prng] voting the clock on ...");
    let on = clock_on();
    crate::kprintln!("[prng] clock {} (halt {:#x}, vote {:#x})", if on { "runs" } else { "did NOT start" }, r(GCC + HALT), r(GCC + VOTE));
    if !on {
        return;
    }
    crate::kprintln!("[prng] reading STATUS ...");
    let st = r(PRNG + 4);
    crate::kprintln!("[prng] STATUS {st:#x}; reading DATA_OUT ...");
    let mut w = [0u64; 4];
    let n = read(&mut w);
    crate::kprintln!("[prng] {n} words: {:016x} {:016x} {:016x} {:016x}", w[0], w[1], w[2], w[3]);
}

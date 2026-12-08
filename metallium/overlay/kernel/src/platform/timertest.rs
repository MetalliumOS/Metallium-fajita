// SPDX-License-Identifier: GPL-2.0-only
//! Debug build (`FAJITA_TIMER_TEST=1`): finds out why interrupts arrive ~5.85 s late on the phone. Runs on the boot core, interrupts masked, before
//! the scheduler: for the virtual timer (PPI 27) and the physical timer (PPI 30) it arms 10 ms and watches (a) when the timer's own ISTATUS
//! sets, (b) when the GIC CPU interface shows the interrupt as pending (`ICC_HPPIR1_EL1`; `HPPIR0` for Group 0), (c) how long a `wfi`
//! (masked interrupts still wake it) really sleeps. The result is printed (kernel log on the screen) and held there for 60 s.
use core::arch::asm;
use core::ptr::read_volatile;

fn cnt() -> u64 {
    let v: u64;
    // SAFETY: reads CNTVCT_EL0; no memory is accessed.
    unsafe { asm!("isb", "mrs {}, cntvct_el0", out(reg) v, options(nomem, nostack)) };
    v
}
fn freq() -> u64 {
    let v: u64;
    // SAFETY: reads CNTFRQ_EL0; no memory is accessed.
    unsafe { asm!("mrs {}, cntfrq_el0", out(reg) v, options(nomem, nostack)) };
    v
}
fn ctl(virt: bool) -> u64 {
    let v: u64;
    // SAFETY: reads this core's own timer control register; no memory is accessed.
    unsafe {
        if virt {
            asm!("mrs {}, cntv_ctl_el0", out(reg) v, options(nomem, nostack))
        } else {
            asm!("mrs {}, cntp_ctl_el0", out(reg) v, options(nomem, nostack))
        }
    }
    v
}
fn arm(virt: bool, after: u64) -> u64 {
    let at = cnt() + after;
    // SAFETY: programs this core's own timer (compare value, then enable with the interrupt unmasked); no memory is accessed.
    unsafe {
        if virt {
            asm!("msr cntv_cval_el0, {}", "msr cntv_ctl_el0, {}", "isb", in(reg) at, in(reg) 1u64, options(nomem, nostack))
        } else {
            asm!("msr cntp_cval_el0, {}", "msr cntp_ctl_el0, {}", "isb", in(reg) at, in(reg) 1u64, options(nomem, nostack))
        }
    }
    at - after
}
fn off(virt: bool) {
    // SAFETY: disables this core's own timer; no memory is accessed.
    unsafe {
        if virt {
            asm!("msr cntv_ctl_el0, {}", "isb", in(reg) 0u64, options(nomem, nostack))
        } else {
            asm!("msr cntp_ctl_el0, {}", "isb", in(reg) 0u64, options(nomem, nostack))
        }
    }
}
fn hppir1() -> u64 {
    let v: u64;
    // SAFETY: ICC_HPPIR1_EL1, read-only: the highest-priority pending Group 1 interrupt; no memory is accessed.
    unsafe { asm!("mrs {}, S3_0_C12_C12_2", out(reg) v, options(nomem, nostack)) };
    v & 0xFF_FFFF
}
#[allow(dead_code)]
fn hppir0() -> u64 {
    let v: u64;
    // SAFETY: ICC_HPPIR0_EL1, read-only: the same for Group 0; no memory is accessed.
    unsafe { asm!("mrs {}, S3_0_C12_C8_2", out(reg) v, options(nomem, nostack)) };
    v & 0xFF_FFFF
}
fn drain() {
    for _ in 0..8 {
        let iar: u64;
        // SAFETY: ICC_IAR1_EL1 / ICC_EOIR1_EL1: acknowledge and end whatever is pending (interrupts are masked, nothing else is using them yet).
        unsafe {
            asm!("mrs {}, S3_0_C12_C12_0", out(reg) iar, options(nomem, nostack));
            if iar & 0xFF_FFFF < 1020 {
                asm!("msr S3_0_C12_C12_1, {}", in(reg) iar, options(nomem, nostack));
            }
        }
        if iar & 0xFF_FFFF >= 1020 {
            break;
        }
    }
}
fn sysreg(which: u8) -> u64 {
    let v: u64;
    // SAFETY: reads one GIC CPU-interface / exception-level register; no memory is accessed.
    unsafe {
        match which {
            0 => asm!("mrs {}, S3_0_C12_C12_5", out(reg) v, options(nomem, nostack)), // ICC_SRE_EL1
            1 => asm!("mrs {}, S3_0_C12_C12_4", out(reg) v, options(nomem, nostack)), // ICC_CTLR_EL1
            2 => asm!("mrs {}, S3_0_C4_C6_0", out(reg) v, options(nomem, nostack)),   // ICC_PMR_EL1
            3 => asm!("mrs {}, S3_0_C12_C12_7", out(reg) v, options(nomem, nostack)), // ICC_IGRPEN1_EL1
            4 => asm!("mrs {}, CurrentEL", out(reg) v, options(nomem, nostack)),
            5 => asm!("mrs {}, cntpct_el0", out(reg) v, options(nomem, nostack)),
            _ => asm!("mrs {}, S3_0_C12_C12_6", out(reg) v, options(nomem, nostack)), // ICC_IGRPEN0_EL1
        }
    }
    v
}
fn r32(a: usize) -> u32 {
    // SAFETY: a GICD/GICR register inside the device window `map_devices` maps; 4-aligned volatile read.
    unsafe { read_volatile(a as *const u32) }
}

/// This core's redistributor (the one whose affinity is this core's MPIDR).
fn my_rd() -> Option<usize> {
    use core::sync::atomic::Ordering::Relaxed;
    let mpidr: u64;
    // SAFETY: reads MPIDR_EL1; no memory is accessed.
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nomem, nostack)) };
    let aff = ((mpidr >> 32 & 0xFF) << 24 | (mpidr & 0xFF_FFFF)) as u32;
    let (base, size) = (super::gicv3::GICR.load(Relaxed), super::gicv3::GICR_SIZE.load(Relaxed));
    let mut at = base;
    while at + 0x20000 <= base + size {
        let typer = (r32(at + 8) as u64) | (r32(at + 12) as u64) << 32;
        if (typer >> 32) as u32 == aff {
            return Some(at);
        }
        if typer & 16 != 0 {
            return None;
        }
        at += if typer & 2 != 0 { 0x40000 } else { 0x20000 };
    }
    None
}

/// Every redistributor frame's affinity, pending, enabled and active PPI/SGI bits.
fn snap(out: &mut [(u32, u32, u32, u32); 8]) {
    use core::sync::atomic::Ordering::Relaxed;
    let base = super::gicv3::GICR.load(Relaxed);
    let mut at = base;
    for o in out.iter_mut() {
        let typer = (r32(at + 8) as u64) | (r32(at + 12) as u64) << 32;
        let s = at + 0x10000;
        *o = ((typer >> 32) as u32, r32(s + 0x200), r32(s + 0x100), r32(s + 0x300));
        if typer & 16 != 0 {
            break;
        }
        at += if typer & 2 != 0 { 0x40000 } else { 0x20000 };
    }
}

fn ms(ticks: u64, f: u64) -> u64 {
    ticks.saturating_mul(1000) / f.max(1)
}

fn one(virt: bool, f: u64) {
    let (name, ppi) = if virt { ("virt", 19u64) } else { ("phys", 18u64) };
    if let Some(rd) = my_rd() {
        // SAFETY: GICR_ISENABLER0 of this core's own redistributor (device window): enable this timer's PPI; aligned volatile write.
        unsafe { core::ptr::write_volatile((rd + 0x10100) as *mut u32, 1 << ppi) };
    }
    drain();
    let start = arm(virt, f / 100);
    let (mut st, mut gi) = (u64::MAX, u64::MAX);
    let mut h1_at_st = 0;
    let mut rdv = [0u32; 6];
    let mut frames = [(0u32, 0u32, 0u32, 0u32); 8];
    loop {
        let now = cnt();
        let d = now - start;
        if d > 2 * f {
            break;
        }
        if st == u64::MAX && ctl(virt) & 4 != 0 {
            st = d;
            h1_at_st = hppir1();
            snap(&mut frames);
            if let Some(rd) = my_rd() {
                let g = rd + 0x10000;
                let prio = r32(g + 0x400 + (ppi as usize & !3)) >> (8 * (ppi % 4)) & 0xFF;
                rdv = [r32(g + 0x200), r32(g + 0x300), prio, r32(g + 0xD00), r32(g + 0xC04), r32(g + 0x80)];
            }
        }
        if gi == u64::MAX && hppir1() == ppi {
            gi = d;
        }
        if st != u64::MAX && (gi != u64::MAX || d > st + f / 10) {
            break;
        }
    }
    let show = |v: u64| if v == u64::MAX { -1i64 } else { (v * 10000 / f.max(1)) as i64 };
    crate::kprintln!(
        "[tt] {name}: ISTATUS at {} /10ms, GIC grp1 pending at {} (-1 = never); HPPIR1 {h1_at_st:#x} at ISTATUS",
        show(st), show(gi)
    );
    crate::kprintln!(
        "[tt] {name}: at ISTATUS redistributor ISPENDR0 {:#x} ISACTIVER0 {:#x} prio {:#x} IGRPMODR0 {:#x} ICFGR1 {:#x} IGROUPR0 {:#x}",
        rdv[0], rdv[1], rdv[2], rdv[3], rdv[4], rdv[5]
    );
    for (i, f) in frames.iter().enumerate() {
        crate::kprintln!("[tt] {name}: frame {i}: affinity {:#x} ISPENDR0 {:#x} ISENABLER0 {:#x} ISACTIVER0 {:#x}", f.0, f.1, f.2, f.3);
    }
    off(virt);
    drain();
    for n in 0..1 {
        let start = arm(virt, f / 100);
        let mut wakes = 0;
        loop {
            // SAFETY: waits for an interrupt; with PSTATE.I set it only wakes (the interrupt stays pending).
            unsafe { asm!("wfi", options(nomem, nostack)) };
            wakes += 1;
            if cnt() - start > 8 * f || hppir1() == ppi || ctl(virt) & 4 != 0 && hppir1() < 1020 {
                break;
            }
        }
        let d = cnt() - start;
        crate::kprintln!("[tt] {name}: wfi #{n} slept {} ms ({} wakes), HPPIR1 {:#x}", ms(d, f), wakes, hppir1());
        off(virt);
        drain();
    }
}

/// Read a register the hypervisor refuses: the phone ends in Qualcomm crash dump mode, where the host reads the log (see README).
pub fn crash_on_purpose() {
    let _ = sysreg(6);
}

pub fn run() {
    let daif: u64;
    // SAFETY: reads DAIF and masks IRQs on this core (DAIF is restored below); no memory is accessed.
    unsafe { asm!("mrs {}, daif", "msr daifset, #2", out(reg) daif, options(nomem, nostack)) };
    let f = freq();
    let mpidr: u64;
    // SAFETY: reads MPIDR_EL1; no memory is accessed.
    unsafe { asm!("mrs {}, mpidr_el1", out(reg) mpidr, options(nomem, nostack)) };
    crate::kprintln!("[tt] MPIDR_EL1 {mpidr:#x}");
    crate::kprintln!("[tt] ---- timer test: cntfrq {f} Hz, EL{}, cntvct-cntpct {}", sysreg(4) >> 2, cnt() as i64 - sysreg(5) as i64);
    crate::kprintln!("[tt] reading ICC_SRE ...");
    let a = sysreg(0);
    crate::kprintln!("[tt] reading ICC_PMR ...");
    let b = sysreg(2);
    crate::kprintln!("[tt] reading ICC_IGRPEN1 ...");
    let c = sysreg(3);
    crate::kprintln!("[tt] ICC_SRE {a:#x} PMR {b:#x} IGRPEN1 {c}");
    use core::sync::atomic::Ordering::Relaxed;
    let d = super::gicv3::GICD.load(Relaxed);
    match my_rd() {
        Some(rd) => {
            let s = rd + 0x10000;
            crate::kprintln!(
                "[tt] GICD_CTLR {:#x}  GICR_WAKER {:#x} IGROUPR0 {:#x} ISENABLER0 {:#x} ISPENDR0 {:#x}",
                r32(d), r32(rd + 0x14), r32(s + 0x80), r32(s + 0x100), r32(s + 0x200)
            );
        }
        None => crate::kprintln!("[tt] GICD_CTLR {:#x}, no redistributor for this core", r32(d)),
    }
    one(true, f);
    one(false, f);
    crate::kprintln!("[tt] ---- done; stopping on purpose (a read the secure firmware refuses: the phone ends in crash dump mode, where the host reads this log)");
    // the Group 0 enable register: the hypervisor traps it and the phone ends in crash dump mode (seen 2026-12-07; that is the point here)
    let _ = sysreg(6);
    // the tests left the timer off: set the kernel's own tick up again, then give IRQs back as they were
    crate::timer::init_core();
    // SAFETY: restores the DAIF value read at the start; no memory is accessed.
    unsafe { asm!("msr daif, {}", in(reg) daif, options(nomem, nostack)) };
}

// SPDX-License-Identifier: GPL-2.0-only
// Run: cargo run --manifest-path tests/fdt-host/Cargo.toml -- <tree.dtb>   (x86_64 Linux host; e.g. metallium/out/fajita.dtb or boot/live/fdt.dtb)
// Host test of metallium-fajita's kernel/src/platform/fdt.rs: the tree is placed at a fixed address in the phone's DRAM range with mmap.
// (fdt.rs names `super::LOW_WINDOW_*`: here its parent is the crate root)
pub const LOW_WINDOW_PA: usize = 0x8000_0000;
pub const LOW_WINDOW_VA: usize = 0x4000_0000;
#[path = "../../../metallium/overlay/kernel/src/platform/fdt.rs"]
mod fdt;

fn mmap_fixed(addr: usize, len: usize) -> usize {
    let r: usize;
    unsafe { std::arch::asm!("syscall", inlateout("rax") 9usize => r, in("rdi") addr, in("rsi") len, in("rdx") 3usize, in("r10") 0x32usize, in("r8") usize::MAX, in("r9") 0usize, lateout("rcx") _, lateout("r11") _) };
    r
}

fn main() {
    let path = std::env::args().nth(1).unwrap();
    let blob = std::fs::read(&path).unwrap();
    let at = 0x83e0_0000usize; // where ABL typically puts the tree
    assert_eq!(mmap_fixed(at, 4 << 20), at, "mmap failed");
    unsafe { std::ptr::copy_nonoverlapping(blob.as_ptr(), at as *mut u8, blob.len()) };
    fdt::parse(at);
    println!("blob {:x?}", fdt::blob());
    for i in 0..fdt::MAX_BANKS { if let Some(b) = fdt::memory_bank(i) { println!("bank {i}: {:#x}..{:#x}", b.0, b.1); } }
    for i in 0..fdt::MAX_RESERVED { if let Some(r) = fdt::reserved(i) { println!("reserved {i}: {:#x}..{:#x}", r.0, r.1); } }
    println!("initrd {:x?}", fdt::initrd());
    println!("kaslr-seed {:x?}", fdt::kaslr_seed());
    // copy_low of the first 64 bytes of the tree must give the tree's header back
    let mut out = vec![0u8; 70];
    fdt::copy_low(at as u64, out.as_mut_ptr() as usize, 70);
    assert_eq!(&out[..], &blob[..70]);
    println!("copy_low ok");
}

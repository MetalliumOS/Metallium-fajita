// SPDX-License-Identifier: GPL-2.0-only
//! Host tool for the firmware archive: `fwzstd <block bytes> <in> <out>` compresses a file into one Zstandard frame that the kernel's allocation-free decompressor
//! (`metallium_zstd::lite`) reads, checks the result by decompressing it again, and prints `<in size> <out size>`. The block size is the match window (the encoder finds matches
//! inside a block only) and the scratch the decompressor needs for Huffman literals, so a small one costs ratio and a large one costs kernel memory.
use metallium_zstd::{encode::Workspace, lite};

fn run(block: usize, input: &[u8]) -> Vec<u8> {
    macro_rules! with_block {
        ($b:literal) => {{
            let mut ws = Box::new(Workspace::<$b, { $b / 4 + 1 }>::new());
            let mut out = vec![0u8; Workspace::<$b, { $b / 4 + 1 }>::max_compressed_len(input.len())];
            let n = ws.compress(input, &mut out, true).expect("compress");
            out.truncate(n);
            out
        }};
    }
    match block {
        4096 => with_block!(4096),
        16384 => with_block!(16384),
        32768 => with_block!(32768),
        65536 => with_block!(65536),
        131072 => with_block!(131072),
        _ => panic!("block size must be 4096, 16384, 32768, 65536 or 131072"),
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() != 4 {
        eprintln!("usage: fwzstd <block: 4096|16384|32768|65536|131072> <in> <out>");
        std::process::exit(2);
    }
    let block: usize = a[1].parse().expect("block size");
    let input = std::fs::read(&a[2]).expect("read input");
    // (the encoder's workspace is large: a thread with a big stack)
    let data = input.clone();
    let packed = std::thread::Builder::new().stack_size(64 << 20).spawn(move || run(block, &data)).unwrap().join().unwrap();
    let mut back = vec![0u8; input.len()];
    let mut scratch = vec![0u8; block];
    let n = lite::decompress_with(&packed, &mut back, &mut scratch).expect("the kernel's decompressor must read what this wrote");
    assert!(n == input.len() && back == input, "round trip differs");
    std::fs::write(&a[3], &packed).expect("write output");
    println!("{} {}", input.len(), packed.len());
}

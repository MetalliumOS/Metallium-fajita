// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's microphone: the WCD9340 codec on the SLIMbus, reached through the apps side NGD block and its BAM, and the audio DSP's capture path (AFE, ADM, ASM).
//! Every register and message here was found on the phone (`docs/mic-oneplus6t-wiring.md`, `Metallium-qcom/docs/slimbus-ngd-bam-registers.md`, `wcd934x-amic-capture-registers.md`):
//! the phone's microphone is AMIC4 on ADC4 and MIC BIAS1, the generic device's registers sit behind a page window at 0x800, the interface device's port registers at 0x800 + register.
//!
//! The service starts it on demand: [`Mic::start`] brings up whatever is not up yet (the QMI requests that power the DSP's bus, the NGD and its BAM pipes, the codec's reset, supply
//! and clock, its registers, the slim channel: once per boot), switches the microphone on (bias, ADC, decimator) and starts the DSP's capture stream. [`Mic::poll`] hands out the
//! samples (48 kHz, mono, 16 bits) as the DSP fills its buffers; [`Mic::stop`] stops the stream and switches the microphone off again (bias and ADC), leaving the bus and the channel up.
use super::mem::{read_bytes, zero};
use super::SLOT_POWERD;
use crate::*;
use core::ptr::{read_volatile, write_volatile};
use metallium_qcom::bam::{Mem, Pipe, Regs, FLAG_EOT};
use metallium_qcom::slimngd::{self as ngd, reg};
use metallium_qcom::{alloc_item, q6, Session};

// the kernel's objects (slots of this task) and where they are mapped (handles: `va()` gives the address, see the auto-map note in `metallium-driver-rt`)
const SVC_SLIMBAM: u64 = 8;
const SVC_SLIMNGD: u64 = 9;
const SVC_SLIMDMA: u64 = 10;
const SVC_PIN64: u64 = 11;
const PIN64_VA: usize = 0x803C_0000;
const SLIMBAM_VA: usize = 0x8030_0000;
const SLIMNGD_VA: usize = 0x8034_0000;
const SLIMDMA_VA: usize = 0x8038_0000;

// the DMA object's layout: the two pipes' descriptor FIFOs, then the message buffers (rx: 32 x 40 bytes, then tx: 33 x 40)
const SLIM_RX_FIFO: usize = 0;
const SLIM_TX_FIFO: usize = 0x8000;
const SLIM_BUFS: usize = 0x10000;

/// The item of the shared-memory partition the DSP fills with samples, and its size (two buffers of one page).
const CAP_ITEM: usize = 901;
const CAP_BUF: u32 = 0x2000;
/// The samples of a buffer (a page of 16-bit samples).
pub const BUF_SAMPLES: usize = 2048;

struct BamW;
struct NgdW;
struct DmaW(u64);

fn rd32(va: usize) -> u32 {
    // SAFETY: inside a mapped device window (see `map_objects`), aligned word read.
    unsafe { read_volatile(va as *const u32) }
}
fn wr32(va: usize, v: u32) {
    // SAFETY: as `rd32`.
    unsafe { write_volatile(va as *mut u32, v) }
}
impl Regs for BamW {
    fn read(&self, off: usize) -> u32 {
        rd32(va(SLIMBAM_VA) + off)
    }
    fn write(&self, off: usize, v: u32) {
        wr32(va(SLIMBAM_VA) + off, v)
    }
}
impl Regs for NgdW {
    /// The NGD block (instance 1): 0x1000 into the controller's window.
    fn read(&self, off: usize) -> u32 {
        rd32(va(SLIMNGD_VA) + 0x1000 + off)
    }
    fn write(&self, off: usize, v: u32) {
        wr32(va(SLIMNGD_VA) + 0x1000 + off, v)
    }
}
impl Mem for DmaW {
    fn pa(&self) -> u64 {
        self.0
    }
    fn read(&self, off: usize, out: &mut [u8]) {
        for (i, b) in out.iter_mut().enumerate() {
            // SAFETY: inside the DMA object's mapping (offsets are kept below its size by the callers).
            *b = unsafe { read_volatile((va(SLIMDMA_VA) + off + i) as *const u8) };
        }
    }
    fn write(&self, off: usize, data: &[u8]) {
        for (i, b) in data.iter().enumerate() {
            // SAFETY: as `read`.
            unsafe { write_volatile((va(SLIMDMA_VA) + off + i) as *mut u8, *b) };
        }
    }
    fn barrier(&self) {
        // SAFETY: a barrier instruction only.
        unsafe { core::arch::asm!("dsb sy") };
    }
}

// ---- the codec's registers (16 bits: page = register >> 8) ----

#[derive(Clone, Copy)]
enum Op {
    Write(u16, u8),
    Read(u16, u8),
    /// Wait this many milliseconds.
    Wait(u16),
    /// Read, then write back `(old & !mask) | value`.
    Rmw(u16, u8, u8),
    /// The interface device's port registers (slim address = 0x800 + register % 0x400, no page).
    IfdWrite(u16, u8),
    IfdRmw(u16, u8, u8),
}
use Op::*;

/// Once per boot, after the codec has enumerated: Linux's `wcd934x_bring_up` (reset control, the SIDO buck's start values, the digital power domain), the codec's clock path
/// (`wcd934x_enable_ana_bias_and_sysclk`), the downstream driver's extras, efuse sensing, then the capture path of the microphone: MIC BIAS1's voltage, AMIC4 on ADC4, decimator 0
/// to slim TX port 0 at 48 kHz, the interface device's port registers.
const BASE: &[Op] = &[
    Read(0x0021, 2), // the chip id (01 00 08 01 on this phone)
    Read(0x0023, 2),
    Write(0x0009, 0x01), // CODEC_RPM_RST_CTL
    Write(0x071b, 0x19), // SIDO_NEW_VOUT_A_STARTUP
    Write(0x071c, 0x15), // SIDO_NEW_VOUT_D_STARTUP
    Wait(2),
    Write(0x0011, 0x05), // CODEC_RPM_PWR_CDC_DIG_HM_CTL
    Write(0x0011, 0x07),
    Write(0x0009, 0x03),
    Write(0x0009, 0x07),
    Write(0x0011, 0x03),
    Rmw(0x0003, 0x01, 0x01), // MCLK_CFG: 9.6 MHz
    Rmw(0x0601, 0x80, 0x80), // ANA_BIAS enable
    Rmw(0x0601, 0x40, 0x40), // PRECHRG_EN
    Wait(2),
    Rmw(0x0601, 0x60, 0x00),
    Rmw(0x0711, 0xB3, 0x91), // CLK_SYS_MCLK_PRG: ext clock buffer on, divide by 2, source external, MCLK on
    Rmw(0x0d42, 0x01, 0x01), // FS_CNT_CONTROL
    Rmw(0x0d41, 0x01, 0x01), // MCLK_CONTROL
    Rmw(0x0002, 0x1B, 0x00), // CODEC_RPM_CLK_GATE: ungate
    Wait(1),
    Rmw(0x0603, 0x80, 0x80), // ANA_RCO: BG_EN
    Wait(1),
    Rmw(0x0606, 0x02, 0x02), // ANA_BUCK_CTL: the SIDO buck's steps, 100 us apart (the downstream driver)
    Wait(1),
    Rmw(0x0606, 0x01, 0x01),
    Wait(1),
    Rmw(0x0606, 0x04, 0x04),
    Wait(1),
    Rmw(0x0003, 0x04, 0x04),
    Rmw(0x0d82, 0x02, 0x02), // CDC_TOP_TOP_CFG1
    Rmw(0x0d82, 0x01, 0x01),
    Rmw(0x0629, 0xFF, 0x75), // BIAS_VBG_FINE_ADJ
    Rmw(0x0a33, 0x01, 0x00), // TX0_TX_PATH_CFG1
    Rmw(0x0671, 0xFF, 0xFA), // MICB3_TEST_CTL_1 (the downstream driver sets it for all four; only MIC BIAS1 is used here)
    Rmw(0x0025, 0x1E, 0x10), // EFUSE_CTL: sense state default
    Rmw(0x0025, 0x01, 0x01), // sense enable
    Wait(5),
    Read(0x0039, 1), // EFUSE_STATUS: bit 0 = sensing done
];

/// The capture path's registers: MIC BIAS1's voltage, AMIC4 on ADC4, decimator 0 to slim TX port 0 at 48 kHz, the interface device's port registers. Written at every start (the DSP
/// takes the port down when a stream ends).
const PATH: &[Op] = &[
    Rmw(0x0622, 0x3F, 0x22), // ANA_MICB1: 2.7 V ((mV - 1000) / 50)
    Rmw(0x0727, 0x80, 0x00), // TX_NEW_AMIC_4_5_SEL: AMIC4
    Rmw(0x0d1d, 0x07, 0x04), // AMIC MUX0 = ADC4
    Rmw(0x0d1d, 0x38, 0x00), // DMIC MUX0 = zero
    Rmw(0x0a32, 0x80, 0x00), // TX0 input = ADC
    Rmw(0x0d1e, 0x03, 0x01), // ADC MUX0 = AMIC
    Rmw(0x0d3a, 0x03, 0x02), // CDC_IF TX0 MUX = DEC0
    Rmw(0x0a31, 0x0F, 0x04), // TX0 rate 48 kHz
    IfdWrite(0x900, 0x01),   // TX_PORT_MULTI_CHNL_0: channel bit 0 (slim channel 128)
    IfdWrite(0x901, 0x00),
    IfdWrite(0x850, 0x05), // TX_PORT_CFG: watermark 12 bytes, enable
    IfdRmw(0x832, 0x01, 0x01), // PORT_INT_TX_EN0: port 0
];

/// The microphone on: MIC BIAS1, the decimator (muted while it starts), ADC4 (the OnePlus mixer's gain of 12 = 3 dB), 12 dB of digital gain, unmute after 40 ms, the ADC's output hold
/// released after 300 ms with the high-pass cutoff restored (the downstream driver's order).
const ON: &[Op] = &[
    Rmw(0x0622, 0xC0, 0x40),
    Wait(2),
    Rmw(0x0a32, 0x06, 0x00),
    Rmw(0x0a31, 0x10, 0x10),
    Rmw(0x0a31, 0x20, 0x20),
    Rmw(0x0a32, 0x60, 0x40),
    Rmw(0x0a39, 0x02, 0x02),
    Wait(2),
    Rmw(0x0a39, 0x02, 0x00),
    Rmw(0x0a34, 0xFF, 0x0C),
    Rmw(0x0611, 0x20, 0x20),
    Rmw(0x0611, 0x9F, 0x8C),
    Wait(40),
    Rmw(0x0a31, 0x10, 0x00),
    Wait(300),
    Rmw(0x0611, 0x20, 0x00),
    Rmw(0x0a32, 0x60, 0x00),
    Rmw(0x0a39, 0x02, 0x02),
    Wait(2),
    Rmw(0x0a39, 0x02, 0x00),
];

/// The microphone off: mute, ADC off, decimator clock off, bias off.
const OFF: &[Op] = &[Rmw(0x0a31, 0x10, 0x10), Rmw(0x0611, 0x80, 0x00), Rmw(0x0a31, 0x20, 0x00), Rmw(0x0622, 0xC0, 0x00)];

// ---- the bus ----

/// The apps side of the SLIMbus: the NGD's message queues (two BAM pipes), what the codec's two devices were called by the manager, and the codec register page in use.
struct Bus {
    rx: Pipe,
    tx: Pipe,
    mem: DmaW,
    rx_base: u32,
    tx_base: u32,
    head: u32,
    tx_n: u32,
    tid: u8,
    page: u16,
    la_gen: u8,
    la_ifd: u8,
    /// The QRTR link to the DSP stays up while the bus is used (the DSP's SLIMbus service belongs to this client).
    _node: &'static mut metallium_qcom::qrtr::Node<'static>,
}

/// A received message: a copy of its first bytes.
struct Got {
    buf: [u8; ngd::BUF_LEN],
}

impl Got {
    fn parse(&self) -> Option<ngd::Rx<'_>> {
        ngd::parse(&self.buf)
    }
}

impl Bus {
    fn send(&mut self, t: ngd::Tx) {
        let i = (self.tx_n % ngd::QUEUE_BUFS as u32) as usize;
        self.tx_n += 1;
        self.mem.write(SLIM_BUFS + ngd::QUEUE_BUFS * ngd::BUF_LEN + i * ngd::BUF_LEN, &t.buf);
        self.tx.post(&self.mem, self.tx_base + (i * ngd::BUF_LEN) as u32, t.desc_len, FLAG_EOT);
        self.tx.ring(&BamW, &self.mem);
        // (wait until the engine has taken it: a burst of register writes must not overtake its own buffers)
        for _ in 0..500 {
            if self.tx.done(&BamW) == self.tx.tail {
                break;
            }
            sleep_us(100);
        }
    }

    /// The next message the manager sent, if any (its buffer goes back to the queue).
    fn pump(&mut self) -> Option<Got> {
        let bam = BamW;
        if self.head == self.rx.done(&bam) {
            return None;
        }
        let (addr, _, _) = self.rx.desc(&self.mem, self.head);
        let idx = (addr.wrapping_sub(self.rx_base) / ngd::BUF_LEN as u32) as usize % ngd::QUEUE_BUFS;
        let mut b = [0u8; ngd::BUF_LEN];
        self.mem.read(SLIM_BUFS + idx * ngd::BUF_LEN, &mut b);
        self.rx.post(&self.mem, self.rx_base + (idx * ngd::BUF_LEN) as u32, ngd::BUF_LEN as u16, FLAG_EOT);
        self.rx.ring(&bam, &self.mem);
        self.head = (self.head + 1) % 4095;
        Some(Got { buf: b })
    }

    /// Wait up to `ms` for a message `f` accepts (others are dropped).
    fn wait(&mut self, ms: u32, mut f: impl FnMut(&ngd::Rx) -> bool) -> Option<Got> {
        for _ in 0..ms / 2 + 1 {
            while let Some(g) = self.pump() {
                if g.parse().is_some_and(|m| f(&m)) {
                    return Some(g);
                }
            }
            sleep_us(2000);
        }
        None
    }

    fn next_tid(&mut self) -> u8 {
        self.tid = if self.tid >= 200 { 100 } else { self.tid + 1 };
        self.tid
    }

    fn write_value(&mut self, la: u8, addr: u16, v: u8) {
        if let Some(t) = ngd::change_value(la, addr, &[v]) {
            self.send(t);
        }
    }

    fn read_value(&mut self, la: u8, addr: u16, n: usize) -> Option<[u8; 16]> {
        let tid = self.next_tid();
        self.send(ngd::request_value(tid, la, addr, n)?);
        let g = self.wait(200, |m| m.mt == 0 && m.mc == ngd::core_mc::REPLY_VALUE && m.tid == tid)?;
        let mut out = [0u8; 16];
        out[..n].copy_from_slice(&g.parse()?.payload[..n]);
        Some(out)
    }

    /// Select the codec register page (the generic device's window: the page number is written to 0x800).
    fn select_page(&mut self, page: u16) {
        if page != self.page {
            self.page = page;
            let la = self.la_gen;
            self.write_value(la, 0x800, page as u8);
        }
    }

    /// Run a register script; false if a read got no answer.
    #[inline(never)]
    fn run(&mut self, ops: &[Op], log: bool) -> bool {
        let mut ok = true;
        for &op in ops {
            let (la, addr, kind) = match op {
                Write(r, _) | Read(r, _) | Rmw(r, _, _) => {
                    self.select_page(r >> 8);
                    (self.la_gen, 0x800 + (r & 0xff), r)
                }
                IfdWrite(a, _) | IfdRmw(a, _, _) => (self.la_ifd, a, a),
                Wait(ms) => {
                    sleep_us(ms as u64 * 1000);
                    continue;
                }
            };
            match op {
                Write(_, v) | IfdWrite(_, v) => self.write_value(la, addr, v),
                Read(_, n) => match self.read_value(la, addr, n as usize) {
                    Some(v) if log => println!("[mic] codec {kind:#06x}: {:02x?}", &v[..n as usize]),
                    Some(_) => {}
                    None => ok = false,
                },
                Rmw(_, mask, v) | IfdRmw(_, mask, v) => match self.read_value(la, addr, 1) {
                    Some(old) => self.write_value(la, addr, (old[0] & !mask) | v),
                    None => ok = false,
                },
                Wait(_) => {}
            }
        }
        ok
    }

    /// One of the three user messages for the slim channel: sent to the manager, which answers with GENERIC_ACK for the transaction.
    fn send_acked(&mut self, t: ngd::Tx, tid: u8) -> bool {
        self.send(t);
        self.wait(1000, |m| m.mc == ngd::mc::GENERIC_ACK && m.tid == tid).is_some()
    }
}

/// The running capture stream.
struct Running {
    cap: q6::Capture,
    port: q6::SlimPort<'static>,
    buf: u64,
    seq: u32,
    n: u32,
    idle_polls: u32,
    /// The loudest sample and the sum of squares since the start (for the log).
    peak: i32,
    sq: u64,
}

pub struct Mic {
    bus: Option<Bus>,
    codec_up: bool,
    run: Option<Running>,
}

impl Mic {
    pub const fn new() -> Mic {
        Mic { bus: None, codec_up: false, run: None }
    }

    pub fn active(&self) -> bool {
        self.run.is_some()
    }

    /// Start recording: bring up what is not up yet, switch the microphone on, start the DSP's stream.
    #[inline(never)]
    pub fn start(&mut self, s: &mut Session) -> Result<(), &'static str> {
        if self.run.is_some() {
            return Ok(());
        }
        if self.bus.is_none() {
            self.bus = Some(bus_up(s)?);
        }
        let bus = self.bus.as_mut().unwrap();
        // every start brings the codec up from its reset pin (the first start is the only one known to work; the DSP and the codec both lose their state when a stream ends)
        codec_up(bus)?;
        self.codec_up = true;
        if !bus.run(ON, false) {
            return Err("the microphone did not answer");
        }
        bus.run(&[Read(0x0622, 1), Read(0x0611, 1), Read(0x0a31, 1), Read(0x0a32, 1)], true);
        match capture_begin(s) {
            Ok(r) => {
                self.run = Some(r);
                Ok(())
            }
            Err(e) => {
                bus.run(OFF, false);
                Err(e)
            }
        }
    }

    /// Hand the samples the DSP has filled since the last call to `sink` (it does not wait). False once the stream is not delivering any more.
    #[inline(never)]
    pub fn poll(&mut self, s: &mut Session, sink: &mut dyn FnMut(&[i16])) -> bool {
        let Some(r) = self.run.as_mut() else { return false };
        let mut got = false;
        while r.cap.wait_done(s, 0).is_ok() {
            got = true;
            let idx = (r.n % 2) as u64;
            // SAFETY: one task, and `poll` does not nest.
            let samples = unsafe { &mut *core::ptr::addr_of_mut!(SAMPLES) };
            // SAFETY: `i16` has no invalid bit patterns and any alignment of bytes is read through `read_bytes` into the aligned array's bytes.
            let bytes = unsafe { core::slice::from_raw_parts_mut(samples.as_mut_ptr() as *mut u8, BUF_SAMPLES * 2) };
            read_bytes(r.buf + idx * 0x1000, bytes);
            for &v in samples.iter() {
                r.peak = r.peak.max((v as i32).abs());
                r.sq += (v as i64 * v as i64) as u64;
            }
            sink(&samples[..]);
            r.n += 1;
            if r.cap.queue(s, idx as u32, r.buf + idx * 0x1000, 0x1000, r.seq).is_err() {
                return false;
            }
            r.seq += 1;
        }
        // (a buffer is 43 ms: a second without one means the stream has stopped)
        r.idle_polls = if got { 0 } else { r.idle_polls + 1 };
        r.idle_polls < 400
    }

    /// Stop the stream and switch the microphone off (the bus and the channel stay up).
    pub fn stop(&mut self, s: &mut Session) {
        if let Some(r) = self.run.take() {
            q6::close_capture(s, &r.cap);
            q6::afe_slimbus_down(s, &r.port);
            println!("[mic] stopped after {} buffers: peak {}, mean square {}", r.n, r.peak, r.sq / (r.n as u64 * BUF_SAMPLES as u64).max(1));
        }
        if let Some(bus) = self.bus.as_mut() {
            bus.run(OFF, false);
        }
    }
}

static mut NODE: Option<metallium_qcom::qrtr::Node<'static>> = None;
/// The latest buffer's samples (the service's stack is small).
static mut SAMPLES: [i16; BUF_SAMPLES] = [0; BUF_SAMPLES];

fn map_objects() -> bool {
    let m = [mem_map(SVC_SLIMBAM, SLIMBAM_VA, true), mem_map(SVC_SLIMNGD, SLIMNGD_VA, true), mem_map(SVC_SLIMDMA, SLIMDMA_VA, true), mem_map(SVC_PIN64, PIN64_VA, true)];
    if m != [0, 0, 0, 0] {
        println!("[mic] mapping the BAM / NGD / DMA / reset pin objects failed: {m:?}");
    }
    m == [0, 0, 0, 0]
}

/// The two QMI requests that make the DSP's bus master ready for the apps side (select the instance as master, power it), then the NGD and its BAM pipes as Linux's
/// `qcom_slim_ngd_enable` does it, then the manager's capability message answered with REPORT_SATELLITE.
#[inline(never)]
fn bus_up(s: &mut Session) -> Result<Bus, &'static str> {
    use metallium_qcom::qmi::Message;
    use metallium_qcom::{qrtr::Node, slimbus};
    if !map_objects() {
        return Err("the SLIMbus objects did not map");
    }
    // (the node is big: it lives in a static, the service's stack is only 64 KiB)
    // SAFETY: the audio service is one task and `bus_up` runs once per boot (`Mic::start` calls it while it has no bus); nothing else touches the static.
    let node: &'static mut Node<'static> = unsafe { &mut *core::ptr::addr_of_mut!(NODE) }.insert(Node::new());
    node.start(s).map_err(|_| "no QRTR channel to the audio DSP")?;
    // the DSP announces its services after the hello; wait until the list has been quiet for a while (at most 6 s)
    let (mut seen, mut quiet) = (0usize, 0u32);
    for _ in 0..60 {
        node.run(s, 100, |_| false);
        if node.n_servers != seen {
            seen = node.n_servers;
            quiet = 0;
        } else {
            quiet += 1;
        }
        if seen > 0 && quiet >= 10 {
            break;
        }
    }
    let svc = node.lookup(slimbus::SERVICE).ok_or("the audio DSP offers no SLIMbus service")?;
    let (mut req, mut rsp) = ([0u8; 64], [0u8; 128]);
    for build in 0..2 {
        let txn = node.next_txn();
        let n = if build == 0 { slimbus::select_instance(&mut req, txn, 0, slimbus::MODE_MASTER) } else { slimbus::power(&mut req, txn, true) };
        let n = n.ok_or("the SLIMbus request did not fit")?;
        let l = node.call(s, svc, &req[..n], &mut rsp, 2_000).map_err(|_| "the SLIMbus service did not answer")?;
        if !Message::parse(&rsp[..l]).is_some_and(|m| m.result().is_ok()) {
            return Err("the SLIMbus service refused");
        }
    }
    // the NGD's DMA stream must reach memory (the SMMU stream passes through), the object must lie below 4 GiB
    coproc_start(2);
    let (st, pa, pages, _) = cap_info(SVC_SLIMDMA);
    if st < 0 || pages < 17 || pa == 0 || pa + 0x11000 > 0x1_0000_0000 {
        return Err("no usable DMA memory for the SLIMbus");
    }
    let (bam, nw, mem) = (BamW, NgdW, DmaW(pa));
    nw.write(reg::INT_EN, ngd::INT_DEFAULT);
    let c = nw.read(reg::RX_MSGQ_CFG);
    nw.write(reg::RX_MSGQ_CFG, c | ngd::RX_MSGQ_TIMEOUT);
    let rx_base = pa as u32 + SLIM_BUFS as u32;
    let tx_base = rx_base + (ngd::QUEUE_BUFS * ngd::BUF_LEN) as u32;
    let mut rx = Pipe::new(3, 1, SLIM_RX_FIFO, true);
    let mut tx = Pipe::new(4, 1, SLIM_TX_FIFO, false);
    rx.init(&bam, &mem);
    for i in 0..ngd::QUEUE_BUFS as u32 {
        rx.post(&mem, rx_base + i * ngd::BUF_LEN as u32, ngd::BUF_LEN as u16, FLAG_EOT);
    }
    rx.ring(&bam, &mem);
    tx.init(&bam, &mem);
    nw.write(reg::CFG, nw.read(reg::CFG) | ngd::CFG_ENABLE | ngd::CFG_RX_MSGQ_EN | ngd::CFG_TX_MSGQ_EN);
    let mut bus = Bus { rx, tx, mem, rx_base, tx_base, head: 0, tx_n: 0, tid: 100, page: 0, la_gen: 0, la_ifd: 0, _node: node };
    bus.wait(3000, |m| m.mt == ngd::MT_SRC_REFERRED_USER && m.mc == ngd::mc::MASTER_CAPABILITY).ok_or("the bus manager did not announce itself")?;
    bus.send(ngd::report_satellite());
    Ok(bus)
}

/// The codec: supply and clock from the power service, the reset pin low for 20 ms then high for 20 ms, the logical addresses of its two devices, the register script, the slim channel.
#[inline(never)]
fn codec_up(bus: &mut Bus) -> Result<(), &'static str> {
    use crate::powerd::*;
    ask(SLOT_POWERD, OP_CODEC_POWER, 1).map_err(|_| "the power service would not power the codec")?;
    let pin = va(PIN64_VA);
    wr32(pin + 4, 0); // level low
    wr32(pin, 1 << 9); // function gpio, output, no pull, 2 mA
    sleep_us(20_000);
    wr32(pin + 4, 1 << 1); // level high
    sleep_us(20_000);
    bus.page = 0;
    // ask for the logical addresses of the generic device (00 01 50 02 17 02) and the interface device (00 00 ...), again every half second while the codec is still coming up
    let (mut gen, mut ifd) = (0u8, 0u8);
    for _ in 0..12 {
        bus.send(ngd::addr_query(1, [0x00, 0x01, 0x50, 0x02, 0x17, 0x02]));
        bus.send(ngd::addr_query(2, [0x00, 0x00, 0x50, 0x02, 0x17, 0x02]));
        let t = bus.wait(500, |m| {
            if m.mc == ngd::mc::ADDR_REPLY && m.payload[..6].iter().any(|&b| b != 0) {
                match m.tid {
                    1 => gen = m.payload[6],
                    2 => ifd = m.payload[6],
                    _ => {}
                }
            }
            gen != 0 && ifd != 0
        });
        if t.is_some() {
            break;
        }
    }
    if gen == 0 || ifd == 0 {
        return Err("the codec did not show up on the SLIMbus");
    }
    (bus.la_gen, bus.la_ifd) = (gen, ifd);
    println!("[mic] the codec is on the bus: generic device {gen:#x}, interface device {ifd:#x}");
    if !bus.run(BASE, true) {
        return Err("the codec's registers did not answer");
    }
    if !bus.run(PATH, true) {
        return Err("the codec's capture path did not answer");
    }
    if !open_channel(bus, gen) {
        return Err("the bus manager did not set up the slim channel");
    }
    Ok(())
}

/// The slim channel for TX port 0 (channel 128): the three messages NGD sends for a 48 kHz 16-bit mono stream, each answered by the manager's GENERIC_ACK. Logs which were answered.
fn open_channel(bus: &mut Bus, gen: u8) -> bool {
    let (t1, t2, t3) = (bus.next_tid(), bus.next_tid(), bus.next_tid());
    let a = bus.send_acked(ngd::connect(true, t1, gen, 0, 128), t1);
    let b = ngd::def_act_chan(t2, gen, 16, true, 2, 0, 3, &[128]).is_some_and(|m| bus.send_acked(m, t2));
    let c = bus.send_acked(ngd::reconfig_now(t3, gen), t3);
    println!("[mic] slim channel messages answered: connect {a}, define {b}, reconfigure {c}");
    a && b && c
}

/// The DSP's side: the SLIMbus port of the front end, a record copp, a read stream, two buffers queued.
#[inline(never)]
fn capture_begin(s: &mut Session) -> Result<Running, &'static str> {
    let port = q6::SlimPort { port: q6::AFE_PORT_SLIMBUS_0_TX, rate: 48000, bits: 16, channels: &[128] };
    q6::afe_slimbus_up(s, &port)?;
    let buf = match alloc_item(CAP_ITEM, CAP_BUF as u64 + 0x1000) {
        Ok(a) => (a + 0xFFF) & !0xFFF,
        Err(e) => {
            q6::afe_slimbus_down(s, &port);
            return Err(e);
        }
    };
    zero(buf, CAP_BUF as u64);
    let cfg = q6::CaptureConfig { afe_port: q6::AFE_PORT_SLIMBUS_0_TX, rate: 48000, session: 2, buffer_pa: buf, buffer_len: CAP_BUF };
    let cap = match q6::open_capture(s, &cfg) {
        Ok(c) => c,
        Err(e) => {
            q6::afe_slimbus_down(s, &port);
            return Err(e);
        }
    };
    let mut r = Running { cap, port, buf, seq: 0, n: 0, idle_polls: 0, peak: 0, sq: 0 };
    for i in 0..2u32 {
        if r.cap.queue(s, i, buf + i as u64 * 0x1000, 0x1000, r.seq).is_err() {
            q6::close_capture(s, &r.cap);
            q6::afe_slimbus_down(s, &r.port);
            return Err("the DSP did not take the sample buffers");
        }
        r.seq += 1;
    }
    println!("[mic] recording");
    Ok(r)
}

// SPDX-License-Identifier: GPL-2.0-only
//! The OnePlus 6T's audio service (role 20): the loudspeaker. It drains the general tree's audio ring (`audio.rs`: 48 kHz, 16 bit, two channels, a frame is left | right << 16)
//! into the audio DSP's playback stream and drives the amplifier, as a confined user task like every other driver here. The pieces:
//!  * `metallium-qcom` (its own repository): shared memory, SMP2P, GLINK and APR; `audiod/mem.rs` gives it the windows the kernel mapped;
//!  * this file: the DSP's audio front end (AFE: the bit clock and the quaternary MI2S port), its device and stream managers (ADM: the copp, ASM: the playback stream),
//!    the `Speaker` that implements the audio stack's `Output` (`Metallium-audio`, which knows nothing of this device), and the service loop;
//!  * `audiod/tfa9894.rs`, `audiod/amp.rs`: the smart amplifier, its bus (`../i2c.rs`) and its protection DSP.
//! What the kernel keeps (privileged, or waiting for a clock and pin service): serial engine 4's clock and the pins, and `COPROC_START` for the DSP's firmware (the
//! secure-monitor calls). Linux `sound/soc/qcom/qdsp6/` (`q6afe.c`, `q6adm.c`, `q6asm.c`), `sound/soc/qcom/sdm845.c`.
//! The DSP can only read memory it is allowed to through its own SMMU, which nobody has set up: the sample buffers live in an item of the shared-memory partition.
mod amp;
mod mem;
mod tfa9894;

use crate::audio::*;
use crate::*;
use core::ptr::read_volatile;
use core::sync::atomic::{fence, Ordering};
use mem::{write_bytes, zero};
use metallium_qcom::{alloc_item, open_session, q6, smp2p_handshake, Session};

const SVC_EP: u64 = 0;
const SVC_SE: u64 = 1;
const SVC_SMEM: u64 = 2;
const SVC_MAILBOX: u64 = 3;
const SVC_MUTEX: u64 = 4;
const SVC_RING: u64 = 5;
const SLOT_POWERD: u64 = 6;
const SE_VA: usize = 0x8020_0000;
const MAILBOX_VA: usize = 0x8021_0000;
const MUTEX_VA: usize = 0x8022_0000;
const SMEM_VA: usize = 0xB100_0000;

const COPROC_ADSP: u64 = 1;
const PCM_BUF_SIZE: u32 = 0x2000;
const QUAT_MI2S_RX: u16 = 0x1006;
/// The item of the shared-memory partition the sample buffers live in.
const PCM_ITEM: usize = 900;

/// The speaker as the audio stack sees it (`metallium_audio::Output`): 48 kHz, 16-bit, stereo into the DSP's playback stream. Samples are collected into 4 KiB buffers
/// (1024 frames, 21 ms) in the shared-memory item the DSP may read; two buffers are in flight, each refilled when the DSP reports it played. The amplifier's output is
/// switched on once the second buffer is queued (the stream is running by then) and watched for faults at every buffer; at the first fault everything is muted.
struct Speaker<'a> {
    s: &'a mut Session,
    stream: &'a q6::Stream,
    pcm_buf: u64,
    amp_ready: bool,
    enabled: bool,
    started: bool,
    fault: Option<&'static str>,
    stage: [i16; 2048],
    staged: usize,
    seq: u32,
    in_flight: u32,
}

impl Speaker<'_> {
    /// One buffer is full: wait for a free slot, copy it into the shared item and queue it.
    fn flush(&mut self) -> Result<(), metallium_audio::OutputError> {
        use metallium_audio::OutputError::Device;
        if self.fault.is_some() {
            return Err(Device);
        }
        while self.in_flight >= 2 {
            if self.stream.wait_done(self.s, 500).is_err() {
                println!("[speaker] no buffer done");
                self.fault = Some("the DSP stopped answering");
                return Err(Device);
            }
            self.in_flight -= 1;
            if self.enabled {
                if let Err(e) = tfa9894::check() {
                    self.fault = Some(e);
                    return Err(Device);
                }
            }
        }
        let idx = self.seq % 2;
        let at = self.pcm_buf + idx as u64 * 0x1000;
        let mut bytes = [0u8; 4096];
        for (i, v) in self.stage.iter().enumerate() {
            bytes[2 * i..2 * i + 2].copy_from_slice(&v.to_le_bytes());
        }
        write_bytes(at, &bytes);
        if self.stream.queue(self.s, idx, at, 0x1000, self.seq).is_err() {
            self.fault = Some("could not queue a buffer");
            return Err(Device);
        }
        self.seq += 1;
        self.in_flight += 1;
        self.staged = 0;
        if self.amp_ready && !self.enabled && self.seq == 2 {
            match tfa9894::enable() {
                Ok(()) => self.enabled = true,
                Err(e) => {
                    self.fault = Some(e);
                    return Err(Device);
                }
            }
        }
        Ok(())
    }
}

impl metallium_audio::Output for Speaker<'_> {
    fn preferred(&self) -> metallium_audio::Format {
        metallium_audio::Format::new(48000, 2)
    }

    fn start(&mut self, format: metallium_audio::Format) -> Result<(), metallium_audio::OutputError> {
        if format != self.preferred() {
            return Err(metallium_audio::OutputError::Unsupported);
        }
        self.s.n_replies = 0;
        self.started = true;
        Ok(())
    }

    fn write(&mut self, samples: &[i16]) -> Result<usize, metallium_audio::OutputError> {
        if !self.started {
            return Err(metallium_audio::OutputError::NotStarted);
        }
        let whole = samples.len() / 2 * 2;
        let mut taken = 0;
        while taken < whole {
            let n = (self.stage.len() - self.staged).min(whole - taken);
            self.stage[self.staged..self.staged + n].copy_from_slice(&samples[taken..taken + n]);
            self.staged += n;
            taken += n;
            if self.staged == self.stage.len() {
                self.flush()?;
            }
        }
        Ok(taken)
    }

    /// The last partial buffer is padded with silence and played, then the output is muted and powered down.
    fn stop(&mut self) -> Result<(), metallium_audio::OutputError> {
        if !self.started {
            return Err(metallium_audio::OutputError::NotStarted);
        }
        self.started = false;
        if self.staged > 0 && self.fault.is_none() {
            self.stage[self.staged..].fill(0);
            let _ = self.flush();
        }
        while self.in_flight > 0 && self.fault.is_none() {
            if self.stream.wait_done(self.s, 500).is_err() {
                break;
            }
            self.in_flight -= 1;
        }
        if self.amp_ready {
            tfa9894::power_down(); // the output goes off as soon as the sound is over (or anything went wrong)
        }
        match self.fault {
            Some(e) => {
                println!("[speaker] FAULT: {e}: muted");
                Err(metallium_audio::OutputError::Device)
            }
            None => Ok(()),
        }
    }
}

/// The 6T's loudspeaker port: the quaternary MI2S receive port (0x1006) with its internal bit clock (0x106), 48 kHz, 16 bits, on the SD1 data line (the 6T's device tree:
/// `qcom,sd-lines = <1>` = GPIO 61; SD0 is the capture line: a tone on the wrong line is silent).
const I2S: q6::I2s = q6::I2s { port: QUAT_MI2S_RX, bit_clock_id: 0x106, data_lines: 2, rate: 48000, bits: 16 };

/// The clock of serial engine 4 and the pins of the amplifier's bus and of the MI2S port, from the platform power service (role 24).
fn power_up() -> Result<(), &'static str> {
    use crate::powerd::*;
    let level = ask(SLOT_POWERD, OP_ENGINE_CLOCK, ENGINE_AMP).map_err(|_| "the power service would not clock the amplifier's bus")?;
    // SAFETY: SE_GENI_CLK_SEL (0x7C) of serial engine 4, in the window mapped at SE_VA (device memory), now clocked; aligned.
    unsafe { core::ptr::write_volatile((va(SE_VA) + 0x7C) as *mut u32, level as u32) };
    ask(SLOT_POWERD, OP_PIN_GROUP, GROUP_AMP_I2C).map_err(|_| "the power service would not set the bus pins")?;
    ask(SLOT_POWERD, OP_PIN_GROUP, GROUP_QUAT_MI2S).map_err(|_| "the power service would not set the audio pins")?;
    Ok(())
}

/// The DSP, its shared memory handshake and the GLINK session with the audio services: once, at the first sound.
fn bring_up() -> Result<Session, &'static str> {
    match coproc_start(COPROC_ADSP) {
        0 => {}
        -7 => return Err("this build has no audio DSP firmware"),
        _ => return Err("the audio DSP did not start"),
    }
    println!("[audio] DSP released");
    smp2p_handshake()?;
    let mut s = open_session()?;
    // the core service answers: the DSP's audio services are up
    println!("[audio] DSP core state {:x?}", q6::core_ready(&mut s)?);
    Ok(s)
}

/// Play what the ring holds until it has been empty for a while.
fn play(s: &mut Session, ring: usize) {
    use metallium_audio::Output;
    if let Err(e) = q6::afe_up(s, &I2S) {
        println!("[audio] {e}");
        discard(ring);
        return;
    }
    // the amplifier needs the port's clock to bring its own DSP up, so it is prepared after the front end (its output stays off until the stream runs)
    let id = amp::read_reg(0x03);
    if id.is_none_or(|id| id & 0xFF != 0x94) {
        println!("[audio] no TFA9894 answers on the amplifier's bus (register 3: {id:x?}): no sound from the loudspeaker");
    }
    let amp_ready = id.is_some_and(|id| id & 0xFF == 0x94) && tfa9894::prepare();
    // the sample buffer: an item of the shared-memory partition with the DSP, aligned to a page: memory the DSP is certain to be allowed to read
    let pcm_buf = match alloc_item(PCM_ITEM, PCM_BUF_SIZE as u64 + 0x1000) {
        Ok(a) => (a + 0xFFF) & !0xFFF,
        Err(e) => {
            println!("[audio] no sample buffer: {e}");
            q6::afe_down(s, &I2S);
            if amp_ready {
                tfa9894::power_down();
            }
            discard(ring);
            return;
        }
    };
    zero(pcm_buf, PCM_BUF_SIZE as u64);
    let cfg = q6::StreamConfig { afe_port: QUAT_MI2S_RX, rate: 48000, session: 1, buffer_pa: pcm_buf, buffer_len: PCM_BUF_SIZE };
    let st = match q6::open_stream(s, &cfg) {
        Ok(st) => st,
        Err(e) => {
            println!("[audio] {e}");
            q6::afe_down(s, &I2S);
            if amp_ready {
                tfa9894::power_down();
            }
            discard(ring);
            return;
        }
    };
    let mut sp = Speaker { s, stream: &st, pcm_buf, amp_ready, enabled: false, started: false, fault: None, stage: [0; 2048], staged: 0, seq: 0, in_flight: 0 };
    let format = sp.preferred();
    if sp.start(format).is_ok() {
        cset(ring, C_STATE, 1);
        let mut empty_since: Option<u64> = None;
        let mut block = [0i16; 512];
        loop {
            if cget(ring, C_FLUSH) != 0 {
                cset(ring, C_READ, cget(ring, C_WRITE));
                cset(ring, C_FLUSH, 0);
                sp.staged = 0;
            }
            let (mut r, w) = (cget(ring, C_READ), cget(ring, C_WRITE));
            fence(Ordering::SeqCst);
            if r == w {
                let now = ticks();
                if now.wrapping_sub(*empty_since.get_or_insert(now)) >= 20 {
                    break;
                }
                sleep_us(2000);
                continue;
            }
            empty_since = None;
            let mut n = 0;
            while r != w && n < block.len() {
                // SAFETY: `slot_ptr` reduces the index modulo RING_FRAMES, so it stays inside the 64 data pages of the mapped ring.
                let frame = unsafe { read_volatile(slot_ptr(ring, r)) };
                block[n] = frame as i16;
                block[n + 1] = (frame >> 16) as i16;
                n += 2;
                r = r.wrapping_add(1);
            }
            let wrote = sp.write(&block[..n]);
            cset(ring, C_READ, r);
            if wrote.is_err() {
                break; // a fault: the speaker is muted; what is left is thrown away below
            }
        }
        let _ = sp.stop();
    }
    cset(ring, C_STATE, 0);
    q6::close_stream(sp.s, &st);
    q6::afe_down(sp.s, &I2S);
    discard(ring);
}

/// Throw away what is queued (nothing can play it): a client must not wait for ever on a ring nobody empties.
fn discard(ring: usize) {
    cset(ring, C_READ, cget(ring, C_WRITE));
    cset(ring, C_FLUSH, 0);
    cset(ring, C_STATE, 0);
}

pub fn audiod() -> ! {
    println!("[audio] service starting (loudspeaker: DSP, quaternary MI2S, TFA9894; {RATE} Hz stereo 16 bit)");
    if mem_map(SVC_SE, SE_VA, true) != 0
        || mem_map(SVC_SMEM, SMEM_VA, true) != 0
        || mem_map(SVC_MAILBOX, MAILBOX_VA, true) != 0
        || mem_map(SVC_MUTEX, MUTEX_VA, true) != 0
        || mem_map(SVC_RING, RING_VA, true) != 0
    {
        println!("[audio] mapping failed");
        exit(1)
    }
    mem::map(va(SMEM_VA), va(MAILBOX_VA), va(MUTEX_VA));
    let ring = va(RING_VA);
    // a restarted service must not trust what a crashed predecessor left
    cset(ring, C_STATE, 0);
    cset(ring, C_READ, cget(ring, C_WRITE));
    cset(ring, C_FLUSH, 0);
    // (debug builds: FAJITA_AUDIO_TEST=1 queues one second of 1 kHz at 50 % in the ring, as the shell's `play` would)
    if option_env!("FAJITA_AUDIO_TEST").is_some() {
        let mut tone = metallium_audio::Tone::new(metallium_audio::Format::new(48000, 2), 1000, 50);
        let mut block = [0i16; 960];
        let mut w = cget(ring, C_WRITE);
        for _ in 0..100 {
            tone.next(&mut block);
            for f in block.chunks(2) {
                // SAFETY: `slot_ptr` stays inside the mapped ring; nothing else writes it yet.
                unsafe { core::ptr::write_volatile(slot_ptr(ring, w), f[0] as u16 as u32 | (f[1] as u16 as u32) << 16) };
                w = w.wrapping_add(1);
            }
        }
        fence(Ordering::SeqCst);
        cset(ring, C_WRITE, w);
    }
    let mut session: Option<Session> = None;
    let mut failed = false;
    loop {
        // idle: wait for a kick (or for data that arrived while we were deciding to sleep)
        if cget(ring, C_READ) == cget(ring, C_WRITE) {
            let m = recv(SVC_EP);
            if m.is_call {
                reply([0, 0, 0]);
            }
        }
        if failed {
            discard(ring);
            continue;
        }
        if session.is_none() {
            let up = power_up().and_then(|()| amp::init(va(SE_VA))).and_then(|()| bring_up());
            match up {
                Ok(s) => session = Some(s),
                Err(e) => {
                    println!("[audio] not available: {e}");
                    failed = true;
                    discard(ring);
                    continue;
                }
            }
        }
        if let Some(s) = session.as_mut() {
            play(s, ring);
        }
    }
}

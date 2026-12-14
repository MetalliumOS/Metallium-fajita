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
use metallium_qcom::*;

const SVC_EP: u64 = 0;
const SVC_SE: u64 = 1;
const SVC_SMEM: u64 = 2;
const SVC_MAILBOX: u64 = 3;
const SVC_MUTEX: u64 = 4;
const SVC_RING: u64 = 5;
const SE_VA: usize = 0x8020_0000;
const MAILBOX_VA: usize = 0x8021_0000;
const MUTEX_VA: usize = 0x8022_0000;
const SMEM_VA: usize = 0xB100_0000;

const COPROC_ADSP: u64 = 1;
const SVC_ASM: u8 = 7;
const SVC_ADM: u8 = 8;
const PCM_BUF_SIZE: u32 = 0x2000;
const QUAT_MI2S_RX: u16 = 0x1006;
/// The item of the shared-memory partition the sample buffers live in.
const PCM_ITEM: usize = 900;

/// The speaker as the audio stack sees it (`metallium_audio::Output`): 48 kHz, 16-bit, stereo into the DSP's playback stream. Samples are collected into 4 KiB buffers
/// (1024 frames, 21 ms) in the shared-memory item the DSP may read; two buffers are in flight, each refilled when the DSP reports it played. The amplifier's output is
/// switched on once the second buffer is queued (the stream is running by then) and watched for faults at every buffer; at the first fault everything is muted.
struct Speaker<'a> {
    s: &'a mut Session,
    port: u16,
    handle: u32,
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
            if self.s.apr_wait(0x0001_0DAB, 0x0001_0D99, 500).is_err() {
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
        let mut w = [0u8; 32];
        w[0..4].copy_from_slice(&(at as u32).to_le_bytes());
        w[4..8].copy_from_slice(&((at >> 32) as u32).to_le_bytes());
        w[8..12].copy_from_slice(&self.handle.to_le_bytes());
        w[12..16].copy_from_slice(&0x1000u32.to_le_bytes());
        w[16..20].copy_from_slice(&self.seq.to_le_bytes());
        if self.s.apr_send(SVC_ASM, self.port, idx | 0x1000 << 16, 0x0001_0DAB, &w).is_err() {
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
            if self.s.apr_wait(0x0001_0DAB, 0x0001_0D99, 500).is_err() {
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

/// An open playback chain: the copp on the port (ADM), the playback stream (ASM) and its mapped buffer.
struct Stream {
    copp: u16,
    port: u16,
    session: u32,
    handle: u32,
    pcm_buf: u64,
}

/// The playback chain for the quaternary MI2S port, as Linux sets it up for "MultiMedia1": a copp on the port (ADM), a playback stream (ASM) with its PCM format, a
/// mapped buffer, the stream routed to the copp, run.
fn open_stream(s: &mut Session) -> Result<Stream, &'static str> {
    // ADM: open a copp (`q6adm_device_open`): flags 0, playback (path 1), the AFE port, topology NULL (0x10312), 2 channels, 16 bits, 48 kHz, channel map FL FR
    let mut open = [0u8; 28];
    open[2..4].copy_from_slice(&1u16.to_le_bytes());
    open[4..6].copy_from_slice(&QUAT_MI2S_RX.to_le_bytes());
    open[8..12].copy_from_slice(&0x0001_0312u32.to_le_bytes());
    open[12..14].copy_from_slice(&2u16.to_le_bytes());
    open[14..16].copy_from_slice(&16u16.to_le_bytes());
    open[16..20].copy_from_slice(&48000u32.to_le_bytes());
    open[20] = 1; // FL
    open[21] = 2; // FR
    let r = s.apr_call_exp(SVC_ADM, QUAT_MI2S_RX, (QUAT_MI2S_RX as u32) << 16, 0x0001_0326, &open, 0x0001_0329, 3000)?;
    if r.opcode != 0x0001_0329 || r.p[0] != 0 {
        return Err("the DSP refused the device (copp)");
    }
    let copp = (r.p[1] & 0xFFFF) as u16;
    let (session, stream) = (1u32, 1u32);
    let port = ((session << 8) | stream) as u16;
    // ASM: open a playback stream: legacy session, sink = matrix, 16 bits, no post-processing, multi-channel PCM
    let mut o = [0u8; 16];
    o[6..8].copy_from_slice(&16u16.to_le_bytes());
    o[8..12].copy_from_slice(&0x0001_0C68u32.to_le_bytes());
    o[12..16].copy_from_slice(&0x0001_0DA5u32.to_le_bytes());
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0DB3, &o, APR_BASIC_RSP_RESULT, 3000);
    if !matches!(r, Ok(r) if r.p[1] == 0) {
        close_copp(s, copp);
        return Err("the DSP refused the playback stream");
    }
    // the PCM format of the stream
    let mut f = [0u8; 24];
    f[..4].copy_from_slice(&20u32.to_le_bytes()); // format block size
    f[4..6].copy_from_slice(&2u16.to_le_bytes());
    f[6..8].copy_from_slice(&16u16.to_le_bytes());
    f[8..12].copy_from_slice(&48000u32.to_le_bytes());
    f[12..14].copy_from_slice(&1u16.to_le_bytes()); // signed
    f[16] = 1;
    f[17] = 2;
    let r = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0D98, &f, APR_BASIC_RSP_RESULT, 3000);
    // the buffer: an item of the shared-memory partition with the DSP, aligned to a page: memory the DSP is certain to be allowed to read
    let pcm_buf = match alloc_item(PCM_ITEM, PCM_BUF_SIZE as u64 + 0x1000) {
        Ok(a) => (a + 0xFFF) & !0xFFF,
        Err(e) => {
            close_stream_only(s, port, session);
            close_copp(s, copp);
            return Err(e);
        }
    };
    zero(pcm_buf, PCM_BUF_SIZE as u64);
    let mut m = [0u8; 20];
    m[0..2].copy_from_slice(&3u16.to_le_bytes()); // ADSP_MEMORY_MAP_SHMEM8_4K_POOL
    m[2..4].copy_from_slice(&1u16.to_le_bytes());
    m[8..12].copy_from_slice(&(pcm_buf as u32).to_le_bytes());
    m[12..16].copy_from_slice(&((pcm_buf >> 32) as u32).to_le_bytes());
    m[16..20].copy_from_slice(&PCM_BUF_SIZE.to_le_bytes());
    let handle = match s.apr_call_exp(SVC_ASM, 0, session << 8, 0x0001_0D92, &m, 0x0001_0D93, 3000) {
        Ok(r) if r.opcode == 0x0001_0D93 => r.p[0],
        _ => {
            close_stream_only(s, port, session);
            close_copp(s, copp);
            return Err("the DSP did not map the sample buffer");
        }
    };
    // route the stream to the copp (ADM_CMD_MATRIX_MAP_ROUTINGS_V5: RX matrix, one session, one copp)
    let mut mm = [0u8; 16];
    mm[4..8].copy_from_slice(&1u32.to_le_bytes());
    mm[8..10].copy_from_slice(&(session as u16).to_le_bytes());
    mm[10..12].copy_from_slice(&1u16.to_le_bytes());
    mm[12..14].copy_from_slice(&copp.to_le_bytes());
    let routed = s.apr_call_exp(SVC_ADM, 0, 0, 0x0001_0325, &mm, APR_BASIC_RSP_RESULT, 3000);
    let run = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0DAA, &[0u8; 12], APR_BASIC_RSP_RESULT, 3000);
    let st = Stream { copp, port, session, handle, pcm_buf };
    if !(matches!(r, Ok(_)) && matches!(routed, Ok(r) if r.p[1] == 0) && matches!(run, Ok(r) if r.p[1] == 0)) {
        close_stream(s, &st);
        return Err("the DSP did not route or run the stream");
    }
    Ok(st)
}

fn close_stream_only(s: &mut Session, port: u16, session: u32) {
    let _ = s.apr_call_exp(SVC_ASM, port, session, 0x0001_0BCD, &[], APR_BASIC_RSP_RESULT, 3000);
}

fn close_copp(s: &mut Session, copp: u16) {
    s.dport = Some(copp);
    let _ = s.apr_call_exp(SVC_ADM, QUAT_MI2S_RX, (QUAT_MI2S_RX as u32) << 16, 0x0001_0327, &[], APR_BASIC_RSP_RESULT, 3000);
}

/// Tear down: stop the stream, unmap the buffer, close the copp.
fn close_stream(s: &mut Session, st: &Stream) {
    s.run_until(300, |_| false);
    close_stream_only(s, st.port, st.session);
    let _ = s.apr_call_exp(SVC_ASM, 0, st.session << 8, 0x0001_0D94, &st.handle.to_le_bytes(), APR_BASIC_RSP_RESULT, 3000);
    close_copp(s, st.copp);
}

/// The front end for the quaternary MI2S output, as Linux's `q6afe` and the SDM845 sound card set it up: the bit clock, the port's I2S configuration, then the port started.
fn afe_up(s: &mut Session) -> Result<(), &'static str> {
    // the bit clock: AFE_MODULE_CLOCK_SET / AFE_PARAM_ID_CLOCK_SET, internal source, 1.536 MHz (48 kHz x 16 bits x 2 channels)
    let mut clk = [0u8; 20];
    clk[0..4].copy_from_slice(&1u32.to_le_bytes()); // minor version
    clk[4..8].copy_from_slice(&0x106u32.to_le_bytes()); // QUAD_MI2S_IBIT
    clk[8..12].copy_from_slice(&1_536_000u32.to_le_bytes());
    clk[12..14].copy_from_slice(&1u16.to_le_bytes()); // attribute: couple no
    clk[14..16].copy_from_slice(&0u16.to_le_bytes()); // root: default
    clk[16..20].copy_from_slice(&1u32.to_le_bytes()); // enable
    let ok = |r: Result<(u32, u32), &'static str>| matches!(r, Ok((_, 0)));
    if !ok(s.afe_set_param(None, 0x0001_028F, 0x0001_0290, &clk)) {
        return Err("the DSP refused the bit clock");
    }
    // the I2S configuration of the port: AFE_MODULE_AUDIO_DEV_INTERFACE / AFE_PARAM_ID_I2S_CONFIG
    let mut i2s = [0u8; 20];
    i2s[0..4].copy_from_slice(&1u32.to_le_bytes()); // minor version
    i2s[4..6].copy_from_slice(&16u16.to_le_bytes()); // bit width
    i2s[6..8].copy_from_slice(&2u16.to_le_bytes()); // channel mode: SD1 (the 6T's device tree: quaternary MI2S RX `qcom,sd-lines = <1>`, GPIO 61; SD0 is the capture line)
    i2s[8..10].copy_from_slice(&1u16.to_le_bytes()); // stereo
    i2s[10..12].copy_from_slice(&1u16.to_le_bytes()); // word select: internal (the DSP is the clock provider)
    i2s[12..16].copy_from_slice(&48000u32.to_le_bytes());
    // (data format 0 = linear PCM and the reserved half-word are the last four bytes, zero)
    if !ok(s.afe_set_param(Some(QUAT_MI2S_RX), 0x0001_020C, 0x0001_020D, &i2s)) {
        return Err("the DSP refused the port's configuration");
    }
    let mut st = [0u8; 4];
    st[..2].copy_from_slice(&QUAT_MI2S_RX.to_le_bytes());
    if !ok(s.apr_call(SVC_AFE, 0, 0x0001_00E5, &st)) {
        return Err("the DSP did not start the port");
    }
    Ok(())
}

fn afe_down(s: &mut Session) {
    let mut st = [0u8; 4];
    st[..2].copy_from_slice(&QUAT_MI2S_RX.to_le_bytes());
    let _ = s.apr_call(SVC_AFE, 0, 0x0001_00E6, &st);
    let mut off = [0u8; 20];
    off[0..4].copy_from_slice(&1u32.to_le_bytes());
    off[4..8].copy_from_slice(&0x106u32.to_le_bytes());
    off[12..14].copy_from_slice(&1u16.to_le_bytes());
    let _ = s.afe_set_param(None, 0x0001_028F, 0x0001_0290, &off);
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
    match s.apr_call_exp(SVC_CORE, 0, 0, 0x0001_290C, &[], 0x0001_290D, 2000) {
        Ok(r) => println!("[audio] DSP core state {:x?}", r.p),
        Err(e) => return Err(e),
    }
    Ok(s)
}

/// Play what the ring holds until it has been empty for a while.
fn play(s: &mut Session, ring: usize) {
    use metallium_audio::Output;
    if let Err(e) = afe_up(s) {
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
    let st = match open_stream(s) {
        Ok(st) => st,
        Err(e) => {
            println!("[audio] {e}");
            afe_down(s);
            if amp_ready {
                tfa9894::power_down();
            }
            discard(ring);
            return;
        }
    };
    let mut sp = Speaker { s, port: st.port, handle: st.handle, pcm_buf: st.pcm_buf, amp_ready, enabled: false, started: false, fault: None, stage: [0; 2048], staged: 0, seq: 0, in_flight: 0 };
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
    close_stream(sp.s, &st);
    afe_down(sp.s);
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
            let up = amp::init(va(SE_VA)).and_then(|()| bring_up());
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

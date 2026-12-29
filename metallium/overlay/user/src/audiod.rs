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
mod mic;
mod tfa9894;

use crate::audio::*;
use crate::*;
use core::ptr::read_volatile;
use metallium_driver_rt::{svc, Msg, CAP_GRANT, CAP_REVOKE, MEM_MAP};
use core::sync::atomic::{fence, Ordering};
use mem::{read_bytes, write_bytes, zero};
use metallium_qcom::{alloc_item, open_session_with, q6, smp2p_handshake, Session};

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
    // (the DSP's QRTR channel is carried too: the microphone's SLIMbus service is one of the services behind it, see `mic.rs`)
    let mut s = open_session_with("IPCRTR")?;
    // the core service answers: the DSP's audio services are up
    println!("[audio] DSP core state {:x?}", q6::core_ready(&mut s)?);
    Ok(s)
}

// ---------------------------------------------------------------------------------------------------------------------
// The streams
// ---------------------------------------------------------------------------------------------------------------------
// Programs open streams of their own (`metallium_programs::audio`, op OPEN): the service makes a ring of shared memory for each (SHM_CREATE), grants it to the caller and reads it
// as it plays. Stream 0 is the old ring the shell's `play` fills. The service mixes every stream that has frames into the speaker's one (with the stream's volume, then the master volume).

const SHM_CREATE: u64 = 37;
const OP_KICK: u64 = 1;
const OP_OPEN: u64 = 2;
const OP_CLOSE: u64 = 3;
const OP_VOLUME: u64 = 4;
const OP_MASTER: u64 = 5;
const OP_MASTER_GET: u64 = 6;
/// Recording (one recorder at a time): OPEN gives the program a read-only ring of 16-bit mono samples at 48 kHz (page 0 a control block, then `REC_PAGES` pages of samples); CLOSE ends it;
/// STATE says whether the microphone is on (the indicator in SystemUI asks).
const OP_REC_OPEN: u64 = 7;
const OP_REC_CLOSE: u64 = 8;
const OP_REC_STATE: u64 = 9;
const REC_PAGES: usize = 16;
const REC_SAMPLES: u32 = (REC_PAGES * 2048) as u32;
/// The recording ring's control block (u32 words): the write index (in samples, never reduced), whether the microphone still runs (0 after the service stopped it).
const RC_WRITE: usize = 0;
const RC_RUNNING: usize = 1;
/// A stream's ring: a control page and this many pages of frames (as the SDK's `RING_FRAMES`).
const STREAM_PAGES: usize = 32;
const STREAM_FRAMES: u32 = (STREAM_PAGES * 1024) as u32;
/// Streams programs may have open at once (besides the shell's).
const MAX_STREAMS: usize = 8;
/// Rights for a program's copy of its ring: map and write.
const R_MAP_WRITE: u64 = 8 | 16;
/// The shell's ring has no owner task.
const SHELL: u64 = u64::MAX;
/// Replies: 0 done, 1 no stream free, 2 failed, 3 not yours.
const BUSY: u64 = 1;
const FAILED: u64 = 2;
const NOT_YOURS: u64 = 3;
/// Replies for recording: the microphone does not work here or stopped.
const NO_MIC: u64 = 4;
/// The master volume at start, in percent.
const MASTER_START: u32 = 60;
/// Frames mixed at a time.
const BLOCK_FRAMES: usize = 256;

struct Stream {
    ring: usize,
    frames: u32,
    /// The program's task (`SHELL` for stream 0).
    client: u64,
    /// The service's own slot of the ring's memory (to revoke it).
    slot: u64,
    vol: u32,
}

/// The recorder: its ring (the service's mapping and slot) and the task that holds it.
struct Rec {
    ring: usize,
    slot: u64,
    client: u64,
    polls: u32,
}

struct Hub {
    s: [Option<Stream>; 1 + MAX_STREAMS],
    master: u32,
    playing: bool,
    rec: Option<Rec>,
    mic: mic::Mic,
}

fn frame_ptr(st: &Stream, idx: u32) -> *mut u32 {
    (st.ring + DATA_OFF + (idx % st.frames) as usize * 4) as *mut u32
}

fn task_alive(task: u64) -> bool {
    // SYSINFO page 3: state 0 = free, 7 = dead
    let r = sysinfo_at(3, task);
    r[0] as i64 == 0 && !matches!(r[3], 0 | 7)
}

impl Hub {
    fn pending(&self) -> bool {
        self.s.iter().flatten().any(|st| cget(st.ring, C_READ) != cget(st.ring, C_WRITE))
    }

    fn set_state(&mut self, playing: bool) {
        self.playing = playing;
        for st in self.s.iter().flatten() {
            cset(st.ring, C_STATE, playing as u32);
        }
    }

    /// Nothing can play what is queued (no sound at all): a client must not wait for ever on a ring nobody empties.
    fn discard(&mut self) {
        self.playing = false;
        for st in self.s.iter().flatten() {
            discard(st.ring);
        }
    }

    fn close(&mut self, i: usize) {
        if let Some(st) = self.s[i].take() {
            // (the ring goes with every mapping of it: the program's too)
            svc(CAP_REVOKE, st.slot, 1, 0, 0, 0);
        }
    }

    /// End the streams of programs that are gone.
    fn reap(&mut self) {
        for i in 1..self.s.len() {
            if self.s[i].as_ref().is_some_and(|st| !task_alive(st.client)) {
                println!("[audio] stream {i}: its program is gone");
                self.close(i);
            }
        }
    }

    /// Start recording for `client`: the ring, then the microphone (the first time this takes a few seconds: the bus and the codec come up).
    #[inline(never)]
    fn rec_open(&mut self, client: u64, s: Option<&mut Session>) -> [u64; 3] {
        if self.rec.is_some() {
            return [BUSY, 0, 0];
        }
        let Some(s) = s else { return [NO_MIC, 0, 0] };
        // the microphone first (it takes seconds the first time), then the ring made, mapped and granted in one go as a stream's is
        if let Err(e) = self.mic.start(s) {
            println!("[mic] not available: {e}");
            return [NO_MIC, 0, 0];
        }
        let slot = svc(SHM_CREATE, REC_PAGES as u64 + 1, 0, 0, 0, 0)[0] as i64;
        if slot < 0 {
            self.mic.stop(s);
            return [FAILED, 0, 0];
        }
        let slot = slot as u64;
        let at = svc(MEM_MAP, slot, 0, 1, 0, 0)[0] as i64;
        let given = if at > 0 { svc(CAP_GRANT, slot, client, R_MAP_WRITE, 0, 0)[0] as i64 } else { -1 };
        if given < 0 {
            self.mic.stop(s);
            svc(CAP_REVOKE, slot, 1, 0, 0, 0);
            return [FAILED, 0, 0];
        }
        let ring = at as usize;
        cset(ring, RC_WRITE, 0);
        cset(ring, RC_RUNNING, 1);
        println!("[mic] ring: slot {slot}, mapped at {ring:#x}, granted to task {client} as slot {given}");
        self.rec = Some(Rec { ring, slot, client, polls: 0 });
        [0, given as u64, 0]
    }

    #[inline(never)]
    fn rec_close(&mut self, s: Option<&mut Session>) {
        if let Some(r) = self.rec.take() {
            cset(r.ring, RC_RUNNING, 0);
            if let Some(s) = s {
                self.mic.stop(s);
            }
            svc(CAP_REVOKE, r.slot, 1, 0, 0, 0);
        }
    }

    /// While recording: move the samples the DSP has filled into the ring; end the recording when its program is gone or the stream stopped.
    #[inline(never)]
    fn rec_poll(&mut self, s: &mut Session) {
        let Some(r) = self.rec.as_mut() else { return };
        let (ring, mut w) = (r.ring, cget(r.ring, RC_WRITE));
        let alive = self.mic.poll(s, &mut |samples: &[i16]| {
            for &v in samples {
                // SAFETY: the index is reduced modulo the ring's samples, so it stays inside its data pages (mapped in `rec_open`).
                unsafe { core::ptr::write_volatile((ring + DATA_OFF + (w % REC_SAMPLES) as usize * 2) as *mut i16, v) };
                w = w.wrapping_add(1);
            }
            fence(Ordering::SeqCst);
            cset(ring, RC_WRITE, w);
        });
        r.polls += 1;
        let gone = r.polls % 100 == 0 && !task_alive(r.client);
        if !alive || gone {
            println!("[mic] recording ends: {}", if gone { "its program is gone" } else { "the stream stopped" });
            self.rec_close(Some(s));
        }
    }

    fn open(&mut self, client: u64) -> [u64; 3] {
        self.reap();
        let Some(i) = (1..self.s.len()).find(|&i| self.s[i].is_none()) else { return [BUSY, 0, 0] };
        let slot = svc(SHM_CREATE, STREAM_PAGES as u64 + 1, 0, 0, 0, 0)[0] as i64;
        if slot < 0 {
            return [FAILED, 0, 0];
        }
        let slot = slot as u64;
        let at = svc(MEM_MAP, slot, 0, 1, 0, 0)[0] as i64;
        let given = if at > 0 { svc(CAP_GRANT, slot, client, R_MAP_WRITE, 0, 0)[0] as i64 } else { -1 };
        if given < 0 {
            svc(CAP_REVOKE, slot, 1, 0, 0, 0);
            return [FAILED, 0, 0];
        }
        let st = Stream { ring: at as usize, frames: STREAM_FRAMES, client, slot, vol: 100 };
        cset(st.ring, C_STATE, self.playing as u32);
        self.s[i] = Some(st);
        [0, given as u64, i as u64]
    }

    /// Answer one message.
    fn handle(&mut self, m: Msg, s: Option<&mut Session>) {
        let [op, a, b] = m.w;
        let mine = |hub: &Hub, i: u64| (1..hub.s.len() as u64).contains(&i) && hub.s[i as usize].as_ref().is_some_and(|st| st.client == m.sender);
        let r = match op {
            OP_KICK => [0, 0, 0],
            OP_OPEN => self.open(m.sender),
            OP_CLOSE if mine(self, a) => {
                self.close(a as usize);
                [0, 0, 0]
            }
            OP_VOLUME if mine(self, a) => {
                if let Some(st) = self.s[a as usize].as_mut() {
                    st.vol = b.min(100) as u32;
                }
                [0, 0, 0]
            }
            OP_CLOSE | OP_VOLUME => [NOT_YOURS, 0, 0],
            // (the system volume is the user's: only a message through the control endpoint, which the program manager gives SystemUI and Settings, changes it)
            OP_MASTER if m.ctl => {
                self.master = a.min(100) as u32;
                [0, 0, 0]
            }
            OP_MASTER => [NOT_YOURS, 0, 0],
            OP_MASTER_GET => [0, self.master as u64, 0],
            // (only a message through the microphone endpoint: the program manager gives it to programs the user has allowed the microphone)
            OP_REC_OPEN if m.mic => self.rec_open(m.sender, s),
            OP_REC_OPEN => [NOT_YOURS, 0, 0],
            OP_REC_CLOSE if self.rec.as_ref().is_some_and(|r| r.client == m.sender) => {
                self.rec_close(s);
                [0, 0, 0]
            }
            OP_REC_CLOSE => [NOT_YOURS, 0, 0],
            OP_REC_STATE => [0, self.rec.is_some() as u64, 0],
            _ => [FAILED, 0, 0],
        };
        if m.is_call {
            reply(r);
        }
    }

    fn serve_waiting(&mut self, mut s: Option<&mut Session>) {
        while let Some(m) = try_recv(SVC_EP) {
            self.handle(m, s.as_deref_mut());
        }
    }
}

/// Play what the streams hold until they have all been empty for a while.
fn play(s: &mut Session, hub: &mut Hub) {
    use metallium_audio::Output;
    if let Err(e) = q6::afe_up(s, &I2S) {
        println!("[audio] {e}");
        hub.discard();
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
            hub.discard();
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
            hub.discard();
            return;
        }
    };
    let mut sp = Speaker { s, stream: &st, pcm_buf, amp_ready, enabled: false, started: false, fault: None, stage: [0; 2048], staged: 0, seq: 0, in_flight: 0 };
    let format = sp.preferred();
    if sp.start(format).is_ok() {
        hub.set_state(true);
        let mut mixer = metallium_audio::Mixer::new(format);
        let mut empty_since: Option<u64> = None;
        let mut bufs = [[0i16; BLOCK_FRAMES * 2]; 1 + MAX_STREAMS];
        let mut out = [0i16; BLOCK_FRAMES * 2];
        let mut round = 0u32;
        'play: loop {
            hub.serve_waiting(Some(&mut *sp.s));
            hub.rec_poll(&mut *sp.s);
            round = round.wrapping_add(1);
            if round % 64 == 0 {
                hub.reap();
            }
            // what each stream has: up to a block of frames
            let mut taken = [0usize; 1 + MAX_STREAMS];
            let mut total = 0;
            for (i, slot) in hub.s.iter().enumerate() {
                let Some(stm) = slot else { continue };
                if cget(stm.ring, C_FLUSH) != 0 {
                    cset(stm.ring, C_READ, cget(stm.ring, C_WRITE));
                    cset(stm.ring, C_FLUSH, 0);
                    if i == 0 {
                        sp.staged = 0;
                    }
                }
                let (mut r, w) = (cget(stm.ring, C_READ), cget(stm.ring, C_WRITE));
                fence(Ordering::SeqCst);
                let mut n = 0;
                while r != w && n < BLOCK_FRAMES {
                    // SAFETY: `frame_ptr` reduces the index modulo the stream's frames, so it stays inside the ring's data pages (mapped when the stream was made).
                    let frame = unsafe { read_volatile(frame_ptr(stm, r)) };
                    bufs[i][2 * n] = frame as i16;
                    bufs[i][2 * n + 1] = (frame >> 16) as i16;
                    n += 1;
                    r = r.wrapping_add(1);
                }
                taken[i] = n;
                total = total.max(n);
            }
            if total == 0 {
                let now = ticks();
                if now.wrapping_sub(*empty_since.get_or_insert(now)) >= 20 {
                    break;
                }
                sleep_us(2000);
                continue;
            }
            empty_since = None;
            mixer.master = hub.master;
            let mut parts: [(&[i16], u32); 1 + MAX_STREAMS] = [(&[], 0); 1 + MAX_STREAMS];
            let mut np = 0;
            for (i, slot) in hub.s.iter().enumerate() {
                if let (Some(stm), n) = (slot, taken[i]) {
                    if n != 0 {
                        parts[np] = (&bufs[i][..2 * n], stm.vol);
                        np += 1;
                    }
                }
            }
            mixer.mix(&parts[..np], &mut out[..2 * total]);
            // (the frames are the speaker's now: the clients may reuse their room)
            for (i, slot) in hub.s.iter().enumerate() {
                if let (Some(stm), n) = (slot, taken[i]) {
                    if n != 0 {
                        cset(stm.ring, C_READ, cget(stm.ring, C_READ).wrapping_add(n as u32));
                    }
                }
            }
            if sp.write(&out[..2 * total]).is_err() {
                break 'play; // a fault: the speaker is muted; what is left is thrown away below
            }
        }
        let _ = sp.stop();
    }
    hub.set_state(false);
    q6::close_stream(sp.s, &st);
    q6::afe_down(sp.s, &I2S);
    hub.discard();
}

/// Throw away what is queued in one ring.
fn discard(ring: usize) {
    cset(ring, C_READ, cget(ring, C_WRITE));
    cset(ring, C_FLUSH, 0);
    cset(ring, C_STATE, 0);
}

pub fn audiod() -> ! {
    println!("[audio] service starting (loudspeaker: DSP, quaternary MI2S, TFA9894; {RATE} Hz stereo 16 bit; streams for programs)");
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
    let mut hub = Hub { s: [const { None }; 1 + MAX_STREAMS], master: MASTER_START, playing: false, rec: None, mic: mic::Mic::new() };
    hub.s[0] = Some(Stream { ring, frames: RING_FRAMES, client: SHELL, slot: 0, vol: 100 });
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
    // brings the DSP up at the first sound or recording
    let mut ensure = |session: &mut Option<Session>, failed: &mut bool| {
        if session.is_none() && !*failed {
            match power_up().and_then(|()| amp::init(va(SE_VA))).and_then(|()| bring_up()) {
                Ok(s) => *session = Some(s),
                Err(e) => {
                    println!("[audio] not available: {e}");
                    *failed = true;
                }
            }
        }
    };
    loop {
        if hub.rec.is_some() {
            // recording: the DSP's buffers are served every 10 ms
            if let Some(s) = session.as_mut() {
                if hub.pending() {
                    // sound to play meanwhile: `play` takes the buffers of the recording too, every round
                    play(s, &mut hub);
                    continue;
                }
                hub.rec_poll(s);
                hub.serve_waiting(Some(s));
            }
            sleep_us(10_000);
            continue;
        }
        // idle: wait for a message (a kick, a stream opened or closed), unless data arrived while we were deciding to sleep
        if !hub.pending() {
            let m = recv(SVC_EP);
            if m.w[0] == OP_REC_OPEN {
                ensure(&mut session, &mut failed);
            }
            hub.handle(m, session.as_mut());
            hub.serve_waiting(session.as_mut());
        }
        if hub.rec.is_some() || !hub.pending() {
            continue;
        }
        if failed {
            hub.discard();
            continue;
        }
        ensure(&mut session, &mut failed);
        if failed {
            hub.discard();
            continue;
        }
        if let Some(s) = session.as_mut() {
            play(s, &mut hub);
        }
    }
}

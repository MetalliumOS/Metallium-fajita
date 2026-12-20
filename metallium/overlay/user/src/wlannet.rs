//! The phone's network driver (role 18, `wlan-net`): what the virtio-net driver is to `netd` on a virtual machine, for the Wi-Fi. The radio itself is
//! driven by `modemd` (the WCN3990 hangs off the modem's subsystem); this task only moves Ethernet frames between `netd`'s ring (`netring`, the same entries
//! as virtio-net's) and the frame exchange `modemd` shares with it (`metallium_wifi::page::frames`), and tells `netd` the station's address and whether the
//! link is up. It parses no frame and keeps no connection state: a crash costs the frames in flight, and the kernel restarts it.
//!
//! Slots (the platform's grants, as virtio-net's): 0 netd's endpoint, 4 the packet buffers, 5 the ring page, 6 netd's kick, 7 the frame exchange.
use crate::*;
use metallium_driver_rt::dring::{self, status, Entry, Next, Push, Server};
use crate::netring::*;
use metallium_wifi::page::frames as fx;

const RING_VA: usize = 0x8024_0000;
const BUFS_VA: usize = 0x8030_0000;
const FRAMES_VA: usize = 0x8026_0000;

fn rd32(at: usize) -> u32 {
    // SAFETY: callers pass an address inside one of this task's mapped windows (the ring page or the frame exchange)
    unsafe { core::ptr::read_volatile(at as *const u32) }
}

fn wr32(at: usize, v: u32) {
    // SAFETY: as `rd32`
    unsafe { core::ptr::write_volatile(at as *mut u32, v) }
}

/// Start the ring afresh and tell netd the driver is up, with the station's address.
fn announce(ring: usize, mac: [u8; 6]) -> Result<Server, &'static str> {
    // SAFETY: the ring page is mapped (slot 5), 4096 bytes and page aligned; it is made afresh before netd is told the driver is up
    unsafe { dring::init(ring as *mut u8, NET_CLASS) };
    // SAFETY: the same page, just initialised for this class
    let srv = unsafe { Server::open(ring as *mut u8, NET_CLASS, 0) }.map_err(|_| "the ring page is not ours")?;
    // SAFETY: INFO..PROTO lie inside the page after what `dring::init` clears (the net-ring crate's tests); READY is written last, behind the fence
    unsafe {
        let m = (ring + INFO) as *mut u8;
        for (i, b) in mac.iter().enumerate() {
            core::ptr::write_volatile(m.add(i), *b);
        }
        let epoch = core::ptr::read_volatile((ring + EPOCH) as *const u32);
        core::ptr::write_volatile((ring + EPOCH) as *mut u32, epoch.wrapping_add(1));
        core::ptr::write_volatile((ring + PROTO) as *mut u32, PROTO_VERSION);
        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        core::ptr::write_volatile((ring + READY) as *mut u32, 1);
    }
    Ok(srv)
}

pub fn wlannet() -> ! {
    println!("[wlan-net] starting");
    if mem_map(4, BUFS_VA, true) != 0 || mem_map(5, RING_VA, true) != 0 || mem_map(7, FRAMES_VA, true) != 0 {
        println!("[wlan-net] the windows could not be mapped (not a FAJITA_WLAN kernel?)");
        exit(1);
    }
    let (ring, bufs, fr) = (va(RING_VA), va(BUFS_VA), va(FRAMES_VA));
    // netd is told the driver is up only once modemd has joined a network (before that it would ask DHCP into nothing): until then, wait
    let mut srv: Option<Server> = None;
    let mut rx_out = [false; NRX];
    let mut last_event = 0u64;
    let mut said_down = true;
    loop {
        let up = rd32(fr + fx::LINK) == 1;
        if up && srv.is_none() {
            let mut mac = [0u8; 6];
            for (i, b) in mac.iter_mut().enumerate() {
                // SAFETY: inside the mapped frame exchange (its words page)
                *b = unsafe { core::ptr::read_volatile((fr + fx::MAC + i) as *const u8) };
            }
            match announce(ring, mac) {
                Ok(s) => {
                    println!("[wlan-net] the Wi-Fi link is up: netd is told (address {:02x}:{:02x}:{:02x}:xx:xx:xx)", mac[0], mac[1], mac[2]);
                    srv = Some(s);
                    rx_out = [false; NRX];
                    said_down = false;
                    // (frames from before the link came up are stale)
                    wr32(fr + fx::RX_TAIL, rd32(fr + fx::RX_HEAD));
                }
                Err(e) => println!("[wlan-net] {e}"),
            }
        } else if !up && srv.is_some() {
            // the link went down: netd sees the driver gone (READY 0) and stops sending until it comes back
            wr32(ring + READY, 0);
            srv = None;
            if !said_down {
                println!("[wlan-net] the Wi-Fi link is down");
                said_down = true;
            }
        }
        // a kick from netd, or a tick (modemd does not kick: the exchange is polled)
        let _ = irq_wait_timeout(6, 1);
        let Some(s) = srv.as_mut() else {
            sleep(10);
            continue;
        };
        let mut news = false;
        // received frames: into free receive slots of netd's, behind the 12-byte header netd expects, while the completion ring has room
        loop {
            let (head, tail) = (rd32(fr + fx::RX_HEAD), rd32(fr + fx::RX_TAIL));
            if fx::waiting(head, tail) == 0 {
                break;
            }
            let Some(slot) = (0..NRX).find(|&i| !rx_out[i]) else { break };
            if !s.cq.space().is_some_and(|n| n > 0) {
                break;
            }
            let at = fr + fx::rx_slot(tail as usize);
            let len = (rd32(at) as usize).min(fx::MAX_FRAME).min(SLOT - HDR);
            let dst = bufs + slot * SLOT;
            // SAFETY: the receive slot lies inside the mapped buffer area (slot < NRX); the frame inside the mapped exchange (len bounded above)
            unsafe {
                core::ptr::write_bytes(dst as *mut u8, 0, HDR);
                core::ptr::copy_nonoverlapping((at + 4) as *const u8, (dst + HDR) as *mut u8, len);
            }
            wr32(fr + fx::RX_TAIL, tail.wrapping_add(1));
            if len == 0 {
                continue;
            }
            let e = Entry { cookie: slot as u64, offset: (slot * SLOT) as u32, len: (len + HDR) as u32, op: OP_RX, status: status::OK, ..Entry::default() };
            if matches!(s.cq.push_quiet(&e), Push::Done { .. }) {
                rx_out[slot] = true;
                news = true;
            }
        }
        // what netd asks: frames to send (copied into the exchange at once, so each is answered at once), receive slots it is done with
        for _ in 0..dring::ENTRIES {
            let Next::Request(t) = s.take() else { break };
            let e = t.entry;
            match e.op {
                OP_RX_RELEASE => {
                    let slot = e.cookie as usize;
                    if slot < NRX {
                        rx_out[slot] = false;
                    }
                }
                OP_TX => {
                    let (slot, len) = (tx_slot(e.offset), e.len as usize);
                    let (head, tail) = (rd32(fr + fx::TX_HEAD), rd32(fr + fx::TX_TAIL));
                    let room = fx::waiting(head, tail) < fx::SLOTS;
                    let ok = slot.is_some() && len > 0 && len + HDR <= SLOT && len <= fx::MAX_FRAME && e.span(BUF_BYTES as u32).is_some();
                    let st = if ok && room {
                        let src = bufs + e.offset as usize + HDR;
                        let at = fr + fx::tx_slot(head as usize);
                        // SAFETY: the transmit slot lies inside the mapped buffer area (checked by `tx_slot` and `span`); the exchange slot inside its window
                        unsafe { core::ptr::copy_nonoverlapping(src as *const u8, (at + 4) as *mut u8, len) };
                        wr32(at, len as u32);
                        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                        wr32(fr + fx::TX_HEAD, head.wrapping_add(1));
                        status::OK
                    } else if ok {
                        // (modemd is behind: the frame is dropped, as a full device queue would; TCP sends it again)
                        status::OK
                    } else {
                        status::BAD_RANGE
                    };
                    let _ = s.cq.push_quiet(&e.done(st, 0));
                    news = true;
                }
                _ => {
                    let _ = s.cq.push_quiet(&e.done(status::BAD_OP, 0));
                    news = true;
                }
            }
        }
        let now = ticks();
        if news || now != last_event {
            last_event = now;
            let _ = send(0, [NET_EVENT, s.cq.space().map_or(0, |n| (dring::ENTRIES - n) as u64), 0]);
        }
    }
}

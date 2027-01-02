#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Builds Metallium-OS for the OnePlus 6T and packages it as an Android boot image (metallium/out/boot.img) that the phone's boot loader can start
# with `fastboot boot` (scripts/boot-ram.sh): nothing is flashed.
#
# The OS is the general tree's (a Metallium-OS checkout: METALLIUM_OS, else ../Metallium-kernel next to this repository; its networking repository
# must sit next to it as usual). This repository adds only what is the phone's own (metallium/overlay: the platform file and its drivers, the
# display and disk drivers). The build copies the general sources into metallium/stage and lays the overlay over them: a file in the overlay
# REPLACES the general tree's file of that name. Never edit metallium/stage (it is thrown away on every build).
#
# Three things are taken from the general tree and adjusted here rather than copied into the overlay, so they follow the general tree:
#   - kernel/src/boot.S and kernel/linker.ld: the link address 0x4008_0000 becomes 0xC008_0000 (the phone's managed RAM starts at 0xC000_0000);
#   - libs/metallium-gfx/src/font.rs becomes the kernel's font for the on-screen log (kernel/src/platform/font5x9.rs).
#
# Environment: METALLIUM_OS (the general tree), DISK (the Metallium disk image used as the RAM disk; default: a fresh one made with the general
# tree's tools/mkdisk.py), METALLIUM_NET / METALLIUM_ENTROPY (the networking and entropy repositories, when they are not next to the general
# tree), PHONE_DTB=1 (append the phone's own device tree pulled by scripts/pull-device-info.sh instead of boot/fajita.dts).
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
GENERAL="$(cd "${METALLIUM_OS:-$HERE/../Metallium-kernel}" && pwd)"
[ -d "$GENERAL/kernel" ] && [ -d "$GENERAL/libs" ] || { echo "no Metallium-OS tree at $GENERAL: set METALLIUM_OS to a checkout of https://github.com/MetalliumOS/Metallium-kernel" >&2; exit 1; }
STAGE="$HERE/metallium/stage"
OVERLAY="$HERE/metallium/overlay"
OUT="$HERE/metallium/out"
mkdir -p "$OUT"

assemble() { # assemble <kernel|user>
    local part="$1"
    rm -rf "$STAGE/$part/src"
    mkdir -p "$STAGE/$part"
    cp -a "$GENERAL/$part/src" "$STAGE/$part/src"
    [ -d "$GENERAL/$part/.cargo" ] && { rm -rf "$STAGE/$part/.cargo"; cp -a "$GENERAL/$part/.cargo" "$STAGE/$part/.cargo"; }
    for f in build.rs linker.ld link.ld Cargo.toml; do
        [ -f "$GENERAL/$part/$f" ] && cp -a "$GENERAL/$part/$f" "$STAGE/$part/$f"
    done
    cp -a "$OVERLAY/$part/." "$STAGE/$part/"
}
"$HERE/scripts/check-placement.sh" || exit 1
assemble kernel
assemble user

# The GPU compositor (FAJITA_GPU3D) is the default: it is on whenever its three firmware files can be found (GMU_FW or the system's copy, SQE_FW or the system's
# copy, and the phone's own zap shader as ZAP_FW or local-firmware/a630_zap.elf, which git ignores). Without them the build goes on with the CPU compositor and
# says so. FAJITA_GPU3D=0 turns it off; FAJITA_GPU3D=1 insists on it (and fails with no firmware). The tasks test whether the variable is set at all, so off means unset.
if [ -z "${ZAP_FW:-}" ] && [ -f "$HERE/local-firmware/a630_zap.elf" ]; then ZAP_FW="$HERE/local-firmware/a630_zap.elf"; fi
if [ -z "${FAJITA_GPU3D+x}" ]; then
    if { [ -n "${GMU_FW:-}" ] || [ -f /usr/lib/firmware/qcom/a630_gmu.bin.zst ] || [ -f /usr/lib/firmware/qcom/a630_gmu.bin ]; } &&
       { [ -n "${SQE_FW:-}" ] || [ -f /usr/lib/firmware/qcom/a630_sqe.fw.zst ] || [ -f /usr/lib/firmware/qcom/a630_sqe.fw ]; } &&
       [ -n "${ZAP_FW:-}" ]; then
        export FAJITA_GPU3D=1
    else
        echo "note: no GPU firmware found (GMU_FW, SQE_FW, ZAP_FW or local-firmware/a630_zap.elf): building with the CPU compositor" >&2
    fi
fi
if [ "${FAJITA_GPU3D:-}" = 0 ]; then unset FAJITA_GPU3D; fi
if [ -n "${FAJITA_GPU3D:-}" ]; then echo "GPU compositor: on" >&2; fi

# The GPU's GMU firmware (linux-firmware's a630_gmu.bin, proprietary: never committed here). A build with FAJITA_GPU3D=1 needs it
# (GMU_FW=<file> or the system's /usr/lib/firmware/qcom/a630_gmu.bin[.zst]); any other build gets an empty file, which the probe refuses.
GMU_BIN="$OUT/a630_gmu.bin" # (not compiled into any task: it goes into the firmware archive, below)
: > "$GMU_BIN"
if [ "${FAJITA_GPU3D:-0}" != 0 ]; then
    if [ -n "${GMU_FW:-}" ]; then cp "$GMU_FW" "$GMU_BIN"
    elif [ -f /usr/lib/firmware/qcom/a630_gmu.bin.zst ]; then zstd -dcq /usr/lib/firmware/qcom/a630_gmu.bin.zst > "$GMU_BIN"
    elif [ -f /usr/lib/firmware/qcom/a630_gmu.bin ]; then cp /usr/lib/firmware/qcom/a630_gmu.bin "$GMU_BIN"
    else echo "FAJITA_GPU3D=1 needs the GMU firmware: set GMU_FW=<a630_gmu.bin>" >&2; exit 1; fi
fi
# ... and the CP's microcode (a630_sqe.fw, same rules: SQE_FW=<file> or the system's copy)
SQE_BIN="$OUT/a630_sqe.fw"
: > "$SQE_BIN"
if [ "${FAJITA_GPU3D:-0}" != 0 ]; then
    if [ -n "${SQE_FW:-}" ]; then cp "$SQE_FW" "$SQE_BIN"
    elif [ -f /usr/lib/firmware/qcom/a630_sqe.fw.zst ]; then zstd -dcq /usr/lib/firmware/qcom/a630_sqe.fw.zst > "$SQE_BIN"
    elif [ -f /usr/lib/firmware/qcom/a630_sqe.fw ]; then cp /usr/lib/firmware/qcom/a630_sqe.fw "$SQE_BIN"
    else echo "FAJITA_GPU3D=1 needs the CP microcode: set SQE_FW=<a630_sqe.fw>" >&2; exit 1; fi
fi
# The modem's images (FAJITA_MBA=<mba.mbn>, FAJITA_MODEM_META=<modem.mdt>, FAJITA_MODEM_HEAD=<the start of the modem image as it lies in memory>, for the segment tests
# FAJITA_MODEM_EXP; never committed) are not compiled into any task: they go into the firmware archive after the RAM disk (below), which only the firmware store (role 26) can read.
# ... and the zap shader. It is signed for one device: use the phone's own (adb root; adb pull /vendor/firmware/a630_zap.elf) as ZAP_FW=<file>.
# (linux-firmware's sdm845/a630_zap.mbn is the fallback, and the secure side refuses it on a retail phone.)
ZAP_BIN="$OUT/a630_zap.mbn"
: > "$ZAP_BIN"
if [ "${FAJITA_GPU3D:-0}" != 0 ]; then
    if [ -n "${ZAP_FW:-}" ]; then cp "$ZAP_FW" "$ZAP_BIN"
    elif [ -f /usr/lib/firmware/qcom/sdm845/a630_zap.mbn.zst ]; then zstd -dcq /usr/lib/firmware/qcom/sdm845/a630_zap.mbn.zst > "$ZAP_BIN"
    elif [ -f /usr/lib/firmware/qcom/sdm845/a630_zap.mbn ]; then cp /usr/lib/firmware/qcom/sdm845/a630_zap.mbn "$ZAP_BIN"
    else echo "FAJITA_GPU3D=1 needs the zap shader: set ZAP_FW=<a630_zap.mbn>" >&2; exit 1; fi
fi

# The audio DSP's firmware (the phone's own: adb root; adb pull /vendor/firmware_mnt/image/adsp.mdt and adsp.b00..b13 into one directory): the split files are
# joined into one ELF (each segment file at its program header's file offset, as the kernel's loader expects), only with FAJITA_ADSP_START=1.
# the loudspeaker amplifier's container file (vendor firmware of the phone, FAJITA_TFA_CNT=<file>, never committed), empty without it
TFA_BIN="$OUT/tfa98xx.cnt"
if [ -n "${FAJITA_TFA_CNT:-}" ]; then cp "$FAJITA_TFA_CNT" "$TFA_BIN"; else : > "$TFA_BIN"; fi
ADSP_BIN="$OUT/adsp.elf"
: > "$ADSP_BIN"
if [ "${FAJITA_ADSP_START:-0}" != 0 ]; then
    [ -f "${FAJITA_ADSP_FW:-}/adsp.mdt" ] || { echo "FAJITA_ADSP_START=1 needs FAJITA_ADSP_FW=<directory with adsp.mdt and adsp.b00..>" >&2; exit 1; }
    python3 - "$FAJITA_ADSP_FW" "$ADSP_BIN" <<'PY'
import struct, sys
d, out = sys.argv[1], sys.argv[2]
mdt = open(d + "/adsp.mdt", "rb").read()
phoff, = struct.unpack_from("<I", mdt, 28)
phentsize, phnum = struct.unpack_from("<HH", mdt, 42)
img = bytearray()
for i in range(phnum):
    t, off, va, pa, fs, ms, fl, al = struct.unpack_from("<8I", mdt, phoff + i * phentsize)
    if fs == 0:
        continue
    seg = open(d + "/adsp.b%02d" % i, "rb").read()
    assert len(seg) == fs, (i, len(seg), fs)
    img.extend(b"\0" * (off + fs - len(img)))
    img[off:off + fs] = seg
open(out, "wb").write(img)
PY
fi

# the packet-processing block's firmware (the phone's own /vendor/firmware/ipa_fws.*, never committed): FAJITA_IPA_START=1 FAJITA_IPA_FW=<directory with ipa_fws.mdt and ipa_fws.b00..>
IPA_BIN="$OUT/ipa_fws.elf"
: > "$IPA_BIN"
if [ "${FAJITA_IPA_START:-0}" != 0 ]; then
    [ -f "${FAJITA_IPA_FW:-}/ipa_fws.mdt" ] || { echo "FAJITA_IPA_START=1 needs FAJITA_IPA_FW=<directory with ipa_fws.mdt and ipa_fws.b00..>" >&2; exit 1; }
    python3 - "$FAJITA_IPA_FW" "$IPA_BIN" <<'PY'
import struct, sys
d, out = sys.argv[1], sys.argv[2]
mdt = open(d + "/ipa_fws.mdt", "rb").read()
phoff, = struct.unpack_from("<I", mdt, 28)
phentsize, phnum = struct.unpack_from("<HH", mdt, 42)
img = bytearray()
for i in range(phnum):
    t, off, va, pa, fs, ms, fl, al = struct.unpack_from("<8I", mdt, phoff + i * phentsize)
    if fs == 0:
        continue
    seg = open(d + "/ipa_fws.b%02d" % i, "rb").read()
    assert len(seg) == fs, (i, len(seg), fs)
    img.extend(b"\0" * (off + fs - len(img)))
    img[off:off + fs] = seg
open(out, "wb").write(img)
PY
fi

# the link address: exactly the expected occurrences, or the general tree changed and this script must be looked at
patch() { # patch <file> <from> <to> <count>
    local n
    n=$(grep -c -- "$2" "$1" || true)
    [ "$n" = "$4" ] || { echo "$1: expected $4 line(s) with '$2', found $n: the general tree changed, update scripts/build-metallium.sh" >&2; exit 1; }
    sed -i "s/$2/$3/g" "$1"
}
patch "$STAGE/kernel/src/boot.S" '#0x4008, lsl #16' '#0xC008, lsl #16' 2
patch "$STAGE/kernel/linker.ld" '0x40080000' '0xC0080000' 3
# FAJITA_NOKASLR=1 (debug): the kernel stays where the boot loader put it instead of moving to a random place in RAM (to find out whether a placement can reset the phone).
# FAJITA_KASLR_AT=0x<address> (debug): the kernel always moves to that address (a page-aligned one inside RAM where the image fits).
[ -z "${FAJITA_KASLR_AT:-}" ] || patch "$STAGE/kernel/src/kaslr.rs" 'let at = LINK_BASE + rng.below(n) as usize \* PAGE;' "let at = ${FAJITA_KASLR_AT}usize;" 1
[ "${FAJITA_NOKASLR:-0}" != 1 ] || patch "$STAGE/kernel/src/kaslr.rs" 'let mut hw = \[0u8; 32\];' 'if crate::mem::PAGE != 0 { return 0; } let mut hw = [0u8; 32];' 1
# The generic timer: the kernel enters at EL1 under Qualcomm's hypervisor, which may keep the EL1 *physical* timer and counter to itself;
# Linux on this phone uses the virtual ones ("arch_timer: ... (virt/virt)" in its log), so this build does the same: counter cntvct_el0,
# timer cntv_* instead of cntpct_el0, cntp_*. FAJITA_PHYS_TIMER=1 keeps the general tree's choice of timer.
# The timers' interrupt numbers are NOT the usual ARM ones (27 virtual, 30 physical): this SoC's device tree says GIC_PPI 3 (virtual) and GIC_PPI 2
# (physical), interrupt ids 19 and 18, and Linux's /proc/interrupts shows `arch_timer` on hwirq 19. With 27/30 the kernel enabled and waited for lines
# nothing drives, so no timer interrupt ever arrived and an idle core only woke for something else, ~5.85 s later (found 2026-12-07 with
# FAJITA_TIMER_TEST=1: the timer's ISTATUS rose after 10 ms and PPI 19 (virtual) / 18 (physical) went pending in the redistributor, 27/30 never did).
if [ "${FAJITA_PHYS_TIMER:-0}" != 1 ]; then
    patch "$STAGE/kernel/src/timer.rs" 'TIMER_PPI: u32 = 30;' 'TIMER_PPI: u32 = 19;' 1
    patch "$STAGE/kernel/src/timer.rs" 'cntpct_el0' 'cntvct_el0' 1
    patch "$STAGE/kernel/src/timer.rs" 'cntp_ctl_el0' 'cntv_ctl_el0' 1
    patch "$STAGE/kernel/src/timer.rs" 'cntp_cval_el0' 'cntv_cval_el0' 1
    patch "$STAGE/kernel/src/frame.rs" 'cntpct_el0' 'cntvct_el0' 1
    patch "$STAGE/kernel/src/kaslr.rs" 'cntpct_el0' 'cntvct_el0' 1
    patch "$STAGE/kernel/src/platform/qemu_virt/gicv3.rs" '0xFFFF | 1 << 30' '0xFFFF | 1 << 19' 1
    for f in "$STAGE/kernel/src/platform.rs" "$STAGE/kernel/src/platform/"*.rs; do
        case "$f" in */timertest.rs) ;; *) sed -i 's/cntpct_el0/cntvct_el0/g' "$f" ;; esac # (timertest.rs names both timers on purpose)
    done
    left=$(grep -rln 'cntpct_el0\|cntp_ctl_el0\|cntp_cval_el0' "$STAGE/kernel/src" --include=*.rs | grep -v 'qemu_virt\|timertest' || true)
    [ -z "$left" ] || { echo "the physical timer is still named in: $left (the general tree changed: update scripts/build-metallium.sh)" >&2; exit 1; }
fi
if [ "${FAJITA_PHYS_TIMER:-0}" = 1 ]; then
    patch "$STAGE/kernel/src/timer.rs" 'TIMER_PPI: u32 = 30;' 'TIMER_PPI: u32 = 18;' 1
    patch "$STAGE/kernel/src/platform/qemu_virt/gicv3.rs" '0xFFFF | 1 << 30' '0xFFFF | 1 << 18' 1
fi
# Idle that cannot sleep through a late timer: only with FAJITA_WFE_IDLE=1 (it was the workaround for the wrong timer interrupt number above,
# and costs battery). `wfe` instead of `wfi`, with the architected event stream switched on in CNTKCTL_EL1 (an event every 0.85 ms).
# Entropy: ABL gives no kaslr-seed to a `fastboot boot` image and the SoC PRNG (0x0079_3000) is protected (touching it crashes the phone into
# Qualcomm crash dump mode), so each build carries 32 random bytes from this computer. Every boot of ONE image shares them: fine for trying
# the OS out from RAM, not for a real install (needs a driver for a hardware source).
export FAJITA_BUILD_SEED="${FAJITA_BUILD_SEED:-$(head -c 32 /dev/urandom | xxd -p -c 64)}"
if [ "${FAJITA_WFE_IDLE:-0}" = 1 ]; then
    patch "$STAGE/kernel/src/smp.rs" 'asm!("wfi", "msr daifclr, #2"' 'asm!("wfe", "msr daifclr, #2"' 1
    patch "$STAGE/kernel/src/timer.rs" 'cntkctl_el1, {}", in(reg) 3u64' 'cntkctl_el1, {}", in(reg) 0xD7u64' 1
fi
# The touchscreen (user/src/touch.rs, this overlay's): a pointer source for the general input driver (role 14), which already turns absolute
# pointer events into what the lock screen's on-screen keyboard reads. Four hooks, each checked: the module, polling it with the other devices,
# counting it as a device, and reporting "has a pointer".
patch "$STAGE/user/src/main.rs" '^mod kbd;$' 'mod kbd;\nmod touch; \/\/ (the phone'"'"'s touchscreen: metallium-fajita overlay)\nmod buttons; \/\/ (its volume and power keys: the same)\nmod i2c;\nmod gauge; \/\/ (its battery gauge)\nmod power; \/\/ (the battery status for other tasks)\nmod haptics; \/\/ (its vibration motor)\nmod ufsd; \/\/ (its UFS storage)\nmod camerad; \/\/ (its camera service)\nmod usbd; \/\/ (its USB device driver)' 1
patch "$STAGE/user/src/main.rs" '^        26 => fwd::fwd(),$' '        26 => fwd::fwd(),\n        27 => ufsd::ufsd(),\n        28 => camerad::camerad(),\n        30 => usbd::usbd(),' 1
# the network driver is the Wi-Fi's (the phone has no virtio-net): wlan-net moves frames between netd and modemd
patch "$STAGE/user/src/main.rs" '^mod ufsd; \/\/ (its UFS storage)$' 'mod ufsd; \/\/ (its UFS storage)\nmod wlannet; \/\/ (its network driver: the Wi-Fi, through modemd)' 1
patch "$STAGE/user/src/main.rs" '^        18 => netdrv::net_driver(),$' '        18 => wlannet::wlannet(),' 1
patch "$STAGE/user/src/kbd.rs" '^    fn pump(&mut self) {$' '    fn pump(\&mut self) {\n        crate::touch::poll(self);\n        crate::buttons::poll(self);' 1
# the multitouch events of the touchscreen: the sink gets a `touch` call (the default does nothing: the USB keyboards and mice have none), the input driver's own handler takes it
patch "$STAGE/user/src/xhci.rs" '^    fn pointer(&mut self, ty: u16, code: u16, value: u32);$' '    fn pointer(\&mut self, ty: u16, code: u16, value: u32);\n    \/\/\/ A multitouch (type B) event of a touchscreen: slot, tracking id, position, pressure, then the end of the frame.\n    fn touch(\&mut self, _ty: u16, _code: u16, _value: u32) {}' 1
patch "$STAGE/user/src/kbd.rs" '^        self.pointer_event(ty, code, value);$' '        self.pointer_event(ty, code, value);\n    }\n    fn touch(\&mut self, ty: u16, code: u16, value: u32) {\n        self.touch_event(ty, code, value);' 1
patch "$STAGE/user/src/kbd.rs" 'self.usb.as_ref().is_some_and(|u| u.pointers > 0) as u64) << 8$' 'self.usb.as_ref().is_some_and(|u| u.pointers > 0) as u64 | crate::touch::present() as u64) << 8' 1
patch "$STAGE/user/src/kbd.rs" '^    let usb = if cap_info(7).0 == 0 {$' '    let touch = crate::touch::init();\n    crate::buttons::init();\n    let usb = if cap_info(7).0 == 0 {' 1
patch "$STAGE/user/src/kbd.rs" 'POWER_STATUS => reply(\[0, 0, 0\]),$' 'POWER_STATUS => reply(crate::power::status()),' 1
patch "$STAGE/user/src/kbd.rs" 'VIBRATE => reply(\[1, 0, 0\]),$' 'VIBRATE => reply(crate::haptics::vibrate(m.w[1], m.w[2])),' 1
patch "$STAGE/user/src/kbd.rs" 'CLOCK_COUNTER => reply(\[0, 0, 0\]),$' 'CLOCK_COUNTER => reply(crate::power::counter()),' 1
patch "$STAGE/user/src/kbd.rs" 'second.is_none() .. usb.is_none() {$' 'second.is_none() \&\& usb.is_none() \&\& !touch {' 1
# the on-screen log's font
cp "$GENERAL/libs/metallium-gfx/src/font.rs" "$STAGE/kernel/src/platform/font5x9.rs"

# the general manifests, with every relative path made absolute from where it was, and not inside the general tree's workspace
for part in kernel user; do
    sed -i "s#path = \"\.\./#path = \"$GENERAL/$part/../#g" "$STAGE/$part/Cargo.toml"
    grep -q '^\[workspace\]' "$STAGE/$part/Cargo.toml" || printf '\n[workspace]\n' >> "$STAGE/$part/Cargo.toml"
done
# the kernel and the firmware store unpack the firmware archive's images with the general tree's decoder (no allocation)
sed -i "/^metallium-zram = /a metallium-zstd = { path = \"$GENERAL/libs/metallium-zstd\", default-features = false }" "$STAGE/kernel/Cargo.toml"
sed -i "/^metallium-driver-rt = /a metallium-zstd = { path = \"$GENERAL/libs/metallium-zstd\", default-features = false }" "$STAGE/user/Cargo.toml"
# the Adreno command-stream crate (MIT/Apache, in the graphics repository next to this one): the display driver builds its GPU commands with it
GFX="${METALLIUM_GRAPHICS:-$HERE/../Metallium-graphics}"
if [ -d "$GFX/crates/metallium-a6xx" ]; then
    GFX="$(cd "$GFX" && pwd)"
    sed -i "/^metallium-surface = /a metallium-a6xx = { path = \"$GFX/crates/metallium-a6xx\" }" "$STAGE/user/Cargo.toml"
fi
# the general tree's sibling repositories, if they are checked out somewhere else than next to it
[ -n "${METALLIUM_NET:-}" ] && sed -i "s#path = \"[^\"]*/Metallium-networking#path = \"$(cd "$METALLIUM_NET" && pwd)#" "$STAGE/user/Cargo.toml"
# the audio stack (Metallium-audio, next to this repository, or METALLIUM_AUDIO=<checkout>): the audio service (user/src/audiod.rs) implements its `Output`
AUDIO_DIR="$(cd "${METALLIUM_AUDIO:-$(dirname "$0")/../../Metallium-audio}" 2>/dev/null && pwd)" || { echo "the audio stack is missing: check out Metallium-audio next to this repository or set METALLIUM_AUDIO=<checkout>" >&2; exit 1; }
sed -i "/^metallium-driver-rt = /a metallium-audio = { path = \"$AUDIO_DIR\" }" "$STAGE/user/Cargo.toml"
# the Qualcomm remote-processor protocols (Metallium-qcom, next to this repository, or METALLIUM_QCOM=<checkout>)
QCOM_DIR="$(cd "${METALLIUM_QCOM:-$(dirname "$0")/../../Metallium-qcom}" 2>/dev/null && pwd)" || { echo "the Qualcomm stack is missing: check out Metallium-qcom next to this repository or set METALLIUM_QCOM=<checkout>" >&2; exit 1; }
sed -i "/^metallium-driver-rt = /a metallium-qcom = { path = \"$QCOM_DIR\" }" "$STAGE/user/Cargo.toml"
# the 802.11 stack (Metallium-networking's metallium-wifi crate, next to this repository, or METALLIUM_NET=<checkout>): the Wi-Fi driver reads beacons with it
NET_DIR="$(cd "${METALLIUM_NET:-$(dirname "$0")/../../Metallium-networking}" 2>/dev/null && pwd)" || { echo "the networking stack is missing: check out Metallium-networking next to this repository or set METALLIUM_NET=<checkout>" >&2; exit 1; }
sed -i "/^metallium-driver-rt = /a metallium-wifi = { path = \"$NET_DIR/crates/metallium-wifi\" }" "$STAGE/user/Cargo.toml"
[ -n "${METALLIUM_ENTROPY:-}" ] && sed -i "s#path = \"[^\"]*/Metallium-entropy#path = \"$(cd "$METALLIUM_ENTROPY" && pwd)#" "$STAGE/user/Cargo.toml"

# The desktop (DESKTOP=<a desktop checkout such as eclipse-shell>, as `make ... DESKTOP=` in the general tree): the general Makefile's
# `desktop-lib` and `desktop-programs` build its `metallium-desktop-boot` rlib and its packages; the rlib is linked into the screen task and
# the packages go on the RAM disk (METALLIUM_EXTRA_PACKAGES, read by the general tree's tools/mkmap.py).
DESKTOP_FLAGS=""
if [ -n "${DESKTOP:-}" ]; then
    DDIR="$(cd "$DESKTOP" && pwd)"
    # a phone has no mouse: the shell keeps its pointer for routing touches but does not draw the arrow (FAJITA_SHOW_POINTER=1 draws it)
    [ "${FAJITA_SHOW_POINTER:-0}" = 1 ] || export ECLIPSE_HIDE_POINTER=1
    ( cd "$GENERAL" && make desktop-lib desktop-programs DESKTOP="$DDIR" )
    DOUT="$DDIR/target-metallium-os/aarch64-unknown-none-softfloat/release"
    DESKTOP_FLAGS="--cfg desktop --extern metallium_desktop_boot=$DOUT/libmetallium_desktop_boot.rlib"
    for d in "$DOUT/deps" "$DOUT"/build/*/*/out; do [ -d "$d" ] && DESKTOP_FLAGS="$DESKTOP_FLAGS -L dependency=$d"; done
    [ -d "$DDIR/os" ] && export METALLIUM_EXTRA_PACKAGES="$DDIR/target-metallium-os/pkg"
fi

# user space first: the kernel embeds user/build/user.elf. (The general tree builds it position-independent in user/.cargo/config.toml;
# setting RUSTFLAGS would replace that, so it is repeated.)
USER_TARGET="${USER_TARGET_DIR:-$HERE/metallium/user-target}"
( cd "$STAGE/user" && RUSTFLAGS="-C relocation-model=pic $DESKTOP_FLAGS" CARGO_TARGET_DIR="$USER_TARGET" cargo build --release \
  && mkdir -p build && cp "$USER_TARGET/aarch64-unknown-none-softfloat/release/metallium-user" build/user.elf )
# FAJITA_USER_ONLY=1: stop here (scripts/phone-push.sh window-service pushes this user image to the running phone: no kernel, no boot image)
[ -n "${FAJITA_USER_ONLY:-}" ] && { echo "user image: $STAGE/user/build/user.elf ($(stat -c %s "$STAGE/user/build/user.elf") bytes)"; exit 0; }
TARGET_DIR="${CARGO_TARGET_DIR:-$HERE/metallium/target}"
( cd "$STAGE/kernel" && CARGO_TARGET_DIR="$TARGET_DIR" cargo build --release )
ELF="$TARGET_DIR/aarch64-unknown-none-softfloat/release/metallium-kernel"

# the flat arm64 Image (its header is boot.S's; image_size is the linker's __image_size), gzip'ed with the tree appended: what ABL expects
mkdir -p "$OUT"
aarch64-linux-gnu-objcopy -O binary "$ELF" "$OUT/Image"
python3 - "$OUT/Image" <<'PY'
import sys
d = open(sys.argv[1], 'rb').read()
assert d[56:60] == b'ARM\x64', "no arm64 Image header at the start of the file"
print(f"Image: {len(d)} bytes")
PY
gzip -9 -n -c "$OUT/Image" > "$OUT/Image.gz"
# The phone's own tree is the default once pulled: ABL rejects the minimal boot/fajita.dts ("Failed to load/authenticate boot image: Load Error",
# the loader then returns to fastboot; found 2026-12-11 with LineageOS 22.2-20261027), the pulled tree is accepted. PHONE_DTB=0 forces the minimal one.
[ -z "${PHONE_DTB:-}" ] && [ -f "$HERE/boot/live/fdt.dtb" ] && PHONE_DTB=1
if [ "${PHONE_DTB:-0}" = 1 ]; then
    DTB="$HERE/boot/live/fdt.dtb"
    [ -f "$DTB" ] || { echo "no $DTB: run scripts/pull-device-info.sh first" >&2; exit 1; }
else
    DTB="$OUT/fajita.dtb"
    dtc -q -I dts -O dtb -o "$DTB" "$HERE/boot/fajita.dts"
fi
cat "$OUT/Image.gz" "$DTB" > "$OUT/Image.gz-dtb"

# The RAM disk: a fresh Metallium-OS disk image made here by the general tree's tools/mkdisk.py from its built programs (`make programs`
# there). Not the general tree's disk.img: the QEMU suites leave test state on it (the encrypted-volume tests leave a /data locked with a
# test passphrase, which is what the first console on the phone asked for). DISK=<image> uses a given one instead.
if [ -z "${DISK:-}" ]; then
    [ -d "$GENERAL/programs/build" ] || { echo "no built programs in $GENERAL/programs/build: run 'make programs' there" >&2; exit 1; }
    DISK="$OUT/disk.img"
    ( cd "$GENERAL" && python3 tools/mkdisk.py "$DISK" )
fi
[ -f "$DISK" ] || { echo "no disk image at $DISK" >&2; exit 1; }
# the firmware archive after the disk (scripts/mkfwarchive.py; numbers as in user/src/fwd.rs: 1 the MBA, 2 the modem's metadata, 3 the start of the modem image, 6 and 7 the GPU's GMU firmware and CP microcode, 8 the amplifier's container, 12 the modem's WLAN domain image, 13 the WLAN chip's board data, 4 the audio DSP's firmware, 5 the GPU's zap shader: the last two are read by the kernel, which hands them to the secure monitor). The disk file itself is not touched.
RAMDISK="$OUT/ramdisk.img"
# the modem's WLAN domain image, which modemd serves to the modem over TFTP (FAJITA_WLAN=1 FAJITA_WLAN_FW=<directory with the phone's own wlanmdsp.mbn>; never committed): image 12
WLAN_DSP=""
WLAN_BDF=""
if [ -n "${FAJITA_WLAN:-}" ]; then
    [ -f "${FAJITA_WLAN_FW:-}/wlanmdsp.mbn" ] || { echo "FAJITA_WLAN=1 needs FAJITA_WLAN_FW=<directory with wlanmdsp.mbn>" >&2; exit 1; }
    WLAN_DSP="$FAJITA_WLAN_FW/wlanmdsp.mbn"
    # and the WLAN chip's board data (the phone's own bdwlan.bin, beside it): image 13
    [ -f "$FAJITA_WLAN_FW/bdwlan.bin" ] && WLAN_BDF="$FAJITA_WLAN_FW/bdwlan.bin"
fi
# the modem image's segments (FAJITA_MODEM_BUNDLE=<directory with modem.mdt and modem.bNN>, with FAJITA_MODEM_LOAD): image 14, which the kernel unpacks into the modem's
# staging buffer at boot, so no computer has to send them
MODEM_FW=""
if [ -n "${FAJITA_MODEM_BUNDLE:-}" ]; then
    [ -n "${FAJITA_MODEM_LOAD:-}" ] || { echo "FAJITA_MODEM_BUNDLE needs FAJITA_MODEM_LOAD=1" >&2; exit 1; }
    MODEM_FW="$OUT/modem-segments.bin"
    python3 -I "$HERE/scripts/usb-load.py" "$FAJITA_MODEM_BUNDLE" --out "$MODEM_FW" >/dev/null || { echo "cannot read the modem image in $FAJITA_MODEM_BUNDLE" >&2; exit 1; }
fi
# (the images are packed with the project's own Zstandard encoder, which the kernel's allocation-free decoder reads: tools/fwzstd)
( cd "$HERE/tools/fwzstd" && cargo build --release --offline -q ) || { echo "cannot build tools/fwzstd" >&2; exit 1; }
FWZSTD="$HERE/tools/fwzstd/target/release/fwzstd" python3 "$HERE/scripts/mkfwarchive.py" "$DISK" "$RAMDISK" "1=${FAJITA_MBA:-}" "2=${FAJITA_MODEM_META:-}" "3=${FAJITA_MODEM_HEAD:-}" "6=$GMU_BIN" "7=$SQE_BIN" "8=$TFA_BIN" "4=$ADSP_BIN" "5=$ZAP_BIN" "9=$IPA_BIN" "12=$WLAN_DSP" "13=$WLAN_BDF" "14=$MODEM_FW"

# boot image header version 0 (kernel + appended tree + ramdisk), 4 KiB pages, the offsets LineageOS uses for this phone. The OS version and
# patch level only matter to the keymaster; they are set to the installed LineageOS's so ABL has nothing to complain about.
# (the ramdisk sits 16 MiB above the kernel; no firmware is in the kernel image any more, so it stays small)
RAMDISK_OFFSET=0x01000000
mkbootimg --header_version 0 --pagesize 4096 --base 0x00000000 --kernel_offset 0x00008000 --ramdisk_offset "$RAMDISK_OFFSET" --tags_offset 0x00000100 \
    --os_version 15.0.0 --os_patch_level 2025-05 --cmdline "metallium" \
    --kernel "$OUT/Image.gz-dtb" --ramdisk "$RAMDISK" -o "$OUT/boot.img"
# The one limit on the system image: the whole boot image has to fit the phone's boot partition (the system partition inside it has no size of its own).
BOOT_PART=$((64 * 1024 * 1024))
BOOT_BYTES=$(stat -c %s "$OUT/boot.img")
echo "boot image: $((BOOT_BYTES / 1024 / 1024)) MiB of the boot partition's $((BOOT_PART / 1024 / 1024)) MiB"
[ "$BOOT_BYTES" -le "$BOOT_PART" ] || { echo "error: boot.img does not fit the boot partition" >&2; rm -f "$OUT/boot.img"; exit 1; }
ls -l "$OUT/boot.img"

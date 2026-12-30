#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# The phone's full image (GUI, camera, modem and Wi-Fi, audio, GPU) built from the LATEST GitHub commits of every sibling repository.
#   scripts/gui-image.sh [--no-pull] [--user-only]       --user-only: build only the user image (metallium/stage/user/build/user.elf), for scripts/phone-push.sh window-service
# Vendor files stay outside every git repository (RVP=<dir>, default ~/Downloads/rvp/firmware): vendor_firmware/firmware (GPU, IPA), modem (MBA, modem, Wi-Fi), audio (adsp, tfa98xx.cnt).
# Afterwards: scripts/phone-flash.sh. The modem firmware is inside the image, so no computer is needed after a reboot.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
TOP="$(dirname "$HERE")"
RVP="${RVP:-$HOME/Downloads/rvp/firmware}"
F="$RVP/vendor_firmware/firmware"; M="$RVP/modem"; A="$RVP/audio"
for f in "$F/a630_gmu.bin" "$F/a630_sqe.fw" "$F/a630_zap.elf" "$M/mba.mbn" "$M/modem.mdt" "$M/wlanmdsp.mbn" "$A/adsp" "$A/tfa98xx.cnt"; do
    [ -e "$f" ] || { echo "missing vendor file: $f" >&2; exit 1; }
done
if [ "$(ps -eo comm | grep -c '^qemu')" != 0 ]; then echo "QEMU is running: stop it before building" >&2; exit 1; fi
USER_ONLY=
for a in "$@"; do [ "$a" = --user-only ] && USER_ONLY=1; done
if [ "$1" != "--no-pull" ] && [ "$2" != "--no-pull" ]; then
    for r in "$TOP"/Metallium-*/; do
        [ -d "$r/.git" ] || continue
        if [ -n "$(git -C "$r" status --porcelain --untracked-files=no)" ]; then echo "$(basename "$r"): local changes, not pulled (the build uses the working tree)"; continue; fi
        git -C "$r" pull -q --ff-only && echo "$(basename "$r"): $(git -C "$r" log -1 --format='%h %s' | cut -c1-70)"
    done
fi
if [ -z "$USER_ONLY" ]; then
    echo "== make programs (the image packs the program manager and session daemon from here)"
    (cd "$TOP/Metallium-kernel" && make programs >/dev/null)
fi
rm -rf "$HERE"/metallium/user-target/aarch64-unknown-none-softfloat/release/{build,.fingerprint}/metallium-user-*
cd "$HERE"
env -u FAJITA_MODEM_SMP2P FAJITA_USER_ONLY="$USER_ONLY" FAJITA_CAMERA=1 FAJITA_CAMERA_SENSOR=1 FAJITA_CAMERA_CPHY=1 FAJITA_CAMERA_LANES=3 FAJITA_USB_PUSH=1 FAJITA_SCENE_TEST=1 FAJITA_GPU_TIMING=1 FAJITA_TEARCHECK=1 FAJITA_LATCH_FENCE=1 \
  FAJITA_TOUCH_INJECT=1 METALLIUM_SCREEN_DEBUG=1 FAJITA_UFS=1 FAJITA_UFS_MARK=1 GMU_FW="$F/a630_gmu.bin" SQE_FW="$F/a630_sqe.fw" ZAP_FW="$F/a630_zap.elf" \
  DESKTOP=../Metallium-window-service FP_DESKTOP_PROGRAMS= FAJITA_MODEM=1 FAJITA_ADSP_START=1 FAJITA_ADSP_FW="$A/adsp" FAJITA_TFA_CNT="$A/tfa98xx.cnt" \
  FAJITA_MBA="$M/mba.mbn" FAJITA_MODEM_META="$M/modem.mdt" FAJITA_MODEM_LOAD=1 FAJITA_MODEM_BUNDLE="$M" FAJITA_MODEM_SSR=1 FAJITA_MODEM_EARLY=1 FAJITA_MODEM_RMTFS=1 FAJITA_MODEM_GLINK=1 \
  FAJITA_IPA_START=1 FAJITA_IPA_SMMU=1 FAJITA_IPA_HW=1 FAJITA_IPA_SETUP=1 FAJITA_WLAN=1 FAJITA_WLAN_FW="$M" FAJITA_IPA_FW="$F" bash scripts/build-metallium.sh
[ -n "$USER_ONLY" ] || ls -la metallium/out/boot.img

# OnePlus 6T (fajita): hardware facts used by this port

Measured on the phone used for this port (6 GB model, ONEPLUS A6013, LineageOS 22.2 `lineage_fajita-userdebug 15 BP1A.250505.005`, slot a,
boot loader unlocked), read-only over root adb on 2026-11-24 (`scripts/pull-device-info.sh` reproduces it), and cross-checked against mainline
Linux (`arch/arm64/boot/dts/qcom/sdm845.dtsi`, `sdm845-oneplus-common.dtsi`, `sdm845-oneplus-fajita.dts`).

## Boot loader hand-off (ABL)
- Enters the kernel at **EL1** (Qualcomm's hypervisor keeps EL2), MMU off, x0 = device tree.
- The tree is selected by `qcom,msm-id = <321 0x20001>` (SDM845 v2.1) and `qcom,board-id = <8 0 18801 41>` (OnePlus project 18801 = fajita, hw 41).
- ABL patches the tree: `/memory` reg, `/chosen` `linux,initrd-start/-end`, `kaslr-seed`, `bootargs`. Under LineageOS the tree was at
  0x83E0_0000 (564 KiB) and the initrd at 0x8466_9000..0x855F_E628: both in the first GiB of DRAM.
- ABL also applies an overlay from the `dtbo` partition (`androidboot.dtbo_idx=10`): the minimal tree has no `__symbols__`, so if ABL treats a
  failed overlay as fatal, build with `PHONE_DTB=1` (see PORT-PLAN.md).
- PSCI 1.1 through SMC; the generic timer runs at 19.2 MHz, and Linux uses the **virtual** timer and counter (`arch_timer: ... (virt/virt)`).

## Memory
| Range | What |
|---|---|
| 0x8000_0000..0x1_4000_0000 | DRAM bank 0 (3 GiB) |
| 0x1_4000_0000..0x1_FD4A_0000 | DRAM bank 1 (the rest of the 6 GB model) |
| 0x8570_0000..0x97D0_0000 | firmware carve-outs, all `no-map`: hyp, xbl, AOP/smem/TZ ("removed_region" 0x85FC_0000 + 0x4B4_0000), qseecom, camera, IPA, GPU, ADSP, WLAN, modem, video, CDSP, MBA, SLPI, SPSS |
| 0x9D40_0000 + 0x240_0000 | `cont_splash_region`: the boot loader's framebuffer, still scanned out |
| 0x9FFF_7000 + 0x10_0000 | boot loader log |
| 0xAC20_0000 + 0x10_0000 | OnePlus `param` |
| 0xAC30_0000 + 0x40_0000 | **pstore/ramoops**: record 0x40000, console 0x40000, ftrace 0x40000, pmsg 0x200000, device-info 0x1000 (OnePlus), no ECC |
| 0xAC70_0000 + 0xB0_0000 | OnePlus `mtp_mem` |
Nothing is reserved at or above 0xC000_0000: Metallium manages 0xC000_0000..0x1_FD40_0000 (5076 MiB on the 6 GB model).

## Interrupts, cores
- GIC-600 (GICv3): GICD 0x17A0_0000, GICR 0x17A6_0000 (8 x 0x20000, one region). Timer PPIs: virtual 27, non-secure physical 30.
- 8 cores, MPIDR Aff1 = core: 0x000..0x300 Kryo 385 Silver (MIDR 0x517F803C, capacity 611), 0x400..0x700 Gold (MIDR 0x516F802D, capacity 1024).

## Display
- MDSS at 0x0AE0_0000 (downstream `mdp_phys`; mainline's DPU "mdp" region is 0x0AE0_1000 with offsets 0x1000 lower). From the phone's tree:
  CTL 0x2000/0x2200/0x2400/0x2600/0x2800; SSPP VIG 0x5000/0x7000/0x9000/0xB000, DMA 0x25000/0x27000/0x29000/0x2B000; PINGPONG 0x71000 + n*0x800;
  INTF 0x6B000 + n*0x800 (dp, dsi, dsi, dp).
- Panel: Samsung S6E3FC2X01 (`dsi_samsung_s6e3fc2x01_cmd_display`), **command mode**, 1080x2340. The framebuffer is not refreshed by itself:
  every update needs CTL_FLUSH (pipe bits + bit 17) then CTL_START = 1 (DPU 4.0 legacy CTL path, `dpu_hw_ctl.c`).
- Registers: CTL_TOP 0x14 (bits 7:4 interface, bit 17 command mode), CTL_FLUSH 0x18, CTL_START 0x1C; SSPP_SRC_SIZE 0x00, SRC0_ADDR 0x14,
  YSTRIDE0 0x24, SRC_FORMAT 0x30; PP_AUTOREFRESH_CONFIG 0x30. Flush bits: VIG0..3 = 0, 1, 2, 18; DMA0..3 = 11, 12, 24, 25.
- Mainline describes the splash as `simple-framebuffer` a8r8g8b8, stride 4320.

## USB
- DWC3 core 0x0A60_0000 (0xCD00 bytes, SPI 133), Qualcomm wrapper 0x0A6F_8800, QUSB2 PHY 0x088E_2000, QMP USB3 PHY 0x088E_8000;
  SMMU stream 0x740 on the apps SMMU (0x1500_0000). The OnePlus trees use the port as USB 2 only (`qcom,select-utmi-as-pipe-clk`).
- GCC (0x0010_0000): USB30_PRIM GDSC 0xF004; branch clocks master 0xF00C, sleep 0xF010, mock UTMI 0xF014, NoC AXI 0x502C, aggre AXI 0x8201C,
  PHY AHB 0x6A004 (bit 0 enable, bit 31 off).
- DWC3: GSNPSID 0xC120 ("U3"), GCTL 0xC110 (PrtCapDir 13:12, host = 1), DCTL 0xC704 (RunStop 31, CSftRst 30), DSTS 0xC70C (DevCtrlHlt 22).

## PMIC (PM8998 over SPMI)
- PMIC arbiter: core 0x0C44_0000, observer 0x0E60_0000, EE 0. APID table at core + 0x800; observer channel = 0x8000 * apid; CMD 0x0,
  STATUS 0x8, RDATA0 0x18; EXT_READL = opcode 1.
- Power key = PON block (peripheral 0x08, `qcom,power-on@800`): RT_STS 0x810 bit 0 (KPDPWR; subtype register 0x805 reads 4 = GEN2 primary, so bit 0 not bit 7); set = held. Holding it ~10 s makes the PMIC reset the phone (`qcom,pon_3`).
- Volume down = PM8998 GPIO 5 (0xC400), volume up = GPIO 6 (0xC500): RT_STS 0x10 bit 0, EN_CTL 0x46 bit 7; active low.

## Battery, charger, haptics (surveyed 2026-12-14)
- Battery gauge: TI bq27411 (device type register reads 0x0421, the bq27421 command set) on I2C address 0x55, serial engine 10 (0x00A8_8000, GPIO 55/56 function 1, 100 kHz,
  clock branch 0x18274, root 0x18278, vote bit 24 of 0x5200C). Standard commands: temperature 0x02 (0.1 K), voltage 0x04 (mV), flags 0x06, current 0x10 (mA, signed), percent 0x1C.
  First read on the phone: 99 %, 4317 mV, +35 mA (charging, nearly full), 29.7 C. The chip is powered by the battery: nothing to switch on.
- Charger: PMI8998 SMB2 (slave 2): CHGR 0x1000 (status 1 at 0x1006 bits 2:0 = charge state), OTG 0x1100, BATIF 0x1200, USB input 0x1300 (RT_STS 0x1310 bit 4 = plugged), DC 0x1400, MISC 0x1500.
  The firmware already charges; reading these through the observer channels is enough for "charging / plugged". Writing them (current limits) is not needed yet.
- PMI8998 fuel gauge (FG gen3, slave 2 peripherals 0x40, 0x41, 0x44) exists and answers, but the phone's battery is the bq27411 (Linux's tree uses only that).
- Haptics: PMI8998 haptics peripheral, slave 3, 0xC000 (an LRA in "buffer" play mode in the vendor tree). No mainline driver; only the vendor `qpnp-haptics`. Not started.
- Backlight: the panel (Samsung AMOLED, `samsung,s6e3fc2x01`) takes brightness as a DCS command: set_display_brightness 0x51 with a 16-bit value (0..1023 range in Linux's `panel-samsung-sofef00.c`), after `0x53 = 0x20` (brightness control on). It needs the DSI host to send DCS commands (the display driver only flips buffers today). Not started.

## Display host (DSI 0, surveyed 2026-12-14 with FAJITA_DSI_SURVEY=1; nothing written)
- DSI controller 0 at 0x0AE9_4000 (`qcom,mdss_dsi_ctrl0@ae94000`), PHY 0xAE94400. Hardware version 0x20020001 = "6G" v2.2.1: register 0 is the version, all of dsi.xml's other
  offsets are shifted up by 4 (`DSI_6G_REG_SHIFT`), the driver's own VERSION (0x1F0 + 4) reads 0x03000104.
- State the firmware leaves: CTRL (0x04) = 0x1F5: enabled, **command mode**, lanes 0..3, clock on. STATUS0 (0x08) = 5 (command-mode engine and MDP stream busy: the display processor is
  streaming). CLK_CTRL (0x11C) = 0x23F. CMD_DMA_CTRL (0x3C) = 0x14000000. DMA_BASE (0x48) = 0x9C0DE000, DMA_LEN (0x4C) = 8 (the firmware's last command buffer, in the splash region).
- The panel is the Samsung S6E3FC1 (vendor tree `samsung s6e3fc1 cmd mode dsi panel`; Linux calls it `samsung,s6e3fc2x01` for the 6T). Brightness: DCS 0x51 with two bytes, high byte
  first, 0x001..0x3FF (`qcom,mdss-dsi-bl-min-level` 1, `bl-max-level` 0x3FF, `bl_ctrl_dcs`), after `0x53 0x20` (brightness control on, already in the vendor's on-command list) and
  `0x55 0x00`. High brightness mode: `0x53 0xE8` (off: `0x53 0x28`).
- Sending a command (Linux `dsi_host.c`, `dsi_cmd_dma_add`, `dsi_cmd_dma_tx`): a packet in memory as `[WC low, WC high, DT | VC << 6, flags]` (flags: 0x80 last packet, 0x40 long packet,
  0x20 expects a reply) then the payload, padded to a multiple of 4 with 0xFF; DMA_BASE = its bus address, DMA_LEN = its length, then the DMA trigger. A DCS long write is data type 0x39
  (the vendor commands are `39 01 00 00 00 00 03 51 hh ll`: type, VC, ..., length 3, 0x51, high, low).
- Open: whether the display's DMA reaches a page of ours (the splash region is where the firmware's buffer is; the display processor already reads our second buffer there), how a
  command interleaves with the autorefresh stream (`INTERLEAVE_OP_CONTENTION`, STATUS0 bit 31), and low-power versus high-speed mode (CMD_DMA_CTRL bit LOW_POWER).

## Shared memory and the other processors (surveyed 2026-12-14 with FAJITA_SMEM_SURVEY=1; read only)
- SMEM at 0x8600_0000, 2 MiB (reads through the low window work). Header: initialized 1, free offset 0x1000, `version[7]` (SBL) 0xC0000: partition layout, the old global table at the start is unused. Partition table in the last 4 KiB (0x861F_F000): `$TOC`, version 1, 15 entries of **48 bytes** (offset, size, flags, host0, host1, cacheline, 7 reserved words) after a 32-byte header.
- Hosts: 0 apps, 1 modem, 2 audio DSP (lpass), 3 sensor DSP, 5 compute DSP, 8 (likely the always-on processor), 7 (unknown). Partitions with the apps: 0/2 at 0x1AF000 (192 KiB), 0/5 at 0x18F000 (128 KiB), 0/3 at 0x15F000 (192 KiB), 0/8 at 0x14F000 (16 KiB), 0/1 at 0xB9000 (496 KiB); global (0xFFFE/0xFFFE) at 0x1000 (544 KiB).
- **Every private partition with the apps is empty** (header only: free uncached offset 0x20): none of the modem, audio DSP, sensor DSP or compute DSP has started, so nothing is running that would answer; the kernel has to load and start them (PAS through TrustZone, as the GPU zap shader already does with `SVC_PIL`). Partitions between two other hosts (0xFFFF table, 2/3, 7/8, 7/1, 1/8, 1/5, 1/2, 1/3) are protected: **reading one stops the bus and the phone falls into crash dump mode** (the first survey did; skip any partition without host 0).
- The global partition holds 14 items from the boot firmware (item numbers 469, 473, 602, 404, 403, 81, 137, 136, 604, 474, 402, 603, 614, 612; sizes 0x10 .. 0x3000 bytes), 0x77A0 bytes used; not decoded yet.
- Memory carve-outs for the processors (from the phone's tree, `sdm845.dtsi`): audio DSP 0x8C50_0000 (26 MiB), wlan MSA 0x8DF0_0000 (1 MiB), modem 0x8E00_0000 (120 MiB), compute DSP 0x95D0_0000 (8 MiB), modem boot image 0x9650_0000 (2 MiB), sensor DSP 0x9670_0000 (20 MiB). The audio DSP is started with PAS id 1 (as `qcom_q6v5_pas.c` does: `PAS_INIT_IMAGE` with the image's header, `PAS_MEM_SETUP`, copy the segments into the carve-out, `PAS_AUTH_AND_RESET`), then it publishes its SMP2P entry (SMEM item 443, outgoing 429) and the GLINK channels over the mailbox at 0x1799_0000 (APCS: signals bits 8 and 10 for the audio DSP).
- Firmware files named by the phone's tree: `qcom/sdm845/oneplus6/adsp.mbn`, `cdsp.mbn`, `slpi.mbn`, `modem.mbn` + `mba.mbn`; the audio DSP's `adsp.mbn` comes from the phone's own firmware partition (never from this repository).

### Audio DSP started (2026-12-14, FAJITA_ADSP_START=1)
- Works with Linux's sequence: `PAS_INIT_IMAGE` (id 1; ELF header + program headers + hash segment, 0x1D1C bytes, in the unmanaged DRAM at 0x9800_0000), `PAS_MEM_SETUP` (0x8C50_0000, 0x1A0_0000 bytes), the 13 loadable segments copied (and their tails zeroed) with the MMU's device window, `PAS_AUTH_AND_RESET`: all return 0. No clock, regulator or AOSS message was needed. **Within 250 ms the DSP has published in its shared-memory partition (0/2 at 0x1AF000)**: items 443 (0x158 bytes: its SMP2P outgoing entry), 478 (0x20), 480 (0x4000: the GLINK FIFOs and descriptors), 606 (0x20). Next: decode the SMP2P entry, answer it (item 429 is ours), then GLINK on the mailbox.
- **SMP2P handshake works** (adsp.rs `smp2p_handshake`): we allocate item 429 (20-byte header + 16 entries of 16-byte name and 32-bit value = 340 bytes) in the partition under the shared-memory lock (TCSR mutex 3 at 0x01F4_3000: write 1, read it back; reachable from the kernel), set magic `$SMP`(0x504D5324), pids 0->2, 16 entries, features 1, version 1 last, and write bit 10 to the mailbox at 0x1799_000C (APCS apss-shared, offset 12 for the SDM845; channel n = bit n: SMP2P-lpass 10, GLINK-lpass 8). The DSP's item (pids 2->0, version 1, features 1) then lists three entries: `smp2p` = 0, `rdbg` = 0, **`slave-kernel` = 0x6**: the bits are fatal 0, ready 1, handover 2, stop-ack 3, so the audio DSP reports itself ready and handed over (no resources held for the boot) about a second after the release. It needs nothing else from us for that.
- **GLINK works** (adsp.rs `glink_observe`): descriptor item 478 (DSP-allocated, 32 bytes: our TX tail, TX head, RX tail, RX head), FIFO item 479 (we allocate 16 KiB, we send in it) and 480 (the DSP's, we read it), mailbox bit 8. We send `VERSION 1, features 1`; the DSP answers `VERSION 1, features 7` and a `VERSION_ACK`, then opens six channels: `fastrpcglink-apps-dsp`, `glink_ssr`, `IPCRTR`, `LOOPBACK_CTL_LPASS`, **`apr_audio_svc`**, `apr_apps2`. We acknowledge each and open our side of the same name; the DSP acks and advertises receive intents (16 of 128 bytes, then 512 bytes ...) on our channels. Message framing: 8-byte header (cmd u16, param1 u16, param2 u32), payload padded to 8; TX_DATA has two more words (chunk size, left size).
- **APR answers** (adsp.rs `apr_send`): channel ids in INTENT, RX_INTENT_REQ(_ACK) and TX_DATA are the *sender's* ids (the remote id for what the DSP sends, our id for what we send). The DSP offers no send intents until asked: after the channel's OPEN_ACK we send `RX_INTENT_REQ` (our id, size 64), it grants (`RX_INTENT_REQ_ACK` granted) and advertises intents of 128 bytes; we also advertise four 1024-byte intents of ours. An APR packet is `TX_DATA` (our id, the DSP's intent id) + chunk size + left size + the packet: 20-byte header (hdr_field 0x0250 = sequenced command, 5 words, version 0; pkt_size; source service/domain/port; destination service/domain/port; token; opcode), service ids from `include/dt-bindings/soc/qcom,apr.h` (core 3, AFE 4, ASM 7, ADM 8), domains (audio DSP 4, apps 5). Sent `AVCS_CMD_ADSP_EVENT_GET_STATE` (0x1290C) to the core service; **the DSP replied** with `AVCS_CMDRSP_ADSP_EVENT_GET_STATE` (0x1290D) from service 3, 36 bytes, in the intent we offered, and we returned the intent with `RX_DONE`. So the APR layer works end to end; the audio services (AFE, ASM, ADM) are next.
- **AFE (audio front end) answers** (adsp.rs `audio_frontend`; all with status 0): core state 1 (ready); bit clock `AFE_SVC_CMD_SET_PARAM` 0x100F3 (module 0x1028F, param 0x10290, `afe_clk_set` {minor 1, clk id 0x106 = QUAD_MI2S_IBIT, 1 536 000 Hz, attribute 1, root 0, enable 1}); port I2S config `AFE_PORT_CMD_SET_PARAM_V2` 0x100EF (port 0x1006 = QUATERNARY_MI2S_RX, module 0x1020C, param 0x1020D, 20 bytes: minor 1, 16 bit, channel mode SD0 = 1, stereo, word select internal, 48000 Hz, PCM); `AFE_PORT_CMD_DEVICE_START` 0x100E5; later `..._STOP` 0x100E6 and the clock off. The answer is `APR_BASIC_RSP_RESULT` (0x110E8) whose payload is the command it acknowledges and a status. **The DSP's own packets have a 32-byte header** (the size nibble of hdr_field = 8 words; the opcode stays at offset 16) while our 20-byte-header packets are accepted. GLINK lessons: send `RX_DONE_W_REUSE` (14, not 6) for the DSP's messages or it runs out of our intents after four; the DSP's intents are a queue. The pins of the quaternary MI2S port are not muxed yet (nothing leaves the chip), and no stream (ASM) or routing (ADM) exists yet.
- **The DSP's I2S clock reaches the amplifier** (2026-12-14): with GPIO 58 (bit clock), 59 (word select), 60 and 61 (data) on the NORTH tile set to function 1 `qua_mi2s` (8 mA, no pull; `sdm845.dtsi` `quat_mi2s_active`) and the AFE port started, the TFA9894's status register changes. TFA9894 register map (LineageOS `sound/soc/codecs/tfa9894_tfafieldnames_N2.h`, a bit field is 0xRRSW: register, start bit, width-1): register **0x00 is control** (PWDN bit 0, I2CR 1, CFE 2, AMPE 3, DCA 4, ...; power-on value 0x8245 = powered down, DSP enable set, amplifier disabled), register **0x10 is status** (VDDS bit 0, PLLS 1, OTDS 2, OVDS 3, UVDS 4, OCDS 5, CLKS 6, MTPB 7, NOCLK 8, ACS 9, ...). Powered down the status reads 0x021D (meaningless); with PWDN cleared (control 0x8244, AMPE still off) and no clock 0x235E (PLL locked, clocks stable, **NOCLK set**); with the port running **0x225E: NOCLK cleared**: the amplifier sees the bit clock. The vendor driver (`tfa_init.c` `tfa9894_specific`, rev 0x1A94 "V17") then writes the settings 0x00 = 0xA245, 0x01 = 0x15DA, 0x02 = 0x5288, 0x52 = 0xBE17, 0x53 = 0x0DBE, 0x56 = 0x05C3, 0x57 = 0x0344, 0x61 = 0x0032, 0x71 = 0x00CF, 0x72 = 0x34A9, 0x73 = 0x38C8, 0x76 = 0x0067, 0x80 = 0, 0x81 = 0x5799, 0x82 = 0x0104 after an unlock (0x0F = 0x5A6B, read 0xFB, write 0xA0 = value ^ 0x005A); the speaker protection settings come from a container file the vendor firmware holds (not read yet). Nothing but PWDN was written in this test and it was put back (control 0x8245).
- **The DSP plays a stream into the port** (2026-12-14, `adsp.rs` `stream_test`; every step status 0, silence only): ADM `DEVICE_OPEN_V5` 0x10326 (flags 0, path 1 playback, endpoint = port 0x1006, topology NULL 0x10312, 2 channels, 16 bit, 48 kHz, map FL FR; header src = dest = port 0x1006, token port<<16 | copp index) answers `0x10329` {status, copp id u16}; ASM `STREAM_CMD_OPEN_WRITE_V3` 0x10DB3 (header ports = session<<8 | stream, token = session; legacy session, sink matrix, 16 bit, no post-processing 0x10C68, multi-channel PCM 0x10DA5), `MEDIA_FMT_UPDATE_V2` 0x10D98 (block size 20, 2 channels, 16 bit, 48 kHz, signed, map FL FR), `SHARED_MEM_MAP_REGIONS` 0x10D92 (**header ports 0, token session<<8 | direction**: with the stream ports the answer is status 8 = EHANDLE; pool 3 = 4 KiB pages, one region, address lsw/msw, size) answers `0x10D93` with the handle, ADM `MATRIX_MAP_ROUTINGS_V5` 0x10325 (RX matrix, one session, copp ids), ASM `SESSION_CMD_RUN_V2` 0x10DAA, `DATA_CMD_WRITE_V2` 0x10DAB (buffer address lsw/msw, map handle, size, sequence, time, flags; token = buffer index | length << shift) answered by the event `0x10D99` (WRITE_DONE_V2), teardown `STREAM_CMD_CLOSE` 0x10BCD, `UNMAP_REGIONS` 0x10D94 (handle), ADM `DEVICE_CLOSE_V5` 0x10327 (**src port = AFE port, dest port = copp id**, else status 2). **The buffer must be memory the DSP may read: a buffer in free DRAM (0x9810_0000) froze the whole phone the moment the DSP touched it** (the DSP's DMA is not allowed there without a mapping in the DSP's SMMU context, which Linux sets up); a page-aligned item of the SMEM partition shared with the DSP works (both writes completed). So the PCM ring has to live in shared memory (or in the DSP's carveout) until the SMMU is set up.
- **Audio path, what is known**: the phone's tree (`sdm845-oneplus-fajita.dts`) deletes the speaker link: the loudspeaker sits behind an NXP TFA9894 smart amplifier (I2C 0x34 on the quaternary MI2S port) that mainline Linux has no driver for, so on the 6T the DSP's audio service alone does not make the speaker sound. The phone has no headphone jack; the codec WCD9340 (SLIMbus) serves the earpiece and USB-C audio goes elsewhere. A first sound therefore needs: APR on `apr_audio_svc` (q6core, AFE, ASM, ADM), and either the earpiece through the codec or a TFA9894 driver with the amplifier's configuration from the phone's own firmware.
- **Loudspeaker amplifier reachable** (amp.rs, `FAJITA_AMP_SURVEY=1`, read only): NXP TFA9894 on `i2c4` = QUP wrapper 0 engine 4 at 0x0089_0000, GPIO 89 (SDA, function 2) and 90 (SCL, function 3) on the SOUTH tile, clock `gcc_qupv3_wrap0_s4_clk` (bit 14 of 0x5200C, halt 0x174F0, root 0x174F4), wrapper 0 AHB bits 6/7. The lines idle high (the board's pull-ups are powered) and the chip answers at 0x34 with 16-bit big-endian registers: **register 0x03 = 0x1A94** (the TFA9894 id 0x94, revision 0x1A), reg 0x00 = 0x8245, 0x01 = 0x11CA, 0x02 = 0x55C8, 0x04 = 0, 0x05 = 0x000E. A bare one-byte read at any address gives a bus error (no address answers), so scan with register reads. GPIO function numbers count the names of a PINGROUP line from 1 (gpio 89: tsif1_clk, **qup4**; gpio 90: tsif1_en, mdp_vsync0, **qup4**): the first try with function 1 left the bus dead (timeouts, no NACK).
- Gotchas found: the kernel maps its image with one table per 2 MiB block, so an image over 12 MiB panics in `mmu::init` before anything prints (the phone just restarts into LineageOS; the build raises `KERNEL_L3_N`); the program header of the last segment has filesz 0 and an offset past the file's end (do not slice it); `/sys/fs/pstore/console-ramoops-0` (`scripts/read-log.sh`) shows what the USB log could not.

## Other
- APSS watchdog 0x1798_0000: WDT_RST 0x4, WDT_EN 0x8, WDT_BITE_TIME 0x14.
- Debug UART: QUP v3 SE9 at 0x00A8_4000 (GENI), 115200 8N1, only on internal test pads.
- UFS (the phone's storage): ufshc 0x01D8_4000. Not used by this port.

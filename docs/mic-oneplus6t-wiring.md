# OnePlus 6T (fajita): microphone wiring and bring-up facts

The device-specific half of the microphone research (2026-12-25, from mainline Linux and the LineageOS sdm845 tree). The generic protocol half (WCD934x registers, SLIMbus, the DSP's capture path) is in `Metallium-qcom/docs/wcd934x-slimbus-q6-capture.md`.


All sources fetched 2026-12-25 from raw.githubusercontent.com/torvalds/linux/master (abbrev. L/) unless noted. Treated as data. Local copies: /tmp/claude-1000/s/630313859865/scratchpad/src/.
Abbrev: DTS = L/arch/arm64/boot/dts/qcom/ . SND = L/sound/soc/ .

## 1. Device tree (fajita + common + sdm845 SoC)

Files: DTS/sdm845-oneplus-fajita.dts, DTS/sdm845-oneplus-common.dtsi, DTS/sdm845-wcd9340.dtsi (included by common), DTS/sdm845.dtsi.

### sound node (fajita.dts `&sound`, common.dtsi `&sound`)
- compatible "qcom,sdm845-sndcard"; model "OnePlus 6T".
- audio-routing (fajita.dts): "RX_BIAS","MCLK"; "AMIC1","MIC BIAS3"; "AMIC2","MIC BIAS2"; "AMIC3","MIC BIAS4"; "AMIC4","MIC BIAS1"; "AMIC5","MIC BIAS3".
- No DMIC routes at all. No jack widget routes beyond the machine driver's "Headset Jack"/"Headset Mic" pins.
- Capture dai-link in common.dtsi: `slimcap-dai-link` link-name "SLIM Capture 1": cpu = &q6afedai SLIMBUS_0_TX; platform = &q6routing; codec = &wcd9340 1 (= AIF1_CAP, DAI "wcd934x_tx1", stream "AIF1 Capture"). Other capture links: SLIM Capture 2 (SLIMBUS_1_TX <-> wcd9340 3), SLIM Capture 3 (SLIMBUS_2_TX <-> wcd9340 5 AIF3_CAP). Playback: SLIMBUS_0_RX <-> wcd9340 0; SLIMBUS_1_RX <-> wcd9340 2.
- Front ends: MultiMedia1..6 via q6asmdai (MSM_FRONTEND_DAI_MULTIMEDIA1..6). Pinctrl for sound node is only the quaternary MI2S pins (speaker amp, not mic).
- fajita.dts deletes speaker_playback_dai (TFA9894 @ i2c4 0x34 unsupported). Speaker irrelevant to capture.

### wcd9340 node (DTS/sdm845-wcd9340.dtsi + common.dtsi + fajita.dts)
Lives under `&slim` -> child `slim@1 { reg=<1> }` with two slim devices:
- `wcd9340_ifd: ifd@0,0` compatible "slim217,250", reg <0 0> (interface device, dev_index 0)
- `wcd9340: codec@1,0` compatible "slim217,250", reg <1 0> (generic device, dev_index 1, instance 0), slim-ifc-dev=<&wcd9340_ifd>
- Enumeration address (L/include/linux/mfd/wcd934x/registers.h): SLIM_MANF_ID_QCOM 0x217, SLIM_PROD_CODE_WCD9340 0x250, SLIM_DEV_IDX_WCD9340 0x1, SLIM_DEV_INSTANCE_ID_WCD9340 0. Downstream confirms: generic dev elemental-addr [00 01 50 02 17 02], ifd [00 00 50 02 17 02] (bytes: instance, dev_idx, prod LE, manf LE).
- interrupts-extended = <&tlmm 54 IRQ_TYPE_LEVEL_HIGH>; pinctrl wcd_intr_default: gpio54, function gpio, bias-pull-down, drive-strength 2. The codec is its own irq controller (regmap-irq: status 0x..INTR_PIN1_STATUS0, 4 regs).
- reset-gpios = <&tlmm 64 GPIO_ACTIVE_HIGH> (common.dtsi). Driver: request LOW, wait 20 ms, drive HIGH, wait 20 ms. No pinctrl node for gpio64 in mainline (downstream has cdc_reset_active/sleep).
- Supplies (common.dtsi): vdd-buck, vdd-buck-sido, vdd-tx, vdd-rx, vdd-io ALL = &vreg_s4a_1p8 = PM8998 SMPS4 at 1.8 V (declared in common.dtsi as regulator-fixed "pm8998-smps4", always-on, boot-on; real rail is PM8998 S4 via RPMh, `pm8998_s4` downstream, qcom,cdc-vdd-buck-current 650 mA, sido 250 mA, tx-h/rx-h 25 mA, vddpx-1 10 mA). No PM8005 rail involved. Downstream also lists cdc-vddpx-1 on S4 (mainline has no such supply).
- extclk: clock-names "extclk", clocks = <&rpmhcc RPMH_LN_BB_CLK2> (PMIC low-noise baseband clock 2, 19.2 MHz source; codec divides by 2 -> 9.6 MHz MCLK). clock-frequency <9600000>, clock-output-names "mclk". Downstream: clock_rpmh RPMH_LN_BB_CLK2, qcom,cdc-mclk-clk-rate 9600000.
- micbias: dtsi default 1800000 uV x4; fajita.dts overrides all four `qcom,micbiasN-microvolt = <2700000>`. (Downstream fajita.dtsi also 2700 mV x4.) Encoding: vout field = (mV-1000)/50 -> 2700 mV = 34 = 0x22; 1800 mV = 16 (wcd-common.c).
- mbhc (headset detect): buttons thresholds etc. in common.dtsi; irrelevant for built-in mic. Downstream also has mbhc_sw gpio36, hp_sw tlmm103, usb_sw pmi8998 gpio10, ldo_sw pmi8998 gpio6 (headset/USB-C switch; not needed for handset mics).
- wcdgpio gpio-controller@42 (reg 0x42..0x43), soundwire@c85 (not used by the 6T: no WSA/SWR speakers).

### SLIMbus NGD controller (DTS/sdm845.dtsi)
```
slim: slim-ngd@171c0000 {
  compatible = "qcom,slim-ngd-v2.1.0";
  reg = <0 0x171c0000 0 0x2c000>;
  interrupts = <GIC_SPI 163 IRQ_TYPE_LEVEL_HIGH>;
  dmas = <&slimbam 3>, <&slimbam 4>;  dma-names = "rx", "tx";
  iommus = <&apps_smmu 0x1806 0x0>;
  ...status disabled (enabled by sdm845-wcd9340.dtsi: &slim { status = "okay"; })
slimbam: dma-controller@17184000 { compatible "qcom,bam-v1.7.4"; qcom,controlled-remotely;
  reg 0x17184000 size 0x2a000; num-channels 23; interrupts SPI 164; qcom,ee = <1>; qcom,num-ees = <4>;
  iommus apps_smmu 0x1806 }
```
Owner: apps side owns an NGD (non-ported generic device) register block + BAM message queues (BAM channels 3=rx,4=tx, EE 1); the ADSP is the bus MASTER/framer (see item 4). NGD instance id 1 (child `slim@1`): register base = 0x171c0000 + id*0x1000 + (id-1)*0x1000 = 0x171c1000.
No clocks/pinctrl listed for the slim pads in mainline (SLIMbus CLK/DATA are dedicated pads driven by ADSP-owned master).

### lpass / q6 / ADSP (sdm845.dtsi `adsp_pas`, enabled in common.dtsi with firmware-name "qcom/sdm845/OnePlus/enchilada/adsp.mbn" -- note enchilada's ADSP image is used for fajita too)
- remoteproc-adsp: compatible "qcom,sdm845-adsp-pas"; wdog SPI 162; clocks RPMH_CXO_CLK; memory-region adsp_mem; qcom,qmp = aoss_qmp; smp2p states.
- glink-edge: interrupts SPI 156; label "lpass"; qcom,remote-pid = <2>; mboxes = <&apss_shared 8>.
- `apr { compatible "qcom,apr-v2"; qcom,glink-channels = "apr_audio_svc"; qcom,domain = APR_DOMAIN_ADSP; qcom,intents = <512 20>; }` with services: q6core (APR_SVC_ADSP_CORE, reg 3), q6afe (APR_SVC_AFE, 4; dais), q6asm (APR_SVC_ASM, 7; iommus apps_smmu 0x1821), q6adm (APR_SVC_ADM, 8; routing). All with qcom,protection-domain = "avs/audio", "msm/adsp/audio_pd" (needs PDR service from ADSP).
- adsp_pas depends on adsp firmware (adsp.mbn) loaded from Android vendor image (signed; fajita dir: qcom/sdm845/OnePlus/enchilada/).
- Not in dts: no topology/ACDB.

## 2. Machine driver SND/qcom/sdm845.c

- Slim capture link needs NO special hw_params clocking: `sdm845_snd_hw_params` -> for cpu_dai->id SLIMBUS_0_RX...SLIMBUS_6_TX calls `sdm845_slim_snd_hw_params`: for each codec dai `snd_soc_dai_get_channel_map()` (codec returns the list of slim channel numbers of ports enabled via the SLIM TXn mixer), then `snd_soc_dai_set_channel_map(cpu_dai, tx_ch_cnt, tx_ch, 0, NULL)` for capture -> q6afe `ch_mapping[i]=tx_slot[i]`, `num_channels=tx_num`.
- dai init (`sdm845_dai_init`, first slim link only): codec channel maps set:
  tx_ch[16] = {128,129,...,143} (slim channel numbers for codec TX ports 0..15),
  rx_ch[13] = {144,...,156};
  `snd_soc_dai_set_sysclk(codec_dai, 0, WCD934X_DEFAULT_MCLK_RATE=9600000, PLAYBACK)` -> wcd934x_comp_set_sysclk: writes CODEC_RPM_CLK_MCLK_CFG, clk_set_rate(extclk, 9600000). Then set_jack (MBHC).
- startup/shutdown for SLIMBUS_* do nothing besides soundwire (qcom_snd_sdw_startup - no-op without SDW).
- No LPASS MCLK on slim path (MCLK is codec-side from LN_BB_CLK2). Slim rates: rate from hw_params of the PCM (codec supports 8/16/32/48/96/192/384 kHz; capture S16_LE only, 1-4 ch).
- Jack pins "Headphone Jack" and "Headset Mic" for mbhc.

## 3. Codec bring-up on this board

### 3a. Bring-up sequence (mfd/wcd934x.c `wcd934x_slim_probe` / `_status_up` / `wcd934x_bring_up`)
1. Enable 5 supplies (vdd-buck, vdd-buck-sido, vdd-tx, vdd-rx, vdd-io), all PM8998 S4 1.8 V. Sleep 600-650 us ("Vout_A/Vout_D ready after BUCK_SIDO").
2. reset GPIO64 driven LOW; msleep(20); drive HIGH; msleep(20).
3. (extclk RPMH_LN_BB_CLK2 must be enabled/running before codec register access is useful: codec driver enables it in `__wcd934x_cdc_mclk_enable` via clk_prepare_enable(extclk); mfd probe only `devm_clk_get`.)
4. The ADSP master enumerates the codec on SLIMbus (REPORT_PRESENT). Apps NGD driver then gets the logical address: `slim_get_logical_addr` -> NGD sends user message ADDR_QUERY (see item 4). When laddr valid -> device_status UP -> `wcd934x_slim_status_up`.
5. `regmap_init_slimbus(sdev (generic device 1,0), config)`: reg_bits 16, val_bits 8, max 0xffff, virtual range: selector_reg 0x800 (mask 0xff), window_start 0x800, window_len 0x100 (page = reg>>8 written to phys 0x800; access at 0x800 + (reg&0xff)). Volatile regs include INTR_PIN1_STATUS0..CLEAR3, ANA_MICB2, ANA_RCO, ANA_BIAS, MBHC results. Each SLIMbus access = value-element message: slim_write -> MC CHANGE_VALUE, slim_read -> MC REQUEST_VALUE, element code ec = (sizecode | 1<<3) | ((addr & 0xFFF) << 4) with sizecode table {1:0? see messaging.c: sizetocode[n-1] = 0,1,2,3,3,4,4,5,5,5,5,6,6,6,6,7}, max 16 bytes, addr < 0xC00 (so physical window 0x800..0x8ff and low regs 0x000-0x7ff reachable).  [messaging.c: L/drivers/slimbus/messaging.c]
6. `wcd934x_bring_up()` register writes (generic device regmap):
   - read CHIP_TIER_CTRL_CHIP_ID_BYTE0 (0x0021, 2 bytes) and BYTE2 (0x0023, 2 bytes) -> chip id sanity
   - CODEC_RPM_RST_CTL (0x0009) = 0x01
   - SIDO_NEW_VOUT_A_STARTUP (0x071b) = 0x19
   - SIDO_NEW_VOUT_D_STARTUP (0x071c) = 0x15
   - wait 1 ms
   - CODEC_RPM_PWR_CDC_DIG_HM_CTL (0x0011) = 0x5, then 0x7
   - CODEC_RPM_RST_CTL (0x0009) = 0x3, then 0x7
   - CODEC_RPM_PWR_CDC_DIG_HM_CTL (0x0011) = 0x3
7. Then irq chip (gpio54 level high -> regmap-irq, SLIMBUS irq = reg bit0 of INTR group 0) and child mfd devices ("wcd934x-codec", gpio, soundwire).
8. Codec probe (`wcd934x_codec_probe`): gets interface-device regmap: `of_slim_get_device(ifd)`, `slim_get_logical_addr(sidev)`, `devm_regmap_init_slimbus(sidev, wcd934x_ifc_regmap_config)` with range: selector_reg 0x800 mask 0xfff, window_start 0x800, window_len 0x400 (INTERFACE device = "if_regmap", used for slim port config registers). Writes CODEC_RPM_CLK_MCLK_CFG (0x0003) 9P6MHZ (BIT0). Requests slim irq.
9. Component probe (`wcd934x_comp_probe`): `__wcd934x_cdc_mclk_enable(true)` (kept on during init), then:
   - `wcd934x_hw_init`: CDC_RX7/8_RX_PATH_CFG1 |=0x08; CPE_SS_DMIC_CFG (0x021b) bit7 cleared (DMICs out of reset)
   - efuse sensing: CHIP_TIER_CTRL_EFUSE_CTL (0x0025) sense state default+enable; wait 5 ms; set SIDO source RCO_BG; read EFUSE_STATUS (0x0039) bit0 must be 1
   - get version (EFUSE_VAL_OUT14/15)
   - `wcd934x_init_dmic`: ANA_MICB1/2/3/4 (0x0622,0x0623,0x0625,0x0626) low 6 bits (mask 0x3f) = vout code (34 for 2700 mV); TEST_DEBUG_PAD_DRVCTL_0 bits[3:2]=0
   - MBHC init.
   mclk enable (`wcd934x_enable_ana_bias_and_sysclk`, refcounted): clk_prepare_enable(extclk); ANA_BIAS (0x0601) |=0x80 (EN); |=0x40 (PRECHRG_EN); wait 1 ms; clear PRECHRG_EN (0x40); clear PRECHRG_MODE bit5; CLK_SYS_MCLK_PRG (0x0711): bit7 EXT_CLK_BUF_EN=1; bits[5:4] DIV_RATIO = 0x10 (div by 2); bit1 MCLK_SRC = 0 (ext clk); bit0 MCLK_EN=1; CDC_CLK_RST_CTRL_FS_CNT_CONTROL (0x0d42) bit0=1; CDC_CLK_RST_CTRL_MCLK_CONTROL (0x0d41) bit0=1; CODEC_RPM_CLK_GATE (0x0002) mask 0x3 = 0; wait 10 us; ANA_RCO (0x0603) bit7 (BG_EN)=1, wait 100 us.

## 6. Which mic(s) the 6T uses

- Mainline fajita routing: AMIC1<-MIC BIAS3, AMIC2<-MIC BIAS2, AMIC3<-MIC BIAS4, AMIC4<-MIC BIAS1, AMIC5<-MIC BIAS3. All ANALOG mics; no DMIC routes; DMIC pins unused.
- Downstream (LineageOS/android_kernel_oneplus_sdm845, branch lineage-22.2, arch/arm64/boot/dts/qcom/fajita.dtsi lines ~35-72; sdm845-audio-overlay.dtsi): 
  "AMIC1","MIC BIAS3" (unnamed second analog mic: no external widget name);
  "AMIC2","MIC BIAS2" + "MIC BIAS2","Headset Mic" (3.5mm jack... on 6T the 3.5mm jack is absent; the headset mic goes via USB-C analog adapter);
  "AMIC3","MIC BIAS4" + "ANCRight Headset Mic"; "AMIC4","MIC BIAS1" + "ANCLeft Headset Mic";
  "AMIC5","MIC BIAS3" + "MIC BIAS3","Handset Mic" => AMIC5 = main handset mic (bottom, via ADC4/AMIC4_5 SEL=AMIC5).
  DMIC0..5 routed in downstream (biases 1,1,3,3,4,4) but board has no DMIC evidence. (Enchilada, the 6, routes AMIC5 to MIC BIAS4 and has no AMIC1; 6T differs: it adds AMIC1 and puts both on MIC BIAS3.)
- Downstream micbias all 2700 mV (fajita.dtsi `&wcd934x_cdc`), static supplies on pm8998_s4.
- Physical location: no source found stating which of AMIC1/AMIC5 is bottom vs top. Press reports (Android Police Jan 2019 etc.: https://www.androidpolice.com/2019/01/30/oneplus-6-and-6t-wrecking-audio-quality-by-using-the-wrong-mic-in-some-apps-like-snapchat-and-whatsapp/) say the bottom mic is the main one and the top mic is used for noise cancellation; some apps wrongly use the top mic. Likely: AMIC5 ("Handset Mic") = bottom/main, AMIC1 = top/noise-cancel -- UNCONFIRMED inference. A third mic (near camera/back) exists on some units' spec, not seen in routing.

## 6b. What the phone showed (2026-12-28/29, measured)

- The handset microphone is **AMIC4 on ADC4 with MIC BIAS1** (`ANA_MICB1` 0x0622, `TX_NEW_AMIC_4_5_SEL` 0x0727 bit 7 = 0 for AMIC4); **AMIC3 / ADC3 / MIC BIAS4** is the second mic. AMIC1, AMIC2 and AMIC5 hear nothing. This supersedes the inference above that AMIC5 is the handset mic.
- The codec is at slim ids 0x217:0x250, reset on TLMM GPIO 64, supply PM8998 S4 (1.8 V), MCLK 9.6 MHz; the ADSP is the SLIMbus master and the apps side drives NGD instance 1 (BAM pipes rx 3, tx 4, EE 1). Logical addresses seen: generic device 0xcf, interface device 0xce; TX port 0 is slim channel 128.
- **The codec must be brought up from its reset pin at every recording.** After the first stream ends, the DSP and the codec both lose their state; re-sending only the slim channel messages and the capture-path registers gave recordings of all zeros (peak 0) from the second one on. Running the whole bring-up (reset low 20 ms, high 20 ms, address query, register script, channel) at every start fixed it.
- Code: `metallium/overlay/user/src/audiod/mic.rs` (engine), `audiod.rs` (record service, ops 7 to 9), `Metallium-window-service/os/src/bin/recorder.rs` (app).

## 7. Open questions / what we cannot know without hardware

(Items 1 and 7 are answered by section 6b: AMIC4 works, the data is non-zero.)


1. Which of AMIC1 / AMIC5 is which physical mic; whether AMIC1 actually works on the 6T (mainline lists it, downstream lists it).
2. Whether the ADSP firmware on the user's phone (adsp.mbn, Android vendor image) comes up with the audio protection domain and a SLIMbus master without further apps-side setup (e.g. LPASS/AOSS power, `qcom,qmp` aoss_qmp votes, remoteproc handover/smp2p state, GLINK intents 512x20, APR q6core handshake, PDR "msm/adsp/audio_pd" service registry via QRTR, "qcom,protection-domain" notifications). This is the largest unknown for a bare-metal OS: the whole stack (SMEM/GLINK/QRTR/QMI/PDR/APR) is a prerequisite; none of the register-level details of the NGD are reachable without QMI power-up first.
3. BAM-lite/slimbam details are only available in Linux's drivers/dma/qcom/bam_dma.c (not read here); SMMU stream IDs 0x1806 (NGD/BAM) and 0x1821 (ASM) imply buffers need IOMMU mapping or Linux-like SMMU bypass config by the secure world/bootloader state.
4. Exact enumeration timing: ADSP master must see codec out of reset with MCLK (LN_BB_CLK2) running; whether the ADSP (not apps) toggles anything with the codec reset line, and what happens if GPIO64 reset is asserted after ADSP boot (re-enumeration timing). Unknown how long REPORT_PRESENT takes.
5. Register semantic details: TX hold bit (ANA_AMICn 0x20/0x40 never cleared in code seen), CFG0 power bits, exact WATER_MARK_VAL numeric value (defined in codec .c lines 41-52: (12BYTES<<1)|enable -> 0x05 expected, not printed), gain defaults (analog 0..20 steps), TX volume (CDC_TXn_TX_VOL_CTL) defaults -> capture level; mainline has no calibration so levels may be low/noisy.
6. Whether the apps-side NGD MMIO region at 0x171c0000 is accessible to non-secure EL1/EL2 on this phone without the Android TZ/XPU (Linux does it, so likely yes); whether the ADSP expects apps NGD EE index 1 (qcom,ee=<1>).
7. The mainline codec file differs from older docs: it enables MCLK for capture via route {"ADCn", NULL, "MCLK"} (comment in file) -- the fajita.dts only has "RX_BIAS","MCLK" so capture-only relied on that added route; confirm on hardware that analog ADC data is non-zero.
8. Slim regmap virtual page window: registers whose low byte is 0x00 would alias the page register at 0x800; Linux relies on regmap semantic; unclear how the hardware handles these (none used in the mic path above).
9. 6T headset/USB-C analog switches (tlmm 103, 36; pmi8998 gpio 6, 10) only matter for headset mic.
10. Not fetched: drivers/dma/qcom/bam_dma.c, net/qrtr, drivers/soc/qcom/qmi_*.c, rpmsg glink, apr.c, q6core.c (out of the numbered scope); QMI wire format details (TLV encoding) must be taken from qmi_encdec.c.

## Source URLs (all under raw.githubusercontent.com/torvalds/linux/master/ unless noted)
arch/arm64/boot/dts/qcom/{sdm845-oneplus-fajita.dts, sdm845-oneplus-common.dtsi, sdm845-wcd9340.dtsi, sdm845.dtsi}; sound/soc/qcom/sdm845.c; sound/soc/codecs/{wcd934x.c, wcd-common.c, wcd-common.h}; drivers/mfd/wcd934x.c; include/linux/mfd/wcd934x/{registers.h, wcd934x.h}; drivers/slimbus/{qcom-ngd-ctrl.c, core.c, messaging.c, stream.c, slimbus.h}; drivers/base/regmap/regmap-slimbus.c; sound/soc/qcom/qdsp6/{q6afe.c, q6afe-dai.c, q6asm.c, q6asm-dai.c, q6adm.c, q6routing.c, q6adm.h}; include/dt-bindings/sound/qcom,q6afe.h.
Downstream: https://raw.githubusercontent.com/LineageOS/android_kernel_oneplus_sdm845/lineage-22.2/arch/arm64/boot/dts/qcom/{fajita.dtsi, enchilada.dtsi, sdm845-audio-overlay.dtsi}.
Could not fetch: Documentation/devicetree bindings (404 on guessed paths), drivers/slimbus/qcom-ctrl.c (not the NGD one), qmi_interface.c path guess.


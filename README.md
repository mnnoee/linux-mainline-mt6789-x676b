# Infinix Note 12 Pro (X676B / MT6789) — Linux `7.4`

[Русская версия](README.x676b.ru.md) · [Upstream Linux README](README)

Mainline kernel port for the **Infinix Note 12 Pro (X676B)** based on upstream **Linux `v7.4`** (`87b69755c`).

## Device
- **Model:** Infinix Note 12 Pro (`X676B`)
- **SoC:** MediaTek MT6789 (Helio G99), 2× Cortex-A76 @ 2.2 GHz + 6× Cortex-A55 @ 2.0 GHz
- **GPU:** ARM Mali-G57 MC2 (Panfrost)
- **RAM / Storage:** 8 GiB RAM, UFS 256 GB, microSD (MSDC1)
- **Display:** 1080×2400 AMOLED, Ilitek ILI7835 (DSI command mode, 60 fps)
- **Touch:** FocalTech FT5452 (`edt-ft5x06`)
- **Audio:** MT6789 AFE + MT6358/MT6366 PMIC codec, FS1559 bottom speaker amp, earpiece, ACCDET headset jack
- **Cameras:** S5KHM6SX (108 MP, C-PHY), HI1631Q (16 MP, D-PHY), GC02M1 (2 MP, D-PHY)
- **Connectivity:** MT6631 Wi-Fi / BT / FM / GNSS (out-of-tree vendor modules), NXP PN557 NFC, MT6789 MD1 LTE modem
- **Charging / Power:** RT9471 charger, HL7138 charge pump/ADC, MT6358/MT6366 PMIC + FGADC
- **Sensors / Misc:** SCP sensorhub (`mxc4005` accel, `mmc5603` magn, `stk33562` ALS/PS), AW8622x haptic, OCP81375 dual flash

## Branch & Boot
- **Branch:** `x676b-7.4` (`7.4.0-x676b+`)
- **Kernel / DTB:** `arch/arm64/boot/Image`, `arch/arm64/boot/dts/mediatek/mt6789-infinix-x676b-linux.dtb`
- **Bootloader:** [U-Boot](https://github.com/mnnoee/u-boot-mtk-g99)
- **Out-of-tree connectivity:** [mt6789-connectivity](https://github.com/mnnoee/mt6789-connectivity) (MediaTek MT6631 vendor modules: `wlan_gen4m` / `wmt_drv`)
- **Native modem / VoLTE stack:** [x676b-modem-stack](https://github.com/mnnoee/x676b-modem-stack) (Android-free LTE data, SMS, CS voice, VoLTE HD Voice)
- **VoLTE IPsec config fragments:** `arch/arm64/configs/x676b_volte.config` (`=y`) and `x676b_volte_m.config` (`=m`)

## Working
- **Platform:** U-Boot boot, 8 GiB RAM, UFS (`sda/sdb/sdc`), rootfs on UFS `linux` (`/dev/sdc65`) and microSD (`mmcblk0p1`; `tranfs` reserved for recovery-linux), USB gadget (RNDIS + ACM), SSH, RTC, watchdog, ramoops/pstore, `cpufreq` (`performance`/`powersave`/`schedutil`, 2.0/2.2 GHz), `cpuidle` (`WFI`, `cpuoff_l`, `clusteroff_l`) with `systimer@10017000` (`mtk-clkevt`), clean reboot (~46–51 s to U-Boot)
- **IOMMU:** `14016000.iommu` (`iommu_groups/0`: OVL, RDMA, VDEC `vcu-dma`, VENC, CAM)
- **Display & GPU:** ILI7835 1080×2400 @ 60 fps (`OVL0→RDMA0→DSI0` direct-link, TE pacing), backlight, Mali-G57 MC2 via Panfrost (`EGL 1.5`, `OpenGL 3.1`, `OpenGL ES 3.1` Mesa 26.3.3)
- **Input & Feedback:** FT5452 touch, PMIC/volume/power keys, AW8622x haptic (`vibrator`), OCP81375 **front** flash (`main:flash` / `LED1`)
- **Audio:** Bottom speaker (`Speaker`), top earpiece (`Earpiece`, capped at `-6 dB`), microphone capture (`arecord`), headset jack (`mt6358-accdet`)
  - Stereo enable order:
    ```sh
    amixer -c 0 cset name="Ext_Speaker_Amp Switch" on
    amixer -c 0 cset name="LOL Mux" 2
    amixer -c 0 cset name="Lineout Volume" 10,10
    amixer -c 0 cset name="RCV Mux" "Dual Voice Playback"
    amixer -c 0 cset name="Handset Volume" 4
    ```
- **Video decode (VDEC, `vcu-v4l2-out`→`vcu-v4l2-cap`):** Direct in-kernel backends for H.264, HEVC, MPEG-2, VP8, VP9 (`ffmpeg *_v4l2m2m`; `/dev/video1`→`/dev/video2` when `x676b_cam` occupies `/dev/video0`, `/dev/video0`→`/dev/video1` without it)
- **Video encode (VENC, `mtk_vcu_venc_v4l2`):** H.264 and HEVC Main 8-bit (`v4l2-compliance -s` 55/55 OK; `/dev/video3` with `x676b_cam` loaded, `/dev/video2` without it)
- **Cameras (RAW capture only):** S5KHM6SX (`4000×3000`), HI1631Q (`2320×1744`), GC02M1 (`1600×1200`) via `x676b-cam` + `CAMSV2`
- **Thermal:** 21 zones (13 LVTS + 4 `pmic6366_*` + `hl7138` + `ap_ntc` + `ltepa_ntc` + `x676b-battery`)
- **Power / Battery:** Unified `x676b-battery`, `rt9471`, `hl7138`, `x676b_fgadc`, `x676b_battery_algo`, NTC `BAT_TEMP`
- **SCP / Sensors:** `mtk_scp_tinysys` + `x676b-scp-accel` (`mxc4005` accel, `mmc5603` magn, `stk33562` ALS/PS)
- **Wi-Fi:** `wlan_gen4m` + `wmt_drv` + `mtk_btif_drv` + `vendor_syms` (2.4/5 GHz scan and connection verified)
- **Modem (MD1), SMS, CS Voice & Native VoLTE HD Voice:** `md1:4 READY` (`GENPD_FLAG_NO_STAY_ON` fix), LTE data (`ccmni0` via `md1d at`, `ping 1.1.1.1` 3/3), SMS send (`AT+CMGS`, ASCII + Cyrillic UCS-2 PDU) & receive (`+CMT:` concat UCS-2), USSD (`AT+CUSD`), CS voice calls (full-duplex `8000 Hz, 2 ch`), and **100% native VoLTE / IMS HD Voice** (`REGISTER`→`401`→ISIM AKA→`ip xfrm`→`200 OK`→`INVITE`/`200 OK`/`ACK`/`BYE` + `RTP/AMR-WB/16000`, `23.85 kbps`, `HD` icon on peer phone). See [x676b-modem-stack](https://github.com/mnnoee/x676b-modem-stack).
- **NFC (`nxp-nci-i2c`):** NXP PN557 (NCI 2.0, FW `12.41.16`), bank card (ISO14443-4) and **NTAG216 Type 2 Tag** (`CC=e1106d00`, 872 B, UTF-8 `NDEF` read) verified end-to-end
- **Userspace:** Docker (`29.10.2`)

## Not Working
- **ISP / Camera HAL:** no ISP, 3A, or hardware JPEG pipeline (RAW capture only)
- **Mainline connectivity drivers:** Wi-Fi, BT, FM, and GNSS rely on out-of-tree vendor modules
- **Modem recovery / runtime restart:** no EE dump or Linux-side MD1 restart
- **Suspend-to-RAM (`s2idle` / `rtcwake -m mem`):** hangs on suspend/resume (does not wake from RTC wakealarm or buttons, resets to U-Boot)
- **Video codecs:** no AV1, WMV, RV30, RV40, HEIF; VP9 with `tile_cols_log2 > 1` returns `-EINVAL`

## Not Tested on `7.4`
- **Rear flash (`ocp81375:aux:flash` / `LED2`):** did not light up at `brightness=2` or `6` (`flash_fault` empty)
- **VDEC bit-exactness:** full MD5 comparison against software `ffmpeg`
- **Charging cycles:** active `Charging`, QC2.0 9 V, and PE2.0 auto-selection with cable replug
- **NFC write:** T2T `WRITE 0xA2` on NTAG216
- **VoLTE extras:** persistent daemon for incoming VoLTE calls (`re-REGISTER`), speakerphone AEC
- **Bluetooth / FM / GNSS:** live runtime tests on `7.4`
- **USB host / OTG:** external peripherals
- **SCP long-term stability:** stress test

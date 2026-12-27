# Infinix Note 12 Pro (X676B / MT6789) — Linux `7.4`

[English](README.md) · [Upstream Linux README](README)

Порт mainline-ядра для **Infinix Note 12 Pro (X676B)** поверх чистого **Linux `v7.4`** (`87b69755c`).

## Устройство
- **Модель:** Infinix Note 12 Pro (`X676B`)
- **SoC:** MediaTek MT6789 (Helio G99), 2× Cortex-A76 @ 2.2 ГГц + 6× Cortex-A55 @ 2.0 ГГц
- **GPU:** ARM Mali-G57 MC2 (Panfrost)
- **RAM / Хранилище:** 8 ГиБ RAM, UFS 256 ГБ, microSD (MSDC1)
- **Дисплей:** 1080×2400 AMOLED, Ilitek ILI7835 (DSI command mode, 60 fps)
- **Тачскрин:** FocalTech FT5452 (`edt-ft5x06`)
- **Аудио:** MT6789 AFE + кодек PMIC MT6358/MT6366, усилитель нижнего динамика FS1559, верхний динамик (receiver), разъём гарнитуры ACCDET
- **Камеры:** S5KHM6SX (108 МП, C-PHY), HI1631Q (16 МП, D-PHY), GC02M1 (2 МП, D-PHY)
- **Связь:** MT6631 Wi-Fi / BT / FM / GNSS (внешние вендорские модули), NFC NXP PN557, модем LTE MT6789 MD1
- **Зарядка / Питание:** RT9471, HL7138 (charge pump/ADC), PMIC MT6358/MT6366 + FGADC
- **Сенсоры / Прочее:** SCP sensorhub (акселерометр `mxc4005`, магнитометр `mmc5603`, ALS/PS `stk33562`), вибромотор AW8622x, двойная вспышка OCP81375

## Ветка и загрузка
- **Ветка:** `x676b-7.4` (`7.4.0-x676b+`)
- **Ядро / DTB:** `arch/arm64/boot/Image`, `arch/arm64/boot/dts/mediatek/mt6789-infinix-x676b-linux.dtb`
- **Загрузчик:** [U-Boot](https://github.com/mnnoee/u-boot-mtk-g99)
- **Внешние модули связи:** [mt6789-connectivity](https://github.com/mnnoee/mt6789-connectivity) (вендорские модули MediaTek MT6631: `wlan_gen4m` / `wmt_drv`)
- **Нативный стек модема / VoLTE:** [x676b-modem-stack](https://github.com/mnnoee/x676b-modem-stack) (без Android: LTE-данные, SMS, CS-звонки, VoLTE HD Voice)
- **Фрагменты конфига для VoLTE IPsec:** `arch/arm64/configs/x676b_volte.config` (`=y`) и `x676b_volte_m.config` (`=m`)

## Что работает
- **Платформа:** загрузка через U-Boot, 8 ГиБ RAM, UFS (`sda/sdb/sdc`), rootfs на UFS `linux` (`/dev/sdc65`) и microSD (`mmcblk0p1`; `tranfs` под recovery-linux), USB-гаджет (RNDIS + ACM), SSH, RTC, watchdog, ramoops/pstore, `cpufreq` (`performance`/`powersave`/`schedutil`, 2.0/2.2 ГГц), `cpuidle` (`WFI`, `cpuoff_l`, `clusteroff_l`) с `systimer@10017000` (`mtk-clkevt`), чистый ребут (~46–51 с до U-Boot)
- **IOMMU:** `14016000.iommu` (`iommu_groups/0`: OVL, RDMA, VDEC `vcu-dma`, VENC, CAM)
- **Дисплей и GPU:** ILI7835 1080×2400 @ 60 fps (direct-link `OVL0→RDMA0→DSI0`, TE-пейсинг), подсветка, Mali-G57 MC2 через Panfrost (`EGL 1.5`, `OpenGL 3.1`, `OpenGL ES 3.1` Mesa 26.3.3)
- **Ввод и фидбек:** тач FT5452, кнопки PMIC/громкость/питание, вибромотор AW8622x (`vibrator`), **передняя** вспышка OCP81375 (`main:flash` / `LED1`)
- **Аудио:** нижний динамик (`Speaker`), верхний динамик (`Earpiece`, ограничен `-6 dB`), запись с микрофона (`arecord`), гарнитура (`mt6358-accdet`)
  - Порядок включения стерео:
    ```sh
    amixer -c 0 cset name="Ext_Speaker_Amp Switch" on
    amixer -c 0 cset name="LOL Mux" 2
    amixer -c 0 cset name="Lineout Volume" 10,10
    amixer -c 0 cset name="RCV Mux" "Dual Voice Playback"
    amixer -c 0 cset name="Handset Volume" 4
    ```
- **Декодирование видео (VDEC, `vcu-v4l2-out`→`vcu-v4l2-cap`):** прямые in-kernel backend'ы для H.264, HEVC, MPEG-2, VP8, VP9 (`ffmpeg *_v4l2m2m`; `/dev/video1`→`/dev/video2`, когда `/dev/video0` занят `x676b_cam`, иначе `/dev/video0`→`/dev/video1`)
- **Кодирование видео (VENC, `mtk_vcu_venc_v4l2`):** H.264 и HEVC Main 8-bit (`v4l2-compliance -s` 55/55 OK; `/dev/video3` при загруженном `x676b_cam`, иначе `/dev/video2`)
- **Камеры (только RAW-захват):** S5KHM6SX (`4000×3000`), HI1631Q (`2320×1744`), GC02M1 (`1600×1200`) через `x676b-cam` + `CAMSV2`
- **Термалка:** 21 зона (13 LVTS + 4 `pmic6366_*` + `hl7138` + `ap_ntc` + `ltepa_ntc` + `x676b-battery`)
- **Питание / Батарея:** единый `x676b-battery`, `rt9471`, `hl7138`, `x676b_fgadc`, `x676b_battery_algo`, NTC `BAT_TEMP`
- **SCP / Сенсоры:** `mtk_scp_tinysys` + `x676b-scp-accel` (`mxc4005`, `mmc5603`, `stk33562` ALS/PS)
- **Wi-Fi:** `wlan_gen4m` + `wmt_drv` + `mtk_btif_drv` + `vendor_syms` (скан 2.4/5 ГГц и подключение проверены)
- **Модем (MD1), SMS, CS-звонки и нативный VoLTE HD Voice:** `md1:4 READY` (фикс `GENPD_FLAG_NO_STAY_ON`), LTE-данные (`ccmni0` через `md1d at`, `ping 1.1.1.1` 3/3), отправка SMS (`AT+CMGS`, ASCII + кириллица UCS-2 PDU) и приём (`+CMT:` concat UCS-2), USSD (`AT+CUSD`), CS-звонки (полный дуплекс `8000 Hz, 2 ch`), а также **100% нативный VoLTE / IMS HD Voice** (`REGISTER`→`401`→ISIM AKA→`ip xfrm`→`200 OK`→`INVITE`/`200 OK`/`ACK`/`BYE` + `RTP/AMR-WB/16000`, `23.85 kbps`, значок `HD` на втором смартфоне). См. [x676b-modem-stack](https://github.com/mnnoee/x676b-modem-stack).
- **NFC (`nxp-nci-i2c`):** NXP PN557 (NCI 2.0, FW `12.41.16`), банковская карта (ISO14443-4) и **NTAG216 Type 2 Tag** (`CC=e1106d00`, 872 B, чтение UTF-8 `NDEF`) проверены end-to-end
- **Userspace:** Docker (`29.10.2`)

## Что не работает
- **ISP / Camera HAL:** нет ISP, 3A и аппаратного JPEG-конвейера (только RAW)
- **Mainline-драйверы беспроводной связи:** Wi-Fi, BT, FM и GNSS работают через внешние вендорские модули
- **Восстановление / перезапуск модема:** нет EE-дампа и перезапуска MD1 из Linux
- **Suspend-to-RAM (`s2idle` / `rtcwake -m mem`):** зависает при сне/пробуждении (не будится ни от RTC wakealarm, ни от кнопок, уходит в U-Boot)
- **Видеокодеки:** нет AV1, WMV, RV30, RV40, HEIF; VP9 с `tile_cols_log2 > 1` возвращает `-EINVAL`

## Что не проверено на `7.4`
- **Задняя вспышка (`ocp81375:aux:flash` / `LED2`):** не загорелась на `brightness=2` и `6` (`flash_fault` пуст)
- **VDEC bit-exact:** полная сверка MD5 с софтовым `ffmpeg`
- **Циклы зарядки:** активный `Charging`, автовыбор QC2.0 9 В / PE2.0 с переподключением кабеля
- **Запись NFC:** T2T `WRITE 0xA2` на NTAG216
- **Доработки VoLTE:** постоянный демон для входящих VoLTE-звонков (`re-REGISTER`), громкая связь с AEC
- **Bluetooth / FM / GNSS:** живые тесты на `7.4`
- **USB host / OTG:** внешняя периферия
- **SCP:** длительный стресс-тест стабильности

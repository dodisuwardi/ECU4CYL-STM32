# ECU4CYL-STM32

ECU standalone untuk mesin bensin 4 silinder (port injection) berbasis **STM32F407VET6** (board *Black F407VE*), firmware untuk **Arduino IDE + core STM32duino**. Semua hitungan integer/fixed-point.

> **Status:** prototipe. Firmware belum diuji compile/di mesin. Tabel VE dan advance bawaan hanya titik awal, bukan hasil tuning untuk mesin tertentu.

## Isi repository

| Folder | Isi |
|---|---|
| `firmware/ECU4CYL_STM32/` | Firmware ECU (sketch Arduino) |
| `tools/TriggerSim_36_1/` | Simulator sinyal crank 36-1 + cam untuk Arduino Uno/Nano (bare-metal) |
| `hardware/schematics/` | 6 lembar skematik per blok (PNG) |
| `hardware/make_schematics.py` | Skrip Python (schemdraw) pembuat skematik |

## Spesifikasi

| Item | Spesifikasi |
|---|---|
| Trigger | Crank 36-1 (VR lewat MAX9926 atau Hall), input cam disiapkan |
| Injeksi | Semi-sequential berpasangan (1&4, 2&3), injektor high-impedance ≥ 12 Ω |
| Ignition | Wasted spark 2 koil; koil ber-igniter (74AHCT125) atau koil polos (IGBT ISL9V3040) |
| Fuel | Speed-density, VE 16×16 (RPM × MAP), advance 16×16 |
| Koreksi | Warm-up, after-start, IAT, accel enrichment, dead-time vs aki, O2 narrowband closed-loop (opsional) |
| Proteksi | Rev limiter (fuel cut), overdwell per channel, IWDG 250 ms, deteksi sensor rusak + limp-home |
| Output lain | Relay pompa (prime 2 s), relay kipas, idle valve PWM, tacho, CEL |
| Tuning | Serial USB CDC 115200, konfigurasi disimpan di flash |

Scheduler injeksi/pengapian memakai **TIM2 32-bit** (1 tick = 1 µs, 4 channel output compare).

## Peta pin

| Fungsi | Pin | Fungsi | Pin |
|---|---|---|---|
| Crank | PE0 (EXTI0) | INJ A (1&4) | PD8 |
| Cam | PE1 | INJ B (2&3) | PD9 |
| MAP | PC0 | INJ 3 / 4 (cadangan) | PD10 / PD11 |
| TPS | PC1 | IGN A (1&4) | PD12 |
| CLT | PC2 | IGN B (2&3) | PD13 |
| IAT | PC3 | IGN 3 / 4 (cadangan) | PD14 / PD15 |
| O2 | PA4 | Fuel pump | PE7 |
| VBAT | PA5 | Fan | PE8 |
| CAN RX/TX | PB8 / PB9 | Idle valve (PWM) | PE5 |
| USB | PA11 / PA12 | Tacho / CEL | PE13 / PE14 |

## Build firmware

1. Arduino IDE → Board Manager → install **STM32 MCU based boards** (STMicroelectronics).
2. Tools:
   - Board: *Generic STM32F4 series*
   - Board part number: *Black F407VE*
   - USB support: *CDC (generic 'Serial' supersede U(S)ART)*
   - Optimize: *Faster (-O2)*
3. Buka `firmware/ECU4CYL_STM32/ECU4CYL_STM32.ino`, compile, upload (ST-Link atau DFU).

Bagian yang paling mungkin berbeda antar versi core: `HardwareTimer` TIM2 mode `TIMER_DISABLED`, `IWatchdog.set()`, dan fungsi `eeprom_buffered_*`.

## Perintah serial

| Perintah | Fungsi |
|---|---|
| `?` / `help` | Status / daftar perintah |
| `l` | Live data CSV 10 Hz on/off |
| `p` | Tampilkan semua parameter |
| `set <nama> <nilai>` | Ubah parameter (`reqfuel`, `trig`, `revlim`, `fixen`, `fixadv`, …) |
| `t1 <tabel> <idx> <nilai>` | Ubah tabel 1D (`wue`, `crankpw`, `dwell`, `dead`, …) |
| `ve <m> <r> <v>` / `adv <m> <r> <v>` | Ubah sel tabel 2D |
| `dump ve` / `dump adv` | Cetak tabel |
| `cal tpsmin` / `cal tpsmax` | Kalibrasi TPS |
| `test inja\|injb\|igna\|ignb [n]` | Uji output (mesin mati saja) |
| `save` / `load` / `def` | Simpan ke flash / muat / default |

## Kalibrasi awal

**reqfuel** (µs per semprotan pada VE 100 %, MAP 100 kPa, 20 °C; semi-sequential = setengah kebutuhan per siklus):

```
massa udara/silinder = (cc_silinder/1000) × 1.204 g/L
massa bensin         = massa udara / 14.7
flow injektor (g/s)  = (cc/menit × 0.74) / 60
reqfuel (µs)         = massa bensin / flow × 1e6 / 2
```

Contoh 1500 cc, injektor 250 cc/menit → `set reqfuel 4980`.

**Sudut trigger:** `set fixen 1`, `set fixadv 10`, hidupkan mesin, sorot timing light, ubah `set trig <n>` sampai tanda 10° BTDC, lalu `set fixen 0` dan `save`.

## Skematik

| Lembar | File |
|---|---|
| 1. Catu daya | [01_catu_daya.png](hardware/schematics/01_catu_daya.png) |
| 2. Input trigger | [02_input_trigger.png](hardware/schematics/02_input_trigger.png) |
| 3. Input analog | [03_input_analog.png](hardware/schematics/03_input_analog.png) |
| 4. Driver low-side | [04_driver_lowside.png](hardware/schematics/04_driver_lowside.png) |
| 5. Ignition | [05_ignition.png](hardware/schematics/05_ignition.png) |
| 6. Board MCU, tacho, CAN | [06_mcu_tacho_can.png](hardware/schematics/06_mcu_tacho_can.png) |

Belum dipastikan: nilai Rin/Cd dan pin mode MAX9926, serta nomor pin fisik MAX9926, VNLD5090-E dan TJA1051T/3. Ambil dari datasheet sebelum layout PCB.

Membuat ulang gambar:

```
pip install schemdraw matplotlib
python3 hardware/make_schematics.py hardware/schematics
```

## Uji bertahap

1. Catu saja (tanpa board MCU): cek 5 V, 5V_SENSOR, 3V3A, reverse polarity.
2. Upload firmware, cek pembacaan sensor dengan `?`.
3. Uji output dengan lampu 12 V sebagai beban dummy (`test inja` dst.).
4. Simulator `TriggerSim_36_1` ke input CRANK_HALL: cek sinkron, RPM, dan sinyal IGN/INJ di logic analyzer.
5. Di mesin tanpa bensin (relay pompa dicabut): cek RPM dan percikan.
6. Kunci timing, isi `reqfuel`, start pertama dengan APAR siap, tuning VE memakai wideband.

## Keselamatan

Selalu siapkan pemutus pompa bensin dan APAR saat uji. Tuning di jalan raya berbahaya. Penggantian ECU bisa memengaruhi kelaikan uji emisi kendaraan.

# tes_rfid_rc522 (ESP32-C3)

Projek uji baca kartu/tag RFID **RC522** menggunakan library `MFRC522` (`1.4.12`) pada **ESP32-C3** (USB native `/dev/ttyACM0`, `MAC 70:af:09:21:6e:68`).

## Wiring RC522 ↔ ESP32-C3

> **PENTING:** Hubungkan **`VCC` RC522 ke `3,3 V`** (JANGAN ke `5 V`!).

| Pin RC522 | GPIO ESP32-C3 |
| --- | --- |
| `RST` | `10` |
| `MISO` | `5` |
| `MOSI` | `6` |
| `SCK` | `4` |
| `SDA` / `NSS` | `7` |
| `3.3V` | `3V3` |
| `GND` | `GND` |
| `IRQ` | *(tidak dipakai)* |

Kelima pin tersebut tepat cocok dengan default SPI pada varian `esp32c3` (`SCK=4, MISO=5, MOSI=6, SS=7`) dan `RST=10`, tidak menyentuh pin strapping (`2, 8, 9`) maupun USB native (`18, 19`).

## Kompilasi, Upload, dan Monitor

```bash
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/tes_rfid_rc522
arduino-cli upload -p /dev/ttyACM0 /home/fioren/fioren-lfs/Projects/Arduino/tes_rfid_rc522
arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200
```

## Perintah Serial Monitor

| Perintah | Fungsi |
| --- | --- |
| `v` | Cek ulang `VersionReg` (`0x91`/`0x92`/`0x88` = OK, `0x00`/`0xFF` = wiring/daya bermasalah) |
| `r` | Inisialisasi / reset ulang modul RC522 |
| `t` | Jalankan self-test RC522 lalu init ulang |
| `c` | Toggle mode `SEKALI PER TAP` / `TERUS-MENERUS` |
| `h` | Tampilkan bantuan |

## Troubleshooting Singkat

- **`VersionReg: 0x00` atau `0xFF`**: periksa sambungan `SCK/MISO/MOSI/NSS/RST`, solderan header modul RC522, dan pastikan tegangan di pin `3.3V` RC522 stabil.
- **Serial Monitor kosong**: pastikan `sketch.yaml` memakai `CDCOnBoot=cdc` karena board menggunakan USB-Serial/JTAG native (`/dev/ttyACM0`).

# Sistem Robot Pengantar Barang (2 Board: ESP32-C3 RFID ↔ ESP32-S3 RC + Lengan 4-DOF)

Repositori ini berisi sketch uji satuan (`tes_*`) dan sistem terintegrasi **2 board** (`robot_*`). Panduan lengkap perakitan, skema daya, dan langkah uji bertahap ada di [**PANDUAN_RAKIT.md**](PANDUAN_RAKIT.md).

| Folder | Board | Fungsi |
| --- | --- | --- |
| `robot_rfid_c3/` | `ESP32-C3` (`esp32:esp32:esp32c3:CDCOnBoot=cdc`) | Reader **RC522** → kirim perintah `LOKER 1`/`2` via **ESP-NOW** |
| `robot_rc_s3/` | `ESP32-S3` (`esp32:esp32:esp32s3:CDCOnBoot=cdc`) | **All-in-one:** Mobil **4WD** (`1× TB6612FNG`) + **TCRT5000 5ch + CLP** + **Lengan 4-DOF** (2× servo `360°` + 2× servo `180°`) |
| `tes_jalan/` | `ESP32-S3` | Uji manual motor TB6612FNG via Serial |
| `tes_lengan_4dof/` | `ESP32 klasik` | Uji manual 4 servo via Serial |
| `tes_rfid_rc522/` | `ESP32-C3` | Uji baca UID RC522 via Serial |

## Peta Arena & Alur Kerja (Masuk Cabang Sampai Loker → Mundur BASE)

![Alur Benar: Ambil di BASE, Taruh di Loker, Mundur ke BASE](docs/preview_map_alur_benar.jpg)

```text
LOKER 2 - - - |
              |
LOKER 1 - - - |
              |
            BASE
```

1. **Tap kartu RFID** di `ESP32-C3` (`LOKER 1` / `LOKER 2`) → kirim `MSG_CMD_GO_LOCKER` ke `ESP32-S3` (`ESP-NOW`).
2. **Di `BASE`:** preset di `ESP32-S3` (`p`) — **L1 `→0` → L1 `→180` → `[L1 PWM OFF]` → Capit buka (`150`, `100 ms`→`90`) → Base `90°→160°` → `[Base PWM OFF]` → Capit nutup (`30`, `140 ms`→`90`) → Base `160°→90°` → `[Base PWM OFF]`**.
3. **Antar sampai depan `LOKER`:** maju ikut garis `|` (`S1..S5`) → belok kiri lengkung `90°` → maju masuk cabang `- - -` sampai depan `LOKER` (`BRANCH_DRIVE_MS` atau bumper `CLP`).
4. **Di depan `LOKER`:** preset yang sama (`d`) — **L1 `→0` → L1 `→180` → `[L1 PWM OFF]` → Capit buka (`150`, `100 ms`→`90`) → Base `90°→160°` → `[Base PWM OFF]` → Capit nutup (`30`, `140 ms`→`90`) → Base `160°→90°` → `[Base PWM OFF]`**.
5. **Pulang ke `BASE` *(tanpa muter `360°`)*:** mundur keluar cabang → *reverse turn* `90°` → mundur lurus di jalur `|` kembali ke `BASE`.

## Diagram Alur Sistem & Gerakan Lengan 4-DOF

![Alur Sistem dan 5 Langkah Gerakan Lengan 4-DOF](docs/preview_alur_lengan_4dof.jpg)

<details>
<summary>Arsip perbandingan awal (Opsi A vs Opsi B — sudah diganti dengan alur masuk cabang di atas)</summary>

![Perbandingan Awal Opsi A vs Opsi B](docs/preview_opsi_a_vs_b_lama.jpg)

</details>

## Pinout Lengkap (0 Bentrok!)

### Board 1 — `robot_rfid_c3` (`ESP32-C3` + `RC522`, wajib `VCC = 3.3V`)
`RST = 10` · `MISO = 5` · `MOSI = 6` · `SCK = 4` · `NSS = 7`

### Board 2 — `robot_rc_s3` (`ESP32-S3` All-in-One)
- **TB6612FNG:** `PWMA = 38`, `AIN1 = 40`, `AIN2 = 10`, `PWMB = 17`, `BIN1 = 12`, `BIN2 = 13`, `STBY = 14`
- **TCRT5000 + CLP:** `S1 = 4`, `S2 = 5`, `S3 = 6`, `S4 = 7`, `S5 = 15`, `CLP = 16`
- **Lengan 4-DOF** *(memakai 4 channel LEDC 50 Hz terpisah dari 2 channel motor 20 kHz — total 6/8 ch & 2/4 timer)*:
  - **Base (`180°`):** `GPIO 1`
  - **Shoulder / Lengan 1 (`360°`):** `GPIO 2` — `0` = naik, **`90` = STOP (titik 0)**, `180` = turun *(hard limit `2000 ms` → otomatis kembali ke **`90`**)*
  - **Elbow / Lengan 2 (`180°`):** `GPIO 47`
  - **Gripper / Capit (`360°`):** `GPIO 48` — `0` = nutup, **`90` = STOP (titik 0)**, `180` = buka *(durasi awal `800 ms` → otomatis kembali ke **`90`**, hard cap `2000 ms`)* *(catatan: pada beberapa DevKitC-1, `GPIO 48` ikut terhubung ke RGB LED onboard)*

> **Daya:** Motor TB6612FNG dan 4 servo lengan wajib memakai supply eksternal yang memadai dengan **GND disatukan ke GND ESP32-S3**. `RC522` di `ESP32-C3` wajib **`3.3V`**.

## Kompilasi & Perintah Uji

```bash
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/robot_rfid_c3
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/robot_rc_s3
```

- **`robot_rfid_c3`:** `1`/`2` tes kirim tanpa kartu · `x` E-STOP · `v`/`r` cek/reset RC522 · `m` cetak MAC.
- **`robot_rc_s3`:** `1`/`2` tes misi penuh · `p`/`d` tes lengan **AMBIL**/**TARUH** · `i`/`k` L1 turun/naik (`2s`→`90`) · `o`/`c` capit buka/nutup · `f`/`m` L2 lipat/mentok · `r`/`l` monitor/polaritas TCRT5000 · `g` toggle skip lengan · `u` relax PWM · `x`/Spasi E-STOP.

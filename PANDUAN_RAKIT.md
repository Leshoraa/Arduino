# Panduan Rakit & Wiring (2 Board: ESP32-C3 RFID + ESP32-S3 RC & Lengan 4-DOF)

Panduan langkah demi langkah merakit sistem robot pengantar barang sesuai pinout kode di [`robot_rfid_c3/robot_rfid_c3.ino`](robot_rfid_c3/robot_rfid_c3.ino) dan [`robot_rc_s3/robot_rc_s3.ino`](robot_rc_s3/robot_rc_s3.ino).

![Alur Benar: Ambil di BASE, Taruh di Loker, Mundur ke BASE](docs/preview_map_alur_benar.jpg)

---

## 1. Daftar Komponen

| Jumlah | Komponen | Catatan |
| --- | --- | --- |
| 1 | **ESP32-C3** (mis. SuperMini) | Node reader RFID (USB native `/dev/ttyACM0`) |
| 1 | **RFID RC522** + 2 kartu/tag | Wajib suplai **`3.3V`** (jangan `5V`) |
| 1 | **ESP32-S3** DevKit | Controller utama: RC + TCRT5000 + Lengan 4-DOF |
| 1 | **Driver motor TB6612FNG** | 2 kanal (`A` = kiri, `B` = kanan) |
| 4 | **Motor DC + roda** (sasis 4WD) | 2 motor kiri paralel ke kanal `A`, 2 motor kanan paralel ke kanal `B` |
| 1 | **Sensor garis TCRT5000 5-channel + CLP** | Dipasang di bumper depan |
| 2 | **Servo `360°`** *(continuous rotation)* | Lengan 1 & Capit |
| 2 | **Servo `180°`** *(posisi standar)* | Lengan 2 & Base |
| 1 | **Baterai** (mis. 2S Li-Ion / LiPo `7.4V` ≥ `2A` discharge) | Sesuaikan tegangan dengan rating motor (TB6612FNG maks. rekomendasi `13.5V`) |
| 1 | **Step-down / Buck Converter `5V` (min. `3–5A`)** | Khusus suplai **4 servo lengan** *(opsional ke `5V/VIN` ESP32-S3)* |
| 1 | **Saklar utama** + kabel tebal secukupnya | Untuk jalur baterai `VM` & rel servo |
| 1 | **Kapasitor `470–1000 µF / 16V`** *(opsional, disarankan)* | Dipasang paralel di rel `5V–GND` servo untuk meredam drop tegangan |

---

## 2. Skema Jalur Daya & Common GND *(Paling Penting!)*

> **Jangan** ambil daya motor atau 4 servo langsung dari pin `3V3` / USB laptop `ESP32-S3`. Arus puncak motor + servo akan membuat tegangan drop, servo terasa berat/lemah, dan `ESP32-S3` bisa reset sendiri (*brownout*).

```mermaid
flowchart LR
    BAT["Baterai 7.4V (2S)"] --> SW["Saklar Utama"]
    SW --> VM["TB6612FNG: VM (daya motor)"]
    SW --> BUCK["Buck Converter 5V (3-5A)"]
    BUCK --> SERVO["Rel VCC 4 Servo Lengan (+ kapasitor 470-1000uF)"]
    BUCK --> VIN["ESP32-S3: 5V / VIN (atau via USB saat debug)"]
    S3_3V["ESP32-S3: 3V3"] --> TB_VCC["TB6612FNG: VCC (logika 3.3V)"]
    S3_3V --> IR_VCC["TCRT5000: VCC (3.3V)*"]
    BAT -. "GND" .- GND["COMMON GND (semua GND WAJIB disatukan!)"]
    VM -. "GND" .- GND
    BUCK -. "GND" .- GND
    SERVO -. "GND" .- GND
    VIN -. "GND" .- GND
```

*\*Jika modul `TCRT5000` kamu hanya bekerja baik di `5V`, gunakan pembagi tegangan (*voltage divider*, mis. `10kΩ` + `20kΩ`) di setiap kabel sinyal `S1..S5` dan `CLP` sebelum masuk ke GPIO `ESP32-S3`, karena pin GPIO `ESP32-S3` tidak tahan `5V`.*

---

## 3. Wiring Board 1 — `ESP32-C3` + `RC522` (`robot_rfid_c3`)

> **PERINGATAN:** Hubungkan **`VCC` RC522 ke `3V3`**, **bukan `5V`**.

| Pin RC522 | Pin `ESP32-C3` |
| --- | --- |
| `RST` | `GPIO 10` |
| `MISO` | `GPIO 5` |
| `MOSI` | `GPIO 6` |
| `SCK` | `GPIO 4` |
| `SDA` / `NSS` | `GPIO 7` |
| `3.3V` | `3V3` |
| `GND` | `GND` |
| `IRQ` | *(kosong / tidak dipakai)* |

---

## 4. Wiring Board 2 — `ESP32-S3` All-in-One (`robot_rc_s3`)

Total **17 GPIO terpakai**, semuanya unik dan tidak bentrok dengan USB native (`GPIO 19/20`), flash/PSRAM (`26–37`), strapping (`0, 3, 45, 46`), maupun UART0 (`43, 44`). *(Catatan: `GPIO 38` dan `GPIO 48` pada sebagian DevKitC-1 ikut terhubung ke RGB LED onboard; pada varian WROOM-2/Octal tertentu, `GPIO 47/48` mungkin berada di domain `1.8V`.)*

### A. Driver Motor `TB6612FNG` ↔ `ESP32-S3`

| Pin `TB6612FNG` | Koneksi |
| --- | --- |
| `PWMA` | `GPIO 38` *(pada sebagian clone `ESP32-S3`, LED RGB board bisa ikut berkedip — normal)* |
| `AIN1` | `GPIO 40` |
| `AIN2` | `GPIO 10` |
| `PWMB` | `GPIO 17` |
| `BIN1` | `GPIO 12` |
| `BIN2` | `GPIO 13` |
| `STBY` | `GPIO 14` |
| `VCC` *(logika)* | `3V3` `ESP32-S3` |
| `VM` *(motor)* | `+` Baterai (via saklar utama) |
| `GND` | Common `GND` |
| `AO1`, `AO2` | **2 motor sisi KIRI** dihubungkan **paralel** *(pastikan arah putar depan & belakang sama!)* |
| `BO1`, `BO2` | **2 motor sisi KANAN** dihubungkan **paralel** *(pastikan arah putar depan & belakang sama!)* |

> **Cek paralel 4 roda:** Saat menyambung 2 motor kiri ke `AO1/AO2`, pastikan kedua roda kiri sama-sama berputar maju (bukan saling melawan). Jika salah satu berputar terbalik, cukup **tukar kabel `+`/`-` motor itu saja**.

### B. Sensor Garis `TCRT5000` 5-Channel + `CLP` ↔ `ESP32-S3`

| Pin `TCRT5000` | Pin `ESP32-S3` | Posisi Fisik |
| --- | --- | --- |
| `S1` | `GPIO 4` | Paling kiri |
| `S2` | `GPIO 5` | Kiri tengah |
| `S3` | `GPIO 6` | Tengah |
| `S4` | `GPIO 7` | Kanan tengah |
| `S5` | `GPIO 15` | Paling kanan |
| `CLP` | `GPIO 16` | Bumper depan *(opsional stop presisi di loker)* |
| `VCC` | `3V3` *(lihat catatan di atas jika `5V`)* | — |
| `GND` | Common `GND` | — |

### C. Lengan Robot 4-DOF ↔ `ESP32-S3`

| Sendi | Tipe Servo | Kabel Sinyal (Oranye/Kuning) | Kabel Daya (Merah/Coklat) |
| --- | --- | --- | --- |
| **Base** | **`180°`** *(posisi)* | **`GPIO 1`** | Buck `5V` + Common `GND` |
| **Shoulder / Lengan 1** | **`360°`** (`0`=naik, **`90`=STOP**, `180`=turun) | **`GPIO 2`** | Buck `5V` + Common `GND` |
| **Elbow / Lengan 2** | **`180°`** *(posisi)* | **`GPIO 47`** | Buck `5V` + Common `GND` |
| **Gripper / Capit** | **`360°`** (`0`=nutup, **`90`=STOP**, `180`=buka) | **`GPIO 48`** | Buck `5V` + Common `GND` |

---

## 5. Pemasangan Mekanik & Pembuatan Arena

1. **Sasis & Lengan:**
   - Pasang **lengan 4-DOF di bagian depan** sasis menghadap lurus ke depan (sesuai arah masuk ke rak `LOKER`).
   - Pastikan **baut poros lengan tidak terlalu kencang** agar servo tidak seret/keberatan saat start.
   - Rapikan kabel servo agar tidak tertarik atau menyangkut di sekitar roda/poros putar.
2. **Sensor `TCRT5000`:**
   - Pasang bar `S1..S5` di **bagian depan** sasis menghadap lantai dengan jarak **±`1 – 1,5 cm`** dari permukaan.
   - Putar potensiometer trim pada modul `TCRT5000` sampai LED indikator berubah tegas antara lantai terang dan lakban hitam.
   - Jika memakai `CLP` untuk berhenti otomatis di depan loker, posisikan sensor/bumper `CLP` menghadap depan, lalu ubah `branchStopOnClp = true` di `robot_rc_s3.ino`.
3. **Arena (`BASE`, `LOKER 1`, `LOKER 2`):**
   - Gunakan **lakban hitam** (lebar ±`1,8 – 2,5 cm`) di lantai terang/tidak mengilap.
   - Buat sudut cabang `- - -` ke `LOKER 1` dan `LOKER 2` **sedikit melengkung** (radius halus) agar ban 4WD tidak seret saat belok `90°` maupun saat mundur.
   - Pastikan jarak `BASE` ke `LOKER 1` dan ruang di depan loker cukup untuk lengan turun/menjulur (`L1` + `L2`) dan membuka capit.

---

## 6. Urutan Upload & Uji Bertahap *(Jangan Langsung Jalan Penuh!)*

### Langkah 1 — Upload kedua board
```bash
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/robot_rfid_c3
arduino-cli upload -p /dev/ttyACM0 /home/fioren/fioren-lfs/Projects/Arduino/robot_rfid_c3

arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/robot_rc_s3
arduino-cli upload -p /dev/ttyACM0 /home/fioren/fioren-lfs/Projects/Arduino/robot_rc_s3
```
*(Sesuaikan port `/dev/ttyACM0` / `/dev/ttyACM1` saat kedua board tercolok bersamaan.)*

### Langkah 2 — Cek `RC522` & Catat UID + MAC Address
- Buka Serial Monitor `robot_rfid_c3` (`115200` baud): pastikan `VersionReg` terbaca **`0x91` / `0x92` / `0x88`** (bukan `0x00`/`0xFF`).
- Tap kartu `LOKER 1` dan `LOKER 2`, salin array `{0x.., ...}` yang tercetak ke `UID_LOKER_1` dan `UID_LOKER_2` di `robot_rfid_c3.ino`.
- Catat `MAC S3 ini` yang tercetak saat boot `robot_rc_s3`. Default sudah broadcast (`FF:FF:FF:FF:FF:FF`) sehingga langsung terhubung saat uji; setelah lancar, disarankan isi ke `RC_MAC_ADDR` di `robot_rfid_c3.ino` supaya unicast dan ada `[TX-ACK]`.

### Langkah 3 — Uji Arah Motor *(Angkat Roda!)*
- Pastikan kedua roda kiri dan kanan sama-sama berputar maju saat misi dimulai.
- Jika terbalik/tertukar, sesuaikan `invertA`, `invertB`, atau `swapLeftRight` di bagian atas `robot_rc_s3.ino` (atau cek cepat pakai `tes_jalan`).

### Langkah 4 — Uji Sensor `TCRT5000`
- Di Serial Monitor `robot_rc_s3`, tekan **`r`** untuk live monitor `S1..S5` dan `CLP`.
- Geser robot di atas lakban hitam: nilai sensor yang berada di atas garis hitam harus terbaca **`1`**. Jika terbalik (`0`), tekan **`l`** lalu ubah default `lineActiveLow` di kode.

### Langkah 5 — Uji Lengan 4-DOF *(Perhatian: Servo `360°`)*
- Uji di Serial Monitor `robot_rc_s3`:
  - **`i`** → Lengan 1 turun (`180`, maks. `2 detik` → otomatis kembali ke **`90`**).
  - **`k`** → Lengan 1 naik (`0`, maks. `2 detik` → otomatis kembali ke **`90`**).
  - **`o`** / **`c`** → Capit buka (`180` → `90`) / nutup (`0` → `90`).
  - **`f`** / **`m`** → Lengan 2 lipat / mentok.
  - **`p`** / **`d`** → Sekuens penuh **AMBIL** (`BASE`) / **TARUH** (`LOKER`).
  - **`x` / Spasi** → E-STOP (motor rem & servo `360°` dipaksa ke **`90`**).
  - **`u`** → Matikan PWM semua servo (*relax*).
- Jika pada nilai **`90`** servo `360°` masih merayap pelan, geser `L1_STOP_VAL` / `CAPIT_STOP_VAL` (`88..93`) atau aktifkan `RELAX_360_AFTER_STOP = true`.

### Langkah 6 — Kalibrasi Lintasan Tanpa Lengan, Lalu Uji Penuh
- Di Serial `robot_rc_s3`, tekan **`g`** (*skip arm motion*), lalu tekan **`1`** (uji `LOKER 1`) dan **`2`** (uji `LOKER 2`).
- Setel konstanta berikut hingga masuk cabang pas di depan loker dan mundur pas kembali ke `BASE`:
  - `BRANCH_TURN_LEFT_MS` & `BRANCH_REV_TURN_MS` *(sudut belok `90°`)*
  - `BRANCH_DRIVE_MS` *(jarak masuk cabang ke depan loker)*
  - `revTrimLeft` / `revTrimRight` *(koreksi agar mundur tetap lurus)*
  - `REV_TIME_SCALE` *(mis. `1.05f` jika mundur kurang sampai `BASE`)*
- Tekan **`g`** lagi untuk mengaktifkan lengan, lalu **tap kartu RFID asli di `ESP32-C3`** untuk uji penuh!

---

## 7. Troubleshooting Cepat

| Gejala | Penyebab Paling Mungkin | Solusi |
| --- | --- | --- |
| `VersionReg: 0x00` atau `0xFF` | Kabel SPI `RC522` longgar/tertukar atau daya kurang | Cek `RST=10, MISO=5, MOSI=6, SCK=4, NSS=7`, solderan header, dan pastikan `VCC = 3.3V` |
| Servo `1` terasa berat / harus dibantu tarik | Arus `5V` drop, baut terlalu kencang, atau kabel nyangkut | Pakai buck `5V 3–5A` + common `GND`, longgarkan baut poros sedikit, cek beban |
| `ESP32-S3` restart saat motor/servo mulai jalan | Brownout tegangan | Pisahkan rel daya motor & servo dari `3V3`, pasang kapasitor `470–1000 µF` |
| Servo `360°` terus berputar saat diam | Titik netral servo sedikit geser dari `90` | Geser `L1_STOP_VAL` / `CAPIT_STOP_VAL` (±1..3) atau set `RELAX_360_AFTER_STOP = true` |
| Robot tidak sampai depan loker / miring saat mundur | Durasi cabang belum pas atau selisih motor kiri-kanan | Sesuaikan `BRANCH_DRIVE_MS`, `revTrimLeft`/`revTrimRight`, `REV_TIME_SCALE` |
| Perintah `ESP-NOW` tidak sampai | Beda `WIFI_CHANNEL`, `PKT_VERSION`, atau jarak/sumber daya | Pastikan kedua sketch versi terbaru (`WIFI_CHANNEL = 1`, `PKT_VERSION = 3`) & cek Serial `MAC` |

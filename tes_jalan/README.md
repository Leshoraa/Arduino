# tes_jalan (ESP32-S3 + TB6612FNG)

Projek tes motor berlatensi sangat rendah lewat USB Serial (tanpa overhead Wi-Fi/HTTP web).

## Pinout TB6612FNG

| Sinyal | GPIO ESP32-S3 | Catatan |
| --- | --- | --- |
| `PWMA` | `38` | Pada sebagian clone ESP32-S3-DevKitC-1 juga terhubung ke RGB LED bawaan |
| `AIN1` | `40` | Arah Motor A |
| `AIN2` | `10` | Arah Motor A |
| `PWMB` | `17` | PWM Motor B |
| `BIN1` | `12` | Arah Motor B |
| `BIN2` | `13` | Arah Motor B |
| `STBY` | `14` | Ditahan `LOW` saat boot agar motor tidak menyentak |

PWM memakai `20 kHz` 8-bit (`0..255`) — sunyi (di atas frekuensi dengar manusia) dan masih jauh di bawah batas 100 kHz TB6612FNG.

## Isi Projek

- `tes_jalan.ino` — kontrol TB6612FNG non-blocking, deadman `550 ms` (bisa di-toggle ke `LATCH`), short brake/coast, ramp anti-brownout `32 ms` (bisa di-toggle ke instan `0 ms`), dan kalibrasi arah motor langsung dari keyboard.
- `kontrol_serial.py` — kontroler terminal instan (Python stdlib saja, tanpa install library) agar tombol langsung terkirim tanpa menekan Enter.
- `sketch.yaml` — `default_fqbn: esp32:esp32:esp32s3:CDCOnBoot=cdc`.

## Kompilasi, Upload, dan Jalankan

```bash
# Kompilasi
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/tes_jalan

# Upload ke ESP32-S3
arduino-cli upload -p /dev/ttyACM0 /home/fioren/fioren-lfs/Projects/Arduino/tes_jalan

# Jalankan kontrol instan (direkomendasikan — tanpa Enter)
python3 /home/fioren/fioren-lfs/Projects/Arduino/tes_jalan/kontrol_serial.py /dev/ttyACM0
```

Atau pakai Serial Monitor biasa (`115200` baud). Di Serial Monitor biasa (berbasis Enter), tekan `m` + Enter jika ingin mode `LATCH` (jalan terus sampai kirim `x` + Enter).

## Kontrol Keyboard

| Tombol | Fungsi |
| --- | --- |
| `W` / `Panah Atas` | Maju |
| `S` / `Panah Bawah` | Mundur |
| `A` / `Panah Kiri` | Putar kiri (pivot) |
| `D` / `Panah Kanan` | Putar kanan (pivot) |
| `Q` / `E` | Belok maju kiri / kanan halus |
| `Z` / `C` | Belok mundur kiri / kanan halus |
| `Spasi` / `X` / `0` | **STOP instan** |
| `1`..`9` | Preset kecepatan (`80`..`255`) |
| `+` / `-` | Naik / turun kecepatan `15` |
| `I` / `O` | Balik polaritas Motor A / Motor B |
| `T` | Tukar sisi Kiri <-> Kanan (A/B) |
| `M` | Toggle `AUTO-STOP (550ms)` / `LATCH` |
| `B` | Toggle `BRAKE` (short brake) / `COAST` (STBY off) |
| `R` | Toggle `RAMP (32ms)` / `INSTANT (0ms)` |
| `H` / `?` | Cetak bantuan & status |

Setelah arah benar lewat `I` / `O` / `T`, salin nilai `invA`, `invB`, dan `swapLR` ke variabel `invertA`, `invertB`, dan `swapLeftRight` di bagian atas `tes_jalan.ino`.

## Jika Nanti Ingin Wireless yang Tetap Cepat

Web HTTP lambat karena handshake TCP/request berulang. Jika sudah siap wireless setelah tes motor selesai, opsi berlatensi rendah adalah **ESP-NOW** (~1–3 ms antar ESP32), **WebSocket** (satu koneksi persisten), atau **BLE gamepad**.

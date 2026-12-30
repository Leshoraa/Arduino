# tes_lengan_4dof (ESP32)

Projek uji reaksi dan kalibrasi lengan robot **4-DOF** satu per satu lewat USB Serial (tanpa perlu install library `ESP32Servo` — memakai LEDC hardware `50 Hz`, `14-bit` bawaan core `esp32:esp32` `4.0.0`).

## Pinout ESP32

Pin default di [tes_lengan_4dof.ino](tes_lengan_4dof.ino):

| Servo | Sendi | GPIO ESP32 |
| --- | --- | --- |
| `S1` | Base | `18` |
| `S2` | Shoulder | `19` |
| `S3` | Elbow | `22` |
| `S4` | Gripper (Capit) | `21` |

> **Daya Servo:** Gunakan power supply **5 V eksternal** (cukup arus untuk 4 servo) dengan **GND disatukan ke GND ESP32**. Jangan ambil daya 4 servo langsung dari pin 3.3 V / USB ESP32.

`sketch.yaml` memakai `default_fqbn: esp32:esp32:esp32` (ESP32 Dev Module) untuk upload lewat **CH340 / `/dev/ttyUSB0`**.

## Kompilasi, Upload, dan Jalankan

```bash
arduino-cli compile /home/fioren/fioren-lfs/Projects/Arduino/tes_lengan_4dof
arduino-cli upload -p /dev/ttyUSB0 /home/fioren/fioren-lfs/Projects/Arduino/tes_lengan_4dof
python3 /home/fioren/fioren-lfs/Projects/Arduino/tes_lengan_4dof/kontrol_serial.py /dev/ttyUSB0
```

Saat boot, **semua servo mulai dalam kondisi OFF (`duty = 0`)** agar tidak langsung menyentak ke `90°`. Servo baru aktif saat kamu memilih nomor servo dan mulai menekan tambah/kurang (atau `C` / `T`).

## Kontrol Keyboard

| Tombol | Fungsi |
| --- | --- |
| `W` / `S` | **S1 (GPIO 18)** tambah / kurang |
| `A` / `D` | **S2 (GPIO 19)** tambah / kurang |
| `I` / `K` (atau `↑` / `↓`) | **S3 (GPIO 22)** tambah / kurang |
| `Q` / `E` (atau `←` / `→`) | **S4 Capit / Gripper (GPIO 21)** kurang / tambah |
| `V` | Toggle `STEP` (per ketuk) / `JOG` paralel (ketuk `W`/`S`, `A`/`D`, `Q`/`E` sekali agar jalan bersamaan) |
| `Z` | Stop semua `JOG`/tes (tahan posisi, PWM tetap ON) |
| `,` / `.` (`<` / `>`) | Perkecil / perbesar step (`1, 2, 5, 10, 15, 20, 30°`, default `10°`) |
| `1` / `2` / `3` / `4` | Pilih servo aktif untuk `+`/`-`, `C`, `T`, `[`, `]`, `R`, `U` |
| `+` / `-` | Tambah / kurang servo aktif |
| `C` | Ke tengah `90°` (servo aktif) |
| `T` | Tes ayun halus `±10°` lalu kembali (servo aktif) |
| `[` / `]` | Simpan batas `MIN` / `MAX` pada sudut saat ini |
| `R` | Reset batas servo aktif ke `0..180°` |
| `U` | Relax / matikan PWM servo aktif (`duty = 0`) |
| `Spasi` / `X` | Relax / matikan PWM **semua** servo |
| `P` | Cetak tabel status & snippet array C++ siap salin |
| `H` / `?` | Bantuan |

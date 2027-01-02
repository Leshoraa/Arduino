#!/usr/bin/env python3
"""Kontroler terminal instan (zero-dependency) untuk tes_lengan_4dof ESP32.

Setiap tombol dikirim langsung tanpa menekan Enter.
Catatan: saat keluar (Ctrl+C / Ctrl+D), skrip mengirim 'z' (HOLD) untuk
menghentikan gerak JOG/sweep sambil mempertahankan torsi tahan PWM agar lengan
tidak langsung jatuh. Tekan Spasi/X dulu jika ingin relax (PWM OFF).
"""

import glob
import os
import select
import sys
import termios
import tty


def find_port() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    if os.path.exists("/dev/ttyACM0"):
        return "/dev/ttyACM0"
    candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))
    if candidates:
        return candidates[0]
    sys.stderr.write("Error: port serial tidak ditemukan. Contoh: python3 kontrol_serial.py /dev/ttyACM0\n")
    sys.exit(1)


def configure_serial(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)


def write_all(fd: int, data: bytes, timeout_s: float = 0.25) -> None:
    view = memoryview(data)
    written = 0
    while written < len(view):
        try:
            n = os.write(fd, view[written:])
        except BlockingIOError:
            _, writable, _ = select.select([], [fd], [], timeout_s)
            if not writable:
                raise TimeoutError("serial write timed out")
            continue
        if n <= 0:
            raise OSError("serial write returned 0")
        written += n


def main() -> None:
    port = find_port()
    try:
        ser_fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    except OSError as exc:
        sys.stderr.write(f"Gagal membuka {port}: {exc}\n")
        sys.exit(1)

    stdin_fd = sys.stdin.fileno()
    old_tty = None
    if os.isatty(stdin_fd):
        old_tty = termios.tcgetattr(stdin_fd)

    try:
        configure_serial(ser_fd)
        if old_tty is not None:
            tty.setcbreak(stdin_fd)

        print(f"Terhubung ke {port} (mode instan, tanpa Enter).")
        print("W/S=pin18(+/-) | A/D=pin19(+/-) | Q/E=capit pin21(-/+) | I/K/↑↓=pin22(+/-)")
        print("V=step/jog paralel | Z=hold | ,/.=step | 1-4+C/T/[/]/R/U | Spasi/X=relax semua")
        print("Keluar: Ctrl+C atau Ctrl+D.\n")

        try:
            write_all(ser_fd, b"h")
        except (OSError, TimeoutError):
            sys.stderr.write("[Terputus] Gagal menulis perintah awal.\n")
            return

        while True:
            readable, _, _ = select.select([stdin_fd, ser_fd], [], [], 0.1)

            if stdin_fd in readable:
                data = os.read(stdin_fd, 32)
                if not data or b"\x03" in data or b"\x04" in data:
                    break
                try:
                    write_all(ser_fd, data)
                except (OSError, TimeoutError):
                    sys.stderr.write("\n[Terputus] Gagal mengirim ke perangkat serial.\n")
                    break

            if ser_fd in readable:
                try:
                    resp = os.read(ser_fd, 1024)
                except BlockingIOError:
                    continue
                except OSError:
                    sys.stderr.write("\n[Terputus] Koneksi serial hilang.\n")
                    break
                if not resp:
                    sys.stderr.write("\n[Terputus] Perangkat serial dilepas (EOF).\n")
                    break
                sys.stdout.buffer.write(resp)
                sys.stdout.buffer.flush()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            # Stop any active JOG/sweep while keeping holding torque enabled.
            write_all(ser_fd, b"z")
        except (OSError, TimeoutError):
            pass
        if old_tty is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)
        os.close(ser_fd)
        print("\n[Keluar] Gerak JOG/tes dihentikan (HOLD); PWM tahan tetap ON.")


if __name__ == "__main__":
    main()

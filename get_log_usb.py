#!/usr/bin/env python3
"""Lay file Blackbox (.csv) tu QuadX_FC qua cong USB UART (115200 baud) kem kiem tra CRC32."""

import argparse
import base64
import csv
import os
import struct
import sys
import time
import zlib

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("Thieu thu vien pyserial. Cai dat bang: pip install pyserial")
    print("Hoac khong can cai Python: chay web_monitor/start_web_monitor.bat roi dung Chrome/Edge -> USB UART!")
    sys.exit(1)

HDR_FMT = "<I4H3I10f"
SMP_FMT = "<I2iH20hHh11H4B"
HDR_SIZE = struct.calcsize(HDR_FMT)
SMP_SIZE = struct.calcsize(SMP_FMT)
MAGIC = 0x33584251  # "QBX3"

CSV_COLS = [
    "t_ms", "loop_us", "roll_deg", "pitch_deg", "yaw_deg", "tgt_roll_deg", "tgt_pitch_deg",
    "gx_dps", "gy_dps", "gz_dps", "ax_g", "ay_g", "az_g", "pid_r", "pid_p", "pid_y", "tpa",
    "mag_hdg_deg", "mag_x_ut", "mag_y_ut", "mag_z_ut",
    "baro_alt_m", "baro_vel_ms", "baro_hpa", "baro_temp_c",
    "gps_lat", "gps_lon", "gps_spd_kmh", "gps_sats",
    "rc_r", "rc_p", "rc_thr", "rc_y", "ch5", "ch6",
    "esc_fl", "esc_fr", "esc_bl", "esc_br",
    "rx_ok", "mpu_ok", "mag_ok", "baro_ok", "gps_fix", "mix_sat", "failsafe",
]


def pick_port(cli_port):
    if cli_port:
        return cli_port
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        raise RuntimeError("Khong tim thay cong COM nao! Kiem tra cap USB va dong Arduino Serial Monitor.")
    usb_ports = [
        p for p in ports
        if any(k in (p.description or "").upper() for k in ("CH340", "CP210", "USB", "UART", "JTAG", "SERIAL"))
        and p.device.upper() != "COM1"
    ]
    cands = usb_ports or ports
    if len(cands) == 1:
        print(f"Tu dong chon: {cands[0].device} ({cands[0].description})")
        return cands[0].device
    print("Cac cong COM:")
    for idx, p in enumerate(cands, 1):
        print(f"  {idx}. {p.device} - {p.description}")
    raw = input("Chon so thu tu hoac ten COM (vd COM5): ").strip()
    if raw.isdigit() and 1 <= int(raw) <= len(cands):
        return cands[int(raw) - 1].device
    return raw


def fetch_list(ser):
    ser.reset_input_buffer()
    ser.write(b"\nlogs\n")
    ser.flush()
    lines = []
    t_end = time.monotonic() + 2.5
    seen = False
    while time.monotonic() < t_end:
        raw = ser.readline()
        if raw:
            ln = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            lines.append(ln)
            if "BLACKBOX LOGS" in ln:
                seen = True
                t_end = time.monotonic() + 1.0
            elif seen and "get_log_usb" in ln:
                break
        elif seen:
            t_end = min(t_end, time.monotonic() + 0.3)
    return lines


def download_b64(ser, target_id, out_dir):
    cmd = f"logb64 {target_id}\n".encode("ascii") if target_id else b"logb64\n"
    ser.reset_input_buffer()
    ser.write(cmd)
    ser.flush()

    csv_name = ""
    total_bytes = 0
    chunks = []
    started = False
    exp_crc = None
    t_last = time.monotonic()

    while True:
        raw = ser.readline()
        if not raw:
            if time.monotonic() - t_last > (12.0 if started else 4.0):
                raise TimeoutError("Het thoi gian cho du lieu tu ESP32-S3!")
            continue
        t_last = time.monotonic()
        ln = raw.decode("utf-8", errors="replace").strip()
        if not ln:
            continue
        if not started:
            if ln.startswith("#LOG_B64_BEGIN "):
                parts = ln.split()
                csv_name = os.path.basename(parts[1])
                total_bytes = int(parts[2])
                started = True
                print(f"Dang tai {csv_name} ({total_bytes / 1024:.1f} KB nhi phan)...")
            elif "[LOG]" in ln:
                raise RuntimeError(ln)
        else:
            if ln.startswith("#LOG_B64_END "):
                exp_crc = int(ln.split()[1], 16)
                break
            chunks.append(ln)
            if len(chunks) % 100 == 0:
                print(".", end="", flush=True)

    print()
    raw_bin = base64.b64decode("".join(chunks))
    if len(raw_bin) != total_bytes:
        raise ValueError(f"Thieu du lieu: {len(raw_bin)} / {total_bytes} bytes")
    act_crc = zlib.crc32(raw_bin) & 0xFFFFFFFF
    if exp_crc is None or act_crc != exp_crc:
        raise ValueError(f"Loi CRC32: nhan {act_crc:08X} != {exp_crc:08X}")

    hdr = struct.unpack(HDR_FMT, raw_bin[:HDR_SIZE])
    magic, ver, smp_sz, smp_hz, hflags, count, dur_ms, fid, *pids = hdr
    if magic != MAGIC or smp_sz != SMP_SIZE:
        raise ValueError("Sai dinh dang header Blackbox QBX3!")

    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, csv_name)
    if os.path.exists(out_path):
        stem, ext = os.path.splitext(csv_name)
        out_path = os.path.join(out_dir, f"{stem}_{int(time.time())}{ext}")

    with open(out_path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CSV_COLS)
        for i in range(count):
            off = HDR_SIZE + i * SMP_SIZE
            if off + SMP_SIZE > len(raw_bin):
                break
            s = struct.unpack(SMP_FMT, raw_bin[off:off + SMP_SIZE])
            t_us = s[0]
            lat, lon = s[1] * 1e-7, s[2] * 1e-7
            loop_us = s[3]
            r, p, y, tr, tp = [v * 0.01 for v in s[4:9]]
            gx, gy, gz = [v * 0.1 for v in s[9:12]]
            ax, ay, az = [v * 0.001 for v in s[12:15]]
            pr, pp, py_ = [v * 0.1 for v in s[15:18]]
            mhdg, mx, my, mz = [v * 0.1 for v in s[18:22]]
            balt, bvel = s[22] * 0.01, s[23] * 0.01
            bhpa, btmp, gspd = s[24] * 0.1, s[25] * 0.1, s[26] * 0.1
            rc = s[27:33]
            esc = s[33:37]
            tpa = s[37] * 0.01
            gsat = s[38]
            flg = s[39]
            w.writerow([
                f"{t_us * 0.001:.2f}", loop_us,
                f"{r:.2f}", f"{p:.2f}", f"{y:.2f}", f"{tr:.2f}", f"{tp:.2f}",
                f"{gx:.1f}", f"{gy:.1f}", f"{gz:.1f}",
                f"{ax:.3f}", f"{ay:.3f}", f"{az:.3f}",
                f"{pr:.1f}", f"{pp:.1f}", f"{py_:.1f}", f"{tpa:.2f}",
                f"{mhdg:.1f}", f"{mx:.1f}", f"{my:.1f}", f"{mz:.1f}",
                f"{balt:.2f}", f"{bvel:.2f}", f"{bhpa:.1f}", f"{btmp:.1f}",
                f"{lat:.7f}", f"{lon:.7f}", f"{gspd:.1f}", gsat,
                *rc, *esc,
                flg & 1, (flg >> 1) & 1, (flg >> 2) & 1, (flg >> 3) & 1,
                (flg >> 4) & 1, (flg >> 5) & 1, (flg >> 6) & 3,
            ])

    print(f"Thanh cong! Chuyen #{fid:04d} ({dur_ms / 1000:.1f}s @ {smp_hz}Hz, {count} mau)")
    print(f"Da luu CSV tai: {out_path}")
    return out_path


def main():
    ap = argparse.ArgumentParser(description="Tai Blackbox CSV tu QuadX_FC qua USB UART")
    ap.add_argument("--port", help="Cong COM (vd COM5)")
    ap.add_argument("--id", default="", help="ID chuyen bay hoac 'ram' (bo trong = moi nhat)")
    ap.add_argument("--out", default=os.path.join(os.path.dirname(__file__), "flight_logs"), help="Thu muc luu CSV")
    args = ap.parse_args()

    port = pick_port(args.port)
    with serial.Serial(port, 115200, timeout=0.3) as ser:
        time.sleep(1.5)
        for ln in fetch_list(ser):
            if ln.strip():
                print(ln)
        target = args.id
        if not target and sys.stdin.isatty():
            target = input("\nNhap ID can tai (VD: 1 hoac ram, Enter = moi nhat): ").strip()
        download_b64(ser, target, args.out)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\n[LOI] {exc}")
        sys.exit(1)

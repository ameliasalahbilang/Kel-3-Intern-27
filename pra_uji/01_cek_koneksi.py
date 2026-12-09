"""Latihan 1: hubungkan Python ke kapal dan tampilkan telemetri.

Script ini tidak mengubah mode, tidak arm, dan tidak menggerakkan kapal.
Pengaturan: ALAMAT dan DURASI_CEK di config.py
"""

import time

import config
from kapal import jalankan


def misi(kapal):
    kapal.minta_telemetri()
    selesai = time.monotonic() + config.DURASI_CEK
    while time.monotonic() < selesai:
        gps = kapal.baca("GPS_RAW_INT", 2)
        pos = kapal.baca("GLOBAL_POSITION_INT", 2)
        hud = kapal.baca("VFR_HUD", 2)
        bat = kapal.baca("SYS_STATUS", 2)
        if not (gps and pos and hud and bat):
            print("Telemetri belum lengkap ...")
            continue
        print(
            f"{kapal.mode:8s} {'ARMED' if kapal.armed else 'DISARMED':8s} "
            f"fix={gps.fix_type} sat={gps.satellites_visible:2d} "
            f"lat={pos.lat / 1e7:.6f} lon={pos.lon / 1e7:.6f} "
            f"laju={hud.groundspeed:.1f} m/s arah={hud.heading:3d} "
            f"baterai={bat.voltage_battery / 1000:.1f} V"
        )
        kapal.baca(timeout=0.5)


jalankan(misi)

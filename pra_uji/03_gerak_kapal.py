"""Latihan 3: gerakkan kapal dengan perintah kecepatan di mode GUIDED.

Kapal terus bergerak mengulang DAFTAR_GERAK sampai dihentikan dengan Ctrl+C.

Pengaturan: DAFTAR_GERAK di config.py
"""

import config
import time
from kapal import cek_batas, jalankan
from kapal import KapalError, cek_batas, jalankan


def misi(kapal):
    # Periksa semua gerakan sebelum arm.
    for maju, belok, _ in config.DAFTAR_GERAK:
        cek_batas(maju, belok)
    # Tanpa durasi positif, loop di bawah berputar tanpa pernah memantau kapal.
    if not any(durasi > 0 for _, _, durasi in config.DAFTAR_GERAK):
        raise KapalError("DAFTAR_GERAK harus punya gerakan dengan durasi > 0.")

    kapal.minta_telemetri()
    kapal.set_mode("GUIDED")
    kapal.pastikan_armed()  # lewati arm kalau kapal sudah ARMED
    print("Kapal terus bergerak. Tekan Ctrl+C untuk berhenti.")
    # Ctrl+C ditangani jalankan(): kapal di-HOLD lalu disarm.
    while True:
        for maju, belok, durasi in config.DAFTAR_GERAK:
            # kapal.gerak(maju, belok, durasi)
            kapal.gerak(maju, belok, durasi)

# def misi(kapal):
#     # Contoh: maju 1.0 m/s, geser 0.0 m/s
#     vx, vy = -1.0, 0.0
#     cek_batas(vx)

#     kapal.minta_telemetri()
#     kapal.set_mode("GUIDED")
#     kapal.pastikan_armed()
#     print("Kapal bergerak dengan kirim_gerak_v2. Tekan Ctrl+C untuk berhenti.")

#     while True:
#         kapal._pastikan_guided()         # pastikan masih GUIDED & ARMED
#         kapal.kirim_gerak_v2(vx, vy)     # kirim perintah kecepatan (vx, vy)
#         hud = kapal.baca("VFR_HUD", 0.2) # jeda ~0.2s (5 Hz) sambil update heartbeat
#         if hud:
#             print(f"  laju {hud.groundspeed:4.1f} m/s  arah {hud.heading:3d}")


jalankan(misi, bergerak=True)

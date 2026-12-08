"""Latihan 2: baca dan ubah parameter kecepatan di flight controller.

Pengaturan: UBAH_PARAMETER di config.py. Kalau kosong, script hanya membaca.
"""

import math

import config
from kapal import KapalError, jalankan

PARAMETER = {
    "CRUISE_SPEED": "laju acuan (m/s)",
    "CRUISE_THROTTLE": "throttle untuk mencapai CRUISE_SPEED (%)",
    "WP_SPEED": "laju menuju waypoint (m/s)",
    "ATC_SPEED_P": "gain P pengendali laju",
    "ATC_SPEED_I": "gain I pengendali laju",
    "ATC_ACCEL_MAX": "percepatan maksimum (m/s/s)",
    "MOT_THR_MAX": "throttle maksimum (%)",
    "MOT_SLEWRATE": "laju perubahan throttle (%/detik)",
}


def periksa(nama, nilai):
    if nama not in PARAMETER:
        raise KapalError(f"{nama} tidak dikenal. Pilihan: {', '.join(PARAMETER)}")
    if not isinstance(nilai, (int, float)) or not math.isfinite(nilai) or nilai < 0:
        raise KapalError(f"Nilai {nama} harus angka dan tidak boleh negatif.")


def misi(kapal):
    # Periksa semuanya dulu supaya tidak ada perubahan yang setengah jalan.
    for nama, nilai in config.UBAH_PARAMETER.items():
        periksa(nama, nilai)
    if config.UBAH_PARAMETER and kapal.armed:
        raise KapalError("Disarm dulu sebelum mengubah parameter.")

    for nama, nilai in config.UBAH_PARAMETER.items():
        lama = kapal.baca_param(nama)
        baru = kapal.tulis_param(nama, nilai)
        print(f"DIUBAH {nama}: {lama:g} -> {baru:g}")

    print("\nParameter saat ini:")
    for nama, arti in PARAMETER.items():
        print(f"  {nama:16s} {kapal.baca_param(nama):8g}  {arti}")


jalankan(misi)

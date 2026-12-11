"""Validasi nilai config.py sebelum misi visual dijalankan."""

import config
from kapal import KapalError, cek_batas


def validasi_config():
    """Munculkan KapalError bila ada nilai config yang tidak masuk akal."""
    if config.MODEL_KENDARAAN not in ("katamaran", "ackermann"):
        raise KapalError(
            "MODEL_KENDARAAN harus 'katamaran' atau 'ackermann'."
        )
    cek_batas(config.LAJU_KEJAR, config.LAJU_PUTAR)
    cek_batas(0.0, -config.LAJU_PUTAR)
    cek_batas(0.0, -config.LAJU_PUTAR_CARI_BLACK)
    cek_batas(0.0, -config.LAJU_PUTAR_MISI_2)
    if config.LAJU_KEJAR < 0 or config.LAJU_PUTAR <= 0:
        raise KapalError("LAJU_KEJAR harus >= 0 dan LAJU_PUTAR harus > 0.")
    if config.LAJU_PUTAR_CARI_BLACK <= 0:
        raise KapalError("LAJU_PUTAR_CARI_BLACK harus lebih besar dari 0.")
    if config.LAJU_PUTAR_MISI_2 <= 0:
        raise KapalError("LAJU_PUTAR_MISI_2 harus lebih besar dari 0.")
    if config.LAJU_CARI_BLUE <= 0:
        raise KapalError("LAJU_CARI_BLUE harus lebih besar dari 0.")
    if config.MODEL_KENDARAAN == "ackermann":
        if not 0 < config.LAJU_KOREKSI_ACKERMANN <= config.LAJU_KEJAR:
            raise KapalError(
                "LAJU_KOREKSI_ACKERMANN harus lebih besar dari 0 dan "
                "tidak boleh melebihi LAJU_KEJAR."
            )
        cek_batas(config.LAJU_KOREKSI_ACKERMANN, config.LAJU_PUTAR)
        cek_batas(
            config.LAJU_KOREKSI_ACKERMANN,
            -config.LAJU_PUTAR_CARI_BLACK,
        )
        cek_batas(
            config.LAJU_KOREKSI_ACKERMANN,
            -config.LAJU_PUTAR_MISI_2,
        )
    if config.SUDUT_BELOK_KIRI <= 0:
        raise KapalError("SUDUT_BELOK_KIRI harus lebih besar dari 0.")
    if not 0 <= config.PENGURANGAN_KECEPATAN_BELOK <= 1:
        raise KapalError(
            "PENGURANGAN_KECEPATAN_BELOK harus di antara 0 dan 1."
        )
    if not 0 <= config.PENGURANGAN_KECEPATAN_DEKAT <= 1:
        raise KapalError(
            "PENGURANGAN_KECEPATAN_DEKAT harus di antara 0 dan 1."
        )
    if not 0 < config.BATAS_TENGAH_KAMERA < 0.5:
        raise KapalError("BATAS_TENGAH_KAMERA harus di antara 0 dan 0.5.")
    if not 0 < config.TOLERANSI_TEPI_BUOY < 0.5:
        raise KapalError("TOLERANSI_TEPI_BUOY harus di antara 0 dan 0.5.")
    if not 0 < config.BATAS_SELISIH_Y_BUOY < 0.5:
        raise KapalError("BATAS_SELISIH_Y_BUOY harus di antara 0 dan 0.5.")
    if not 0.5 < config.POSISI_GARIS_HORIZONTAL < 1:
        raise KapalError(
            "POSISI_GARIS_HORIZONTAL harus di antara 0.5 dan 1."
        )
    if not 0 < config.TOLERANSI_BOLA_HITAM_GARIS < 0.5:
        raise KapalError(
            "TOLERANSI_BOLA_HITAM_GARIS harus di antara 0 dan 0.5."
        )
    if not 0 < config.POSISI_GARIS_VERTIKAL_BOLA_HITAM < 0.5:
        raise KapalError(
            "POSISI_GARIS_VERTIKAL_BOLA_HITAM harus di antara 0 dan 0.5."
        )
    if config.DURASI_KONTROL <= 0:
        raise KapalError("DURASI_KONTROL harus lebih besar dari 0.")
    if config.BATAS_UMUR_DETEKSI <= 0:
        raise KapalError("BATAS_UMUR_DETEKSI harus lebih besar dari 0.")
    if not 0.0 <= config.CONFIDENCE_YOLO <= 1.0:
        raise KapalError("CONFIDENCE_YOLO harus di antara 0 dan 1.")
    if not config.RASIO_BUKA_AMAN_GATE > 0:
        raise KapalError("RASIO_BUKA_AMAN_GATE harus lebih besar dari 0.")
    if not 0.0 < config.AMBANG_LUAS_BOLA_BIRU <= 1.0:
        raise KapalError(
            "AMBANG_LUAS_BOLA_BIRU harus di atas 0 dan paling besar 1."
        )
    if min(
        config.DURASI_TUNGGU_BLACK,
        config.DURASI_CARI_BLUE,
        config.DURASI_DEKATI_BLUE,
        config.DURASI_GATE_HILANG,
    ) <= 0:
        raise KapalError("Batas waktu tahap gate/blackB/blueB harus lebih besar dari 0.")
    if config.MAKS_FOTO_BOXY < 0:
        raise KapalError("MAKS_FOTO_BOXY tidak boleh kurang dari 0.")
    if config.DURASI_MAJU_BUTA_GATE <= 0:
        raise KapalError("DURASI_MAJU_BUTA_GATE harus lebih besar dari 0.")
    if config.BATAS_WAKTU_GATE <= 0:
        raise KapalError("BATAS_WAKTU_GATE harus lebih besar dari 0.")
    if not config.RASIO_UKURAN_BUOY_PASANGAN >= 1.0:
        raise KapalError("RASIO_UKURAN_BUOY_PASANGAN harus >= 1.")
    if not 0 < config.TOLERANSI_LACAK_GATE < 0.5:
        raise KapalError("TOLERANSI_LACAK_GATE harus di antara 0 dan 0.5.")

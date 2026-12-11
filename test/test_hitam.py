from types import SimpleNamespace

import config
from misi.bola_hitam import BolaHitam, black_di_area_target
from misi.dasar import Hasil


class FakeCoordinates:
    def __init__(self, values):
        self.values = values

    def tolist(self):
        return self.values


class FakeBox:
    def __init__(self, class_id, coordinates):
        self.cls = [class_id]
        self.xyxy = [FakeCoordinates(coordinates)]


def pengamatan_black(tengah_x, tengah_y):
    hasil = SimpleNamespace(
        boxes=[
            FakeBox(
                0,
                [
                    tengah_x - 5,
                    tengah_y - 5,
                    tengah_x + 5,
                    tengah_y + 5,
                ],
            )
        ],
        names={0: config.KELAS_BOLA_HITAM},
    )
    return SimpleNamespace(hasil=hasil, lebar=640, tinggi=480)


def fase_black():
    fase = BolaHitam()
    fase.mulai(0.0)
    return fase


def test_black_di_kanan_garis_dikoreksi_ke_kanan_dengan_belok_proporsional():
    fase = fase_black()
    pengamatan = pengamatan_black(320, 384)

    hasil = fase.langkah(pengamatan, 1.0)

    assert hasil.maju == config.LAJU_KOREKSI_ACKERMANN * 0.76
    assert hasil.belok == config.LAJU_PUTAR_MISI_2 * 0.4
    assert fase.nama == BolaHitam.TUNGGU


def test_black_di_kiri_garis_tetapi_di_luar_rentang_horizontal_maju_pelan():
    fase = fase_black()
    pengamatan = pengamatan_black(
        640 * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM,
        240,
    )

    hasil = fase.langkah(pengamatan, 1.0)

    assert hasil == Hasil(config.LAJU_KOREKSI_ACKERMANN, 0.0)
    assert fase.nama == BolaHitam.TUNGGU


def test_black_masuk_kedua_garis_memulai_belok_kiri():
    fase = fase_black()
    pengamatan = pengamatan_black(
        640 * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM,
        480 * config.POSISI_GARIS_HORIZONTAL,
    )

    hasil = fase.langkah(pengamatan, 1.0)

    assert black_di_area_target(
        pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
    )
    assert fase.nama == BolaHitam.BELOK
    assert hasil == Hasil(
        config.LAJU_KOREKSI_ACKERMANN
        * (1.0 - config.PENGURANGAN_KECEPATAN_BELOK),
        -config.LAJU_PUTAR_MISI_2,
    )


def test_tanpa_black_kapal_melanjutkan_scan_ke_kiri():
    fase = fase_black()
    pengamatan = SimpleNamespace(
        hasil=SimpleNamespace(boxes=[], names={}),
        lebar=640,
        tinggi=480,
    )

    hasil = fase.langkah(pengamatan, 1.0)

    assert hasil == Hasil(
        config.LAJU_KOREKSI_ACKERMANN
        * (
            1.0
            - config.PENGURANGAN_KECEPATAN_BELOK
            * config.LAJU_PUTAR_CARI_BLACK
            / config.LAJU_PUTAR_MISI_2
        ),
        -config.LAJU_PUTAR_CARI_BLACK,
    )
    assert abs(hasil.belok) < abs(-config.LAJU_PUTAR_MISI_2)


def test_tanpa_pengamatan_kapal_berhenti_dan_tidak_scan():
    fase = fase_black()

    hasil = fase.langkah(None, 1.0)

    assert hasil == Hasil(0.0, 0.0)

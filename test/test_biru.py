from types import SimpleNamespace

import config
from misi.biru import Biru
from misi.dasar import Hasil


class FakeCoordinates:
    def __init__(self, values):
        self.values = values

    def tolist(self):
        return self.values


class FakeBox:
    cls = [3]

    def __init__(self, coordinates):
        self.xyxy = [FakeCoordinates(coordinates)]


def pengamatan_biru(tengah_x_norm, atas_y_norm, bawah_y_norm):
    tengah_x = tengah_x_norm * 640
    hasil = SimpleNamespace(
        boxes=[
            FakeBox(
                [
                    tengah_x - 10,
                    atas_y_norm * 480,
                    tengah_x + 10,
                    bawah_y_norm * 480,
                ]
            )
        ],
        names={3: config.KELAS_BOLA_BIRU},
    )
    return SimpleNamespace(
        hasil=hasil,
        lebar=640,
        tinggi=480,
    )


def fase_biru_dekati():
    fase = Biru()
    fase.mulai(0.0)
    fase.langkah(pengamatan_biru(0.5, 0.1, 0.2), 0.0)
    assert fase.nama == Biru.DEKATI
    return fase


def test_blue_di_samping_tetap_dikoreksi_meski_menyentuh_garis_henti():
    fase = fase_biru_dekati()
    pengamatan = pengamatan_biru(
        0.8,
        config.POSISI_GARIS_HORIZONTAL - 0.05,
        config.POSISI_GARIS_HORIZONTAL + 0.05,
    )

    hasil = fase.langkah(pengamatan, 1.0)

    assert hasil.selesai is False
    assert hasil.maju == 0.0
    assert hasil.belok > 0.0


def test_blue_di_tengah_berjalan_lurus_sampai_menyentuh_garis_henti():
    fase = fase_biru_dekati()

    hasil = fase.langkah(
        pengamatan_biru(
            0.5,
            config.POSISI_GARIS_HORIZONTAL - 0.05,
            config.POSISI_GARIS_HORIZONTAL + 0.05,
        ),
        1.0,
    )

    assert hasil == Hasil(0.0, 0.0, selesai=True)


def test_blue_di_tengah_sebelum_garis_henti_maju_lurus():
    fase = fase_biru_dekati()

    hasil = fase.langkah(pengamatan_biru(0.5, 0.6, 0.7), 1.0)

    assert hasil == Hasil(config.LAJU_CARI_BLUE, 0.0)
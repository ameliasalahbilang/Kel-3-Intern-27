from types import SimpleNamespace

import pytest

import config
from kapal import KapalError
from misi.biru import perintah_ke_bola_biru
from misi.bola_hitam import BolaHitam, perintah_belok_kiri
from misi.gate import perintah_dari_pasangan
from misi.validasi import validasi_config


class FakeCoordinates:
    def __init__(self, values):
        self.values = values

    def tolist(self):
        return self.values


class FakeBlackBox:
    cls = [0]

    def __init__(self):
        self.xyxy = [FakeCoordinates([59.0, 379.0, 69.0, 389.0])]


def test_gate_memperlambat_laju_saat_objek_dekat_dan_mengatur_belok():
    pasangan_jauh = {
        "tengah_x": 450.0,
        "hijau": (400.0, 200.0),
        "merah": (500.0, 200.0),
        "lebar_bola": 40.0,
        "koridor_aman": True,
    }
    pasangan_dekat = {
        **pasangan_jauh,
        "lebar_bola": 240.0,
    }

    maju_jauh, belok_jauh = perintah_dari_pasangan(pasangan_jauh, 640)
    maju_dekat, belok_dekat = perintah_dari_pasangan(pasangan_dekat, 640)

    assert 0 < belok_jauh < config.LAJU_PUTAR
    assert belok_dekat == belok_jauh
    assert maju_dekat < maju_jauh
    assert maju_dekat >= config.LAJU_KOREKSI_ACKERMANN


def test_bola_biru_mengurangi_laju_untuk_koreksi_besar_dan_target_dekat():
    tengah_jauh = {
        "tengah_x_norm": 0.5,
        "luas_norm": 0.01,
    }
    samping_jauh = {
        **tengah_jauh,
        "tengah_x_norm": 0.8,
    }
    tengah_dekat = {
        **tengah_jauh,
        "luas_norm": config.AMBANG_LUAS_BOLA_BIRU,
    }

    maju_tengah, belok_tengah = perintah_ke_bola_biru(tengah_jauh)
    maju_samping, belok_samping = perintah_ke_bola_biru(samping_jauh)
    maju_dekat, _ = perintah_ke_bola_biru(tengah_dekat)

    assert belok_tengah == 0.0
    assert belok_samping > 0.0
    assert maju_samping < maju_tengah
    assert maju_dekat < maju_tengah


def test_laju_belok_kiri_dapat_diturunkan_seiring_sudut_target_mendekat():
    laju_maju_penuh, belok_penuh = perintah_belok_kiri()
    laju_maju_lambat, belok_lambat = perintah_belok_kiri(
        config.LAJU_PUTAR_MISI_2 / 2
    )

    assert belok_lambat == belok_penuh / 2
    assert laju_maju_lambat > laju_maju_penuh


def test_fase_belok_kiri_menyelesaikan_sudut_dengan_laju_putar_adaptif():
    fase = BolaHitam()
    fase.mulai(0.0)
    pengamatan = SimpleNamespace(
        hasil=SimpleNamespace(
            boxes=[FakeBlackBox()],
            names={0: config.KELAS_BOLA_HITAM},
        ),
        lebar=640,
        tinggi=480,
    )
    hasil = fase.langkah(pengamatan, 0.0)
    laju_perintah = [abs(hasil.belok)]

    for langkah in range(1, 200):
        hasil = fase.langkah(None, langkah * config.DURASI_KONTROL)
        laju_perintah.append(abs(hasil.belok))
        if hasil.selesai:
            break

    assert hasil.selesai
    assert fase._sudut_belok >= config.SUDUT_BELOK_KIRI
    assert max(laju_perintah) <= config.LAJU_PUTAR_MISI_2
    assert min(laju_perintah[1:-1]) < max(laju_perintah)


def test_config_menolak_ambang_luas_bola_biru_nol(monkeypatch):
    monkeypatch.setattr(config, "AMBANG_LUAS_BOLA_BIRU", 0.0)

    with pytest.raises(KapalError, match="AMBANG_LUAS_BOLA_BIRU"):
        validasi_config()

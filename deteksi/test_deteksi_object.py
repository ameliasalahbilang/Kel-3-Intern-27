"""Tes logika misi visual. Jalankan dari root repository:  python -m pytest

Tidak butuh kamera, YOLO, maupun kapal: semua memakai hasil deteksi buatan.
"""

import sys
import time
from pathlib import Path
from types import SimpleNamespace

import pytest  # noqa: F401  (fixture monkeypatch)

import config
import misi_utama
from deteksi.visi import Pengamatan
from kapal import KapalError
from misi import biru, bola_hitam, foto, gate
from misi.biru import Biru
from misi.bola_hitam import BolaHitam
from misi.dasar import Hasil, Urutan
from misi.gate import Gate
from misi.foto import PotretBoxY
from misi.validasi import validasi_config

LEBAR, TINGGI = 640, 480


# ------------------------------------------------------------------ data palsu
class FakeCoordinates:
    def __init__(self, values):
        self.values = values

    def tolist(self):
        return self.values


class FakeBox:
    def __init__(self, kelas, koordinat):
        self.cls = [kelas]
        self.xyxy = [FakeCoordinates(koordinat)]


def hasil_deteksi(*boxes):
    return SimpleNamespace(
        boxes=boxes,
        names={0: "greenB", 1: "redB", 2: "blackB", 3: "blueB", 4: "BoxY"},
    )


def pengamatan(*boxes, nomor=1, waktu=0.0):
    return Pengamatan(
        nomor_frame=nomor,
        waktu=waktu,
        frame=object(),
        plot=None,
        hasil=hasil_deteksi(*boxes),
        lebar=LEBAR,
        tinggi=TINGGI,
    )


def box_biru(tengah_x_norm, atas_y_norm, bawah_y_norm):
    cx = tengah_x_norm * LEBAR
    return FakeBox(3, [cx - 10, atas_y_norm * TINGGI, cx + 10, bawah_y_norm * TINGGI])


BOX_BLACK_DI_RADAR = FakeBox(2, [100, 440, 120, 460])
BOX_BOXY = FakeBox(4, [300, 100, 340, 140])


def biru_tahap_dekati(mulai=0.0):
    """Biru yang sudah berpindah ke tahap DEKATI_BLUE pada waktu `mulai`."""
    fase = Biru()
    fase.mulai(mulai)
    fase.langkah(pengamatan(box_biru(0.5, 0.1, 0.2)), mulai)
    assert fase.nama == "DEKATI_BLUE"
    return fase


DT = 0.25  # pecahan biner, supaya penjumlahan waktu di tes persis


def buoy_gate(cx, cy=300, lebar=40, jarak=160):
    """Buoy hijau (kiri) dan merah (kanan) berpusat di (cx, cy); celahnya aman."""
    def kotak(kelas, x):
        return FakeBox(kelas, [x - lebar / 2, cy - lebar / 2, x + lebar / 2, cy + lebar / 2])

    return [kotak(0, cx - jarak / 2), kotak(1, cx + jarak / 2)]


def buoy_gate_bertingkat(cy_hijau, cy_merah):
    return [
        FakeBox(0, [200, cy_hijau - 20, 240, cy_hijau + 20]),
        FakeBox(1, [400, cy_merah - 20, 440, cy_merah + 20]),
    ]


class Jalan:
    """Menjalankan satu fase tick demi tick (selang DT) dan mencatat hasilnya."""

    def __init__(self, fase, t=0.0):
        self.fase = fase
        self.t = t
        self.fase.mulai(t)
        self.riwayat = []

    def tick(self, *boxes, basi=False):
        self.t += DT
        pengamatan_ = None if basi else pengamatan(*boxes, nomor=len(self.riwayat) + 1)
        hasil = self.fase.langkah(pengamatan_, self.t)
        self.riwayat.append(hasil)
        return hasil

    def sampai(self, syarat, *boxes, maks=200, basi=False):
        """Tick terus (dengan `boxes` yang sama) sampai syarat() benar; kembalikan jumlah tick."""
        for n in range(1, maks + 1):
            self.tick(*boxes, basi=basi)
            if syarat():
                return n
        raise AssertionError("syarat tidak terpenuhi dalam batas tick")


def gate_terkunci(**kw):
    """Jalan yang sudah mengunci gate di tengah frame dan sempat maju."""
    j = Jalan(Gate(**kw))
    j.tick(*buoy_gate(320))
    assert j.fase.tahap == Gate.MENDEKATI
    return j


def sampai_lewat(j):
    """Lanjutkan dari gate_terkunci() sampai gate dihitung dan tahap LEWAT dimulai."""
    return j.sampai(lambda: j.fase.tahap == Gate.LEWAT)


# ------------------------------------------------------------- gate: pasangan
def test_satu_buoy_tidak_membentuk_gate():
    hasil = hasil_deteksi(FakeBox(0, [100, 100, 140, 140]))

    pasangan = gate.pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is None
    assert gate.perintah_dari_pasangan(pasangan, 640) == (0.0, 0.0)


def test_dua_buoy_warna_sama_tidak_membentuk_gate():
    hasil = hasil_deteksi(
        FakeBox(0, [100, 100, 140, 140]),
        FakeBox(0, [250, 100, 290, 140]),
    )

    assert gate.pasangan_terdekat_tengah(hasil, 640, 480) is None


def test_gate_dengan_celah_terlalu_sempit_tidak_menyuruh_maju():
    hasil = hasil_deteksi(
        FakeBox(0, [200, 100, 260, 160]),
        FakeBox(1, [280, 100, 340, 160]),
    )

    pasangan = gate.pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is not None
    assert pasangan["koridor_aman"] is False
    assert gate.perintah_dari_pasangan(pasangan, 640) == (0.0, 0.0)


def test_gate_merah_hijau_dengan_celah_aman_bisa_dilewati():
    hasil = hasil_deteksi(
        FakeBox(0, [220, 100, 260, 140]),
        FakeBox(1, [380, 100, 420, 140]),
    )

    pasangan = gate.pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is not None
    assert pasangan["koridor_aman"] is True
    assert gate.perintah_dari_pasangan(pasangan, 640) == (config.LAJU_KEJAR, 0.0)


def test_gate_aman_terlihat_dipakai_sebagai_syarat_sebelum_arm():
    aman = pengamatan(FakeBox(0, [220, 100, 260, 140]), FakeBox(1, [380, 100, 420, 140]))
    sempit = pengamatan(FakeBox(0, [200, 100, 260, 160]), FakeBox(1, [280, 100, 340, 160]))
    kosong = pengamatan()

    assert gate.gate_aman_terlihat(aman)
    assert not gate.gate_aman_terlihat(sempit)
    assert not gate.gate_aman_terlihat(kosong)


def test_satu_warna_buoy_memulai_pencarian_gate():
    hijau = pengamatan(FakeBox(0, [100, 100, 140, 140]))
    merah = pengamatan(FakeBox(1, [100, 100, 140, 140]))
    campuran_tidak_valid = pengamatan(
        FakeBox(0, [200, 100, 240, 140]),
        FakeBox(1, [245, 100, 285, 140]),
    )
    kosong = pengamatan()

    assert gate.pencarian_gate_dapat_dimulai(hijau)
    assert gate.pencarian_gate_dapat_dimulai(merah)
    assert not gate.pencarian_gate_dapat_dimulai(campuran_tidak_valid)
    assert not gate.pencarian_gate_dapat_dimulai(kosong)


def test_hijau_memerintahkan_belok_kanan_dan_merah_ke_kiri(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")
    j_hijau = Jalan(Gate())
    j_merah = Jalan(Gate())

    hasil_hijau = j_hijau.tick(FakeBox(0, [100, 100, 140, 140]))
    hasil_merah = j_merah.tick(FakeBox(1, [100, 100, 140, 140]))

    assert hasil_hijau == Hasil(0.0, config.LAJU_PUTAR)
    assert hasil_merah == Hasil(0.0, -config.LAJU_PUTAR)


def test_scan_satu_warna_berlanjut_sampai_pasangan_aman_ditemukan(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")
    j = Jalan(Gate())

    assert j.tick(FakeBox(0, [100, 100, 140, 140])) == Hasil(
        0.0, config.LAJU_PUTAR
    )
    assert j.tick(
        FakeBox(0, [200, 100, 240, 140]),
        FakeBox(1, [245, 100, 285, 140]),
    ) == Hasil(0.0, config.LAJU_PUTAR)
    assert j.tick() == Hasil(0.0, config.LAJU_PUTAR)

    assert j.tick(*buoy_gate(320)) == Hasil(config.LAJU_KEJAR, 0.0)
    assert j.fase.tahap == Gate.MENDEKATI


def test_ackermann_maju_pelan_saat_scan_satu_warna(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "ackermann")
    j = Jalan(Gate())

    hasil = j.tick(FakeBox(0, [100, 100, 140, 140]))

    assert hasil == Hasil(config.LAJU_KOREKSI_ACKERMANN, config.LAJU_PUTAR)


def test_belok_gate_diredam_saat_bola_kanan_dekat_tepi(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")
    pasangan = {
        "tengah_x": 270.0,
        "hijau": (10.0, 100.0),
        "merah": (530.0, 100.0),
        "koridor_aman": True,
    }

    maju, belok = gate.perintah_dari_pasangan(pasangan, 640)
    belok_sebelum_redaman = (pasangan["tengah_x"] - 320) / 320 * config.LAJU_PUTAR

    assert maju == 0.0
    assert belok < 0
    assert abs(belok) < abs(belok_sebelum_redaman)


# ----------------------------------------------------- bola hitam dan belok kiri
def test_black_harus_di_dalam_toleransi_garis_horizontal():
    di_dalam = hasil_deteksi(FakeBox(2, [100, 440, 120, 460]))
    di_luar = hasil_deteksi(FakeBox(2, [100, 448, 120, 468]))

    assert bola_hitam.black_di_radar_garis_horizontal(di_dalam, 480)
    assert not bola_hitam.black_di_radar_garis_horizontal(di_luar, 480)


def test_tunggu_black_mencari_ke_kiri_saat_black_tidak_terdeteksi():
    fase = BolaHitam()
    fase.mulai(0.0)

    hasil = fase.langkah(pengamatan(), 1.0)
    assert fase.nama == "TUNGGU_BLACK"
    assert hasil == Hasil(*bola_hitam.perintah_belok_kiri())

    hasil = fase.langkah(
        pengamatan(FakeBox(2, [100, 100, 120, 120])), 1.25
    )
    assert fase.nama == "TUNGGU_BLACK"
    assert hasil == Hasil(config.LAJU_CARI_BLUE, 0.0)

    hasil = fase.langkah(None, 1.5)  # deteksi basi: kapal berhenti
    assert fase.nama == "TUNGGU_BLACK"
    assert hasil == Hasil(0.0, 0.0)

    hasil = fase.langkah(pengamatan(BOX_BLACK_DI_RADAR), 2.0)
    assert fase.nama == "BELOK_KIRI"
    assert hasil == Hasil(0.0, -config.LAJU_PUTAR_MISI_2)


def test_tunggu_black_melewati_batas_waktu():
    fase = BolaHitam()
    fase.mulai(0.0)

    with pytest.raises(KapalError):
        fase.langkah(pengamatan(), config.DURASI_TUNGGU_BLACK + 0.1)


def test_belok_kiri_selesai_setelah_sudut_tercapai():
    fase = BolaHitam()
    fase.mulai(0.0)
    fase.langkah(pengamatan(BOX_BLACK_DI_RADAR), 0.0)
    durasi_belok = config.SUDUT_BELOK_KIRI / config.LAJU_PUTAR_MISI_2

    assert fase.langkah(pengamatan(), durasi_belok - 0.1) == Hasil(
        0.0, -config.LAJU_PUTAR_MISI_2
    )
    assert fase.langkah(pengamatan(), durasi_belok).selesai


def test_belok_kiri_dipotong_bila_blue_sudah_terlihat():
    fase = BolaHitam()
    fase.mulai(0.0)
    fase.langkah(pengamatan(BOX_BLACK_DI_RADAR), 0.0)

    assert fase.langkah(pengamatan(box_biru(0.5, 0.3, 0.4)), 1.0).selesai


# ------------------------------------------------------------------- bola biru
def test_blue_yang_sudah_terlihat_tetap_menyelesaikan_belok_kiri():
    perintah = biru.perintah_cari_blue(True, 1.0)

    assert perintah == (0.0, -config.LAJU_PUTAR_MISI_2)


def test_katamaran_berputar_di_tempat_selama_menghindari_black():
    perintah = biru.perintah_cari_blue(False, 0.0)

    assert perintah == (0.0, -config.LAJU_PUTAR_MISI_2)


def test_ackermann_berbelok_dengan_laju_koreksi(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "ackermann")

    perintah = biru.perintah_cari_blue(False, 0.0)

    assert perintah == (config.LAJU_KOREKSI_ACKERMANN, -config.LAJU_PUTAR_MISI_2)


def test_blue_didekati_setelah_sudut_belok_kiri_tercapai():
    durasi_belok = config.SUDUT_BELOK_KIRI / config.LAJU_PUTAR_MISI_2

    assert biru.perintah_cari_blue(True, durasi_belok) is None
    assert biru.perintah_cari_blue(False, durasi_belok) == (config.LAJU_CARI_BLUE, 0.0)


def test_cari_blue_maju_pelan_sampai_blue_terlihat():
    fase = Biru()
    fase.mulai(0.0)  # dalam misi, Biru baru mulai setelah belok kiri selesai
    durasi_belok = config.SUDUT_BELOK_KIRI / config.LAJU_PUTAR_MISI_2

    assert fase.langkah(pengamatan(), durasi_belok) == Hasil(config.LAJU_CARI_BLUE, 0.0)
    assert fase.nama == "CARI_BLUE"


def test_fase_cari_blue_langsung_mengarahkan_kapal_saat_blue_terlihat():
    fase = Biru()
    fase.mulai(1.0)

    hasil = fase.langkah(pengamatan(box_biru(0.5, 0.3, 0.4)), 1.0)

    assert fase.nama == "DEKATI_BLUE"
    assert fase.durasi(1.0) == 0.0
    assert hasil == Hasil(0.0, 0.0)


def test_cari_blue_batas_waktu_dihitung_sejak_belok_kiri_dimulai():
    hitam = BolaHitam()
    hitam.mulai(0.0)
    hitam.langkah(pengamatan(BOX_BLACK_DI_RADAR), 100.0)  # belok dimulai t=100
    fase = Biru()
    fase.mulai(111.25, hitam)  # belok selesai

    fase.langkah(pengamatan(), 100.0 + config.DURASI_CARI_BLUE)  # masih boleh
    with pytest.raises(KapalError):
        fase.langkah(pengamatan(), 100.0 + config.DURASI_CARI_BLUE + 0.1)


def test_bola_biru_terbesar_memuat_titik_tengah_x_dan_tepi_atas():
    hasil = hasil_deteksi(
        FakeBox(3, [20, 100, 40, 120]),
        FakeBox(3, [100, 200, 180, 280]),
    )

    bola = biru.bola_biru_terbesar(hasil, 640, 480)

    assert bola == {
        "tengah_x_norm": 140 / 640,
        "atas_y_norm": 200 / 480,
        "bawah_y_norm": 280 / 480,
    }


def test_dekati_blue_mengarahkan_ke_tengah_dan_maju_pelan(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")
    fase = biru_tahap_dekati()

    hasil = fase.langkah(pengamatan(box_biru(0.8, 0.7, 0.75)), 1.0)
    assert hasil.maju == 0.0
    assert abs(hasil.belok - 0.6 * config.LAJU_PUTAR) < 1e-9

    hasil = fase.langkah(pengamatan(box_biru(0.52, 0.7, 0.75)), 1.5)
    assert hasil == Hasil(config.LAJU_CARI_BLUE, 0.0)


def test_dekati_blue_ackermann_mengoreksi_sambil_maju(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "ackermann")
    fase = biru_tahap_dekati()

    hasil = fase.langkah(pengamatan(box_biru(0.2, 0.7, 0.75)), 1.0)

    assert hasil.maju == config.LAJU_KOREKSI_ACKERMANN
    assert abs(hasil.belok + 0.6 * config.LAJU_PUTAR) < 1e-9


def test_blue_menyentuh_garis_putih_menghentikan_misi():
    fase = biru_tahap_dekati()
    garis = config.POSISI_GARIS_HORIZONTAL

    hasil = fase.langkah(pengamatan(box_biru(0.5, garis - 0.05, garis + 0.05)), 1.0)

    assert hasil == Hasil(0.0, 0.0, selesai=True)


def test_dekati_blue_berhenti_saat_blue_hilang_dan_ada_batas_waktu():
    fase = biru_tahap_dekati()

    assert fase.langkah(pengamatan(), 1.0) == Hasil(0.0, 0.0)
    assert fase.langkah(None, 2.0) == Hasil(0.0, 0.0)
    with pytest.raises(KapalError):
        fase.langkah(pengamatan(), config.DURASI_DEKATI_BLUE + 0.1)


# ------------------------------------------------- gate: pasangan buoy
def test_hijau_gate_dekat_tidak_dipasangkan_dengan_merah_gate_jauh():
    hasil = hasil_deteksi(
        FakeBox(0, [250, 320, 310, 380]),  # hijau gate dekat (60 px)
        FakeBox(1, [410, 322, 425, 337]),  # merah gate jauh (15 px), y mirip
    )

    assert gate.semua_pasangan(hasil, LEBAR, TINGGI) == []


def test_satu_buoy_hanya_dipakai_satu_pasangan():
    hasil = hasil_deteksi(
        FakeBox(0, [200, 280, 240, 320]),
        FakeBox(1, [380, 280, 420, 320]),
        FakeBox(1, [480, 280, 520, 320]),
    )

    assert len(gate.semua_pasangan(hasil, LEBAR, TINGGI)) == 1


def test_pelacakan_menoleransi_geser_lebih_dari_lebar_buoy_kecil():
    lama = {"hijau": (100.0, 200.0), "merah": (200.0, 200.0), "lebar_bola": 10.0, "lebar_frame": 640}
    geser_25 = {"hijau": (125.0, 200.0), "merah": (225.0, 200.0), "lebar_bola": 10.0, "lebar_frame": 640}
    geser_80 = {"hijau": (180.0, 200.0), "merah": (280.0, 200.0), "lebar_bola": 10.0, "lebar_frame": 640}

    assert gate.pasangan_gate_sama(lama, geser_25)
    assert not gate.pasangan_gate_sama(lama, geser_80)


def test_cari_pasangan_sama_memilih_yang_paling_dekat():
    target = {"hijau": (100.0, 200.0), "merah": (200.0, 200.0), "lebar_bola": 40.0, "lebar_frame": 640}
    jauh = {"hijau": (120.0, 200.0), "merah": (220.0, 200.0), "lebar_bola": 40.0, "lebar_frame": 640}
    dekat = {"hijau": (102.0, 200.0), "merah": (202.0, 200.0), "lebar_bola": 40.0, "lebar_frame": 640}

    assert gate.cari_pasangan_sama(target, [jauh, dekat]) is dekat
    assert gate.cari_pasangan_sama(target, []) is None


# --------------------------------------------------- gate: tahap dan transisi fase
def test_gate_tanpa_pengamatan_berhenti():
    fase = Gate()
    fase.mulai(0.0)

    assert fase.langkah(None, 1.0) == Hasil(0.0, 0.0)


def test_gate_mencari_diam_sampai_ada_gate():
    j = Jalan(Gate())

    assert j.tick() == Hasil(0.0, 0.0)
    assert j.fase.tahap == Gate.MENCARI


def test_gate_aman_dikunci_lalu_maju_lurus():
    j = Jalan(Gate())

    assert j.tick(*buoy_gate(320)) == Hasil(config.LAJU_KEJAR, 0.0)
    assert j.fase.tahap == Gate.MENDEKATI


def test_gate_dengan_celah_sempit_tidak_dikunci():
    j = Jalan(Gate())

    hasil = j.tick(FakeBox(0, [200, 100, 260, 160]), FakeBox(1, [280, 100, 340, 160]))

    assert hasil == Hasil(0.0, 0.0)
    assert j.fase.tahap == Gate.MENCARI


def test_gate_diarahkan_ke_garis_vertikal_tengah(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")

    kanan = Jalan(Gate()).tick(*buoy_gate(480))
    kiri = Jalan(Gate()).tick(*buoy_gate(160))

    assert kanan.maju == 0.0 and abs(kanan.belok - 0.5 * config.LAJU_PUTAR) < 1e-9
    assert kiri.maju == 0.0 and abs(kiri.belok + 0.5 * config.LAJU_PUTAR) < 1e-9


def test_gate_yang_dikunci_diikuti_bukan_pasangan_lain_yang_tampak_lebih_dekat():
    j = gate_terkunci()

    # Gate lain di kanan tampak lebih bawah (lebih "dekat"), tetapi target tetap gate pertama.
    hasil = j.tick(*buoy_gate(320, cy=310), *buoy_gate(520, cy=400))

    assert hasil == Hasil(config.LAJU_KEJAR, 0.0)
    assert j.fase.tahap == Gate.MENDEKATI


def test_gate_hilang_sebentar_tidak_membuat_kapal_berhenti():
    j = gate_terkunci()

    for _ in range(3):  # 0,5 s hilang < DURASI_GATE_HILANG
        assert j.tick() == Hasil(config.LAJU_KEJAR, 0.0)
    j.tick(*buoy_gate(320))  # muncul lagi: waktu target hilang direset
    for _ in range(3):
        j.tick()

    assert j.fase.tahap == Gate.MENDEKATI
    assert j.fase.jumlah_gate == 0


def test_gate_hilang_maju_buta_lalu_kembali_mencari():
    j = gate_terkunci()

    n = j.sampai(lambda: j.fase.tahap == Gate.MENCARI)

    assert all(h == Hasil(config.LAJU_KEJAR, 0.0) for h in j.riwayat[:-1])
    lama = n * DT
    assert config.DURASI_GATE_HILANG + config.DURASI_MAJU_BUTA_GATE - DT <= lama
    assert lama <= config.DURASI_GATE_HILANG + config.DURASI_MAJU_BUTA_GATE + 2 * DT
    assert j.riwayat[-1] == Hasil(0.0, 0.0)
    assert j.fase.jumlah_gate == 1


def test_gate_hilang_dua_detik_dihitung_meski_kapal_belum_maju(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "katamaran")
    j = Jalan(Gate())
    j.tick(*buoy_gate(480))  # terkunci tetapi kapal baru berputar (maju 0)
    assert j.fase.tahap == Gate.MENDEKATI

    j.sampai(lambda: j.fase.tahap == Gate.LEWAT)

    assert j.fase.jumlah_gate == 1
    assert not j.riwayat[-1].selesai


def test_gate_tidak_mengakhiri_fase_saat_satu_gate_terlewati():
    j = gate_terkunci()

    j.sampai(lambda: j.fase.tahap == Gate.LEWAT)

    assert j.fase.jumlah_gate == 1
    assert not j.riwayat[-1].selesai


def test_gate_dihitung_saat_kedua_pusat_bbox_masuk_rentang_garis():
    j = gate_terkunci()

    j.tick(*buoy_gate_bertingkat(345, 300))
    assert j.fase.jumlah_gate == 0
    j.tick(*buoy_gate_bertingkat(390, 300))
    assert j.fase.jumlah_gate == 0

    j.tick(*buoy_gate_bertingkat(390, 345))

    assert j.fase.jumlah_gate == 1
    assert j.fase.tahap == Gate.LEWAT


def gate_sampai_dua_dari_tiga():
    j = Jalan(Gate())
    for _ in range(2):
        j.tick(*buoy_gate(320))
        j.tick(*buoy_gate(320, cy=345))
        j.sampai(lambda: j.fase.tahap == Gate.MENCARI)
    assert j.fase.jumlah_gate == 2
    return j


def test_gate_selesai_setelah_dua_detik_tanpa_pasangan_di_dua_dari_tiga():
    j = gate_sampai_dua_dari_tiga()

    jumlah_tick = round(config.DURASI_GATE_HILANG / DT)
    for _ in range(jumlah_tick - 1):
        hasil = j.tick()
        assert not hasil.selesai

    hasil = j.tick()

    assert hasil == Hasil(0.0, 0.0, selesai=True)
    assert j.fase.jumlah_gate == 2


def test_gate_pasangan_yang_muncul_di_dua_dari_tiga_melanjutkan_ke_gate_ketiga():
    j = gate_sampai_dua_dari_tiga()
    for _ in range(round(config.DURASI_GATE_HILANG / DT) - 1):
        assert not j.tick().selesai

    hasil = j.tick(*buoy_gate(320))
    assert not hasil.selesai
    assert j.fase.tahap == Gate.MENDEKATI
    assert j.fase.jumlah_gate == 2

    hasil = j.tick(*buoy_gate(320, cy=345))

    assert hasil == Hasil(0.0, 0.0, selesai=True)
    assert j.fase.jumlah_gate == 3


def test_gate_fase_selesai_setelah_tiga_pasangan_dihitung():
    j = Jalan(Gate())

    for nomor_gate in range(1, Gate.JUMLAH_GATE + 1):
        j.tick(*buoy_gate(320))
        hasil = j.tick(*buoy_gate(320, cy=345))
        assert j.fase.jumlah_gate == nomor_gate
        if nomor_gate < Gate.JUMLAH_GATE:
            assert not hasil.selesai
            j.sampai(lambda: j.fase.tahap == Gate.MENCARI)
        else:
            assert hasil == Hasil(0.0, 0.0, selesai=True)


def test_deteksi_basi_membekukan_waktu_gate_dan_menghentikan_kapal():
    j = gate_terkunci()
    sampai_lewat(j)

    for _ in range(20):  # 5 detik tanpa deteksi: tidak dihitung sebagai maju buta
        assert j.tick(basi=True) == Hasil(0.0, 0.0)
    assert j.fase.tahap == Gate.LEWAT

    n = j.sampai(lambda: j.fase.tahap == Gate.MENCARI)
    # Sisa maju buta tetap ~DURASI_MAJU_BUTA_GATE (tick pertama sesudah jeda tidak dihitung).
    assert config.DURASI_MAJU_BUTA_GATE / DT <= n <= config.DURASI_MAJU_BUTA_GATE / DT + 2


def test_gate_gagal_mencari_melewati_batas_waktu():
    fase = Gate()
    fase.mulai(0.0)

    with pytest.raises(KapalError):
        fase.langkah(pengamatan(), config.BATAS_WAKTU_GATE + 0.1)


def test_batas_waktu_gate_berlaku_juga_saat_deteksi_macet():
    fase = Gate()
    fase.mulai(0.0)

    with pytest.raises(KapalError):
        fase.langkah(None, config.BATAS_WAKTU_GATE + 0.1)


def test_gate_gagal_mendekati_melewati_batas_waktu():
    j = gate_terkunci()

    with pytest.raises(KapalError):
        j.fase.langkah(pengamatan(*buoy_gate(320)), j.t + config.BATAS_WAKTU_GATE + 0.1)


def test_black_di_radar_tidak_mengakhiri_fase_gate():
    urutan = Urutan([Gate(), BolaHitam(), Biru()])
    urutan.mulai(0.0)
    hasil = urutan.langkah(pengamatan(BOX_BLACK_DI_RADAR), DT)

    assert urutan.aktif.nama == "GATE"
    assert urutan.aktif.jumlah_gate == 0
    assert hasil == Hasil(0.0, 0.0)


def test_label_fase_gate_menampilkan_penghitungan():
    assert misi_utama._label_fase(Gate()) == "GATE 0/3"


# ------------------------------------------------------------------- foto BoxY
def test_boxy_menyentuh_garis_saat_bbox_melintasi_garis_tengah():
    menyentuh_dari_kiri = FakeBox(4, [280, 100, 320, 140])
    menyentuh_dari_kanan = FakeBox(4, [320, 100, 360, 140])
    belum_menyentuh = FakeBox(4, [280, 100, 319, 140])
    sudah_lewat = FakeBox(4, [321, 100, 360, 140])

    assert foto.boxy_menyentuh_garis(hasil_deteksi(menyentuh_dari_kiri), LEBAR)
    assert foto.boxy_menyentuh_garis(hasil_deteksi(menyentuh_dari_kanan), LEBAR)
    assert foto.boxy_menyentuh_garis(hasil_deteksi(belum_menyentuh), LEBAR) is None
    assert foto.boxy_menyentuh_garis(hasil_deteksi(sudah_lewat), LEBAR) is None
    assert foto.boxy_menyentuh_garis(
        hasil_deteksi(FakeBox(4, [300, 100, 320, 140])), LEBAR + 1
    )


def test_potret_boxy_memotret_pada_frame_pertama_bbox_menyentuh_garis(monkeypatch):
    disimpan = []
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: disimpan.append(p.nomor_frame))
    fase = Biru()
    fase.mulai(0.0)
    potret = PotretBoxY()

    belum_menyentuh = FakeBox(4, [280, 100, 319, 140])
    menyentuh = FakeBox(4, [280, 100, 320, 140])
    assert not potret.proses(fase, pengamatan(belum_menyentuh, nomor=1))
    assert potret.proses(fase, pengamatan(menyentuh, nomor=2))
    assert not potret.proses(fase, pengamatan(menyentuh, nomor=2))
    assert disimpan == [2]
    assert potret.jumlah == 1


def test_potret_boxy_tidak_memotret_sebelum_bbox_menyentuh_garis(monkeypatch):
    disimpan = []
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: disimpan.append(p.nomor_frame))
    fase = Biru()
    fase.mulai(0.0)
    potret = PotretBoxY()
    belum_menyentuh = FakeBox(4, [100, 100, 200, 200])

    assert not potret.proses(fase, pengamatan(belum_menyentuh, nomor=8))
    assert disimpan == []


def test_potret_boxy_mengabaikan_bola_biru_di_garis_tengah(monkeypatch):
    disimpan = []
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: disimpan.append(p.nomor_frame))
    potret = PotretBoxY()
    fase = Biru()
    fase.mulai(0.0)
    bola_biru_di_tengah = box_biru(0.5, 0.1, 0.2)

    assert not potret.proses(fase, pengamatan(bola_biru_di_tengah, nomor=10))
    assert disimpan == []
    assert potret.jumlah == 0


def test_simpan_foto_membuat_folder_dan_file_jpg(monkeypatch, tmp_path):
    folder = tmp_path / "captures"
    monkeypatch.setattr(config, "FOLDER_FOTO", str(folder))

    def tulis_foto(path, gambar):
        Path(path).write_bytes(b"foto")
        return True

    monkeypatch.setitem(sys.modules, "cv2", SimpleNamespace(imwrite=tulis_foto))
    PotretBoxY()._simpan(pengamatan(BOX_BOXY, nomor=1))

    file_foto = list(folder.glob("boxy_*.jpg"))
    assert len(file_foto) == 1
    assert file_foto[0].read_bytes() == b"foto"


def test_folder_foto_default_berada_di_root_proyek():
    assert Path(config.FOLDER_FOTO) == Path(config.__file__).resolve().parent / "captures"


# -------------------------------------------------------------------- urutan
class FaseUji:
    def __init__(self, nama, selesai_pada):
        self.nama = nama
        self.selesai_pada = selesai_pada
        self.dimulai = None
        self.sebelumnya = "belum"

    def mulai(self, sekarang, sebelumnya=None):
        self.dimulai = sekarang
        self.sebelumnya = sebelumnya

    def langkah(self, pengamatan, sekarang):
        return Hasil(1.0, 2.0, selesai=sekarang >= self.selesai_pada)


def test_urutan_berpindah_fase_pada_putaran_yang_sama():
    a, b = FaseUji("A", 5.0), FaseUji("B", 99.0)
    urutan = Urutan([a, b])
    urutan.mulai(0.0)

    assert urutan.langkah(None, 1.0) == Hasil(1.0, 2.0, False)
    assert urutan.aktif is a

    hasil = urutan.langkah(None, 5.0)  # A selesai, B langsung berjalan
    assert urutan.aktif is b
    assert b.dimulai == 5.0 and b.sebelumnya is a
    assert hasil == Hasil(1.0, 2.0, False)
    assert not urutan.selesai


def test_urutan_selesai_saat_fase_terakhir_selesai():
    a = FaseUji("A", 1.0)
    urutan = Urutan([a])
    urutan.mulai(0.0)

    hasil = urutan.langkah(None, 1.0)

    assert urutan.selesai
    assert hasil.selesai


# ------------------------------------------------------------------- validasi
def test_config_bawaan_lolos_validasi():
    validasi_config()


def test_validasi_menolak_nilai_yang_salah(monkeypatch):
    monkeypatch.setattr(config, "MAKS_FOTO_BOXY", -1)
    with pytest.raises(KapalError):
        validasi_config()


def test_validasi_menolak_konstanta_gate_yang_salah(monkeypatch):
    salah = [
        ("DURASI_MAJU_BUTA_GATE", 0),
        ("BATAS_WAKTU_GATE", 0),
        ("RASIO_UKURAN_BUOY_PASANGAN", 0.5),
        ("TOLERANSI_LACAK_GATE", 0.5),
    ]
    for nama, nilai in salah:
        asli = getattr(config, nama)
        monkeypatch.setattr(config, nama, nilai)
        with pytest.raises(KapalError):
            validasi_config()
        monkeypatch.setattr(config, nama, asli)


def test_validasi_menolak_model_kendaraan_tidak_dikenal(monkeypatch):
    monkeypatch.setattr(config, "MODEL_KENDARAAN", "perahu")
    with pytest.raises(KapalError):
        validasi_config()


# ------------------------------------------------- misi utuh, tanpa kapal asli
class WaktuPalsu:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class KapalPalsu:
    def __init__(self, waktu):
        self.waktu = waktu
        self.gerakan = []
        self.mode = None
        self.armed = False

    def minta_telemetri(self):
        pass

    def baca(self, tipe=None, timeout=1.0):
        self.waktu.t += timeout

    def set_mode(self, nama):
        self.mode = nama

    def pastikan_armed(self):
        self.armed = True

    def gerak(self, maju, belok=0.0, durasi=5.0):
        self.gerakan.append((round(self.waktu.t - 1000.0, 2), maju, belok))
        self.waktu.t += durasi


class VisiPalsu:
    """Pengganti Visi: adegan ditentukan oleh waktu virtual."""

    dibuat = []

    def __init__(self):
        VisiPalsu.dibuat.append(self)
        self.waktu = VisiPalsu.waktu
        self.adegan = VisiPalsu.adegan
        self.ditutup = False
        self._syarat = []
        self.nomor = 0

    def mulai_kamera(self):
        pass

    def mulai_deteksi(self):
        pass

    def periksa_error(self):
        pass

    def ada_frame(self):
        return True

    def tampilkan(self, baris=(), pasangan=None):
        pass

    def pantau(self, syarat):
        import threading

        kejadian = threading.Event()
        self._syarat.append((syarat, kejadian))
        return kejadian

    def terbaru(self):
        t = self.waktu.t - 1000.0
        self.nomor = int(t / 0.1)
        p = Pengamatan(
            nomor_frame=self.nomor,
            waktu=self.waktu.t,
            frame=object(),
            plot=None,
            hasil=hasil_deteksi(*self.adegan(t)),
            lebar=LEBAR,
            tinggi=TINGGI,
        )
        for syarat, kejadian in self._syarat:
            if syarat(p):
                kejadian.set()
        return p

    def tutup(self):
        self.ditutup = True


def adegan_misi_lengkap(t):
    """Tiga gate (terlihat 4 s lalu hilang 5 s), blackB, lalu blueB mendekat."""
    boxes = []
    for k in range(3):
        if 9.0 * k <= t < 9.0 * k + 4.0:
            boxes += buoy_gate(320 + 20 * k)
    if 26.0 <= t < 60.0:
        boxes += [BOX_BLACK_DI_RADAR]
    if 40.0 <= t < 60.0:
        boxes += [FakeBox(3, [310, 200, 330, 200 + 15 * (t - 39.0)])]
    if t > 27.0:
        boxes += [BOX_BOXY]
    return boxes


def jalankan_misi_palsu(monkeypatch, adegan):
    waktu = WaktuPalsu()
    monkeypatch.setattr(time, "monotonic", waktu)
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: None)
    VisiPalsu.waktu, VisiPalsu.adegan = waktu, staticmethod(adegan)
    VisiPalsu.dibuat = []
    monkeypatch.setattr(misi_utama, "Visi", VisiPalsu)
    kapal = KapalPalsu(waktu)
    misi_utama.misi(kapal)
    return kapal, VisiPalsu.dibuat[0]


def test_misi_utama_menjalankan_semua_fase_sampai_selesai(monkeypatch):
    kapal, visi = jalankan_misi_palsu(monkeypatch, adegan_misi_lengkap)

    assert kapal.mode == "GUIDED" and kapal.armed
    assert visi.ditutup  # sumber daya dilepas
    maju_belok = [(m, b) for _, m, b in kapal.gerakan]
    assert (config.LAJU_KEJAR, 0.0) in maju_belok  # menembus gate
    assert (0.0, -config.LAJU_PUTAR_MISI_2) in maju_belok  # belok kiri
    assert (config.LAJU_CARI_BLUE, 0.0) in maju_belok  # cari / dekati blueB
    assert maju_belok[-1] == (0.0, 0.0)  # berhenti di akhir


def test_misi_utama_berhenti_dengan_error_bila_gate_tidak_pernah_terlihat(monkeypatch):
    monkeypatch.setattr(config, "BATAS_TUNGGU_DETEKSI", 2.0)

    with pytest.raises(KapalError):
        jalankan_misi_palsu(monkeypatch, lambda t: [])

    assert VisiPalsu.dibuat[0].ditutup  # tetap dibersihkan saat gagal


def test_misi_utama_arm_dan_scan_saat_awal_hanya_green_terlihat(monkeypatch):
    monkeypatch.setattr(config, "BATAS_WAKTU_GATE", 0.1)
    waktu = WaktuPalsu()
    monkeypatch.setattr(time, "monotonic", waktu)
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: None)
    VisiPalsu.waktu = waktu
    VisiPalsu.adegan = staticmethod(
        lambda t: [FakeBox(0, [100, 100, 140, 140])]
    )
    VisiPalsu.dibuat = []
    monkeypatch.setattr(misi_utama, "Visi", VisiPalsu)
    kapal = KapalPalsu(waktu)

    with pytest.raises(KapalError, match="Batas waktu mencari gate"):
        misi_utama.misi(kapal)

    assert kapal.armed
    assert kapal.gerakan[0][2] == config.LAJU_PUTAR
    assert VisiPalsu.dibuat[0].ditutup


def test_misi_utama_berhenti_bila_gate_berikutnya_tidak_pernah_muncul(monkeypatch):
    monkeypatch.setattr(config, "BATAS_WAKTU_GATE", 10.0)

    def hanya_gate_pertama(t):
        return buoy_gate(320) if t < 4.0 else []

    with pytest.raises(KapalError):
        jalankan_misi_palsu(monkeypatch, hanya_gate_pertama)

    assert VisiPalsu.dibuat[0].ditutup

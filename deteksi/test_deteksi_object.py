"""Tes logika misi visual. Jalankan dari root repository:  python -m pytest

Tidak butuh kamera, YOLO, maupun kapal: semua memakai hasil deteksi buatan.
"""

import time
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


def gate_hampir_selesai():
    fase = Gate()
    fase.gate_selesai = 2
    fase.gate_pernah_dilewati = True
    fase.gate_hilang_sejak = 10.0
    return fase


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


def test_tunggu_black_hanya_transisi_saat_black_masuk_radar():
    fase = BolaHitam()
    fase.mulai(0.0)

    hasil = fase.langkah(pengamatan(), 1.0)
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


# ------------------------------------------------------------ gate: penghitung
def test_gate_ketiga_membuka_fase_tunggu_black():
    urutan = Urutan([gate_hampir_selesai(), BolaHitam(), Biru()])
    urutan.mulai(0.0)

    hasil = urutan.langkah(pengamatan(), 10.0 + config.DURASI_GATE_HILANG)

    assert urutan.fases[0].gate_selesai == 3
    assert urutan.aktif.nama == "TUNGGU_BLACK"
    assert hasil == Hasil(config.LAJU_CARI_BLUE, 0.0)


def test_gate_ketiga_dan_black_di_radar_langsung_memulai_belok():
    urutan = Urutan([gate_hampir_selesai(), BolaHitam(), Biru()])
    urutan.mulai(0.0)

    hasil = urutan.langkah(
        pengamatan(BOX_BLACK_DI_RADAR), 10.0 + config.DURASI_GATE_HILANG
    )

    assert urutan.fases[0].gate_selesai == 3
    assert urutan.aktif.nama == "BELOK_KIRI"
    assert hasil == Hasil(0.0, -config.LAJU_PUTAR_MISI_2)


def test_gate_dihitung_setelah_hilang_selama_batas_waktu():
    gate_lewat, hilang_sejak, gate_pernah_dilewati = gate.perbarui_status_gate(
        False, True, None, 10.0
    )
    assert (gate_lewat, hilang_sejak, gate_pernah_dilewati) == (False, 10.0, True)

    gate_lewat, hilang_sejak, gate_pernah_dilewati = gate.perbarui_status_gate(
        False, gate_pernah_dilewati, hilang_sejak, 10.0 + config.DURASI_GATE_HILANG
    )
    assert (gate_lewat, hilang_sejak, gate_pernah_dilewati) == (True, None, False)


def test_gate_tidak_dihitung_jika_kapal_belum_maju_melewatinya():
    assert gate.perbarui_status_gate(False, False, None, 10.0) == (False, None, False)


def test_dropout_deteksi_singkat_mereset_timer_hilang_gate():
    gate_lewat, hilang_sejak, gate_pernah_dilewati = gate.perbarui_status_gate(
        False, True, None, 10.0
    )
    assert gate_lewat is False

    assert gate.perbarui_status_gate(True, gate_pernah_dilewati, hilang_sejak, 10.5) == (
        False,
        None,
        True,
    )


def test_gate_baru_yang_terlihat_menggantikan_gate_lama_dihitung():
    pasangan_lama = {"hijau": (180.0, 200.0), "merah": (460.0, 200.0), "lebar_bola": 40.0}
    pasangan_baru = {"hijau": (100.0, 210.0), "merah": (380.0, 210.0), "lebar_bola": 40.0}
    fase = Gate()
    fase.gate_pernah_dilewati = True
    fase.gate_pasangan = pasangan_lama
    perintah = (config.LAJU_KEJAR, 0.0)

    fase.proses(True, perintah, 10.0, pasangan_baru)
    assert fase.gate_selesai == 0

    fase.proses(True, perintah, 10.0 + config.DURASI_GATE_HILANG, pasangan_baru)

    assert fase.gate_selesai == 1
    assert fase.gate_pasangan is pasangan_baru
    assert fase.gate_pernah_dilewati


def test_perubahan_kecil_posisi_pasangan_tidak_dianggap_gate_baru():
    pasangan_lama = {"hijau": (180.0, 200.0), "merah": (460.0, 200.0), "lebar_bola": 40.0}
    pasangan_bergeser = {"hijau": (190.0, 205.0), "merah": (470.0, 205.0), "lebar_bola": 42.0}

    assert gate.pasangan_gate_sama(pasangan_lama, pasangan_bergeser)


def test_pilihan_gate_berubah_tetapi_gate_lama_masih_terdeteksi():
    pasangan_lama = {"hijau": (180.0, 200.0), "merah": (460.0, 200.0), "lebar_bola": 40.0}
    pasangan_lama_bergeser = {"hijau": (190.0, 205.0), "merah": (470.0, 205.0), "lebar_bola": 42.0}
    pasangan_terpilih = {"hijau": (100.0, 210.0), "merah": (380.0, 210.0), "lebar_bola": 40.0}
    fase = Gate()
    fase.gate_pernah_dilewati = True
    fase.gate_pasangan = pasangan_lama
    perintah = (config.LAJU_KEJAR, 0.0)
    kandidat = [pasangan_lama_bergeser, pasangan_terpilih]

    fase.proses(True, perintah, 10.0, pasangan_terpilih, kandidat)
    fase.proses(True, perintah, 10.0 + config.DURASI_GATE_HILANG, pasangan_terpilih, kandidat)

    assert fase.gate_selesai == 0
    assert fase.gate_hilang_sejak is None


def test_gate_tanpa_pengamatan_berhenti():
    fase = Gate()
    fase.mulai(0.0)

    assert fase.langkah(None, 1.0) == Hasil(0.0, 0.0)


# ------------------------------------------------------------------- foto BoxY
def test_foto_boxy_dimulai_saat_terlihat_setelah_black():
    assert foto.perlu_simpan_foto_boxy("CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None)
    assert foto.perlu_simpan_foto_boxy("DEKATI_BLUE", 1.0, 0, None, 10.0, True, 1, None)
    assert foto.perlu_simpan_foto_boxy("BELOK_KIRI", 1.0, 0, None, 10.0, True, 1, None)
    assert not foto.perlu_simpan_foto_boxy("GATE", 10.0, 0, None, 10.0, True, 1, None)
    assert not foto.perlu_simpan_foto_boxy("TUNGGU_BLACK", 10.0, 0, None, 10.0, True, 1, None)


def test_foto_pertama_menunggu_satu_detik_sejak_fase_black_selesai():
    assert not foto.perlu_simpan_foto_boxy("CARI_BLUE", 0.99, 0, None, 10.0, True, 1, None)
    assert foto.perlu_simpan_foto_boxy("CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None)


def test_foto_boxy_dibatasi_jumlahnya_dengan_jeda_satu_detik():
    assert foto.perlu_simpan_foto_boxy("CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None)
    assert not foto.perlu_simpan_foto_boxy("CARI_BLUE", 2.0, 1, 10.0, 10.99, True, 2, 1)
    assert foto.perlu_simpan_foto_boxy("CARI_BLUE", 2.0, 1, 10.0, 11.0, True, 2, 1)
    # Sudah mencapai batas: tidak ada foto lagi.
    assert not foto.perlu_simpan_foto_boxy(
        "CARI_BLUE", 3.0, foto.MAKS_FOTO, 12.0, 13.0, True, 4, 3
    )
    assert not foto.perlu_simpan_foto_boxy("CARI_BLUE", 2.0, 1, 10.0, 11.0, False, 2, 1)
    assert not foto.perlu_simpan_foto_boxy("CARI_BLUE", 2.0, 1, 10.0, 11.0, True, 1, 1)


def test_potret_boxy_hanya_memotret_frame_baru_dan_memakai_deteksi_segar(monkeypatch):
    disimpan = []
    jam = [5.0]
    monkeypatch.setattr(time, "monotonic", lambda: jam[0])
    monkeypatch.setattr(PotretBoxY, "_simpan", lambda self, p: disimpan.append(p.nomor_frame))
    fase = Biru()
    fase.mulai(0.0)
    potret = PotretBoxY()

    assert not potret.proses(fase, None, 5.0)  # deteksi basi
    assert not potret.proses(fase, pengamatan(nomor=1), 5.0)  # BoxY tidak terlihat
    assert potret.proses(fase, pengamatan(BOX_BOXY, nomor=2), 5.0)
    jam[0] = 6.5
    assert not potret.proses(fase, pengamatan(BOX_BOXY, nomor=2), 6.5)  # frame sama
    assert potret.proses(fase, pengamatan(BOX_BOXY, nomor=3), 6.5)
    assert disimpan == [2, 3]
    assert potret.jumlah == 2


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
    monkeypatch.setattr(config, "JEDA_FOTO_BOXY", 0)
    with pytest.raises(KapalError):
        validasi_config()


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
    """Tiga gate (3 s terlihat, 1,5 s hilang), blackB, lalu blueB mendekat."""
    boxes = []
    siklus = t % 4.5
    if t < 13.5:
        if siklus < 3.0:
            geser = int(t // 4.5) * 20
            boxes += [
                FakeBox(0, [220 + geser, 100, 260 + geser, 140]),
                FakeBox(1, [380 + geser, 100, 420 + geser, 140]),
            ]
    elif t < 16.0:
        boxes += [BOX_BLACK_DI_RADAR]
    elif 28.0 <= t < 40.0:
        boxes += [FakeBox(3, [310, 200, 330, 200 + 15 * (t - 27.0)])]
    if t > 16.0:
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

import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace


SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(SRC))

SPEC = importlib.util.spec_from_file_location(
    "deteksi_objek", SRC / "04_deteksi_objek.py"
)
deteksi_objek = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(deteksi_objek)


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
        names={0: "greenB", 1: "redB", 2: "blackB", 3: "blueB"},
    )


def test_satu_buoy_tidak_membentuk_gate():
    hasil = hasil_deteksi(FakeBox(0, [100, 100, 140, 140]))

    pasangan = deteksi_objek._pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is None
    assert deteksi_objek._perintah_dari_pasangan(pasangan, 640) == (0.0, 0.0)


def test_dua_buoy_warna_sama_tidak_membentuk_gate():
    hasil = hasil_deteksi(
        FakeBox(0, [100, 100, 140, 140]),
        FakeBox(0, [250, 100, 290, 140]),
    )

    assert deteksi_objek._pasangan_terdekat_tengah(hasil, 640, 480) is None


def test_gate_dengan_celah_terlalu_sempit_tidak_menyuruh_maju():
    hasil = hasil_deteksi(
        FakeBox(0, [200, 100, 260, 160]),
        FakeBox(1, [280, 100, 340, 160]),
    )

    pasangan = deteksi_objek._pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is not None
    assert pasangan["koridor_aman"] is False
    assert deteksi_objek._perintah_dari_pasangan(pasangan, 640) == (0.0, 0.0)


def test_gate_merah_hijau_dengan_celah_aman_bisa_dilewati():
    hasil = hasil_deteksi(
        FakeBox(0, [220, 100, 260, 140]),
        FakeBox(1, [380, 100, 420, 140]),
    )

    pasangan = deteksi_objek._pasangan_terdekat_tengah(hasil, 640, 480)

    assert pasangan is not None
    assert pasangan["koridor_aman"] is True
    assert deteksi_objek._perintah_dari_pasangan(pasangan, 640) == (
        deteksi_objek.config.LAJU_KEJAR,
        0.0,
    )


def test_belok_gate_diredam_saat_bola_kanan_dekat_tepi(monkeypatch):
    monkeypatch.setattr(deteksi_objek.config, "MODEL_KENDARAAN", "katamaran")
    pasangan = {
        "tengah_x": 270.0,
        "hijau": (10.0, 100.0),
        "merah": (530.0, 100.0),
        "koridor_aman": True,
    }

    maju, belok = deteksi_objek._perintah_dari_pasangan(pasangan, 640)
    belok_sebelum_redaman = (
        (pasangan["tengah_x"] - 320) / 320 * deteksi_objek.config.LAJU_PUTAR
    )

    assert maju == 0.0
    assert belok < 0
    assert abs(belok) < abs(belok_sebelum_redaman)


def test_blue_yang_sudah_terlihat_tetap_menyelesaikan_belok_kiri():
    perintah = deteksi_objek._perintah_cari_blue(True, 1.0)

    assert perintah == (
        0.0,
        -deteksi_objek.config.LAJU_PUTAR_MISI_2,
    )


def test_katamaran_berputar_di_tempat_selama_menghindari_black():
    perintah = deteksi_objek._perintah_cari_blue(False, 0.0)

    assert perintah == (
        0.0,
        -deteksi_objek.config.LAJU_PUTAR_MISI_2,
    )


def test_ackermann_berbelok_dengan_laju_koreksi(monkeypatch):
    monkeypatch.setattr(deteksi_objek.config, "MODEL_KENDARAAN", "ackermann")

    perintah = deteksi_objek._perintah_cari_blue(False, 0.0)

    assert perintah == (
        deteksi_objek.config.LAJU_KOREKSI_ACKERMANN,
        -deteksi_objek.config.LAJU_PUTAR_MISI_2,
    )


def test_blue_didekati_setelah_sudut_belok_kiri_tercapai():
    durasi_belok = (
        deteksi_objek.config.SUDUT_BELOK_KIRI
        / deteksi_objek.config.LAJU_PUTAR_MISI_2
    )

    assert deteksi_objek._perintah_cari_blue(True, durasi_belok) is None
    assert deteksi_objek._perintah_cari_blue(False, durasi_belok) == (
        deteksi_objek.config.LAJU_CARI_BLUE,
        0.0,
    )


def test_fase_cari_blue_langsung_mengarahkan_kapal_saat_blue_terlihat():
    status = deteksi_objek._StatusMisi("CARI_BLUE", 0.0)

    perintah = deteksi_objek._fase_cari_blue(status, True, 1.0)

    assert status.fase == "DEKATI_BLUE"
    assert status.mulai == 1.0
    assert perintah == (0.0, 0.0)


def test_bola_biru_terbesar_memuat_titik_tengah_x_dan_tepi_atas():
    hasil = hasil_deteksi(
        FakeBox(3, [20, 100, 40, 120]),
        FakeBox(3, [100, 200, 180, 280]),
    )

    bola = deteksi_objek._bola_biru_terbesar(hasil, 640, 480)

    assert bola == {
        "tengah_x_norm": 140 / 640,
        "atas_y_norm": 200 / 480,
        "bawah_y_norm": 280 / 480,
    }


def test_dekati_blue_mengarahkan_ke_tengah_dan_maju_pelan(monkeypatch):
    monkeypatch.setattr(deteksi_objek.config, "MODEL_KENDARAAN", "katamaran")
    status = deteksi_objek._StatusMisi("DEKATI_BLUE", 0.0)

    perintah = deteksi_objek._fase_dekati_blue(
        status,
        {
            "tengah_x_norm": 0.8,
            "atas_y_norm": 0.7,
            "bawah_y_norm": 0.75,
        },
        1.0,
    )
    assert perintah[0] == 0.0
    assert abs(perintah[1] - 0.6 * deteksi_objek.config.LAJU_PUTAR) < 1e-9

    perintah = deteksi_objek._fase_dekati_blue(
        status,
        {
            "tengah_x_norm": 0.52,
            "atas_y_norm": 0.7,
            "bawah_y_norm": 0.75,
        },
        1.5,
    )
    assert perintah == (deteksi_objek.config.LAJU_CARI_BLUE, 0.0)


def test_dekati_blue_ackermann_mengoreksi_sambil_maju(monkeypatch):
    monkeypatch.setattr(deteksi_objek.config, "MODEL_KENDARAAN", "ackermann")
    status = deteksi_objek._StatusMisi("DEKATI_BLUE", 0.0)

    perintah = deteksi_objek._fase_dekati_blue(
        status,
        {
            "tengah_x_norm": 0.2,
            "atas_y_norm": 0.7,
            "bawah_y_norm": 0.75,
        },
        1.0,
    )

    assert perintah[0] == deteksi_objek.config.LAJU_KOREKSI_ACKERMANN
    assert abs(perintah[1] + 0.6 * deteksi_objek.config.LAJU_PUTAR) < 1e-9


def test_blue_menyentuh_garis_putih_menghentikan_misi():
    status = deteksi_objek._StatusMisi("DEKATI_BLUE", 0.0)

    perintah = deteksi_objek._fase_dekati_blue(
        status,
        {
            "tengah_x_norm": 0.5,
            "atas_y_norm": deteksi_objek.config.POSISI_GARIS_HORIZONTAL - 0.05,
            "bawah_y_norm": deteksi_objek.config.POSISI_GARIS_HORIZONTAL + 0.05,
        },
        1.0,
    )

    assert status.fase == "SELESAI"
    assert perintah == (0.0, 0.0)


def test_black_harus_di_dalam_toleransi_garis_horizontal():
    di_dalam = hasil_deteksi(FakeBox(2, [100, 440, 120, 460]))
    di_luar = hasil_deteksi(FakeBox(2, [100, 448, 120, 468]))

    assert deteksi_objek._black_di_radar_garis_horizontal(di_dalam, 480)
    assert not deteksi_objek._black_di_radar_garis_horizontal(di_luar, 480)


def test_tunggu_black_hanya_transisi_saat_black_masuk_radar():
    status = deteksi_objek._StatusMisi("TUNGGU_BLACK", 0.0)

    perintah = deteksi_objek._fase_tunggu_black(status, False, True, 1.0)
    assert status.fase == "TUNGGU_BLACK"
    assert perintah == (deteksi_objek.config.LAJU_CARI_BLUE, 0.0)

    perintah = deteksi_objek._fase_tunggu_black(status, False, False, 1.5)
    assert status.fase == "TUNGGU_BLACK"
    assert perintah == (0.0, 0.0)

    perintah = deteksi_objek._fase_tunggu_black(status, True, True, 2.0)
    assert status.fase == "CARI_BLUE"
    assert perintah == (
        0.0,
        -deteksi_objek.config.LAJU_PUTAR_MISI_2,
    )


def test_gate_ketiga_membuka_fase_tunggu_black():
    status = deteksi_objek._StatusMisi(
        "GATE",
        0.0,
        gate_selesai=2,
        gate_pernah_dilewati=True,
        gate_hilang_sejak=10.0,
    )

    perintah = deteksi_objek._fase_gate(
        status,
        False,
        (0.0, 0.0),
        False,
        True,
        10.0 + deteksi_objek.config.DURASI_GATE_HILANG,
    )

    assert status.gate_selesai == 3
    assert status.fase == "TUNGGU_BLACK"
    assert perintah == (deteksi_objek.config.LAJU_CARI_BLUE, 0.0)


def test_gate_ketiga_dan_black_di_radar_langsung_memulai_belok():
    status = deteksi_objek._StatusMisi(
        "GATE",
        0.0,
        gate_selesai=2,
        gate_pernah_dilewati=True,
        gate_hilang_sejak=10.0,
    )

    perintah = deteksi_objek._fase_gate(
        status,
        False,
        (0.0, 0.0),
        True,
        True,
        10.0 + deteksi_objek.config.DURASI_GATE_HILANG,
    )

    assert status.gate_selesai == 3
    assert status.fase == "CARI_BLUE"
    assert perintah == (
        0.0,
        -deteksi_objek.config.LAJU_PUTAR_MISI_2,
    )


def test_gate_dihitung_setelah_hilang_selama_batas_waktu():
    gate_lewat, hilang_sejak, gate_pernah_dilewati = (
        deteksi_objek._perbarui_status_gate(False, True, None, 10.0)
    )
    assert (gate_lewat, hilang_sejak, gate_pernah_dilewati) == (
        False,
        10.0,
        True,
    )

    gate_lewat, hilang_sejak, gate_pernah_dilewati = (
        deteksi_objek._perbarui_status_gate(
            False,
            gate_pernah_dilewati,
            hilang_sejak,
            10.0 + deteksi_objek.config.DURASI_GATE_HILANG,
        )
    )
    assert (gate_lewat, hilang_sejak, gate_pernah_dilewati) == (
        True,
        None,
        False,
    )


def test_gate_tidak_dihitung_jika_kapal_belum_maju_melewatinya():
    assert deteksi_objek._perbarui_status_gate(False, False, None, 10.0) == (
        False,
        None,
        False,
    )


def test_dropout_deteksi_singkat_mereset_timer_hilang_gate():
    gate_lewat, hilang_sejak, gate_pernah_dilewati = (
        deteksi_objek._perbarui_status_gate(False, True, None, 10.0)
    )
    assert gate_lewat is False

    assert deteksi_objek._perbarui_status_gate(
        True, gate_pernah_dilewati, hilang_sejak, 10.5
    ) == (False, None, True)


def test_gate_baru_yang_terlihat_menggantikan_gate_lama_dihitung():
    pasangan_lama = {
        "hijau": (180.0, 200.0),
        "merah": (460.0, 200.0),
        "lebar_bola": 40.0,
    }
    pasangan_baru = {
        "hijau": (100.0, 210.0),
        "merah": (380.0, 210.0),
        "lebar_bola": 40.0,
    }
    status = deteksi_objek._StatusMisi(
        "GATE",
        0.0,
        gate_pernah_dilewati=True,
        gate_pasangan=pasangan_lama,
    )
    perintah = (deteksi_objek.config.LAJU_KEJAR, 0.0)

    deteksi_objek._fase_gate(
        status, True, perintah, False, True, 10.0, pasangan_baru
    )
    assert status.gate_selesai == 0

    deteksi_objek._fase_gate(
        status,
        True,
        perintah,
        False,
        True,
        10.0 + deteksi_objek.config.DURASI_GATE_HILANG,
        pasangan_baru,
    )

    assert status.gate_selesai == 1
    assert status.gate_pasangan is pasangan_baru
    assert status.gate_pernah_dilewati


def test_perubahan_kecil_posisi_pasangan_tidak_dianggap_gate_baru():
    pasangan_lama = {
        "hijau": (180.0, 200.0),
        "merah": (460.0, 200.0),
        "lebar_bola": 40.0,
    }
    pasangan_bergeser = {
        "hijau": (190.0, 205.0),
        "merah": (470.0, 205.0),
        "lebar_bola": 42.0,
    }

    assert deteksi_objek._pasangan_gate_sama(
        pasangan_lama, pasangan_bergeser
    )


def test_pilihan_gate_berubah_tetapi_gate_lama_masih_terdeteksi():
    pasangan_lama = {
        "hijau": (180.0, 200.0),
        "merah": (460.0, 200.0),
        "lebar_bola": 40.0,
    }
    pasangan_lama_bergeser = {
        "hijau": (190.0, 205.0),
        "merah": (470.0, 205.0),
        "lebar_bola": 42.0,
    }
    pasangan_terpilih = {
        "hijau": (100.0, 210.0),
        "merah": (380.0, 210.0),
        "lebar_bola": 40.0,
    }
    status = deteksi_objek._StatusMisi(
        "GATE",
        0.0,
        gate_pernah_dilewati=True,
        gate_pasangan=pasangan_lama,
    )
    perintah = (deteksi_objek.config.LAJU_KEJAR, 0.0)
    kandidat = [pasangan_lama_bergeser, pasangan_terpilih]

    deteksi_objek._fase_gate(
        status,
        True,
        perintah,
        False,
        True,
        10.0,
        pasangan_terpilih,
        kandidat,
    )
    deteksi_objek._fase_gate(
        status,
        True,
        perintah,
        False,
        True,
        10.0 + deteksi_objek.config.DURASI_GATE_HILANG,
        pasangan_terpilih,
        kandidat,
    )

    assert status.gate_selesai == 0
    assert status.gate_hilang_sejak is None


def test_foto_boxy_dimulai_saat_terlihat_setelah_black():
    assert deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None
    )
    assert deteksi_objek._perlu_simpan_foto_boxy(
        "DEKATI_BLUE", 1.0, 0, None, 10.0, True, 1, None
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "GATE", 10.0, 0, None, 10.0, True, 1, None
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "TUNGGU_BLACK", 10.0, 0, None, 10.0, True, 1, None
    )


def test_foto_pertama_menunggu_satu_detik_sejak_fase_black_selesai():
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 0.99, 0, None, 10.0, True, 1, None
    )
    assert deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None
    )


def test_foto_boxy_disimpan_tiga_kali_dengan_jeda_satu_detik():
    assert deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 1.0, 0, None, 10.0, True, 1, None
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 2.0, 1, 10.0, 10.99, True, 2, 1
    )
    assert deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 2.0, 1, 10.0, 11.0, True, 2, 1
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 3.0, 3, 12.0, 13.0, True, 4, 3
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 2.0, 1, 10.0, 11.0, False, 2, 1
    )
    assert not deteksi_objek._perlu_simpan_foto_boxy(
        "CARI_BLUE", 2.0, 1, 10.0, 11.0, True, 1, 1
    )
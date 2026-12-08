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
        names={0: "greenB", 1: "redB"},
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


def test_blue_yang_sudah_terlihat_tetap_menyelesaikan_belok_kiri():
    perintah = deteksi_objek._perintah_cari_blue(True, 1.0)

    assert perintah == (
        deteksi_objek.config.LAJU_CARI_BLUE,
        -deteksi_objek.config.LAJU_PUTAR,
    )


def test_blue_didekati_setelah_sudut_belok_kiri_tercapai():
    durasi_belok = (
        deteksi_objek.config.SUDUT_BELOK_KIRI
        / deteksi_objek.config.LAJU_PUTAR
    )

    assert deteksi_objek._perintah_cari_blue(True, durasi_belok) is None
    assert deteksi_objek._perintah_cari_blue(False, durasi_belok) == (
        deteksi_objek.config.LAJU_CARI_BLUE,
        0.0,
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


def test_foto_boxy_baru_dimulai_setelah_belok_selesai():
    durasi_belok = (
        deteksi_objek.config.SUDUT_BELOK_KIRI
        / deteksi_objek.config.LAJU_PUTAR
    )

    assert not deteksi_objek._boleh_mulai_foto_boxy(
        "CARI_BLUE", durasi_belok - 0.1, True
    )
    assert deteksi_objek._boleh_mulai_foto_boxy(
        "CARI_BLUE", durasi_belok, True
    )
    assert deteksi_objek._boleh_mulai_foto_boxy(
        "DEKATI_BLUE", 0.0, True
    )
    assert not deteksi_objek._boleh_mulai_foto_boxy(
        "GATE", durasi_belok, True
    )
    assert not deteksi_objek._boleh_mulai_foto_boxy(
        "DEKATI_BLUE", 0.0, False
    )


def test_burst_boxy_hanya_menyimpan_tiga_frame_berbeda():
    assert deteksi_objek._perlu_simpan_foto_boxy(True, 0, 1, None)
    assert not deteksi_objek._perlu_simpan_foto_boxy(True, 1, 1, 1)
    assert not deteksi_objek._perlu_simpan_foto_boxy(True, 3, 4, 3)
    assert not deteksi_objek._perlu_simpan_foto_boxy(False, 0, 1, None)
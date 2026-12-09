"""Aksi pendamping untuk menyimpan satu foto BoxY yang terlihat utuh.

Foto hanya diambil setelah bounding box BoxY tidak terpotong tepi frame,
ukurannya cukup besar, dan kondisi itu bertahan di beberapa frame baru.
"""

from datetime import datetime
from pathlib import Path

import config
from test.visi import nama_kelas
from kapal import KapalError

MAKS_FOTO = config.MAKS_FOTO_BOXY

FASE_FOTO = ("BELOK_KIRI", "CARI_BLUE", "DEKATI_BLUE")


def boxy_penuh(hasil, lebar_frame, tinggi_frame):
    """Ambil bbox BoxY terbesar yang cukup besar dan tidak terpotong frame."""
    if hasil.boxes is None:
        return None

    margin_x = lebar_frame * config.MARGIN_FRAME_BOXY
    margin_y = tinggi_frame * config.MARGIN_FRAME_BOXY
    luas_minimum = lebar_frame * tinggi_frame * config.LUAS_MIN_FRAME_BOXY
    kandidat = []
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOX_KUNING:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        lebar = x2 - x1
        tinggi = y2 - y1
        if (
            x1 < margin_x
            or y1 < margin_y
            or x2 > lebar_frame - margin_x
            or y2 > tinggi_frame - margin_y
            or lebar <= 0
            or tinggi <= 0
            or lebar * tinggi < luas_minimum
        ):
            continue
        kandidat.append((lebar * tinggi, (x1, y1, x2, y2)))
    if not kandidat:
        return None
    return max(kandidat, key=lambda item: item[0])[1]


def perlu_simpan_foto_boxy(
    fase,
    durasi_fase,
    jumlah_foto,
    frame_penuh_berturut,
):
    return (
        fase in FASE_FOTO
        and jumlah_foto < config.MAKS_FOTO_BOXY
        and durasi_fase >= config.JEDA_FOTO_BOXY
        and frame_penuh_berturut >= config.FRAME_PENUH_BERTURUT_BOXY
    )


class PotretBoxY:
    def __init__(self):
        self.jumlah = 0
        self.nomor_frame_terakhir = None
        self._frame_penuh_berturut = 0

    def proses(self, fase, pengamatan, sekarang):
        """Simpan satu foto setelah BoxY penuh terdeteksi di tiga frame baru.

        `fase` adalah fase aktif (butuh `.nama` dan `.durasi(sekarang)`);
        `pengamatan` bernilai None bila deteksi basi. Kembalikan True bila foto
        diambil.
        """
        if self.jumlah >= config.MAKS_FOTO_BOXY:
            return False
        if fase.nama not in FASE_FOTO or pengamatan is None:
            self._frame_penuh_berturut = 0
            self.nomor_frame_terakhir = None
            return False
        if pengamatan.nomor_frame == self.nomor_frame_terakhir:
            return False
        self.nomor_frame_terakhir = pengamatan.nomor_frame

        boxy_bbox = boxy_penuh(
            pengamatan.hasil,
            pengamatan.lebar,
            pengamatan.tinggi,
        )
        if boxy_bbox is None:
            self._frame_penuh_berturut = 0
            return False

        self._frame_penuh_berturut += 1
        if not perlu_simpan_foto_boxy(
            fase.nama,
            fase.durasi(sekarang),
            self.jumlah,
            self._frame_penuh_berturut,
        ):
            return False
        self._simpan(pengamatan)
        self.jumlah += 1
        print("BoxY utuh terdeteksi stabil; satu foto berhasil disimpan.")
        return True

    def _simpan(self, pengamatan):
        import cv2

        gambar = pengamatan.frame
        if gambar is None:
            raise KapalError("Frame BoxY tidak tersedia untuk disimpan.")
        folder = Path(config.FOLDER_FOTO)
        folder.mkdir(parents=True, exist_ok=True)
        nama_file = f"boxy_{datetime.now():%Y%m%d_%H%M%S_%f}.jpg"
        path_foto = folder / nama_file
        if not cv2.imwrite(str(path_foto), gambar):
            raise KapalError(f"Gagal menyimpan foto BoxY ke {path_foto}.")
        print(f"Foto BoxY disimpan: {path_foto}")
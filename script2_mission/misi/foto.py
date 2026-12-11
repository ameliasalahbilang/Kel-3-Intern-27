"""Aksi pendamping untuk memotret BoxY saat bbox-nya menyentuh garis tengah."""

from datetime import datetime
from pathlib import Path

import config
from deteksi.visi import nama_kelas
from kapal import KapalError

MAKS_FOTO = config.MAKS_FOTO_BOXY

FASE_FOTO = ("BELOK_KIRI", "CARI_BLUE", "DEKATI_BLUE")


def boxy_menyentuh_garis(hasil, lebar_frame):
    """Ambil bbox BoxY yang mencakup garis tengah vertikal frame."""
    if hasil.boxes is None:
        return None

    garis_tengah = lebar_frame // 2
    kandidat = []
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOX_KUNING:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        if x2 <= x1 or y2 <= y1:
            continue
        if x1 <= garis_tengah <= x2:
            tengah_box = (x1 + x2) / 2
            kandidat.append((abs(tengah_box - garis_tengah), (x1, y1, x2, y2)))
    if not kandidat:
        return None
    return min(kandidat, key=lambda item: item[0])[1]


class PotretBoxY:
    def __init__(self):
        self.jumlah = 0
        self.nomor_frame_terakhir = None

    def proses(self, fase, pengamatan):
        """Simpan foto saat bbox BoxY menyentuh garis tengah vertikal.

        `fase` adalah fase aktif (butuh `.nama`);
        `pengamatan` bernilai None bila deteksi basi. Kembalikan True bila foto
        diambil.
        """
        if self.jumlah >= config.MAKS_FOTO_BOXY:
            return False
        if fase.nama not in FASE_FOTO or pengamatan is None:
            self.nomor_frame_terakhir = None
            return False
        if pengamatan.nomor_frame == self.nomor_frame_terakhir:
            return False
        self.nomor_frame_terakhir = pengamatan.nomor_frame

        boxy_bbox = boxy_menyentuh_garis(
            pengamatan.hasil,
            pengamatan.lebar,
        )
        if boxy_bbox is None:
            return False

        self._simpan(pengamatan)
        self.jumlah += 1
        print("Bbox BoxY menyentuh garis tengah; foto berhasil disimpan.")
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
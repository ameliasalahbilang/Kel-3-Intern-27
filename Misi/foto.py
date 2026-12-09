"""Aksi pendamping untuk memotret BoxY saat titik tengahnya sejajar."""

from datetime import datetime
from pathlib import Path

import config
from test.visi import nama_kelas
from kapal import KapalError

MAKS_FOTO = config.MAKS_FOTO_BOXY

FASE_FOTO = ("BELOK_KIRI", "CARI_BLUE", "DEKATI_BLUE")


def boxy_di_tengah(hasil, lebar_frame):
    """Ambil bbox BoxY yang titik tengahnya dekat garis tengah vertikal."""
    if hasil.boxes is None:
        return None

    toleransi = lebar_frame * config.TOLERANSI_TENGAH_BOXY
    tengah_frame = lebar_frame / 2
    kandidat = []
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOX_KUNING:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        if x2 <= x1 or y2 <= y1:
            continue
        tengah_box = (x1 + x2) / 2
        selisih = abs(tengah_box - tengah_frame)
        if selisih <= toleransi:
            kandidat.append((selisih, (x1, y1, x2, y2)))
    if not kandidat:
        return None
    return min(kandidat, key=lambda item: item[0])[1]


class PotretBoxY:
    def __init__(self):
        self.jumlah = 0
        self.nomor_frame_terakhir = None
        self._pengamatan_terakhir = None

    def proses(self, fase, pengamatan):
        """Simpan satu foto saat titik tengah BoxY sejajar dengan garis tengah.

        `fase` adalah fase aktif (butuh `.nama`);
        `pengamatan` bernilai None bila deteksi basi. Kembalikan True bila foto
        diambil.
        """
        if pengamatan is not None:
            self._pengamatan_terakhir = pengamatan
        if self.jumlah >= config.MAKS_FOTO_BOXY:
            return False
        if fase.nama not in FASE_FOTO or pengamatan is None:
            self.nomor_frame_terakhir = None
            return False
        if pengamatan.nomor_frame == self.nomor_frame_terakhir:
            return False
        self.nomor_frame_terakhir = pengamatan.nomor_frame

        boxy_bbox = boxy_di_tengah(
            pengamatan.hasil,
            pengamatan.lebar,
        )
        if boxy_bbox is None:
            return False

        self._simpan(pengamatan)
        self.jumlah += 1
        print("Titik tengah BoxY sejajar dengan garis tengah; foto berhasil disimpan.")
        return True

    def simpan_cadangan_saat_selesai(self):
        """Simpan frame terbaru jika misi selesai tanpa foto saat sejajar."""
        if self.jumlah >= config.MAKS_FOTO_BOXY:
            return False
        if self._pengamatan_terakhir is None:
            raise KapalError("Tidak ada frame terbaru untuk foto cadangan BoxY.")
        self._simpan(self._pengamatan_terakhir)
        self.jumlah += 1
        print("Foto cadangan BoxY disimpan saat misi selesai.")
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
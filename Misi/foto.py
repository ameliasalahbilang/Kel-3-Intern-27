"""Misi 3: foto BoxY.

Ini AKSI pendamping, bukan fase berurutan. Foto diambil oportunistik selama
kapal belok kiri, mencari, atau mendekati blueB, kapan pun BoxY terlihat.
misi_utama.py memanggil `PotretBoxY.proses(...)` di setiap putaran.
"""

import time
from datetime import datetime
from pathlib import Path

import config
from deteksi.visi import kelas_terdeteksi
from kapal import KapalError

# Batas jumlah foto. Nilai ini sama dengan yang tertulis di kode sebelumnya
# (jumlah_foto < 5). Pesan terminal lama menyebut "3 foto"; sekarang pesannya
# mengikuti konstanta ini.
MAKS_FOTO = 5

# Fase tempat foto boleh diambil (BELOK_KIRI dulunya bagian dari CARI_BLUE).
FASE_FOTO = ("BELOK_KIRI", "CARI_BLUE", "DEKATI_BLUE")


def perlu_simpan_foto_boxy(
    fase,
    durasi_fase,
    jumlah_foto,
    waktu_foto_terakhir,
    sekarang,
    boxy_terlihat,
    nomor_frame,
    frame_terakhir,
):
    return (
        fase in FASE_FOTO
        and boxy_terlihat
        and jumlah_foto < MAKS_FOTO
        and (jumlah_foto > 0 or durasi_fase >= config.JEDA_FOTO_BOXY)
        and nomor_frame != frame_terakhir
        and (
            waktu_foto_terakhir is None
            or sekarang - waktu_foto_terakhir >= config.JEDA_FOTO_BOXY
        )
    )


class PotretBoxY:
    def __init__(self):
        self.jumlah = 0
        self.waktu_terakhir = None
        self.nomor_frame_terakhir = None

    def proses(self, fase, pengamatan, sekarang):
        """Ambil foto bila syaratnya terpenuhi. Kembalikan True bila foto diambil.

        `fase` adalah fase aktif (butuh `.nama` dan `.durasi(sekarang)`);
        `pengamatan` bernilai None bila deteksi basi.
        """
        if pengamatan is None:
            return False
        boxy_terlihat = config.KELAS_BOX_KUNING in kelas_terdeteksi(pengamatan.hasil)
        if not perlu_simpan_foto_boxy(
            fase.nama,
            fase.durasi(sekarang),
            self.jumlah,
            self.waktu_terakhir,
            sekarang,
            boxy_terlihat,
            pengamatan.nomor_frame,
            self.nomor_frame_terakhir,
        ):
            return False
        if self.jumlah == 0:
            print(
                f"BoxY terlihat setelah blackB; mulai mengambil "
                f"{MAKS_FOTO} foto dengan jeda {config.JEDA_FOTO_BOXY:g} detik."
            )
        self._simpan(pengamatan)
        self.jumlah += 1
        self.nomor_frame_terakhir = pengamatan.nomor_frame
        self.waktu_terakhir = time.monotonic()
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

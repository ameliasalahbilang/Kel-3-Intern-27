"""Kontrak bersama semua fase misi.

Sebuah fase adalah langkah MURNI: ia menerima pengamatan dan waktu, lalu
mengembalikan perintah gerak. Fase tidak menyentuh thread, kamera, maupun
kapal; semua itu urusan misi_utama.py. Karena itu tiap fase bisa dites hanya
dengan data deteksi buatan.
"""

from dataclasses import dataclass

import config


def _batasi_unit(nilai):
    return max(0.0, min(1.0, nilai))


def perintah_adaptif(
    error_x,
    laju_maju_maks,
    laju_belok_maks,
    kedekatan=0.0,
    laju_maju_min=0.0,
):
    """Skalakan laju putar dari error visual dan redam laju saat berbelok/dekat."""
    error_x = max(-1.0, min(1.0, error_x))
    kedekatan = _batasi_unit(kedekatan)
    belok = error_x * laju_belok_maks
    intensitas_belok = abs(error_x)
    faktor_maju = max(
        0.0,
        1.0
        - config.PENGURANGAN_KECEPATAN_BELOK * intensitas_belok
        - config.PENGURANGAN_KECEPATAN_DEKAT * kedekatan,
    )
    laju_maju_min = max(0.0, min(laju_maju_min, laju_maju_maks))
    maju = max(laju_maju_min, laju_maju_maks * faktor_maju)
    return maju, belok


@dataclass(frozen=True)
class Hasil:
    """Keluaran satu langkah fase.

    maju    : m/s, negatif berarti mundur
    belok   : derajat/detik, positif berarti ke kanan
    selesai : True bila fase ini tuntas dan fase berikutnya boleh mengambil alih
    """

    maju: float = 0.0
    belok: float = 0.0
    selesai: bool = False


class Fase:
    """Kelas dasar fase. Turunan wajib mengisi `nama` dan `langkah()`."""

    nama = "FASE"

    def __init__(self):
        self.waktu_mulai = None

    def mulai(self, sekarang, sebelumnya=None):
        """Dipanggil sekali saat fase mulai berjalan.

        `sebelumnya` adalah fase yang baru selesai (None untuk fase pertama),
        untuk fase yang perlu melanjutkan stopwatch pendahulunya.
        """
        self.waktu_mulai = sekarang

    def durasi(self, sekarang):
        """Detik sejak tahap aktif fase ini dimulai (dipakai fase foto)."""
        return sekarang - self.waktu_mulai

    def langkah(self, pengamatan, sekarang) -> Hasil:
        """`pengamatan` bernilai None bila deteksi belum ada atau sudah basi."""
        raise NotImplementedError


class Urutan:
    """Menjalankan daftar fase berurutan.

    Saat sebuah fase melapor `selesai`, fase berikutnya dimulai DAN langsung
    dipanggil pada putaran yang sama, memakai pengamatan yang sama. Perintah
    yang dipakai adalah milik fase yang baru mengambil alih, sehingga tidak ada
    putaran kontrol yang terbuang saat berganti fase.
    """

    def __init__(self, fases):
        self.fases = list(fases)
        self.indeks = 0
        self.selesai = False

    @property
    def aktif(self):
        return self.fases[self.indeks]

    def mulai(self, sekarang):
        self.aktif.mulai(sekarang)

    def langkah(self, pengamatan, sekarang) -> Hasil:
        hasil = self.aktif.langkah(pengamatan, sekarang)
        while hasil.selesai and self.indeks < len(self.fases) - 1:
            sebelumnya = self.aktif
            self.indeks += 1
            self.aktif.mulai(sekarang, sebelumnya)
            hasil = self.aktif.langkah(pengamatan, sekarang)
        if hasil.selesai:
            self.selesai = True
        return hasil

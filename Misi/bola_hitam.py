"""Misi 2: tunggu bola hitam di garis horizontal, lalu belok kiri perlahan.

Dua tahap dalam satu fase:
  TUNGGU_BLACK : saat blackB tidak terlihat, putar kiri untuk mencari; jika
                 terlihat di luar toleransi garis, maju pelan.
  BELOK_KIRI   : berputar ke kiri sebesar SUDUT_BELOK_KIRI (berbasis waktu:
                 SUDUT_BELOK_KIRI / LAJU_PUTAR_MISI_2 detik).
Fase selesai saat belok kiri tuntas, atau lebih awal bila blueB sudah terlihat
(perilaku yang sama dengan versi satu-file sebelumnya).
"""

import config
from deteksi.visi import kelas_terdeteksi, nama_kelas
from kapal import KapalError
from misi.dasar import Fase, Hasil


def black_di_radar_garis_horizontal(hasil, tinggi_frame):
    if hasil.boxes is None:
        return False

    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    toleransi_y = tinggi_frame * config.TOLERANSI_BOLA_HITAM_GARIS
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOLA_HITAM:
            continue
        _, y1, _, y2 = box.xyxy[0].tolist()
        tengah_y = (y1 + y2) / 2
        if abs(tengah_y - garis_y) <= toleransi_y:
            return True
    return False


def durasi_belok_minimum():
    """Detik berputar ke kiri sebelum boleh maju mencari blueB."""
    return config.SUDUT_BELOK_KIRI / config.LAJU_PUTAR_MISI_2


def perintah_belok_kiri():
    laju_maju = (
        0.0
        if config.MODEL_KENDARAAN == "katamaran"
        else config.LAJU_KOREKSI_ACKERMANN
    )
    return laju_maju, -config.LAJU_PUTAR_MISI_2


class BolaHitam(Fase):
    TUNGGU = "TUNGGU_BLACK"
    BELOK = "BELOK_KIRI"

    def __init__(self):
        super().__init__()
        self._tahap = self.TUNGGU
        self.mulai_belok = None  # dibaca Biru untuk menerusi batas waktu cari

    @property
    def nama(self):
        return self._tahap

    def durasi(self, sekarang):
        awal = self.mulai_belok if self._tahap == self.BELOK else self.waktu_mulai
        return sekarang - awal

    def langkah(self, pengamatan, sekarang):
        if self._tahap == self.TUNGGU:
            return self._tunggu_black(pengamatan, sekarang)
        return self._belok_kiri(pengamatan, sekarang)

    def _tunggu_black(self, pengamatan, sekarang):
        black_terlihat = (
            pengamatan is not None
            and config.KELAS_BOLA_HITAM in kelas_terdeteksi(pengamatan.hasil)
        )
        black_di_radar = black_terlihat and black_di_radar_garis_horizontal(
            pengamatan.hasil, pengamatan.tinggi
        )
        if black_di_radar:
            self._tahap = self.BELOK
            self.mulai_belok = sekarang
            print(
                "blackB masuk toleransi garis; mulai belok kiri perlahan."
            )
            return Hasil(*perintah_belok_kiri())
        if sekarang - self.waktu_mulai > config.DURASI_TUNGGU_BLACK:
            raise KapalError("Batas waktu menunggu deteksi blackB tercapai.")
        if pengamatan is not None:
            if not black_terlihat:
                return Hasil(*perintah_belok_kiri())
            return Hasil(config.LAJU_CARI_BLUE, 0.0)
        return Hasil(0.0, 0.0)

    def _belok_kiri(self, pengamatan, sekarang):
        durasi_cari = sekarang - self.mulai_belok
        blue_terlihat = (
            pengamatan is not None
            and config.KELAS_BOLA_BIRU in kelas_terdeteksi(pengamatan.hasil)
        )
        if blue_terlihat:
            return Hasil(0.0, 0.0, selesai=True)
        if durasi_cari > config.DURASI_CARI_BLUE:
            raise KapalError("Batas waktu mencari blueB tercapai.")
        if durasi_cari >= durasi_belok_minimum():
            return Hasil(0.0, 0.0, selesai=True)
        return Hasil(*perintah_belok_kiri())

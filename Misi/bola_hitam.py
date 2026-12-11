"""Misi 2: tempatkan bola hitam di kiri dan pada garis horizontal, lalu belok.

Dua tahap dalam satu fase:
  TUNGGU_BLACK : saat blackB tidak terlihat, scan kiri dengan laju rendah.
                 Jika terlihat di kanan garis vertikal, koreksi ke kanan
                 perlahan; setelah berada di kiri garis, maju sampai sejajar
                 horizontal.
  BELOK_KIRI   : berputar ke kiri sebesar SUDUT_BELOK_KIRI (berbasis waktu:
                 SUDUT_BELOK_KIRI / LAJU_PUTAR_MISI_2 detik).
Fase selesai saat belok kiri tuntas, atau lebih awal bila blueB sudah terlihat
(perilaku yang sama dengan versi satu-file sebelumnya).
"""

import config
from deteksi.visi import kelas_terdeteksi, nama_kelas
from kapal import KapalError
from misi.dasar import Fase, Hasil


def pusat_bola_hitam(hasil):
    if hasil.boxes is None:
        return []

    pusat = []
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOLA_HITAM:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        pusat.append(((x1 + x2) / 2, (y1 + y2) / 2))
    return pusat


def bola_hitam_terdekat_ke_acuan(hasil, lebar_frame, tinggi_frame):
    pusat = pusat_bola_hitam(hasil)
    if not pusat:
        return None

    garis_x = lebar_frame * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM
    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    return min(
        pusat,
        key=lambda titik: ((titik[0] - garis_x) / lebar_frame) ** 2
        + ((titik[1] - garis_y) / tinggi_frame) ** 2,
    )


def black_di_radar_garis_horizontal(hasil, tinggi_frame):
    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    toleransi_y = tinggi_frame * config.TOLERANSI_BOLA_HITAM_GARIS
    return any(
        abs(tengah_y - garis_y) <= toleransi_y
        for _, tengah_y in pusat_bola_hitam(hasil)
    )


def black_di_area_target(hasil, lebar_frame, tinggi_frame):
    pusat = bola_hitam_terdekat_ke_acuan(
        hasil, lebar_frame, tinggi_frame
    )
    return pusat is not None and _pusat_di_area_target(
        pusat, lebar_frame, tinggi_frame
    )


def _pusat_di_area_target(pusat, lebar_frame, tinggi_frame):
    garis_x = lebar_frame * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM
    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    toleransi_y = tinggi_frame * config.TOLERANSI_BOLA_HITAM_GARIS
    return (
        pusat[0] <= garis_x
        and abs(pusat[1] - garis_y) <= toleransi_y
    )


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


def perintah_scan_black():
    laju_maju = (
        0.0
        if config.MODEL_KENDARAAN == "katamaran"
        else config.LAJU_KOREKSI_ACKERMANN
    )
    return laju_maju, -config.LAJU_PUTAR_CARI_BLACK


def perintah_koreksi_bola_hitam(tengah_x, lebar_frame):
    garis_x = lebar_frame * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM
    error_x = max(0.0, (tengah_x - garis_x) / lebar_frame)
    belok = min(config.LAJU_PUTAR_MISI_2, error_x * config.LAJU_PUTAR_MISI_2)
    laju_maju = (
        0.0
        if config.MODEL_KENDARAAN == "katamaran"
        else config.LAJU_KOREKSI_ACKERMANN
    )
    return laju_maju, belok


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
        pusat_black = (
            bola_hitam_terdekat_ke_acuan(
                pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
            )
            if pengamatan is not None
            else None
        )
        black_terlihat = pusat_black is not None
        black_di_target = (
            black_terlihat
            and _pusat_di_area_target(
                pusat_black, pengamatan.lebar, pengamatan.tinggi
            )
        )
        if black_di_target:
            self._tahap = self.BELOK
            self.mulai_belok = sekarang
            print(
                "blackB masuk area target; mulai belok kiri perlahan."
            )
            return Hasil(*perintah_belok_kiri())
        if sekarang - self.waktu_mulai > config.DURASI_TUNGGU_BLACK:
            raise KapalError("Batas waktu menunggu deteksi blackB tercapai.")
        if pengamatan is not None:
            if not black_terlihat:
                return Hasil(config.LAJU_KOREKSI_ACKERMANN, 0.0)
            garis_x = (
                pengamatan.lebar * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM
            )
            if pusat_black[0] > garis_x:
                return Hasil(
                    *perintah_koreksi_bola_hitam(
                        pusat_black[0], pengamatan.lebar
                    )
                )
            return Hasil(config.LAJU_CARI_BLUE, 0.0)
        return Hasil(config.LAJU_KOREKSI_ACKERMANN, 0.0)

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

"""Misi 4: cari bola biru, lalu dekati sampai menyentuh garis horizontal.

Dua tahap dalam satu fase:
  CARI_BLUE   : maju pelan mencari blueB (belok kiri sudah dikerjakan BolaHitam).
  DEKATI_BLUE : arahkan kapal ke tengah frame dan maju pelan; selesai saat
                kotak blueB menyentuh garis horizontal putih.
"""

import config
from deteksi.visi import kelas_terdeteksi, nama_kelas
from kapal import KapalError
from misi.dasar import Fase, Hasil, perintah_adaptif


def bola_biru_terbesar(hasil, lebar_frame, tinggi_frame):
    if hasil.boxes is None:
        return None
    bola_terbesar = None
    luas_terbesar = 0.0
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != config.KELAS_BOLA_BIRU:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        luas = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        if luas > luas_terbesar:
            luas_terbesar = luas
            bola_terbesar = {
                "tengah_x_norm": ((x1 + x2) / 2) / lebar_frame,
                "atas_y_norm": y1 / tinggi_frame,
                "bawah_y_norm": y2 / tinggi_frame,
                "luas_norm": luas / (lebar_frame * tinggi_frame),
            }
    return bola_terbesar


def perintah_ke_bola_biru(bola_biru):
    error_x = 2 * bola_biru["tengah_x_norm"] - 1
    batas_mulai_lambat = config.AMBANG_LUAS_BOLA_BIRU * 0.1
    kedekatan = max(
        0.0,
        (bola_biru["luas_norm"] - batas_mulai_lambat)
        / (config.AMBANG_LUAS_BOLA_BIRU - batas_mulai_lambat),
    )
    laju_min = min(config.LAJU_KOREKSI_ACKERMANN, config.LAJU_CARI_BLUE)
    maju, belok = perintah_adaptif(
        error_x,
        config.LAJU_CARI_BLUE,
        config.LAJU_PUTAR,
        kedekatan,
        laju_min,
    )
    if abs(error_x) <= config.BATAS_TENGAH_KAMERA:
        return maju, 0.0
    if config.MODEL_KENDARAAN == "katamaran":
        return 0.0, belok
    return maju, belok


class Biru(Fase):
    CARI = "CARI_BLUE"
    DEKATI = "DEKATI_BLUE"

    def __init__(self):
        super().__init__()
        self._tahap = self.CARI
        self._awal_cari = None
        self._mulai_dekati = None

    @property
    def nama(self):
        return self._tahap

    def mulai(self, sekarang, sebelumnya=None):
        super().mulai(sekarang, sebelumnya)
        self._tahap = self.CARI
        # Batas waktu cari dihitung sejak belok kiri dimulai, bukan sejak selesai.
        awal = getattr(sebelumnya, "mulai_belok", None)
        self._awal_cari = sekarang if awal is None else awal

    def durasi(self, sekarang):
        awal = self._mulai_dekati if self._tahap == self.DEKATI else self._awal_cari
        return sekarang - awal

    def langkah(self, pengamatan, sekarang):
        if self._tahap == self.CARI:
            return self._cari_blue(pengamatan, sekarang)
        return self._dekati_blue(pengamatan, sekarang)

    def _cari_blue(self, pengamatan, sekarang):
        durasi_fase = sekarang - self._awal_cari
        blue_terlihat = (
            pengamatan is not None
            and config.KELAS_BOLA_BIRU in kelas_terdeteksi(pengamatan.hasil)
        )
        if blue_terlihat:
            self._tahap = self.DEKATI
            self._mulai_dekati = sekarang
            print("blueB terdeteksi setelah belok kiri; mulai pendekatan.")
            return Hasil(config.LAJU_KOREKSI_ACKERMANN, 0.0)
        if durasi_fase > config.DURASI_CARI_BLUE:
            raise KapalError("Batas waktu mencari blueB tercapai.")
        return Hasil(config.LAJU_CARI_BLUE, 0.0)

    def _dekati_blue(self, pengamatan, sekarang):
        if sekarang - self._mulai_dekati > config.DURASI_DEKATI_BLUE:
            raise KapalError("Batas waktu mendekati blueB tercapai.")
        bola_biru = (
            bola_biru_terbesar(pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi)
            if pengamatan is not None
            else None
        )
        if bola_biru is None:
            return Hasil(config.LAJU_KOREKSI_ACKERMANN, 0.0)
        menyentuh_garis = (
            bola_biru["atas_y_norm"]
            <= config.POSISI_GARIS_HORIZONTAL
            <= bola_biru["bawah_y_norm"]
        )
        error_x = 2 * bola_biru["tengah_x_norm"] - 1
        if menyentuh_garis and abs(error_x) <= config.BATAS_TENGAH_KAMERA:
            print(
                "blueB menyentuh garis horizontal putih; kapal berhenti "
                "dan beralih ke HOLD."
            )
            return Hasil(0.0, 0.0, selesai=True)
        maju, belok = perintah_ke_bola_biru(bola_biru)
        if menyentuh_garis:
            return Hasil(0.0, belok)
        return Hasil(maju, belok)

"""Penglihatan kapal: kamera, YOLO, dan jendela preview.

Modul ini TIDAK tahu apa-apa soal misi (gate, bola hitam, bola biru, foto).
Tugasnya hanya menyediakan "pengamatan terbaru": satu frame beserta hasil
mentah YOLO-nya. Setiap fase di misi/ menghitung sendiri apa yang ia butuhkan
dari pengamatan itu.

Pemakaian (lihat misi_utama.py):

    visi = Visi()                  # muat model, buka kamera, buat jendela
    try:
        visi.mulai_kamera()
        syarat = visi.pantau(fungsi_syarat)   # opsional, daftarkan sebelum mulai_deteksi
        visi.mulai_deteksi()
        pengamatan = visi.terbaru()           # Pengamatan atau None
        visi.tampilkan([("teks", (0, 255, 255))])
    finally:
        visi.tutup()

cv2 dan ultralytics baru diimpor saat Visi() dibuat, jadi modul ini aman
diimpor (misalnya oleh tes) di komputer yang belum memasangnya.
"""

import threading
import time
from dataclasses import dataclass
from typing import Any, Callable, List, Optional, Sequence, Tuple

import config
from kapal import KapalError


# ------------------------------------------------------------ data pengamatan
@dataclass(frozen=True)
class Pengamatan:
    """Satu hasil inferensi YOLO untuk satu frame."""

    nomor_frame: int
    waktu: float  # time.monotonic() saat inferensi selesai
    frame: Any  # frame mentah (untuk disimpan sebagai foto)
    plot: Any  # frame dengan kotak deteksi (untuk preview)
    hasil: Any  # hasil mentah ultralytics (hasil.boxes, hasil.names)
    lebar: int
    tinggi: int

    def basi(self, sekarang):
        """True bila sudah lebih tua dari BATAS_UMUR_DETEKSI."""
        return sekarang - self.waktu > config.BATAS_UMUR_DETEKSI


# ----------------------------------------------------- pembaca hasil mentah YOLO
def nama_kelas(hasil, box):
    return hasil.names[int(box.cls[0])]
def kelas_terdeteksi(hasil):
    if hasil.boxes is None:
        return set()
    return {nama_kelas(hasil, box) for box in hasil.boxes}


# -------------------------------------------------------- gambar garis panduan
def gambar_panduan(cv2, gambar, pasangan):
    tinggi, lebar = gambar.shape[:2]
    tengah_frame = lebar // 2
    garis_horizontal = round(tinggi * config.POSISI_GARIS_HORIZONTAL)
    toleransi_y = round(
        tinggi * config.TOLERANSI_BOLA_HITAM_GARIS
    )
    cv2.line(
        gambar,
        (tengah_frame, 0),
        (tengah_frame, tinggi - 1),
        (255, 255, 255),
        2,
    )
    garis_vertikal_black = round(
        lebar * config.POSISI_GARIS_VERTIKAL_BOLA_HITAM
    )
    cv2.line(
        gambar,
        (garis_vertikal_black, 0),
        (garis_vertikal_black, tinggi - 1),
        (255, 255, 0),
        2,
    )
    cv2.line(
        gambar,
        (0, garis_horizontal),
        (lebar - 1, garis_horizontal),
        (255, 255, 255),
        2,
    )
    for batas_y in (
        max(0, garis_horizontal - toleransi_y),
        min(tinggi - 1, garis_horizontal + toleransi_y),
    ):
        cv2.line(
            gambar,
            (0, batas_y),
            (lebar - 1, batas_y),
            (0, 165, 255),
            1,
        )
    if pasangan is not None:
        hijau = tuple(round(v) for v in pasangan["hijau"])
        merah = tuple(round(v) for v in pasangan["merah"])
        tengah = (round(pasangan["tengah_x"]), round(pasangan["tengah_y"]))
        cv2.line(gambar, hijau, merah, (0, 255, 255), 3)
        cv2.circle(gambar, tengah, 8, (255, 0, 255), -1)
    return gambar


# --------------------------------------------------------------------- Visi
class Visi:
    """Dua thread: satu membaca kamera, satu menjalankan YOLO.

    Semua data bersama dijaga satu kunci (`_kunci`). Kesalahan di thread
    dicatat dan dimunculkan lewat `periksa_error()` di thread utama.
    """

    NAMA_JENDELA = "Deteksi buoy (q untuk berhenti)"

    def __init__(self):
        try:
            import cv2
            from ultralytics import YOLO
        except ImportError as e:
            raise KapalError(
                "Dependensi kamera/YOLO belum ada. Pasang opencv-python dan ultralytics."
            ) from e

        self._cv2 = cv2
        self._models = {
            "awal": YOLO(config.MODEL_YOLO_AWAL),
            "akhir": YOLO(config.MODEL_YOLO_AKHIR),
        }
        self._model_aktif = "awal"
        self._kamera = cv2.VideoCapture(config.SUMBER_KAMERA)
        if not self._kamera.isOpened():
            self._kamera.release()
            raise KapalError(f"Tidak bisa membuka kamera/video: {config.SUMBER_KAMERA}")

        cv2.namedWindow(self.NAMA_JENDELA, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(self.NAMA_JENDELA, *config.UKURAN_PREVIEW)

        self._berhenti = threading.Event()
        self._kunci = threading.Lock()
        self._frame = None
        self._nomor_frame = 0
        self._pengamatan: Optional[Pengamatan] = None
        self._error: Optional[str] = None
        self._pantau: List[Tuple[Callable[[Pengamatan], bool], threading.Event]] = []

        fps = (
            self._kamera.get(cv2.CAP_PROP_FPS)
            if isinstance(config.SUMBER_KAMERA, str)
            else 0
        )
        self._jeda_frame = 1.0 / fps if fps and fps > 0 else 0.0

        self._thread_kamera = threading.Thread(target=self._baca_kamera, daemon=True)
        self._thread_deteksi: Optional[threading.Thread] = None

    # ---------------------------------------------------------- siklus hidup
    def mulai_kamera(self):
        self._thread_kamera.start()

    def mulai_deteksi(self):
        self._thread_deteksi = threading.Thread(target=self._deteksi, daemon=True)
        self._thread_deteksi.start()

    def tutup(self):
        self._berhenti.set()
        self._kamera.release()
        if self._thread_kamera.is_alive():
            self._thread_kamera.join(timeout=1.0)
        if self._thread_deteksi and self._thread_deteksi.is_alive():
            self._thread_deteksi.join(timeout=1.0)
        self._cv2.destroyAllWindows()

    def pakai_model(self, nama: str):
        """Ganti model YOLO aktif ('awal' atau 'akhir') secara aman antar-thread."""
        if nama not in self._models:
            raise KapalError(f"Nama model YOLO tidak dikenal: {nama}")
        with self._kunci:
            if self._model_aktif == nama:
                return
            self._model_aktif = nama
            self._pengamatan = None

    # -------------------------------------------------------------- kueri
    def ada_frame(self):
        with self._kunci:
            return self._frame is not None

    def terbaru(self) -> Optional[Pengamatan]:
        with self._kunci:
            return self._pengamatan

    @property
    def error(self):
        with self._kunci:
            return self._error

    def periksa_error(self):
        """Munculkan KapalError bila salah satu thread mencatat kesalahan."""
        pesan = self.error
        if pesan:
            raise KapalError(pesan)

    def pantau(self, syarat: Callable[[Pengamatan], bool]) -> threading.Event:
        """Daftarkan `syarat(pengamatan) -> bool`; kembalikan Event "pernah terpenuhi".

        Syarat dicek di thread YOLO pada SETIAP frame, jadi tidak ada kejadian
        singkat yang terlewat di antara dua pembacaan thread utama. Event tidak
        pernah dikosongkan lagi. Daftarkan sebelum mulai_deteksi().
        """
        kejadian = threading.Event()
        self._pantau.append((syarat, kejadian))
        return kejadian

    # ------------------------------------------------------------ preview
    def tampilkan(self, baris: Sequence[Tuple[str, Tuple[int, int, int]]] = (), pasangan=None):
        """Tampilkan frame terbaru + garis panduan + teks `baris` [(teks, warna BGR)].

        `pasangan` (opsional) dipakai untuk menggambar garis hijau-merah gate.
        Menekan tombol q memunculkan KapalError.
        """
        cv2 = self._cv2
        with self._kunci:
            pengamatan = self._pengamatan
            frame = self._frame
        if pengamatan is not None:
            gambar = pengamatan.plot.copy()
        elif frame is not None:
            gambar = frame.copy()
        else:
            return
        for i, (teks, warna) in enumerate(baris):
            posisi = (10, 28 + 27 * i)
            cv2.putText(
                gambar, teks, posisi, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4, cv2.LINE_AA
            )
            cv2.putText(
                gambar, teks, posisi, cv2.FONT_HERSHEY_SIMPLEX, 0.6, warna, 2, cv2.LINE_AA
            )
        cv2.imshow(self.NAMA_JENDELA, gambar)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            raise KapalError("Preview dihentikan dengan tombol q.")

    # -------------------------------------------------------- thread internal
    def _catat_error(self, pesan):
        with self._kunci:
            self._error = pesan

    def _baca_kamera(self):
        while not self._berhenti.is_set():
            try:
                berhasil, frame = self._kamera.read()
            except Exception as e:
                self._catat_error(f"Gagal membaca kamera/video: {e}")
                return
            if not berhasil:
                self._catat_error("Kamera/video terputus atau video mencapai akhir.")
                return
            with self._kunci:
                self._frame = frame
                self._nomor_frame += 1
            if self._jeda_frame and self._berhenti.wait(self._jeda_frame):
                return

    def _deteksi(self):
        nomor_terakhir = 0
        model_terakhir = None
        while not self._berhenti.is_set():
            with self._kunci:
                nomor_frame = self._nomor_frame
                model_aktif = self._model_aktif
                model = self._models[model_aktif]
                frame = (
                    self._frame
                    if (nomor_frame != nomor_terakhir or model_aktif != model_terakhir)
                    else None
                )
            if frame is None:
                self._berhenti.wait(0.01)
                continue

            nomor_terakhir = nomor_frame
            model_terakhir = model_aktif
            try:
                hasil = model.predict(
                    frame,
                    conf=config.CONFIDENCE_YOLO,
                    imgsz=config.UKURAN_INPUT_YOLO,
                    verbose=False,
                )[0]
                pengamatan = Pengamatan(
                    nomor_frame=nomor_frame,
                    waktu=time.monotonic(),
                    frame=frame,
                    plot=hasil.plot(),
                    hasil=hasil,
                    lebar=frame.shape[1],
                    tinggi=frame.shape[0],
                )
                terpenuhi = [
                    kejadian
                    for syarat, kejadian in self._pantau
                    if not kejadian.is_set() and syarat(pengamatan)
                ]
            except Exception as e:
                self._catat_error(f"Inferensi YOLO gagal: {e}")
                return
            with self._kunci:
                if self._model_aktif != model_aktif:
                    continue
                self._pengamatan = pengamatan
            for kejadian in terpenuhi:
                kejadian.set()

"""Titik masuk misi visual: gate -> bola hitam -> bola biru (+ foto BoxY).

Jalankan dari folder root repository:

    python misi_utama.py

File ini hanya merangkai bagian-bagiannya:
  test/visi.py        kamera + YOLO + preview  -> "pengamatan terbaru"
  misi/validasi.py       pemeriksaan nilai config.py
  misi/gate.py           fase 1: tiga gate hijau-merah
  misi/bola_hitam.py     fase 2: tunggu blackB, belok kiri
  misi/biru.py           fase 3: cari dan dekati blueB
  misi/foto.py           aksi pendamping: foto BoxY
Pengaturan ada di config.py, kontrol kapal di kapal.py (keduanya tidak diubah).
"""

import time

import config
from deteksi.visi import Visi
from kapal import KapalError, cek_batas, jalankan
from misi import bola_hitam, gate
from misi.biru import Biru
from misi.bola_hitam import BolaHitam
from misi.dasar import Urutan
from misi.foto import MAKS_FOTO, PotretBoxY
from misi.gate import Gate
from misi.validasi import validasi_config

WARNA_FASE = (0, 255, 255)
WARNA_YA = (0, 255, 0)
WARNA_TIDAK = (0, 0, 255)


_waktu_tampil_terakhir = None


def _hitung_fps():
    global _waktu_tampil_terakhir
    sekarang = time.monotonic()
    if _waktu_tampil_terakhir is None:
        _waktu_tampil_terakhir = sekarang
        return 0.0
    selisih = sekarang - _waktu_tampil_terakhir
    _waktu_tampil_terakhir = sekarang
    return (1.0 / selisih) if selisih > 0 else 0.0


def _tampilkan(visi, teks_fase, hasil=None):
    """Gambar preview: teks fase, FPS, dan arah gerak/derajat belok."""
    fps = _hitung_fps()
    baris = [
        (f"FASE: {teks_fase}", WARNA_FASE),
        (f"FPS: {fps:.1f}", WARNA_FASE),
    ]
    if hasil is not None:
        if hasil.belok > 0:
            baris.append((f"BELOK: KANAN {abs(hasil.belok):.1f} deg/s", WARNA_FASE))
        elif hasil.belok < 0:
            baris.append((f"BELOK: KIRI {abs(hasil.belok):.1f} deg/s", WARNA_FASE))
        else:
            baris.append(("ARAH: LURUS", WARNA_FASE))
    visi.tampilkan(baris)


def _label_fase(fase):
    if isinstance(fase, Gate):
        return f"{fase.nama} {fase.jumlah_gate}/{fase.JUMLAH_GATE}"
    return fase.nama


def _tunggu_frame_awal(kapal, visi):
    batas = time.monotonic() + config.BATAS_TUNGGU_KAMERA
    while time.monotonic() < batas:
        visi.periksa_error()
        if visi.ada_frame():
            return
        kapal.baca(timeout=0.1)
        _tampilkan(visi, "MENUNGGU_KAMERA")
    raise KapalError("Tidak menerima frame awal dari kamera/video.")


def _tunggu_gate(kapal, visi, gate_terdeteksi):
    batas = time.monotonic() + config.BATAS_TUNGGU_DETEKSI
    while not gate_terdeteksi.is_set() and time.monotonic() < batas:
        visi.periksa_error()
        _tampilkan(visi, "MENCARI_GATE")
        kapal.baca(timeout=0.1)
    visi.periksa_error()
    if not gate_terdeteksi.is_set():
        raise KapalError(
            "Gate atau buoy untuk memulai pencarian tidak terdeteksi sebelum "
            "batas waktu. Dibutuhkan pasangan greenB-redB yang aman atau "
            "deteksi salah satu warna buoy."
        )


def misi(kapal):
    validasi_config()
    visi = Visi()
    try:
        kapal.minta_telemetri()
        visi.mulai_kamera()
        _tunggu_frame_awal(kapal, visi)

        gate_terdeteksi = visi.pantau(gate.pencarian_gate_dapat_dimulai)
        visi.mulai_deteksi()
        _tunggu_gate(kapal, visi, gate_terdeteksi)

        kapal.set_mode("GUIDED")
        kapal.pastikan_armed()
        print("Deteksi buoy ditemukan. Misi dimulai untuk mencari gate.")
        print(f"Foto BoxY akan disimpan di: {config.FOLDER_FOTO}")

        urutan = Urutan([Gate(), BolaHitam(), Biru()])
        potret = PotretBoxY()
        urutan.mulai(time.monotonic())
        model_aktif = "awal"

        terakhir_kirim = 0.0
        while not urutan.selesai:
            visi.periksa_error()

            sekarang = time.monotonic()
            pengamatan = visi.terbaru()
            if pengamatan is not None and pengamatan.basi(sekarang):
                pengamatan = None  # deteksi basi dianggap tidak ada

            potret.proses(urutan.aktif, pengamatan)
            hasil = urutan.langkah(pengamatan, sekarang)
            target_model = "awal" if isinstance(urutan.aktif, Gate) else "akhir"
            if target_model != model_aktif:
                model_aktif = target_model
                if hasattr(visi, "pakai_model"):
                    visi.pakai_model(model_aktif)
                print(f"Beralih ke model YOLO: {model_aktif}")
            _tampilkan(visi, _label_fase(urutan.aktif), hasil)

            cek_batas(hasil.maju, hasil.belok)
            if sekarang - terakhir_kirim >= config.DURASI_KONTROL:
                if hasattr(kapal, "kirim_gerak"):
                    kapal.baca(timeout=0.001)
                    if getattr(kapal, "mode", "GUIDED") != "GUIDED":
                        raise KapalError(
                            f"Mode berubah ke {kapal.mode}. Program berhenti."
                        )
                    if not getattr(kapal, "armed", True):
                        raise KapalError("Kapal DISARMED. Program berhenti.")
                    kapal.kirim_gerak(hasil.maju, hasil.belok)
                else:
                    kapal.gerak(hasil.maju, hasil.belok, config.DURASI_KONTROL)
                terakhir_kirim = sekarang
            time.sleep(0.01)
        print(
            f"Misi buoy selesai. Foto BoxY tersimpan: "
            f"{potret.jumlah}/{MAKS_FOTO} di {config.FOLDER_FOTO}"
        )
    finally:
        visi.tutup()


if __name__ == "__main__":
    jalankan(misi, bergerak=True)
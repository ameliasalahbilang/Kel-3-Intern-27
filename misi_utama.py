"""Titik masuk misi visual: gate -> bola hitam -> bola biru (+ foto BoxY).

Jalankan dari folder root repository:

    python misi_utama.py

File ini hanya merangkai bagian-bagiannya:
  deteksi/visi.py        kamera + YOLO + preview  -> "pengamatan terbaru"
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


def _tampilkan(visi, teks_fase):
    """Gambar preview: teks fase, status blackB, dan garis hijau-merah gate."""
    pengamatan = visi.terbaru()
    black_di_radar = False
    pasangan = None
    if pengamatan is not None:
        black_di_radar = bola_hitam.black_di_radar_garis_horizontal(
            pengamatan.hasil, pengamatan.tinggi
        )
        pasangan = gate.pasangan_terdekat_tengah(
            pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
        )
    teks_black = (
        f"BLACK RADAR +/-{config.TOLERANSI_BOLA_HITAM_GARIS:.0%}: "
        f"{'YA' if black_di_radar else 'TIDAK'}"
    )
    visi.tampilkan(
        [
            (f"FASE: {teks_fase}", WARNA_FASE),
            (teks_black, WARNA_YA if black_di_radar else WARNA_TIDAK),
        ],
        pasangan,
    )


def _label_fase(fase):
    if isinstance(fase, Gate):
        return f"{fase.nama} {fase.gate_selesai}/{fase.jumlah_gate}"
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
        _tampilkan(visi, f"MENCARI_GATE 0/{config.JUMLAH_GATE_MISI_PERTAMA}")
        kapal.baca(timeout=0.1)
    visi.periksa_error()
    if not gate_terdeteksi.is_set():
        raise KapalError(
            "Gate aman tidak terdeteksi sebelum batas waktu. Dibutuhkan "
            "pasangan greenB dan redB dengan celah yang cukup; satu buoy "
            "atau dua buoy dengan warna sama tidak akan membuat kapal maju."
        )


def misi(kapal):
    validasi_config()
    visi = Visi()
    try:
        kapal.minta_telemetri()
        visi.mulai_kamera()
        _tunggu_frame_awal(kapal, visi)

        gate_terdeteksi = visi.pantau(gate.gate_aman_terlihat)
        visi.mulai_deteksi()
        _tunggu_gate(kapal, visi, gate_terdeteksi)

        kapal.set_mode("GUIDED")
        kapal.pastikan_armed()
        print("Pasangan buoy terdeteksi. Misi dimulai dari gate merah-hijau.")
        print(f"Foto BoxY akan disimpan di: {config.FOLDER_FOTO}")

        urutan = Urutan([Gate(), BolaHitam(), Biru()])
        potret = PotretBoxY()
        urutan.mulai(time.monotonic())

        while not urutan.selesai:
            visi.periksa_error()
            _tampilkan(visi, _label_fase(urutan.aktif))

            sekarang = time.monotonic()
            pengamatan = visi.terbaru()
            if pengamatan is not None and pengamatan.basi(sekarang):
                pengamatan = None  # deteksi basi dianggap tidak ada

            potret.proses(urutan.aktif, pengamatan, sekarang)
            hasil = urutan.langkah(pengamatan, sekarang)

            cek_batas(hasil.maju, hasil.belok)
            kapal.gerak(hasil.maju, hasil.belok, config.DURASI_KONTROL)
        print(
            f"Misi buoy selesai. Foto BoxY tersimpan: "
            f"{potret.jumlah}/{MAKS_FOTO} di {config.FOLDER_FOTO}"
        )
    finally:
        visi.tutup()


if __name__ == "__main__":
    jalankan(misi, bergerak=True)

"""Profil awal kapal fisik; belum dipakai otomatis oleh misi_utama.py.

Sebelum dipakai, ganti ALAMAT dan SUMBER_KAMERA sesuai perangkat yang diuji.
Nilai laju operasional sengaja lebih rendah dari batas keras 2 m/s.
"""

from pathlib import Path


ROOT = Path(__file__).resolve().parent

# ---------------------------------------------------------------- koneksi
# SITL di device lain  : "tcp:192.168.1.20:5762"  (isi dengan IP Device B)
# SITL di device ini   : "tcp:127.0.0.1:5762"
# Pixhawk lewat USB    : "/dev/ttyACM0" (Linux) atau "COM5" (Windows)
ALAMAT = "tcp:127.0.0.1:5762" 
BAUD = 115200  
ID_PROGRAM = 254
BATAS_HEARTBEAT = 5.0 


# Batas keras perintah, bukan kecepatan misi yang akan selalu dipakai.
BATAS_KECEPATAN = 2.0
BATAS_BELOK = 12.0
BATAS_JARAK = 10.0  # belum diterapkan di misi visual

DURASI_CEK = 10
UBAH_PARAMETER = {}  # biarkan kosong; parameter autopilot tersimpan permanen
DAFTAR_GERAK = []

# Ganti 0 jika kamera kapal bukan kamera pertama yang dikenali Windows.
SUMBER_KAMERA = 0
MODEL_YOLO = str(ROOT / "deteksi" / "best_openvino_model")
CONFIDENCE_YOLO = 0.5
KELAS_BOX_KUNING = "BoxY"
KELAS_BOLA_HITAM = "blackB"
KELAS_BOLA_BIRU = "blueB"
KELAS_BUOY_HIJAU = "greenB"
KELAS_BUOY_MERAH = "redB"
UKURAN_INPUT_YOLO = 512
UKURAN_PREVIEW = (640, 480)
MODEL_KENDARAAN = "ackermann"

POSISI_GARIS_HORIZONTAL = 0.8
TOLERANSI_BOLA_HITAM_GARIS = 0.15
POSISI_GARIS_VERTIKAL_BOLA_HITAM = 0.1
BATAS_TENGAH_KAMERA = 0.15
TOLERANSI_TEPI_BUOY = 0.05
BATAS_SELISIH_Y_BUOY = 0.15
RASIO_BUKA_AMAN_GATE = 1.0
AMBANG_LUAS_BOLA_BIRU = 0.30

# Kecepatan awal misi; naikkan bertahap setelah uji terikat dan uji air terbuka.
LAJU_KEJAR = 0.5
LAJU_KOREKSI_ACKERMANN = 0.3
LAJU_PUTAR = 8.0
LAJU_PUTAR_CARI_BLACK = 4.0
LAJU_PUTAR_MISI_2 = 8.0
LAJU_CARI_BLUE = 0.3
SUDUT_BELOK_KIRI = 90.0
PENGURANGAN_KECEPATAN_BELOK = 0.6
PENGURANGAN_KECEPATAN_DEKAT = 0.5

DURASI_KONTROL = 0.2
BATAS_UMUR_DETEKSI = 0.7
BATAS_TUNGGU_KAMERA = 10.0
BATAS_TUNGGU_DETEKSI = 120.0
DURASI_TUNGGU_BLACK = 120.0
DURASI_CARI_BLUE = 120.0
DURASI_DEKATI_BLUE = 120.0
DURASI_GATE_HILANG = 1.0
DURASI_MAJU_BUTA_GATE = 1.0
BATAS_WAKTU_GATE = 120.0
RASIO_UKURAN_BUOY_PASANGAN = 2.0
TOLERANSI_LACAK_GATE = 0.08
MAKS_FOTO_BOXY = 1
FOLDER_FOTO = str(ROOT / "captures")

LAJU_WAYPOINT = 0.5
SISI_PERSEGI = 15
RADIUS_SAMPAI = 3.0

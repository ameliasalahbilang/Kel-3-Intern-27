"""Semua pengaturan program. Ubah nilai di file ini, simpan, lalu jalankan script."""

from pathlib import Path

# ---------------------------------------------------------------- koneksi
# SITL di device lain  : "tcp:192.168.1.20:5762"  (isi dengan IP Device B)
# SITL di device ini   : "tcp:127.0.0.1:5762"
# Pixhawk lewat USB    : "/dev/ttyACM0" (Linux) atau "COM5" (Windows)
ALAMAT = "/dev/ttyACM0" # masi pake SITL, kenapa bang? karena masi pake 127 & 5762, nanti kalo udah kapal landas, pake "COM5" atau "/dev/ttyACM0"
BAUD = 115200  # hanya untuk port serial, radio telemetri biasanya 57600

ID_PROGRAM = 254  # jangan 255, itu ID Mission Planner
BATAS_HEARTBEAT = 5.0  # detik tanpa heartbeat sebelum dianggap putus

# -------------------------------------------------------------- batas aman
# Naikkan hanya setelah kapal terbukti stabil.
BATAS_KECEPATAN = 2.0  # m/s
BATAS_BELOK = 45.0  # derajat/detik
BATAS_JARAK = 200.0  # meter, titik terjauh yang boleh dituju KapalMudah

# ------------------------------------------------------ 01_cek_koneksi.py
DURASI_CEK = 10  # detik

# ---------------------------------------------------- 02_set_kecepatan.py
# Kosong berarti hanya membaca. Nilai yang ditulis TERSIMPAN PERMANEN.
# Contoh: UBAH_PARAMETER = {"WP_SPEED": 1.5, "MOT_THR_MAX": 60}
# CRUISE_THROTTLE --> waktu di kapal asli, by default udah jadi 75 walau di sini kita set 9.
# MOT_THR_MAX --> buat kapal asli, set jadi 100, 60 kedikitan, kita pake 60 karena buat simulasi di MP
# kedua param di atas(CRUISE_THROTTLE dan MOT_THR_MAX) itu nilainya cuma kesimpen di FC buat simulasi, jadi waktu ngerun kapal gaperlu ngubah lagi, karena di kapal pake value default, CRUISE_THROTTLE di 75 dan MOT_THR_MAX di 100
# waktu ngerun file 02_set_kecepatan.py dan di terminal muncul list parameter saat ini, itu nilai param untuk simulator, begitu juga param-param yang di confignya MP
UBAH_PARAMETER = {}

# ------------------------------------------------------ 03_gerak_kapal.py
# (maju m/s, belok derajat/detik, durasi detik)
# maju negatif = mundur, belok positif = kanan
# Daftar ini diulang terus sampai Ctrl+C ditekan.
# (maju m/s, belok derajat/detik, durasi detik)
DAFTAR_GERAK = [
    (0.0, 11, 2),    # lurus
    (1.0, 15, 6),    # belok kanan
    (1.0, -15, 6),   # belok kiri
    (0.0, 0, 3),     # berhenti
]

# -------------------------------------------------- 04_deteksi_objek.py
# Gunakan indeks webcam atau path file video.
SUMBER_KAMERA = 0 #"C:/Users/HP/Downloads/202612072052.mp4"
MODEL_YOLO_AWAL = str(
    Path(__file__).resolve().parent / "deteksi" / "yoloawal" / "best_openvino_model"
)
MODEL_YOLO_AKHIR = str(
    Path(__file__).resolve().parent / "deteksi" / "yoloakhir" / "best_openvino_model"
)
MODEL_YOLO = MODEL_YOLO_AWAL
CONFIDENCE_YOLO = 0.5  # confidence 5%
KELAS_BOX_KUNING = "BoxY"
KELAS_BOLA_HITAM = "blackB"
KELAS_BOLA_BIRU = "blueB"
KELAS_BUOY_HIJAU = "greenB"
KELAS_BUOY_MERAH = "redB"
UKURAN_INPUT_YOLO = 512
UKURAN_PREVIEW = (640, 480)  # lebar, tinggi jendela
MODEL_KENDARAAN = "ackermann"  # "katamaran" atau "ackermann"
POSISI_GARIS_HORIZONTAL = 0.8  # posisi garis dari atas frame (0.8 = 80%)
TOLERANSI_BOLA_HITAM_GARIS = 0.15  # toleransi vertikal blackB dari garis
POSISI_GARIS_VERTIKAL_BOLA_HITAM = 0.1  # garis acuan x dari kiri frame
BATAS_TENGAH_KAMERA = 0.15  # proporsi setengah lebar area tengah
TOLERANSI_TEPI_BUOY = 0.05  # redam belok saat buoy mendekati tepi frame
BATAS_SELISIH_Y_BUOY = 0.15  # pasangan harus berada pada kedalaman visual serupa
RASIO_BUKA_AMAN_GATE = 1.0  # celah antarbouy minimal selebar buoy terbesar
AMBANG_LUAS_BOLA_BIRU = 0.30  # proporsi frame; berhenti pada pendekatan dekat
LAJU_KEJAR = 2.0  # m/s, maju di antara pasangan buoy
LAJU_KOREKSI_ACKERMANN = 0.8  # m/s saat mengoreksi arah tanpa berhenti total
LAJU_PUTAR = 45.0  # derajat/detik, target di kiri/kanan
LAJU_PUTAR_CARI_BLACK = 12.0  # derajat/detik; scan kiri saat blackB tidak terlihat
LAJU_PUTAR_MISI_2 = 30.0  # derajat/detik; belok kiri perlahan setelah blackB
LAJU_CARI_BLUE = 1.0  # m/s, bergerak pelan supaya belokan kapal terasa
SUDUT_BELOK_KIRI = 90.0  # derajat minimum sebelum mulai mendekati blueB
PENGURANGAN_KECEPATAN_BELOK = 0.6  # proporsi pengurangan laju saat koreksi arah
PENGURANGAN_KECEPATAN_DEKAT = 0.5  # proporsi pengurangan laju saat target dekat
DURASI_KONTROL = 0.2  # detik; interval pendek agar MAVLink terus diproses
BATAS_UMUR_DETEKSI = 1.0  # detik; deteksi basi membuat kapal berhenti
BATAS_TUNGGU_KAMERA = 10.0  # detik untuk frame awal
BATAS_TUNGGU_DETEKSI = 120.0  # detik menunggu deteksi buoy sebelum arm
DURASI_TUNGGU_BLACK = 120.0  # batas waktu menunggu blackB setelah gate
DURASI_CARI_BLUE = 120.0  # batas waktu belok kiri mencari blueB
DURASI_DEKATI_BLUE = 120.0  # batas waktu mendekati blueB
DURASI_GATE_HILANG = 2.0  # gate hilang sebelum garis selama ini -> dianggap terlewati


#ilangin gasi
DURASI_MAJU_BUTA_GATE = 3.0  # detik maju lurus setelah gate dihitung


BATAS_WAKTU_GATE = 120.0  # detik; batas mencari atau mendekati satu gate sebelum misi berhenti
RASIO_UKURAN_BUOY_PASANGAN = 2.0  # lebar kotak hijau dan merah satu gate maksimal berbeda sekian kali
TOLERANSI_LACAK_GATE = 0.08  # proporsi lebar frame; pergeseran maksimal gate yang dilacak antar pengamatan
MAKS_FOTO_BOXY = 1  # jumlah maksimum foto BoxY yang disimpan
FOLDER_FOTO = str(Path(__file__).resolve().parent / "captures")

# --------------------------------------------------------- 05_waypoint.py
LAJU_WAYPOINT = 1.5  # m/s
SISI_PERSEGI = 15  # meter, antara 5 dan 50
RADIUS_SAMPAI = 3.0  # meter
# Kel-3-Intern-27: Misi ASV Visual

Program misi kapal otonom (ArduPilot Rover/Boat, katamaran Ackermann) yang melewati tiga gate hijau-merah, menunggu bola hitam (`blackB`), berbelok kiri, lalu mendekati bola biru (`blueB`) sambil memotret kotak kuning (`BoxY`). Deteksi objek memakai YOLO (OpenVINO) dari kamera atau video.

## Menjalankan

Jalankan selalu dari folder root repository:

```bash
pip install -r requirements.txt
python misi_utama.py
```

1. Atur `config.py` (alamat kapal `ALAMAT`, `SUMBER_KAMERA`, `MODEL_YOLO`, `MODEL_KENDARAAN`, laju, dan batas waktu).
2. `misi_utama.py` memvalidasi `config.py`, membuka kamera dan model YOLO OpenVINO, lalu **menunggu gate aman atau salah satu warna buoy terdeteksi** sebelum masuk mode `GUIDED` dan `ARM`.
3. Misi berjalan otomatis dengan pengiriman perintah MAVLink tiap `DURASI_KONTROL` (`0.2` detik) secara non-blocking agar preview tetap responsif. Tekan `q` di jendela preview atau `Ctrl+C` untuk berhenti; kapal otomatis di-`HOLD` dan disarm.

## Menjalankan Versi Dua Model YOLO (`script2_mission/`)

Folder `script2_mission/` adalah skrip cadangan yang memisahkan deteksi menjadi dua model YOLO OpenVINO:

```bash
cd script2_mission
python misi_utama.py
```

- **`deteksi/yoloawal/best_openvino_model/`** (`greenB`, `redB`): aktif otomatis saat pra-arm dan sepanjang fase `Gate`.
- **`deteksi/yoloakhir/best_openvino_model/`** (`BoxY`, `blackB`, `blueB`): aktif otomatis begitu fase `Gate` selesai untuk menjalankan `BolaHitam`, `Biru`, dan pemotretan `BoxY`.
- Kedua model dimuat sejak awal di `deteksi/visi.py` dan diganti secara *thread-safe* lewat `visi.pakai_model("awal" | "akhir")` tanpa jeda loading di tengah misi.

## Struktur Proyek

```text
config.py                     semua pengaturan misi, kamera, batas aman, dan laju
kapal.py                      pembungkus pymavlink: koneksi, mode, arm, kirim_gerak
misi_utama.py                 titik masuk utama; loop preview, FPS, dan pengiriman MAVLink
requirements.txt              daftar dependensi Python
deteksi/
  visi.py                     thread kamera + thread YOLO + jendela preview
  best_openvino_model/        model YOLO26n format OpenVINO (5 kelas)
  test_deteksi_object.py      unit test logika misi (tanpa kapal/kamera)
  test_biru_alignment.py      unit test alignment fase Biru
  uji_kesetaraan.py           skrip pembanding lama (tidak dipakai di alur utama)
misi/
  dasar.py                    kontrak fase (Hasil, Fase, Urutan)
  validasi.py                 validasi_config() sebelum misi dimulai
  gate.py                     fase 1: melewati hingga 3 gate greenB-redB
  bola_hitam.py               fase 2: tunggu blackB di area target, lalu belok kiri 90°
  biru.py                     fase 3: cari dan dekati blueB hingga menyentuh garis
  foto.py                     aksi pendamping: memotret BoxY saat menyentuh garis tengah
  test_bola_hitam.py          unit test lama untuk fase BolaHitam
script2_mission/              versi misi cadangan dengan dua model YOLO (yoloawal & yoloakhir)
captures/                     folder penyimpanan otomatis foto BoxY
```

## Cara Kerja

`Visi` menjalankan dua *thread* (pembaca kamera dan inferensi YOLO) dan menyediakan **pengamatan terbaru**: frame kamera, hasil mentah YOLO, serta dimensi frame. Modul ini tidak menyimpan logika misi; setiap fase menghitung keputusannya sendiri.

Setiap fase mengikuti kontrak:

```python
class Fase:
    def langkah(self, pengamatan, sekarang) -> Hasil(maju, belok, selesai)
```

`pengamatan` bernilai `None` bila deteksi belum tersedia atau lebih tua dari `BATAS_UMUR_DETEKSI` (`1.0` detik). `Urutan` menjalankan `[Gate(), BolaHitam(), Biru()]`: saat sebuah fase mengembalikan `selesai=True`, fase berikutnya langsung dimulai dan dipanggil pada putaran yang sama. `PotretBoxY.proses(...)` dipanggil di setiap putaran dan aktif pada fase `BELOK_KIRI`, `CARI_BLUE`, dan `DEKATI_BLUE`.

| Fase / Aksi | Tahap | Logika & Kriteria Selesai |
|---|---|---|
| `Gate` | `MENCARI`, `MENDEKATI`, `LEWAT` | Mengunci pasangan `greenB`–`redB` terdekat dengan `koridor_aman`. Hanya satu warna terlihat -> scan (`greenB` kanan, `redB` kiri). Terhitung lewat jika kedua pusat bbox masuk rentang garis horizontal (`0.8 ± 0.15`), atau hilang selama `DURASI_GATE_HILANG` (`2.0` detik). Selesai setelah 3 gate, atau setelah 2/3 gate jika tidak ada pasangan selama `2.0` detik. |
| `BolaHitam` | `TUNGGU_BLACK`, `BELOK_KIRI` | Menuju `blackB` hingga berada di kiri garis vertikal (`x <= 0.1`) dan rentang garis horizontal (`0.8 ± 0.15`), lalu berbelok kiri `SUDUT_BELOK_KIRI` (`90°`). Selesai saat belok tuntas atau `blueB` sudah terlihat. |
| `Biru` | `CARI_BLUE`, `DEKATI_BLUE` | Menyelesaikan sisa belok kiri (jika perlu), lalu mendekati `blueB` terbesar ke tengah frame hingga bbox menyentuh garis horizontal (`0.8`), lalu berhenti (`HOLD`). |
| `PotretBoxY` | aksi pendamping | Memotret frame mentah saat bbox `BoxY` memotong garis tengah vertikal (`x1 <= lebar/2 <= x2`), maksimal `MAKS_FOTO_BOXY` (`1` foto). |

## Kendali Gerak

- **Mode `ackermann`:** Kapal tidak berhenti di tempat saat mengoreksi arah, melakukan scan satu warna, atau saat deteksi belum tersedia—kecepatan maju minimal memakai `LAJU_KOREKSI_ACKERMANN` (`0.8 m/s`).
- **Belok proporsional & redaman tepi:** Pada `Gate` dan `Biru`, laju belok diskalakan terhadap jarak target ke garis vertikal tengah (maksimal `±LAJU_PUTAR`, `45°/s`). Khusus `Gate`, belok diredam saat buoy mendekati `TOLERANSI_TEPI_BUOY` (`5%` tepi layar) agar target tidak keluar frame.

## Tes

```bash
pip install pytest
python -m pytest deteksi/test_deteksi_object.py
```

Tes memakai objek deteksi dan kapal tiruan sehingga tidak membutuhkan kamera, model YOLO, maupun koneksi MAVLink.
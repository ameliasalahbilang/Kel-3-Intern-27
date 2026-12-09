# Kel-3-Intern-27: Misi ASV visual

Program misi kapal (ArduPilot Rover/Boat, dua thruster) yang melewati tiga gate
hijau-merah, menunggu bola hitam, belok kiri, lalu mendekati bola biru sambil
memotret kotak kuning (BoxY). Deteksi memakai YOLO (OpenVINO) dari kamera atau video.

## Menjalankan

Selalu dari folder root repository:

    pip install pymavlink opencv-python ultralytics
    python misi_utama.py

1. Atur `config.py` (alamat kapal, `SUMBER_KAMERA`, `MODEL_YOLO`, laju, batas waktu).
2. `misi_utama.py` memvalidasi config, membuka kamera dan YOLO, lalu **menunggu gate
   yang aman terdeteksi** sebelum GUIDED dan arm.
3. Misi berjalan otomatis. Tekan `q` di jendela preview atau `Ctrl+C` untuk berhenti;
   kapal otomatis di-HOLD dan disarm.

Skrip latihan di `settings/` mengimpor `config` dan `kapal` dari root, jadi jalankan
dengan `PYTHONPATH=.` (PowerShell: `$env:PYTHONPATH="."`), misalnya
`python settings/01_cek_koneksi.py`.

## Struktur

    config.py              semua pengaturan (tidak diubah oleh pemecahan misi)
    kapal.py               pembungkus pymavlink: koneksi, mode, arm, gerak (tidak diubah)
    misi_utama.py          satu-satunya titik masuk; loop tipis
    test/
      visi.py              kamera + YOLO + preview -> "pengamatan terbaru"
      test_deteksi_object.py   tes logika misi (tanpa kapal/kamera)
      best_openvino_model/     model YOLO
    misi/
      dasar.py             kontrak fase (Hasil, Fase, Urutan)
      validasi.py          validasi_config()
      gate.py              fase 1: tiga gate hijau-merah
      bola_hitam.py        fase 2: tunggu blackB, belok kiri 90 derajat
      biru.py              fase 3: cari blueB, dekati sampai menyentuh garis
      foto.py              aksi pendamping: foto BoxY
    pra_uji/              pra-uji koneksi, parameter, dan gerak

## Cara kerja

`Visi` memegang dua thread (kamera dan YOLO) dan hanya menyediakan **pengamatan
terbaru**: frame + hasil mentah YOLO. Ia tidak tahu apa-apa soal gate atau bola.
Tiap fase menghitung sendiri yang ia perlukan dari hasil mentah itu.

Setiap fase memenuhi kontrak yang sama dan tidak menyentuh thread, kamera, maupun kapal:

    class Fase:
        def langkah(self, pengamatan, sekarang) -> Hasil(maju, belok, selesai)

`pengamatan` bernilai `None` bila deteksi belum ada atau lebih tua dari
`BATAS_UMUR_DETEKSI`. `Urutan` menjalankan `[Gate(), BolaHitam(), Biru()]`: saat sebuah
fase `selesai`, fase berikutnya mulai dan langsung dipanggil pada putaran yang sama.
`PotretBoxY.proses(...)` dipanggil di setiap putaran (BoxY bisa terlihat di fase mana pun
sesudah gate, jadi foto bukan fase berurutan).

| Fase / aksi | Tahap | Selesai ketika |
|---|---|---|
| `Gate` | GATE (count/3) | pusat bbox greenB dan redB sama-sama berada dalam rentang toleransi garis horizontal pada frame yang sama; pasangan yang hilang sebelum itu dihitung terlewati setelah 2 detik |
| `BolaHitam` | TUNGGU_BLACK, BELOK_KIRI | belok kiri `SUDUT_BELOK_KIRI` tuntas (atau blueB terlihat) |
| `Biru` | CARI_BLUE, DEKATI_BLUE | kotak blueB menyentuh garis horizontal |
| `PotretBoxY` | aksi | maksimal `foto.MAKS_FOTO` foto, jeda `JEDA_FOTO_BOXY` |

Menambah fase baru: buat kelas turunan `Fase` di `misi/`, isi `nama` dan `langkah()`,
lalu masukkan ke daftar `Urutan([...])` di `misi_utama.py`.

## Tes

    pip install pytest
    python -m pytest

Tes memakai hasil deteksi buatan; tidak perlu kamera, YOLO, atau kapal.

## Catatan

- Belok kiri berbasis waktu (`SUDUT_BELOK_KIRI / LAJU_PUTAR_MISI_2` detik), bukan kompas.
  Kalau respons kapal berbeda dari perkiraan, sudut sebenarnya bisa meleset.
- Batas jumlah foto ada di `misi/foto.py` (`MAKS_FOTO`), bukan di `config.py`.

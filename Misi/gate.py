"""Fase gate: melewati tiga pasangan buoy hijau-merah.

Satu gate = sepasang buoy greenB + redB. Pusat bounding box kedua buoy harus
berada di rentang garis horizontal yang sama untuk menghitung gate. Jika
pasangan hilang sebelum itu, tunggu DURASI_GATE_HILANG sebelum menganggapnya terlewati.

  MENCARI   : belum ada gate yang dikunci. Pilih pasangan buoy yang paling dekat
              ke KAPAL; begitu celahnya aman, gate itu dikunci sebagai target.
  MENDEKATI : arahkan titik tengah gate ke garis vertikal tengah frame lalu maju.
              Yang diikuti selalu gate yang dikunci, bukan pasangan lain yang
              kebetulan tampak lebih dekat ke garis horizontal.
  LEWAT     : gate terhitung; kapal maju lurus DURASI_MAJU_BUTA_GATE detik
              sebelum kembali mencari.

Fase ini selesai setelah tiga gate terhitung. Setelah 2/3, bila pencarian tidak
menemukan pasangan selama DURASI_GATE_HILANG, fase selesai tanpa memaksa hitungan
gate ketiga.

Aturan pasangan buoy (lihat `semua_pasangan`): selisih y kecil, celah positif,
ukuran kotak hijau dan merah mirip (kedalaman sama), dan tiap buoy dipakai
paling banyak satu pasangan, sehingga hijau gate dekat tidak dipasangkan dengan
merah gate jauh.

Deteksi basi (pengamatan None) menghentikan kapal dan membekukan waktu "gate
hilang" dan "maju buta", jadi gangguan YOLO tidak disalahartikan sebagai gate
yang sudah dilewati. Batas waktu (BATAS_WAKTU_GATE) memakai jam nyata.
"""

import config
from deteksi.visi import nama_kelas
from misi.dasar import Fase, Hasil, perintah_adaptif
from kapal import KapalError


# ------------------------------------------------------------ membentuk pasangan
def _daftar_buoy(hasil, kelas):
    daftar = []
    for box in hasil.boxes:
        if nama_kelas(hasil, box) != kelas:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        daftar.append(
            {
                "x1": x1,
                "x2": x2,
                "x": (x1 + x2) / 2,
                "y": (y1 + y2) / 2,
                "lebar": x2 - x1,
            }
        )
    return daftar


def semua_pasangan(hasil, lebar_frame, tinggi_frame):
    """Semua pasangan greenB-redB yang masuk akal sebagai satu gate.

    Calon pasangan diurutkan dari yang paling serasi (selisih y dan selisih
    ukuran kecil), lalu dipilih satu per satu; buoy yang sudah dipakai tidak
    boleh dipakai pasangan lain.
    """
    if hasil.boxes is None:
        return []

    hijau = _daftar_buoy(hasil, config.KELAS_BUOY_HIJAU)
    merah = _daftar_buoy(hasil, config.KELAS_BUOY_MERAH)

    calon = []
    for i, bh in enumerate(hijau):
        for j, bm in enumerate(merah):
            selisih_y = abs(bh["y"] - bm["y"])
            if selisih_y > tinggi_frame * config.BATAS_SELISIH_Y_BUOY:
                continue
            kiri, kanan = sorted((bh, bm), key=lambda buoy: buoy["x"])
            jarak_buka = kanan["x1"] - kiri["x2"]
            if jarak_buka <= 0:
                continue
            terkecil = max(min(bh["lebar"], bm["lebar"]), 1e-6)
            rasio_ukuran = max(bh["lebar"], bm["lebar"]) / terkecil
            if rasio_ukuran > config.RASIO_UKURAN_BUOY_PASANGAN:
                continue
            biaya = selisih_y / tinggi_frame + (rasio_ukuran - 1.0)
            calon.append((biaya, i, j, jarak_buka))
    calon.sort(key=lambda item: item[0])

    pasangan = []
    hijau_terpakai = set()
    merah_terpakai = set()
    for _, i, j, jarak_buka in calon:
        if i in hijau_terpakai or j in merah_terpakai:
            continue
        hijau_terpakai.add(i)
        merah_terpakai.add(j)
        bh, bm = hijau[i], merah[j]
        lebar_bola = max(bh["lebar"], bm["lebar"])
        tengah_x = (bh["x"] + bm["x"]) / 2
        tengah_y = (bh["y"] + bm["y"]) / 2
        jarak_tengah = (
            ((tengah_x - lebar_frame / 2) / lebar_frame) ** 2
            + ((tengah_y - tinggi_frame / 2) / tinggi_frame) ** 2
        )
        pasangan.append(
            {
                "tengah_x": tengah_x,
                "tengah_y": tengah_y,
                "hijau": (bh["x"], bh["y"]),
                "merah": (bm["x"], bm["y"]),
                "lebar_bola": lebar_bola,
                "koridor_aman": jarak_buka >= lebar_bola * config.RASIO_BUKA_AMAN_GATE,
                "jarak_tengah": jarak_tengah,
                "lebar_frame": lebar_frame,
            }
        )
    return pasangan


def pilih_terdekat(pasangan):
    """Pasangan yang paling dekat ke kapal: tengah_y terbesar (paling bawah di frame).

    Bila seri, pilih yang titik tengahnya paling dekat ke pusat frame.
    """
    if not pasangan:
        return None
    return min(pasangan, key=lambda p: (-p["tengah_y"], p["jarak_tengah"]))


def pasangan_terdekat_tengah(hasil, lebar_frame, tinggi_frame):
    """Pasangan terdekat ke kapal, dengan daftar semua kandidat di `pasangan_kandidat`."""
    pasangan = semua_pasangan(hasil, lebar_frame, tinggi_frame)
    terpilih = pilih_terdekat(pasangan)
    if terpilih is None:
        return None
    terpilih = dict(terpilih)
    terpilih["pasangan_kandidat"] = [dict(p) for p in pasangan]
    return terpilih


# --------------------------------------------------------------------- kendali
def perintah_dari_pasangan(pasangan, lebar_frame):
    """Arahkan titik tengah gate ke garis vertikal tengah frame."""
    if pasangan is None:
        return 0.0, 0.0
    if not pasangan["koridor_aman"]:
        return 0.0, 0.0

    error_x = (pasangan["tengah_x"] - lebar_frame / 2) / (lebar_frame / 2)
    rasio_lebar = pasangan.get("lebar_bola", 0.0) / lebar_frame
    kedekatan = max(0.0, min(1.0, (rasio_lebar - 0.1) / 0.25))
    laju_min = (
        config.LAJU_KOREKSI_ACKERMANN
        if config.MODEL_KENDARAAN == "ackermann"
        else 0.0
    )
    maju_adaptif, belok = perintah_adaptif(
        error_x,
        config.LAJU_KEJAR,
        config.LAJU_PUTAR,
        kedekatan,
        laju_min,
    )
    toleransi = config.BATAS_TENGAH_KAMERA
    if abs(error_x) <= toleransi:
        return maju_adaptif, 0.0
    if belok < 0:
        jarak_tepi = min(pasangan["hijau"][0], pasangan["merah"][0])
    elif belok > 0:
        jarak_tepi = lebar_frame - max(
            pasangan["hijau"][0], pasangan["merah"][0]
        )
    else:
        jarak_tepi = lebar_frame
    batas_tepi = lebar_frame * config.TOLERANSI_TEPI_BUOY
    belok *= max(0.0, min(1.0, jarak_tepi / batas_tepi))
    if config.MODEL_KENDARAAN == "katamaran":
        return 0.0, belok
    return maju_adaptif, belok


# ------------------------------------------------------------- melacak satu gate
def pasangan_gate_sama(pasangan_lama, pasangan_baru):
    """True bila kedua pasangan tampak sebagai gate yang sama pada dua pengamatan.

    Tiap buoy boleh bergeser paling jauh `batas` piksel. `batas` adalah yang
    terbesar dari lebar buoy dan TOLERANSI_LACAK_GATE x lebar frame, sebab saat
    kapal berputar, buoy jauh yang kecil bisa bergeser lebih dari lebarnya
    sendiri di antara dua pengamatan.
    """
    if pasangan_lama is None or pasangan_baru is None:
        return False

    batas = max(pasangan_lama["lebar_bola"], pasangan_baru["lebar_bola"])
    lebar_frame = pasangan_baru.get("lebar_frame")
    if lebar_frame:
        batas = max(batas, config.TOLERANSI_LACAK_GATE * lebar_frame)
    batas_kuadrat = batas**2
    for warna in ("hijau", "merah"):
        x_lama, y_lama = pasangan_lama[warna]
        x_baru, y_baru = pasangan_baru[warna]
        if (x_lama - x_baru) ** 2 + (y_lama - y_baru) ** 2 > batas_kuadrat:
            return False
    return True


def _jarak_kuadrat(pasangan_a, pasangan_b):
    total = 0.0
    for warna in ("hijau", "merah"):
        xa, ya = pasangan_a[warna]
        xb, yb = pasangan_b[warna]
        total += (xa - xb) ** 2 + (ya - yb) ** 2
    return total


def cari_pasangan_sama(target, kandidat):
    """Kandidat yang sama dengan `target` (yang paling dekat bila ada beberapa), atau None."""
    terbaik = None
    jarak_terbaik = None
    for calon in kandidat:
        if not pasangan_gate_sama(target, calon):
            continue
        jarak = _jarak_kuadrat(target, calon)
        if jarak_terbaik is None or jarak < jarak_terbaik:
            terbaik, jarak_terbaik = calon, jarak
    return terbaik


def gate_aman_terlihat(pengamatan):
    """Syarat pra-arm: ada pasangan greenB-redB dengan celah cukup lebar."""
    pasangan = pasangan_terdekat_tengah(
        pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
    )
    return pasangan is not None and pasangan["koridor_aman"]


def arah_pencarian_satu_warna(hasil):
    """Arah scan saat hanya satu warna buoy terdeteksi: hijau kanan, merah kiri."""
    if hasil.boxes is None:
        return 0
    warna = {nama_kelas(hasil, box) for box in hasil.boxes}
    hijau = config.KELAS_BUOY_HIJAU in warna
    merah = config.KELAS_BUOY_MERAH in warna
    if hijau and not merah:
        return 1
    if merah and not hijau:
        return -1
    return 0


def pencarian_gate_dapat_dimulai(pengamatan):
    """Gate aman boleh langsung dikunci; satu warna buoy memulai scan pencarian."""
    return gate_aman_terlihat(pengamatan) or bool(
        arah_pencarian_satu_warna(pengamatan.hasil)
    )


def perintah_belok_pencarian(arah, hasil_deteksi=None, lebar_frame=None):
    """Belok di tempat untuk katamaran, atau maju koreksi untuk Ackermann."""
    intensitas = 1.0
    if hasil_deteksi is not None and lebar_frame:
        kelas = (
            config.KELAS_BUOY_HIJAU if arah > 0 else config.KELAS_BUOY_MERAH
        )
        pusat_x = []
        for box in hasil_deteksi.boxes:
            if nama_kelas(hasil_deteksi, box) == kelas:
                x1, _, x2, _ = box.xyxy[0].tolist()
                pusat_x.append((x1 + x2) / 2)
        if pusat_x:
            intensitas = max(
                0.2,
                min(
                    1.0,
                    abs(sum(pusat_x) / len(pusat_x) - lebar_frame / 2)
                    / (lebar_frame / 2),
                ),
            )
    maju, belok = perintah_adaptif(
        arah * intensitas,
        config.LAJU_KOREKSI_ACKERMANN,
        config.LAJU_PUTAR,
        laju_maju_min=0.0,
    )
    if config.MODEL_KENDARAAN == "katamaran":
        maju = 0.0
    return maju, belok


# ------------------------------------------------------------------------ fase
class Gate(Fase):
    nama = "GATE"
    JUMLAH_GATE = 3

    MENCARI = "MENCARI"
    MENDEKATI = "MENDEKATI"
    LEWAT = "LEWAT"

    def __init__(self):
        super().__init__()
        self._tahap = self.MENCARI
        self._target = None  # pasangan gate yang dikunci
        self._arah_pencarian = 0
        self._pernah_maju = False  # kapal sempat maju menuju target
        self._lama_hilang = None  # detik target hilang (None: target terlihat)
        self._lama_lewat = 0.0  # detik maju buta pada tahap LEWAT
        self._lama_tanpa_pasangan = 0.0
        self._waktu_terakhir = None
        self._segar_sebelumnya = True
        self._mulai_tahap = None  # jam nyata saat tahap MENCARI/MENDEKATI dimulai
        self._jumlah_gate = 0

    @property
    def tahap(self):
        return self._tahap

    @property
    def jumlah_gate(self):
        return self._jumlah_gate

    def mulai(self, sekarang, sebelumnya=None):
        super().mulai(sekarang, sebelumnya)
        self._waktu_terakhir = sekarang
        self._mulai_tahap = sekarang

    def langkah(self, pengamatan, sekarang):
        dt = 0.0 if self._waktu_terakhir is None else max(0.0, sekarang - self._waktu_terakhir)
        self._waktu_terakhir = sekarang
        self._periksa_batas_waktu(sekarang)
        if pengamatan is None:
            # Jangan bergerak membabi buta; waktu ini tidak dihitung sebagai
            # gate hilang atau maju buta.
            self._segar_sebelumnya = False
            return Hasil(0.0, 0.0)
        if not self._segar_sebelumnya:
            dt = 0.0  # kapal diam pada selang sebelumnya
        self._segar_sebelumnya = True

        baru_mencari = False
        if self._tahap == self.LEWAT:
            hasil = self._lewat(dt, sekarang)
            if hasil is not None:
                return hasil
            # Gate ini tuntas dan masih ada gate lagi: lanjut mencari pada
            # putaran yang sama, memakai pengamatan yang sama.
            # Interval dt yang sama tidak dihitung ulang sebagai waktu tanpa gate.
            baru_mencari = True

        pasangan = semua_pasangan(pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi)
        if self._tahap == self.MENCARI:
            if self._jumlah_gate == self.JUMLAH_GATE - 1:
                if pasangan:
                    self._lama_tanpa_pasangan = 0.0
                elif not baru_mencari:
                    self._lama_tanpa_pasangan += dt
                    if self._lama_tanpa_pasangan >= config.DURASI_GATE_HILANG:
                        print(
                            "Tidak ada pasangan gate selama "
                            f"{config.DURASI_GATE_HILANG:g} detik; fase gate selesai."
                        )
                        return Hasil(0.0, 0.0, selesai=True)
            return self._cari(
                pasangan, pengamatan.hasil, pengamatan.lebar, sekarang
            )
        return self._dekati(pasangan, pengamatan.lebar, pengamatan.tinggi, dt)

    # ------------------------------------------------------------------ tahap
    def _periksa_batas_waktu(self, sekarang):
        """Jam nyata: berlaku juga saat deteksi basi supaya kapal tidak diam selamanya."""
        if self._tahap == self.LEWAT:
            return
        if sekarang - self._mulai_tahap <= config.BATAS_WAKTU_GATE:
            return
        if self._tahap == self.MENCARI:
            raise KapalError("Batas waktu mencari gate tercapai.")
        raise KapalError("Batas waktu mendekati gate tercapai.")

    def _cari(self, pasangan, hasil_deteksi, lebar_frame, sekarang):
        terdekat = pilih_terdekat(pasangan)
        if terdekat is not None and terdekat["koridor_aman"]:
            perintah = perintah_dari_pasangan(terdekat, lebar_frame)
            self._tahap = self.MENDEKATI
            self._mulai_tahap = sekarang
            self._target = terdekat
            self._arah_pencarian = 0
            self._pernah_maju = False
            self._lama_hilang = None
            print(
                "Pasangan gate terkunci; mulai mendekati."
            )
            self._catat_maju(perintah)
            return Hasil(*perintah)

        arah_terdeteksi = arah_pencarian_satu_warna(hasil_deteksi)
        if arah_terdeteksi:
            if arah_terdeteksi != self._arah_pencarian:
                warna = "greenB" if arah_terdeteksi > 0 else "redB"
                arah = "kanan" if arah_terdeteksi > 0 else "kiri"
                print(f"Hanya {warna} terdeteksi; scan berbelok ke {arah}.")
            self._arah_pencarian = arah_terdeteksi
            return Hasil(
                *perintah_belok_pencarian(
                    self._arah_pencarian, hasil_deteksi, lebar_frame
                )
            )
        if terdekat is not None:
            if self._arah_pencarian:
                return Hasil(*perintah_belok_pencarian(self._arah_pencarian))
            return Hasil(*perintah_dari_pasangan(terdekat, lebar_frame))
        if self._arah_pencarian:
            return Hasil(*perintah_belok_pencarian(self._arah_pencarian))
        return Hasil(0.0, 0.0)

    def _dekati(self, pasangan, lebar_frame, tinggi_frame, dt):
        cocok = cari_pasangan_sama(self._target, pasangan)
        if cocok is not None:
            self._target = cocok
            self._lama_hilang = None
            if self._pasangan_mengenai_rentang_garis(cocok, tinggi_frame):
                return self._hitung_gate()
            perintah = perintah_dari_pasangan(cocok, lebar_frame)
            self._catat_maju(perintah)
            return Hasil(*perintah)

        # Target tidak terlihat. Pasangan lain yang tampak diabaikan: kapal
        # belum tentu sudah melewati gate yang dikunci.
        if self._lama_hilang is None:
            self._lama_hilang = 0.0
        else:
            self._lama_hilang += dt
        if self._lama_hilang < config.DURASI_GATE_HILANG:
            # Mungkin hanya dropout atau buoy keluar dari frame: jangan berhenti
            # di depan gate, pertahankan arah.
            return Hasil(config.LAJU_KEJAR if self._pernah_maju else config.LAJU_KOREKSI_ACKERMANN, 0.0)
        print(
            f"Pasangan gate hilang selama {config.DURASI_GATE_HILANG:g} detik; "
            "dianggap terlewati."
        )
        return self._hitung_gate()

    @staticmethod
    def _pasangan_mengenai_rentang_garis(pasangan, tinggi_frame):
        """True bila pusat bbox greenB dan redB sama-sama di rentang garis."""
        garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
        toleransi_y = tinggi_frame * config.TOLERANSI_BOLA_HITAM_GARIS
        tengah_hijau_y = pasangan["hijau"][1]
        tengah_merah_y = pasangan["merah"][1]
        return (
            abs(tengah_hijau_y - garis_y) <= toleransi_y
            and abs(tengah_merah_y - garis_y) <= toleransi_y
        )

    def _hitung_gate(self):
        self._jumlah_gate += 1
        print(f"Gate {self._jumlah_gate}/{self.JUMLAH_GATE} terlewati.")
        if self._jumlah_gate >= self.JUMLAH_GATE:
            return Hasil(0.0, 0.0, selesai=True)
        self._tahap = self.LEWAT
        self._lama_lewat = 0.0
        return Hasil(config.LAJU_KEJAR, 0.0)

    #ini sambungan dari config durasi lewat tadi
    def _lewat(self, dt, sekarang):
        """Maju lurus melewati gate, lalu mulai mencari gate berikutnya."""
        self._lama_lewat += dt
        if self._lama_lewat < config.DURASI_MAJU_BUTA_GATE:
            return Hasil(config.LAJU_KEJAR, 0.0)
        print("Gate terlampaui; lanjut mencari.")
        self._lepas_target(sekarang)
        return None

    # ----------------------------------------------------------------- bantu
    def _catat_maju(self, perintah):
        if perintah[0] > 0:
            self._pernah_maju = True

    def _lepas_target(self, sekarang):
        self._tahap = self.MENCARI
        self._mulai_tahap = sekarang
        self._target = None
        self._arah_pencarian = 0
        self._pernah_maju = False
        self._lama_hilang = None
        self._lama_lewat = 0.0
        self._lama_tanpa_pasangan = 0.0

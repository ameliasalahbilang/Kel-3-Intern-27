"""Misi 1: melewati tiga gate hijau-merah.

Fase `Gate` menghitung sendiri pasangan buoy dari hasil mentah YOLO. Satu gate
dihitung "terlampaui" bila pasangannya hilang dari frame selama
DURASI_GATE_HILANG setelah kapal sempat maju menuju pasangan itu.
"""

import config
from deteksi.visi import nama_kelas
from misi.dasar import Fase, Hasil


def pasangan_terdekat_tengah(hasil, lebar_frame, tinggi_frame):
    boxes = hasil.boxes
    if boxes is None:
        return None

    hijau = []
    merah = []
    for box in boxes:
        kelas = nama_kelas(hasil, box)
        if kelas == config.KELAS_BUOY_HIJAU:
            hijau.append(box)
        elif kelas == config.KELAS_BUOY_MERAH:
            merah.append(box)

    pasangan = []
    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    for box_hijau in hijau:
        x1, y1, x2, y2 = box_hijau.xyxy[0].tolist()
        tengah_hijau = ((x1 + x2) / 2, (y1 + y2) / 2)
        for box_merah in merah:
            mx1, my1, mx2, my2 = box_merah.xyxy[0].tolist()
            tengah_merah = ((mx1 + mx2) / 2, (my1 + my2) / 2)
            if abs(tengah_hijau[1] - tengah_merah[1]) > (
                tinggi_frame * config.BATAS_SELISIH_Y_BUOY
            ):
                continue
            kiri, kanan = sorted(
                ((x1, x2), (mx1, mx2)), key=lambda batas: (batas[0] + batas[1]) / 2
            )
            jarak_buka = kanan[0] - kiri[1]
            if jarak_buka <= 0:
                continue
            lebar_bola = max(x2 - x1, mx2 - mx1)
            tengah_x = (tengah_hijau[0] + tengah_merah[0]) / 2
            tengah_y = (tengah_hijau[1] + tengah_merah[1]) / 2
            jarak_tengah = (
                ((tengah_x - lebar_frame / 2) / lebar_frame) ** 2
                + ((tengah_y - tinggi_frame / 2) / tinggi_frame) ** 2
            )
            jarak_garis = abs(tengah_y - garis_y)
            pasangan.append(
                (
                    jarak_garis,
                    jarak_tengah,
                    {
                        "tengah_x": tengah_x,
                        "tengah_y": tengah_y,
                        "hijau": tengah_hijau,
                        "merah": tengah_merah,
                        "lebar_bola": lebar_bola,
                        "koridor_aman": (
                            jarak_buka
                            >= lebar_bola * config.RASIO_BUKA_AMAN_GATE
                        ),
                    },
                )
            )
    if not pasangan:
        return None
    pasangan_terpilih = min(pasangan, key=lambda item: item[:2])[2]
    pasangan_terpilih["pasangan_kandidat"] = [
        dict(item[2]) for item in pasangan
    ]
    return pasangan_terpilih
def perintah_dari_pasangan(pasangan, lebar_frame):
    """Arahkan titik tengah gate ke garis vertikal tengah frame."""
    if pasangan is None:
        return 0.0, 0.0
    if not pasangan["koridor_aman"]:
        return 0.0, 0.0

    error_x = (pasangan["tengah_x"] - lebar_frame / 2) / (lebar_frame / 2)
    toleransi = config.BATAS_TENGAH_KAMERA
    if abs(error_x) <= toleransi:
        return config.LAJU_KEJAR, 0.0

    belok = max(
        -config.LAJU_PUTAR,
        min(config.LAJU_PUTAR, error_x * config.LAJU_PUTAR),
    )
    if belok < 0:
        jarak_tepi = lebar_frame - max(
            pasangan["hijau"][0], pasangan["merah"][0]
        )
    elif belok > 0:
        jarak_tepi = min(
            pasangan["hijau"][0], pasangan["merah"][0]
        )
    else:
        jarak_tepi = lebar_frame
    batas_tepi = lebar_frame * config.TOLERANSI_TEPI_BUOY
    belok *= max(0.0, min(1.0, jarak_tepi / batas_tepi))
    if config.MODEL_KENDARAAN == "katamaran":
        return 0.0, belok
    return config.LAJU_KOREKSI_ACKERMANN, belok
def perbarui_status_gate(gate_terlihat, gate_pernah_dilewati, hilang_sejak, sekarang):
    if gate_terlihat or not gate_pernah_dilewati:
        return False, None, gate_pernah_dilewati
    if hilang_sejak is None:
        return False, sekarang, gate_pernah_dilewati
    if sekarang - hilang_sejak >= config.DURASI_GATE_HILANG:
        return True, None, False
    return False, hilang_sejak, gate_pernah_dilewati
def pasangan_gate_sama(pasangan_lama, pasangan_baru):
    if pasangan_lama is None or pasangan_baru is None:
        return False

    batas_gerak = max(
        pasangan_lama["lebar_bola"], pasangan_baru["lebar_bola"]
    )
    batas_gerak_kuadrat = batas_gerak**2
    for warna in ("hijau", "merah"):
        x_lama, y_lama = pasangan_lama[warna]
        x_baru, y_baru = pasangan_baru[warna]
        if (x_lama - x_baru) ** 2 + (y_lama - y_baru) ** 2 > batas_gerak_kuadrat:
            return False
    return True

def gate_aman_terlihat(pengamatan):
    """Syarat pra-arm: ada pasangan greenB-redB dengan celah cukup lebar."""
    pasangan = pasangan_terdekat_tengah(
        pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
    )
    return pasangan is not None and pasangan["koridor_aman"]


class Gate(Fase):
    nama = "GATE"

    def __init__(self, jumlah_gate=None):
        super().__init__()
        self.jumlah_gate = (
            config.JUMLAH_GATE_MISI_PERTAMA if jumlah_gate is None else jumlah_gate
        )
        self.gate_selesai = 0
        self.gate_pernah_dilewati = False
        self.gate_hilang_sejak = None
        self.gate_pasangan = None

    def langkah(self, pengamatan, sekarang):
        if pengamatan is not None:
            pasangan_gate = pasangan_terdekat_tengah(
                pengamatan.hasil, pengamatan.lebar, pengamatan.tinggi
            )
            perintah_gate = perintah_dari_pasangan(pasangan_gate, pengamatan.lebar)
            gate_terlihat = pasangan_gate is not None
            kandidat_gate = (
                pasangan_gate["pasangan_kandidat"] if gate_terlihat else []
            )
        else:
            pasangan_gate = None
            perintah_gate = (0.0, 0.0)
            gate_terlihat = False
            kandidat_gate = []
        return self.proses(
            gate_terlihat, perintah_gate, sekarang, pasangan_gate, kandidat_gate
        )

    def proses(
        self,
        gate_terlihat,
        perintah_gate,
        sekarang,
        pasangan_gate=None,
        kandidat_gate=None,
    ):
        """Logika murni penghitung gate, terpisah dari pembacaan pengamatan."""
        gate_lewat = False
        if gate_terlihat:
            maju, belok = perintah_gate
            if not self.gate_pernah_dilewati:
                self.gate_pasangan = pasangan_gate
                self.gate_hilang_sejak = None
                if maju > 0:
                    self.gate_pernah_dilewati = True
            elif self.gate_pasangan is None:
                self.gate_pasangan = pasangan_gate
                self.gate_hilang_sejak = None
            else:
                kandidat_gate = kandidat_gate or [pasangan_gate]
                pasangan_lama = next(
                    (
                        kandidat
                        for kandidat in kandidat_gate
                        if pasangan_gate_sama(self.gate_pasangan, kandidat)
                    ),
                    None,
                )
                if pasangan_lama is not None:
                    self.gate_pasangan = pasangan_lama
                    self.gate_hilang_sejak = None
                elif self.gate_hilang_sejak is None:
                    self.gate_hilang_sejak = sekarang
                elif sekarang - self.gate_hilang_sejak >= config.DURASI_GATE_HILANG:
                    gate_lewat = True
                    self.gate_selesai += 1
                    self.gate_pernah_dilewati = maju > 0
                    self.gate_pasangan = pasangan_gate
                    self.gate_hilang_sejak = None
        else:
            maju, belok = 0.0, 0.0
            (
                gate_lewat,
                self.gate_hilang_sejak,
                self.gate_pernah_dilewati,
            ) = perbarui_status_gate(
                gate_terlihat,
                self.gate_pernah_dilewati,
                self.gate_hilang_sejak,
                sekarang,
            )
            if gate_lewat:
                self.gate_selesai += 1
                self.gate_pasangan = None

        selesai = False
        if gate_lewat:
            print(f"Gate {self.gate_selesai}/{self.jumlah_gate} terlampaui.")
            if self.gate_selesai >= self.jumlah_gate:
                selesai = True
                print(
                    f"{self.jumlah_gate} gate selesai; "
                    "menunggu blackB berada di radar garis horizontal."
                )
        return Hasil(maju, belok, selesai)

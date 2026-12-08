"""Uji kesetaraan SEMENTARA: state machine lama (misi/04_deteksi_objek.py) vs hasil pecahan.

Skenario deteksi acak yang sama dimasukkan ke keduanya, tick demi tick
(DURASI_KONTROL = 0.2 s), lalu dibandingkan: perintah (maju, belok), fase,
jumlah gate, jumlah foto, dan pesan kesalahan. Beberapa varian config diuji
(katamaran/ackermann, batas waktu pendek, dst.) dan config dipulihkan sesudahnya.

    python deteksi/uji_kesetaraan.py        # 300 skenario per varian
    python deteksi/uji_kesetaraan.py 1000

Berhenti dengan kode 1 bila ada selisih. Hapus file ini bersama
misi/04_deteksi_objek.py setelah Anda yakin hasil pecahan sudah sesuai.
Catatan: BELOK_KIRI di versi baru dipetakan ke CARI_BLUE di versi lama.
"""
import contextlib, importlib.util, io, random, sys
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import time as _time
import config
from kapal import KapalError

spec = importlib.util.spec_from_file_location("asli", ROOT / "misi" / "04_deteksi_objek.py")
asli = importlib.util.module_from_spec(spec); spec.loader.exec_module(asli)

from misi.dasar import Urutan
from misi.gate import Gate
from misi.bola_hitam import BolaHitam
from misi.biru import Biru
from misi import foto as modul_foto
from misi.foto import PotretBoxY
from deteksi.visi import Pengamatan

# --- jam virtual (dipakai oleh kedua versi lewat time.monotonic) -----------------
VT = [0.0]
_time.monotonic = lambda: VT[0]

# --- hasil YOLO palsu -----------------------------------------------------------
NAMA = {0: "greenB", 1: "redB", 2: "blackB", 3: "blueB", 4: "BoxY"}
class Koord:
    def __init__(s, v): s.v = v
    def tolist(s): return s.v
class Box:
    def __init__(s, k, xyxy): s.cls = [k]; s.xyxy = [Koord(xyxy)]
def hasil_palsu(boxes): return SimpleNamespace(boxes=boxes, names=NAMA)

W, H = 640, 480

def kotak(k, cx, cy, w, h=None):
    h = h or w
    return Box(k, [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2])

def scene(rng, mode):
    b = []
    if mode in ("G", "G2", "Gsempit", "Gtepi"):
        cy = rng.uniform(150, 420)
        lebar = rng.uniform(20, 60)
        if mode == "G":   cx = rng.uniform(200, 440); jarak = rng.uniform(1.5, 5) * lebar * 2
        elif mode == "G2": cx = rng.uniform(80, 560);  jarak = rng.uniform(1.5, 5) * lebar * 2
        elif mode == "Gsempit": cx = rng.uniform(200, 440); jarak = rng.uniform(1.0, 1.9) * lebar
        else: cx = rng.uniform(40, 100); jarak = rng.uniform(300, 480)
        b += [kotak(0, cx - jarak / 2, cy, lebar), kotak(1, cx + jarak / 2, cy + rng.uniform(-10, 10), lebar)]
        if rng.random() < 0.2:  # kandidat ekstra
            b += [kotak(0, rng.uniform(50, 590), cy + rng.uniform(-30, 30), lebar)]
    elif mode == "K":
        b += [kotak(2, rng.uniform(50, 590), rng.uniform(340, 430), rng.uniform(15, 40))]
    elif mode == "Kout":
        b += [kotak(2, rng.uniform(50, 590), rng.uniform(40, 250), rng.uniform(15, 40))]
    elif mode == "B":
        b += [kotak(3, rng.uniform(40, 600), rng.uniform(100, 420), rng.uniform(20, 120))]
    elif mode == "Bsentuh":
        b += [kotak(3, rng.uniform(280, 360), 384, rng.uniform(40, 120))]
    if rng.random() < 0.25: b += [kotak(4, rng.uniform(50, 590), rng.uniform(50, 430), rng.uniform(20, 60))]
    if rng.random() < 0.08: b += [kotak(3, rng.uniform(40, 600), rng.uniform(100, 420), 30)]
    if rng.random() < 0.08: b += [kotak(2, rng.uniform(40, 600), rng.uniform(100, 420), 30)]
    return hasil_palsu(b)

MODES = ["G", "G2", "Gsempit", "Gtepi", "gap", "K", "Kout", "B", "Bsentuh"]
def pilih_mode(rng, mode, bobot):
    if rng.random() < 0.85: return mode
    return rng.choices(MODES, weights=bobot)[0]

def buat_timeline(rng, n_tick):
    """Daftar (waktu_tick, hasil, waktu_deteksi, nomor_frame) tiap tick."""
    # bias berurutan supaya sering mencapai fase lanjut
    segmen = rng.choice([
        [(1, "G"), (0.2, "gap")] * 6 + [(1, "K")] * 2 + [(1, "B")] * 2 + [(1, "Bsentuh")],
        None,
    ])
    mode = "G"
    tick, rows = 0.0, []
    nomor = 0; ganti = 0
    det = None; waktu_det = -9.0
    for i in range(n_tick):
        tick += 0.2 + rng.choice([0, 0, 0, 0.05])
        # deteksi diperbarui tiap 1-3 tick, dengan latensi acak dan sesekali padam
        if i >= ganti:
            ganti = i + rng.choice([1, 1, 2, 3])
            if segmen is not None and rng.random() < 0.25:
                bobotlok = segmen[min(len(segmen) - 1, int(i / n_tick * len(segmen)))][1]
                mode = bobotlok
            else:
                mode = pilih_mode(rng, mode, [6, 4, 1, 1, 5, 4, 2, 4, 2])
            if mode == "gap":
                det = hasil_palsu([])
            else:
                det = scene(rng, mode)
            nomor += 1
            waktu_det = tick - rng.uniform(0.0, 0.4)
        if rng.random() < 0.02: waktu_det = tick - 1.5      # deteksi basi
        rows.append((tick, det, waktu_det, nomor))
    return rows

# --- versi ASLI: salinan isi loop misi() --------------------------------------
class VersiAsli:
    def __init__(self, t0):
        self.s = asli._StatusMisi("GATE", t0)
        self.jumlah = 0; self.waktu_foto = None; self.nomor_foto = None

    def tick(self, sekarang, hasil, waktu_det, nomor):
        deteksi = None
        if hasil is not None:
            kelas = asli._kelas_terdeteksi(hasil)
            black = asli._black_di_radar_garis_horizontal(hasil, H)
            biru = asli._bola_biru_terbesar(hasil, W, H)
            pasangan = asli._pasangan_terdekat_tengah(hasil, W, H)
            perintah = asli._perintah_dari_pasangan(pasangan, W)
            deteksi = {"kelas": kelas, "black_di_radar": black, "bola_biru": biru,
                       "perintah": perintah, "gate_terlihat": pasangan is not None,
                       "pasangan": pasangan,
                       "pasangan_kandidat": pasangan["pasangan_kandidat"] if pasangan is not None else [],
                       "waktu": waktu_det, "nomor_frame": nomor}
        deteksi_baru = deteksi is not None and sekarang - deteksi["waktu"] <= config.BATAS_UMUR_DETEKSI
        if deteksi_baru:
            kelas = deteksi["kelas"]; black_di_radar = deteksi["black_di_radar"]
            bola_biru = deteksi["bola_biru"]; perintah_gate = deteksi["perintah"]
            gate_terlihat = deteksi["gate_terlihat"]; pasangan_gate = deteksi["pasangan"]
            kandidat_gate = deteksi["pasangan_kandidat"]
        else:
            kelas = set(); black_di_radar = False; bola_biru = None
            perintah_gate = (0.0, 0.0); gate_terlihat = False; pasangan_gate = None; kandidat_gate = []
        sm = self.s
        durasi_fase = sekarang - sm.mulai
        if deteksi_baru and asli._perlu_simpan_foto_boxy(
            sm.fase, durasi_fase, self.jumlah, self.waktu_foto, sekarang,
            config.KELAS_BOX_KUNING in kelas, deteksi["nomor_frame"], self.nomor_foto):
            self.jumlah += 1
            self.nomor_foto = deteksi["nomor_frame"]
            self.waktu_foto = _time.monotonic()
        if sm.fase == "GATE":
            maju, belok = asli._fase_gate(sm, gate_terlihat, perintah_gate, black_di_radar,
                                          deteksi_baru, sekarang, pasangan_gate, kandidat_gate)
        elif sm.fase == "TUNGGU_BLACK":
            maju, belok = asli._fase_tunggu_black(sm, black_di_radar, deteksi_baru, sekarang)
        elif sm.fase == "CARI_BLUE":
            maju, belok = asli._fase_cari_blue(sm, config.KELAS_BOLA_BIRU in kelas, sekarang)
        elif sm.fase == "DEKATI_BLUE":
            maju, belok = asli._fase_dekati_blue(sm, bola_biru, sekarang)
        return (maju, belok), sm.fase, sm.gate_selesai, self.jumlah, sm.fase == "SELESAI"

# --- versi BARU ---------------------------------------------------------------
PETA = {"GATE": "GATE", "TUNGGU_BLACK": "TUNGGU_BLACK", "BELOK_KIRI": "CARI_BLUE",
        "CARI_BLUE": "CARI_BLUE", "DEKATI_BLUE": "DEKATI_BLUE"}
class VersiBaru:
    def __init__(self, t0):
        self.gate = Gate(); self.u = Urutan([self.gate, BolaHitam(), Biru()]); self.u.mulai(t0)
        self.potret = PotretBoxY()
    def tick(self, sekarang, hasil, waktu_det, nomor):
        p = None
        if hasil is not None:
            p = Pengamatan(nomor_frame=nomor, waktu=waktu_det, frame=object(), plot=None,
                           hasil=hasil, lebar=W, tinggi=H)
            if p.basi(sekarang): p = None
        self.potret.proses(self.u.aktif, p, sekarang)
        h = self.u.langkah(p, sekarang)
        fase = "SELESAI" if self.u.selesai else PETA[self.u.aktif.nama]
        return (h.maju, h.belok), fase, self.gate.gate_selesai, self.potret.jumlah, self.u.selesai

modul_foto.PotretBoxY._simpan = lambda self, pengamatan: None  # tanpa cv2/disk

def jalankan_satu(seed, n_tick=700):
    rng = random.Random(seed)
    rows = buat_timeline(rng, n_tick)
    t0 = rows[0][0] - 0.2
    VT[0] = t0
    a, b = VersiAsli(t0), VersiBaru(t0)
    fase_dilihat = set(); selesai = False; error = None
    for i, (t, hasil, wd, nomor) in enumerate(rows):
        VT[0] = t
        out = []
        for v in (a, b):
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    out.append(("ok",) + v.tick(t, hasil, wd, nomor))
            except KapalError as e:
                out.append(("err", str(e)))
        ra, rb = out
        # Pada tick selesai: perintah tetap dikirim lalu loop berhenti (sama di kedua versi)
        if ra != rb:
            return False, f"seed {seed} tick {i} (t={t:.2f}): ASLI={ra} BARU={rb}", fase_dilihat, selesai, error
        if ra[0] == "err":
            error = ra[1]; break
        fase_dilihat.add(ra[2])
        if ra[5]:
            selesai = True; break
    return True, "", fase_dilihat, selesai, error

def sapu(n_seed, varian, label):
    cover = Counter(); selesai = 0; err = Counter(); gagal = []
    for seed in range(n_seed):
        ok, pesan, fase, sls, error = jalankan_satu(seed)
        if not ok:
            gagal.append(pesan); 
            if len(gagal) >= 3: break
            continue
        for f in fase: cover[f] += 1
        selesai += sls
        if error: err[error] += 1
    print(f"[{label}] seed={n_seed} beda={len(gagal)} selesai={selesai} cover={dict(cover)}")
    for e, n in err.most_common(): print(f"     error ({n}x): {e}")
    for g in gagal: print("   BEDA:", g)
    return len(gagal)

if __name__ == "__main__":
    asli_cfg = {k: getattr(config, k) for k in dir(config) if k.isupper()}
    total = 0
    varian = [
        ("katamaran default", {}),
        ("ackermann", {"MODEL_KENDARAAN": "ackermann"}),
        ("timeout pendek", {"DURASI_TUNGGU_BLACK": 6.0, "DURASI_CARI_BLUE": 15.0, "DURASI_DEKATI_BLUE": 8.0}),
        ("cari < belok minimum", {"DURASI_CARI_BLUE": 5.0}),
        ("gate=2, jeda foto 0.4", {"JUMLAH_GATE_MISI_PERTAMA": 2, "JEDA_FOTO_BOXY": 0.4, "SUDUT_BELOK_KIRI": 45.0}),
        ("batas umur 0.3", {"BATAS_UMUR_DETEKSI": 0.3}),
    ]
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    for label, ov in varian:
        for k, v in asli_cfg.items(): setattr(config, k, v)
        for k, v in ov.items(): setattr(config, k, v)
        total += sapu(n, ov, label)
    sys.exit(1 if total else 0)

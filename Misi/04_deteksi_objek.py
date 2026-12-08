"""Misi visual berbasis deteksi gate dan buoy."""

import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Optional

import config
from kapal import KapalError, cek_batas, jalankan


def _nama_kelas(hasil, box):
    return hasil.names[int(box.cls[0])]


def _kelas_terdeteksi(hasil):
    if hasil.boxes is None:
        return set()
    return {_nama_kelas(hasil, box) for box in hasil.boxes}


def _bola_biru_terbesar(hasil, lebar_frame, tinggi_frame):
    if hasil.boxes is None:
        return None
    bola_terbesar = None
    luas_terbesar = 0.0
    for box in hasil.boxes:
        if _nama_kelas(hasil, box) != config.KELAS_BOLA_BIRU:
            continue
        x1, y1, x2, y2 = box.xyxy[0].tolist()
        luas = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        if luas > luas_terbesar:
            luas_terbesar = luas
            bola_terbesar = {
                "tengah_x_norm": ((x1 + x2) / 2) / lebar_frame,
                "atas_y_norm": y1 / tinggi_frame,
                "bawah_y_norm": y2 / tinggi_frame,
            }
    return bola_terbesar


def _black_di_radar_garis_horizontal(hasil, tinggi_frame):
    if hasil.boxes is None:
        return False

    garis_y = tinggi_frame * config.POSISI_GARIS_HORIZONTAL
    toleransi_y = tinggi_frame * config.TOLERANSI_BOLA_HITAM_GARIS
    for box in hasil.boxes:
        if _nama_kelas(hasil, box) != config.KELAS_BOLA_HITAM:
            continue
        _, y1, _, y2 = box.xyxy[0].tolist()
        tengah_y = (y1 + y2) / 2
        if abs(tengah_y - garis_y) <= toleransi_y:
            return True
    return False


def _pasangan_terdekat_tengah(hasil, lebar_frame, tinggi_frame):
    boxes = hasil.boxes
    if boxes is None:
        return None

    hijau = []
    merah = []
    for box in boxes:
        kelas = _nama_kelas(hasil, box)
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


def _perintah_dari_pasangan(pasangan, lebar_frame):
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


def _perintah_cari_blue(blue_terlihat, durasi_cari):
    durasi_belok_minimum = (
        config.SUDUT_BELOK_KIRI / config.LAJU_PUTAR_MISI_2
    )
    if durasi_cari < durasi_belok_minimum:
        laju_maju = (
            0.0
            if config.MODEL_KENDARAAN == "katamaran"
            else config.LAJU_KOREKSI_ACKERMANN
        )
        return laju_maju, -config.LAJU_PUTAR_MISI_2
    if blue_terlihat:
        return None
    return config.LAJU_CARI_BLUE, 0.0


def _perbarui_status_gate(gate_terlihat, gate_pernah_dilewati, hilang_sejak, sekarang):
    if gate_terlihat or not gate_pernah_dilewati:
        return False, None, gate_pernah_dilewati
    if hilang_sejak is None:
        return False, sekarang, gate_pernah_dilewati
    if sekarang - hilang_sejak >= config.DURASI_GATE_HILANG:
        return True, None, False
    return False, hilang_sejak, gate_pernah_dilewati


def _pasangan_gate_sama(pasangan_lama, pasangan_baru):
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


@dataclass
class _StatusMisi:
    fase: str
    mulai: float
    gate_selesai: int = 0
    gate_pernah_dilewati: bool = False
    gate_hilang_sejak: Optional[float] = None
    gate_pasangan: Optional[dict] = None


# ------------------------- Misi 1: melewati gate hijau-merah
def _fase_gate(
    status,
    gate_terlihat,
    perintah_gate,
    black_di_radar,
    deteksi_valid,
    sekarang,
    pasangan_gate=None,
    kandidat_gate=None,
):
    gate_lewat = False
    if gate_terlihat:
        maju, belok = perintah_gate
        if not status.gate_pernah_dilewati:
            status.gate_pasangan = pasangan_gate
            status.gate_hilang_sejak = None
            if maju > 0:
                status.gate_pernah_dilewati = True
        elif status.gate_pasangan is None:
            status.gate_pasangan = pasangan_gate
            status.gate_hilang_sejak = None
        else:
            kandidat_gate = kandidat_gate or [pasangan_gate]
            pasangan_lama = next(
                (
                    kandidat
                    for kandidat in kandidat_gate
                    if _pasangan_gate_sama(status.gate_pasangan, kandidat)
                ),
                None,
            )
            if pasangan_lama is not None:
                status.gate_pasangan = pasangan_lama
                status.gate_hilang_sejak = None
            elif status.gate_hilang_sejak is None:
                status.gate_hilang_sejak = sekarang
            elif sekarang - status.gate_hilang_sejak >= config.DURASI_GATE_HILANG:
                gate_lewat = True
                status.gate_selesai += 1
                status.gate_pernah_dilewati = maju > 0
                status.gate_pasangan = pasangan_gate
                status.gate_hilang_sejak = None
    else:
        maju, belok = 0.0, 0.0
        (
            gate_lewat,
            status.gate_hilang_sejak,
            status.gate_pernah_dilewati,
        ) = _perbarui_status_gate(
            gate_terlihat,
            status.gate_pernah_dilewati,
            status.gate_hilang_sejak,
            sekarang,
        )
        if gate_lewat:
            status.gate_selesai += 1
            status.gate_pasangan = None

    if gate_lewat:
        print(
            f"Gate {status.gate_selesai}/"
            f"{config.JUMLAH_GATE_MISI_PERTAMA} terlampaui."
        )
        if status.gate_selesai >= config.JUMLAH_GATE_MISI_PERTAMA:
            status.mulai = sekarang
            status.fase = "TUNGGU_BLACK"
            print(
                f"{config.JUMLAH_GATE_MISI_PERTAMA} gate selesai; "
                "menunggu blackB berada di radar garis horizontal."
            )
    if status.fase == "TUNGGU_BLACK":
        return _fase_tunggu_black(
            status, black_di_radar, deteksi_valid, sekarang
        )
    if status.fase != "GATE":
        return 0.0, 0.0
    return maju, belok


# ------------------------- Transisi misi 2: menunggu blackB
def _fase_tunggu_black(status, black_di_radar, deteksi_valid, sekarang):
    if black_di_radar:
        status.fase = "CARI_BLUE"
        status.mulai = sekarang
        print(
            "blackB masuk toleransi garis setelah 3 gate; "
            "mulai belok kiri 90 derajat perlahan."
        )
    elif sekarang - status.mulai > config.DURASI_TUNGGU_BLACK:
        raise KapalError("Batas waktu menunggu deteksi blackB tercapai.")
    if black_di_radar:
        return _perintah_cari_blue(False, 0.0)
    if deteksi_valid:
        return config.LAJU_CARI_BLUE, 0.0
    return 0.0, 0.0


# ------------------------- Misi 2: mencari blueB
def _fase_cari_blue(status, blue_terlihat, sekarang):
    durasi_fase = sekarang - status.mulai
    if blue_terlihat:
        status.fase = "DEKATI_BLUE"
        status.mulai = sekarang
        print("blueB terdeteksi setelah belok kiri; mulai pendekatan.")
        return 0.0, 0.0
    if durasi_fase > config.DURASI_CARI_BLUE:
        raise KapalError("Batas waktu mencari blueB tercapai.")
    return _perintah_cari_blue(False, durasi_fase)


def _perintah_ke_bola_biru(bola_biru):
    error_x = 2 * bola_biru["tengah_x_norm"] - 1
    if abs(error_x) <= config.BATAS_TENGAH_KAMERA:
        return config.LAJU_CARI_BLUE, 0.0

    belok = max(
        -config.LAJU_PUTAR,
        min(config.LAJU_PUTAR, error_x * config.LAJU_PUTAR),
    )
    if config.MODEL_KENDARAAN == "katamaran":
        return 0.0, belok
    return config.LAJU_KOREKSI_ACKERMANN, belok


# ------------------------- Misi 2: mendekati blueB
def _fase_dekati_blue(status, bola_biru, sekarang):
    if sekarang - status.mulai > config.DURASI_DEKATI_BLUE:
        raise KapalError("Batas waktu mendekati blueB tercapai.")
    if bola_biru is None:
        return 0.0, 0.0
    if (
        bola_biru["atas_y_norm"]
        <= config.POSISI_GARIS_HORIZONTAL
        <= bola_biru["bawah_y_norm"]
    ):
        status.fase = "SELESAI"
        print(
            "blueB menyentuh garis horizontal putih; kapal berhenti "
            "dan beralih ke HOLD."
        )
        return 0.0, 0.0
    return _perintah_ke_bola_biru(bola_biru)


def _perlu_simpan_foto_boxy(
    fase,
    durasi_fase,
    jumlah_foto,
    waktu_foto_terakhir,
    sekarang,
    boxy_terlihat,
    nomor_frame,
    frame_terakhir,
):
    return (
        fase in ("CARI_BLUE", "DEKATI_BLUE")
        and boxy_terlihat
        and jumlah_foto < 5
        and (jumlah_foto > 0 or durasi_fase >= config.JEDA_FOTO_BOXY)
        and nomor_frame != frame_terakhir
        and (
            waktu_foto_terakhir is None
            or sekarang - waktu_foto_terakhir >= config.JEDA_FOTO_BOXY
        )
    )


def _gambar_panduan(cv2, gambar, pasangan):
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


def misi(kapal):
    if config.MODEL_KENDARAAN not in ("katamaran", "ackermann"):
        raise KapalError(
            "MODEL_KENDARAAN harus 'katamaran' atau 'ackermann'."
        )
    cek_batas(config.LAJU_KEJAR, config.LAJU_PUTAR)
    cek_batas(0.0, -config.LAJU_PUTAR)
    cek_batas(0.0, -config.LAJU_PUTAR_MISI_2)
    if config.LAJU_KEJAR < 0 or config.LAJU_PUTAR <= 0:
        raise KapalError("LAJU_KEJAR harus >= 0 dan LAJU_PUTAR harus > 0.")
    if config.LAJU_PUTAR_MISI_2 <= 0:
        raise KapalError("LAJU_PUTAR_MISI_2 harus lebih besar dari 0.")
    if config.LAJU_CARI_BLUE <= 0:
        raise KapalError("LAJU_CARI_BLUE harus lebih besar dari 0.")
    if config.MODEL_KENDARAAN == "ackermann":
        if not 0 < config.LAJU_KOREKSI_ACKERMANN <= config.LAJU_KEJAR:
            raise KapalError(
                "LAJU_KOREKSI_ACKERMANN harus lebih besar dari 0 dan "
                "tidak boleh melebihi LAJU_KEJAR."
            )
        cek_batas(config.LAJU_KOREKSI_ACKERMANN, config.LAJU_PUTAR)
        cek_batas(
            config.LAJU_KOREKSI_ACKERMANN,
            -config.LAJU_PUTAR_MISI_2,
        )
    if config.SUDUT_BELOK_KIRI <= 0:
        raise KapalError("SUDUT_BELOK_KIRI harus lebih besar dari 0.")
    if config.JUMLAH_GATE_MISI_PERTAMA <= 0:
        raise KapalError("JUMLAH_GATE_MISI_PERTAMA harus lebih besar dari 0.")
    if not 0 < config.BATAS_TENGAH_KAMERA < 0.5:
        raise KapalError("BATAS_TENGAH_KAMERA harus di antara 0 dan 0.5.")
    if not 0 < config.TOLERANSI_TEPI_BUOY < 0.5:
        raise KapalError("TOLERANSI_TEPI_BUOY harus di antara 0 dan 0.5.")
    if not 0 < config.BATAS_SELISIH_Y_BUOY < 0.5:
        raise KapalError("BATAS_SELISIH_Y_BUOY harus di antara 0 dan 0.5.")
    if not 0.5 < config.POSISI_GARIS_HORIZONTAL < 1:
        raise KapalError(
            "POSISI_GARIS_HORIZONTAL harus di antara 0.5 dan 1."
        )
    if not 0 < config.TOLERANSI_BOLA_HITAM_GARIS < 0.5:
        raise KapalError(
            "TOLERANSI_BOLA_HITAM_GARIS harus di antara 0 dan 0.5."
        )
    if config.DURASI_KONTROL <= 0:
        raise KapalError("DURASI_KONTROL harus lebih besar dari 0.")
    if config.BATAS_UMUR_DETEKSI <= 0:
        raise KapalError("BATAS_UMUR_DETEKSI harus lebih besar dari 0.")
    if not 0.0 <= config.CONFIDENCE_YOLO <= 1.0:
        raise KapalError("CONFIDENCE_YOLO harus di antara 0 dan 1.")
    if not config.RASIO_BUKA_AMAN_GATE > 0:
        raise KapalError("RASIO_BUKA_AMAN_GATE harus lebih besar dari 0.")
    if min(
        config.DURASI_TUNGGU_BLACK,
        config.DURASI_CARI_BLUE,
        config.DURASI_DEKATI_BLUE,
        config.DURASI_GATE_HILANG,
    ) <= 0:
        raise KapalError("Batas waktu tahap gate/blackB/blueB harus lebih besar dari 0.")
    if config.JEDA_FOTO_BOXY <= 0:
        raise KapalError("JEDA_FOTO_BOXY harus lebih besar dari 0.")
    try:
        import cv2
        from ultralytics import YOLO
    except ImportError as e:
        raise KapalError(
            "Dependensi kamera/YOLO belum ada. Pasang opencv-python dan ultralytics."
        ) from e

    model = YOLO(config.MODEL_YOLO)
    kamera = cv2.VideoCapture(config.SUMBER_KAMERA)
    if not kamera.isOpened():
        kamera.release()
        raise KapalError(f"Tidak bisa membuka kamera/video: {config.SUMBER_KAMERA}")

    nama_jendela = "Deteksi buoy (q untuk berhenti)"
    cv2.namedWindow(nama_jendela, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(nama_jendela, *config.UKURAN_PREVIEW)
    berhenti = threading.Event()
    frame_lock = threading.Lock()
    status = {
        "frame": None,
        "nomor_frame": 0,
        "preview": None,
        "deteksi": None,
        "error": None,
        "fase_misi": "MENUNGGU_KAMERA",
        "gate_selesai": 0,
        "black_di_radar": False,
    }
    pasangan_terdeteksi = threading.Event()

    fps = (
        kamera.get(cv2.CAP_PROP_FPS)
        if isinstance(config.SUMBER_KAMERA, str)
        else 0
    )
    jeda_frame = 1.0 / fps if fps and fps > 0 else 0.0

    def catat_error(pesan):
        with frame_lock:
            status["error"] = pesan

    def error_tercatat():
        with frame_lock:
            return status["error"]

    def tampilkan_preview():
        with frame_lock:
            gambar = status["preview"]
            if gambar is None:
                gambar = status["frame"]
            fase = status["fase_misi"]
            gate_selesai = status["gate_selesai"]
            black_di_radar = status["black_di_radar"]
        if gambar is not None:
            gambar_preview = gambar.copy()
            teks_fase = f"FASE: {fase}"
            if fase in ("GATE", "MENCARI_GATE"):
                teks_fase += (
                    f" {gate_selesai}/{config.JUMLAH_GATE_MISI_PERTAMA}"
                )
            teks_black = (
                f"BLACK RADAR +/-{config.TOLERANSI_BOLA_HITAM_GARIS:.0%}: "
                f"{'YA' if black_di_radar else 'TIDAK'}"
            )
            warna_black = (0, 255, 0) if black_di_radar else (0, 0, 255)
            for teks, posisi, warna in (
                (teks_fase, (10, 28), (0, 255, 255)),
                (teks_black, (10, 55), warna_black),
            ):
                cv2.putText(
                    gambar_preview,
                    teks,
                    posisi,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 0),
                    4,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    gambar_preview,
                    teks,
                    posisi,
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    warna,
                    2,
                    cv2.LINE_AA,
                )
            cv2.imshow(nama_jendela, gambar_preview)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                raise KapalError("Preview dihentikan dengan tombol q.")

    def simpan_foto_boxy(deteksi):
        gambar = deteksi["frame"]
        if gambar is None:
            raise KapalError("Frame BoxY tidak tersedia untuk disimpan.")
        folder = Path(config.FOLDER_FOTO)
        folder.mkdir(parents=True, exist_ok=True)
        nama_file = f"boxy_{datetime.now():%Y%m%d_%H%M%S_%f}.jpg"
        path_foto = folder / nama_file
        if not cv2.imwrite(str(path_foto), gambar):
            raise KapalError(f"Gagal menyimpan foto BoxY ke {path_foto}.")
        print(f"Foto BoxY disimpan: {path_foto}")

    def baca_kamera():
        while not berhenti.is_set():
            try:
                berhasil, frame = kamera.read()
            except Exception as e:
                catat_error(f"Gagal membaca kamera/video: {e}")
                return
            if not berhasil:
                catat_error("Kamera/video terputus atau video mencapai akhir.")
                return
            with frame_lock:
                status["frame"] = frame
                status["nomor_frame"] += 1
            if jeda_frame and berhenti.wait(jeda_frame):
                return

    def deteksi_objek():
        nomor_terakhir = 0
        while not berhenti.is_set():
            with frame_lock:
                nomor_frame = status["nomor_frame"]
                frame = status["frame"] if nomor_frame != nomor_terakhir else None
            if frame is None:
                berhenti.wait(0.01)
                continue

            nomor_terakhir = nomor_frame
            try:
                hasil = model.predict(
                    frame,
                    conf=config.CONFIDENCE_YOLO,
                    imgsz=config.UKURAN_INPUT_YOLO,
                    verbose=False,
                )[0]
                kelas = _kelas_terdeteksi(hasil)
                black_di_radar = _black_di_radar_garis_horizontal(
                    hasil, frame.shape[0]
                )
                bola_biru = _bola_biru_terbesar(
                    hasil, frame.shape[1], frame.shape[0]
                )
                pasangan = _pasangan_terdekat_tengah(
                    hasil, frame.shape[1], frame.shape[0]
                )
                perintah = _perintah_dari_pasangan(pasangan, frame.shape[1])
                gambar_annotasi = _gambar_panduan(
                    cv2, hasil.plot(), pasangan
                )
            except Exception as e:
                catat_error(f"Inferensi YOLO gagal: {e}")
                return
            with frame_lock:
                status["deteksi"] = {
                    "kelas": kelas,
                    "black_di_radar": black_di_radar,
                    "bola_biru": bola_biru,
                    "perintah": perintah,
                    "gate_terlihat": pasangan is not None,
                    "pasangan": pasangan,
                    "pasangan_kandidat": (
                        pasangan["pasangan_kandidat"]
                        if pasangan is not None
                        else []
                    ),
                    "waktu": time.monotonic(),
                    "nomor_frame": nomor_frame,
                    "frame": frame,
                    "preview": gambar_annotasi,
                }
                status["black_di_radar"] = black_di_radar
                status["preview"] = gambar_annotasi
            if pasangan is not None and pasangan["koridor_aman"]:
                pasangan_terdeteksi.set()

    kamera_thread = threading.Thread(target=baca_kamera, daemon=True)
    deteksi_thread = None
    try:
        kapal.minta_telemetri()
        kamera_thread.start()

        batas = time.monotonic() + config.BATAS_TUNGGU_KAMERA
        while time.monotonic() < batas:
            error = error_tercatat()
            if error:
                raise KapalError(error)
            with frame_lock:
                ada_frame = status["frame"] is not None
            if ada_frame:
                break
            kapal.baca(timeout=0.1)
            tampilkan_preview()
        else:
            raise KapalError("Tidak menerima frame awal dari kamera/video.")

        deteksi_thread = threading.Thread(target=deteksi_objek, daemon=True)
        deteksi_thread.start()
        with frame_lock:
            status["fase_misi"] = "MENCARI_GATE"
        batas = time.monotonic() + config.BATAS_TUNGGU_DETEKSI
        while not pasangan_terdeteksi.is_set() and time.monotonic() < batas:
            error = error_tercatat()
            if error:
                raise KapalError(error)
            tampilkan_preview()
            kapal.baca(timeout=0.1)
        error = error_tercatat()
        if error:
            raise KapalError(error)
        if not pasangan_terdeteksi.is_set():
            raise KapalError(
                "Gate aman tidak terdeteksi sebelum batas waktu. Dibutuhkan "
                "pasangan greenB dan redB dengan celah yang cukup; satu buoy "
                "atau dua buoy dengan warna sama tidak akan membuat kapal maju."
            )

        kapal.set_mode("GUIDED")
        kapal.pastikan_armed()
        print("Pasangan buoy terdeteksi. Misi dimulai dari gate merah-hijau.")
        print(f"Foto BoxY akan disimpan di: {config.FOLDER_FOTO}")

        status_misi = _StatusMisi("GATE", time.monotonic())
        with frame_lock:
            status["fase_misi"] = status_misi.fase
        jumlah_foto_boxy = 0
        waktu_foto_boxy_terakhir = None
        nomor_frame_foto_terakhir = None

        while status_misi.fase != "SELESAI":
            error = error_tercatat()
            if error:
                raise KapalError(error)
            tampilkan_preview()
            with frame_lock:
                deteksi = status["deteksi"]
            sekarang = time.monotonic()
            deteksi_baru = (
                deteksi is not None
                and sekarang - deteksi["waktu"] <= config.BATAS_UMUR_DETEKSI
            )
            if deteksi_baru:
                kelas = deteksi["kelas"]
                black_di_radar = deteksi["black_di_radar"]
                bola_biru = deteksi["bola_biru"]
                perintah_gate = deteksi["perintah"]
                gate_terlihat = deteksi["gate_terlihat"]
                pasangan_gate = deteksi["pasangan"]
                kandidat_gate = deteksi["pasangan_kandidat"]
            else:
                kelas = set()
                black_di_radar = False
                bola_biru = None
                perintah_gate = (0.0, 0.0)
                gate_terlihat = False
                pasangan_gate = None
                kandidat_gate = []

            durasi_fase = sekarang - status_misi.mulai
            if (
                deteksi_baru
                and _perlu_simpan_foto_boxy(
                    status_misi.fase,
                    durasi_fase,
                    jumlah_foto_boxy,
                    waktu_foto_boxy_terakhir,
                    sekarang,
                    config.KELAS_BOX_KUNING in kelas,
                    deteksi["nomor_frame"],
                    nomor_frame_foto_terakhir,
                )
            ):
                if jumlah_foto_boxy == 0:
                    print(
                        "BoxY terlihat setelah blackB; mulai mengambil "
                        "3 foto dengan jeda 1 detik."
                    )
                simpan_foto_boxy(deteksi)
                jumlah_foto_boxy += 1
                nomor_frame_foto_terakhir = deteksi["nomor_frame"]
                waktu_foto_boxy_terakhir = time.monotonic()

            durasi_perintah = config.DURASI_KONTROL
            if status_misi.fase == "GATE":
                maju, belok = _fase_gate(
                    status_misi,
                    gate_terlihat,
                    perintah_gate,
                    black_di_radar,
                    deteksi_baru,
                    sekarang,
                    pasangan_gate,
                    kandidat_gate,
                )
            elif status_misi.fase == "TUNGGU_BLACK":
                maju, belok = _fase_tunggu_black(
                    status_misi, black_di_radar, deteksi_baru, sekarang
                )
            elif status_misi.fase == "CARI_BLUE":
                maju, belok = _fase_cari_blue(
                    status_misi,
                    config.KELAS_BOLA_BIRU in kelas,
                    sekarang,
                )
            elif status_misi.fase == "DEKATI_BLUE":
                maju, belok = _fase_dekati_blue(
                    status_misi, bola_biru, sekarang
                )
            else:
                raise KapalError(f"Fase misi tidak dikenal: {status_misi.fase}")

            with frame_lock:
                status["fase_misi"] = status_misi.fase
                status["gate_selesai"] = status_misi.gate_selesai
            cek_batas(maju, belok)
            kapal.gerak(maju, belok, durasi_perintah)
        print(
            f"Misi buoy selesai. Foto BoxY tersimpan: "
            f"{jumlah_foto_boxy}/3 di {config.FOLDER_FOTO}"
        )
    finally:
        berhenti.set()
        kamera.release()
        if kamera_thread.is_alive():
            kamera_thread.join(timeout=1.0)
        if deteksi_thread and deteksi_thread.is_alive():
            deteksi_thread.join(timeout=1.0)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    jalankan(misi, bergerak=True)
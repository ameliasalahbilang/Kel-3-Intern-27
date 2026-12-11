"""Pembungkus pymavlink sederhana untuk kapal ArduPilot Rover dua thruster.

Modul ini dipakai oleh semua script latihan. Bacalah dari atas ke bawah:
koneksi -> telemetri -> parameter -> mode & arming -> gerak.
Semua pengaturan ada di config.py, file ini hanya berisi fungsi.
"""

import math
import sys
import time

from pymavlink import mavutil

import config

mavlink = mavutil.mavlink

# Konstanta protokol MAVLink, bukan pengaturan.
# type_mask: bit bernilai 1 berarti field tersebut DIABAIKAN oleh ArduPilot.
MASK_KECEPATAN_DAN_YAW_RATE = 1511
MASK_POSISI = 3580
MASK_KECEPATAN = 3559


class KapalError(Exception):
    """Kesalahan yang pesannya layak ditampilkan langsung ke pengguna."""


class Kapal:
    def __init__(self, alamat, baud=115200, timeout=15):
        print(f"Menghubungkan ke {alamat} ...")
        try:
            self.mav = mavutil.mavlink_connection(
                alamat, baud=baud, source_system=config.ID_PROGRAM
            )
        except Exception as e:
            raise KapalError(f"Tidak bisa membuka {alamat}: {e}") from e

        # Bawaan pymavlink terus mencetak "EOF" tanpa henti saat TCP putus.
        self.mav.handle_eof = self._koneksi_ditutup
        self.mav.handle_disconnect = self._koneksi_ditutup

        self.mode = None
        self.armed = False
        self._heartbeat_terakhir = time.monotonic()
        self._baca_terakhir = time.monotonic()
        self._armed_oleh_program = False
        self._tunggu_heartbeat(timeout)

    # ---------------------------------------------------------------- koneksi

    def _tunggu_heartbeat(self, timeout):
        """Tunggu heartbeat autopilot, abaikan heartbeat Mission Planner."""
        batas = time.monotonic() + timeout
        while time.monotonic() < batas:
            msg = self.mav.recv_match(type="HEARTBEAT", blocking=True, timeout=1)
            if msg and msg.autopilot == mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA:
                self.sysid = msg.get_srcSystem()
                self.compid = msg.get_srcComponent()
                self.mav.target_system = self.sysid
                self.mav.target_component = self.compid
                if msg.type not in (
                    mavlink.MAV_TYPE_SURFACE_BOAT,
                    mavlink.MAV_TYPE_GROUND_ROVER,
                ):
                    raise KapalError(
                        f"Kendaraan bertipe {msg.type}, bukan ArduPilot Rover/Boat."
                    )
                self._catat_heartbeat(msg)
                print(f"Terhubung: system {self.sysid}, mode {self.mode}")
                return
        raise KapalError("Tidak ada heartbeat dari ArduPilot. Cek alamat dan port.")

    def _koneksi_ditutup(self):
        raise KapalError("Koneksi TCP ditutup oleh SITL atau jaringan.")

    def _catat_heartbeat(self, msg):
        self.mode = mavutil.mode_string_v10(msg)
        self.armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        self._heartbeat_terakhir = time.monotonic()

    def _proses(self, msg):
        """Catat isi pesan. Kembalikan jenisnya, atau None kalau bukan dari kapal."""
        if msg is None or msg.get_srcSystem() != self.sysid:
            return None
        nama = msg.get_type()
        if nama == "HEARTBEAT" and msg.get_srcComponent() == self.compid:
            self._catat_heartbeat(msg)
        elif nama == "STATUSTEXT":
            print(f"  [kapal] {msg.text}")
        return nama

    def _segarkan(self):
        """Proses antrean lama kalau program sempat berhenti membaca.

        Tanpa ini, time.sleep() atau input() membuat data basi dan koneksi
        yang sehat bisa dikira putus.
        """
        if time.monotonic() - self._baca_terakhir > 0.5:
            self._heartbeat_terakhir = time.monotonic()
            while (msg := self.mav.recv_match(blocking=False)) is not None:
                self._proses(msg)
            self._baca_terakhir = time.monotonic()

    def baca(self, tipe=None, timeout=1.0):
        """Baca pesan sampai ketemu `tipe`. Kembalikan None jika waktu habis.

        Mode, status arm, dan STATUSTEXT ikut diperbarui setiap kali dipanggil.
        """
        self._segarkan()
        batas = time.monotonic() + timeout
        while True:
            sisa = batas - time.monotonic()
            msg = self.mav.recv_match(blocking=True, timeout=max(sisa, 0.001))
            self._baca_terakhir = time.monotonic()
            nama = self._proses(msg)
            if tipe and nama == tipe:
                return msg
            if time.monotonic() - self._heartbeat_terakhir > config.BATAS_HEARTBEAT:
                raise KapalError("Koneksi putus: heartbeat berhenti.")
            if time.monotonic() >= batas:
                return None

    def tutup(self):
        self.mav.close()

    # -------------------------------------------------------------- telemetri

    def minta_pesan(self, id_pesan, hz):
        """Minta ArduPilot mengirim satu jenis pesan dengan frekuensi tertentu."""
        self._perintah(mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, id_pesan, 1e6 / hz)

    def minta_telemetri(self, hz=4):
        for id_pesan in (
            mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
            mavlink.MAVLINK_MSG_ID_VFR_HUD,
            mavlink.MAVLINK_MSG_ID_GPS_RAW_INT,
            mavlink.MAVLINK_MSG_ID_SYS_STATUS,
            mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
        ):
            self.minta_pesan(id_pesan, hz)

    def posisi(self, timeout=3):
        """Kembalikan (lat, lon) dalam derajat."""
        msg = self.baca("GLOBAL_POSITION_INT", timeout)
        if msg is None or (msg.lat == 0 and msg.lon == 0):
            raise KapalError("Posisi belum tersedia. Tunggu GPS fix.")
        return msg.lat / 1e7, msg.lon / 1e7

    # -------------------------------------------------------------- parameter

    def baca_param(self, nama):
        self._segarkan()  # sebelum mengirim, supaya jawabannya tidak terbuang
        for _ in range(3):
            self.mav.mav.param_request_read_send(
                self.sysid, self.compid, nama.encode(), -1
            )
            nilai = self._tunggu_param(nama)
            if nilai is not None:
                return nilai
        raise KapalError(f"Parameter {nama} tidak ditemukan.")

    def tulis_param(self, nama, nilai):
        """Tulis parameter, lalu pastikan nilainya benar-benar tersimpan."""
        self.baca_param(nama)  # gagal lebih awal kalau namanya salah
        self.mav.mav.param_set_send(
            self.sysid,
            self.compid,
            nama.encode(),
            float(nilai),
            mavlink.MAV_PARAM_TYPE_REAL32,
        )
        self._tunggu_param(nama)
        hasil = self.baca_param(nama)
        if not math.isclose(hasil, nilai, rel_tol=1e-4, abs_tol=1e-4):
            raise KapalError(f"{nama} gagal diubah, nilainya masih {hasil:g}.")
        return hasil

    def _tunggu_param(self, nama, timeout=1.5):
        batas = time.monotonic() + timeout
        while time.monotonic() < batas:
            msg = self.baca("PARAM_VALUE", batas - time.monotonic())
            if msg and msg.param_id == nama:
                return msg.param_value
        return None

    # ---------------------------------------------------------- mode & arming

    def _perintah(self, perintah, *param, percobaan=5):
        """Kirim COMMAND_LONG dan tunggu COMMAND_ACK.

        Perintah atau ACK bisa hilang di jalan, jadi dikirim ulang tiap 1 detik.
        """
        self._segarkan()  # sebelum mengirim, supaya ACK-nya tidak terbuang
        param = [float(p) for p in param] + [0.0] * (7 - len(param))
        for ke in range(percobaan):
            self.mav.mav.command_long_send(
                self.sysid, self.compid, perintah, ke, *param
            )
            batas = time.monotonic() + 1.0
            while time.monotonic() < batas:
                msg = self.baca("COMMAND_ACK", batas - time.monotonic())
                if msg and msg.command == perintah:
                    if msg.result != mavlink.MAV_RESULT_ACCEPTED:
                        hasil = mavlink.enums["MAV_RESULT"][msg.result].name
                        raise KapalError(f"Perintah {perintah} ditolak: {hasil}.")
                    return
        raise KapalError(f"Perintah {perintah} tidak dijawab.")

    def _tunggu(self, syarat, timeout, pesan):
        batas = time.monotonic() + timeout
        while not syarat():
            if time.monotonic() > batas:
                raise KapalError(pesan)
            self.baca("HEARTBEAT", 1.0)

    def set_mode(self, nama):
        nomor = self.mav.mode_mapping().get(nama)
        if nomor is None:
            raise KapalError(f"Mode {nama} tidak dikenal.")
        try:
            self._perintah(
                mavlink.MAV_CMD_DO_SET_MODE,
                mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                nomor,
            )
        except KapalError as e:
            # Kapal yang sudah ARMED tidak bisa masuk GUIDED sebelum posisinya siap.
            saran = " Tunggu GPS/EKF siap, lalu ulangi." if nama == "GUIDED" else ""
            raise KapalError(f"Gagal pindah ke mode {nama}. {e}{saran}") from e
        self._tunggu(lambda: self.mode == nama, 5, f"Gagal pindah ke mode {nama}.")
        print(f"Mode: {nama}")

    def arm(self, timeout=60):
        """Arm kapal. Dicoba ulang karena EKF butuh waktu setelah dinyalakan."""
        if self.armed:
            raise KapalError("Kapal sudah ARMED oleh pihak lain. Disarm dulu.")
        batas = time.monotonic() + timeout
        while True:
            try:
                self._perintah(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                break
            except KapalError:
                if time.monotonic() > batas:
                    raise KapalError(
                        "Gagal arm. Baca pesan PreArm/Arm di atas."
                    ) from None
                print("Belum bisa arm, mencoba lagi ...")
                self.baca(timeout=3)
        self._armed_oleh_program = True
        self._tunggu(lambda: self.armed, 5, "Status ARMED tidak terkonfirmasi.")
        print("ARMED: thruster aktif!")

    def pastikan_armed(self):
        """Arm hanya kalau kapal belum ARMED."""
        # Tunggu heartbeat baru supaya status arm yang diperiksa tidak basi.
        if self.baca("HEARTBEAT", 3) is None:
            raise KapalError("Status arm tidak diketahui: tidak ada heartbeat.")
        if self.armed:
            print("Status: sudah ARMED, langsung kirim gerak.")
            # Ambil tanggung jawab supaya Ctrl+C tetap HOLD dan disarm.
            self._armed_oleh_program = True
        else:
            print("Status: DISARMED, menjalankan arm ...")
            self.arm()

    def disarm(self):
        self._perintah(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        self._tunggu(lambda: not self.armed, 5, "Gagal disarm.")
        self._armed_oleh_program = False
        print("DISARMED")

    # ------------------------------------------------------------------ gerak

    def _pastikan_guided(self):
        """Jangan melawan operator yang mengambil alih lewat RC atau MP."""
        self._segarkan()
        if self.mode != "GUIDED":
            raise KapalError(f"Mode berubah ke {self.mode}. Program berhenti.")
        if not self.armed:
            raise KapalError("Kapal DISARMED. Program berhenti.")

    def set_kecepatan(self, mps):
        """Ubah kecepatan menuju waypoint saat ini (tidak disimpan permanen).

        Di GUIDED, ArduPilot hanya menerimanya setelah ada target waypoint.
        """
        cek_batas(mps)
        self._pastikan_guided()
        self._perintah(
            mavlink.MAV_CMD_DO_CHANGE_SPEED, mavlink.SPEED_TYPE_GROUNDSPEED, mps, -1
        )

    def kirim_gerak(self, maju, belok=0.0):
        """Kirim SATU perintah gerak.

        maju  : m/s, negatif berarti mundur
        belok : derajat/detik, positif berarti ke kanan
        """
        cek_batas(maju, belok)
        self.mav.mav.set_position_target_local_ned_send(
            0,
            self.sysid,
            self.compid,
            mavlink.MAV_FRAME_BODY_NED,
            MASK_KECEPATAN_DAN_YAW_RATE,
            0, 0, 0,  # posisi (diabaikan)
            maju, 0, 0,  # kecepatan
            0, 0, 0,  # akselerasi (diabaikan)
            0,  # yaw (diabaikan)
            math.radians(belok),
        )
        
    
    def kirim_gerak_v2(self, vx, vy, belok=0.0):
            """Kirim SATU perintah gerak.
    
            maju  : m/s, negatif berarti mundur
            belok : derajat/detik, positif berarti ke kanan
            """
            self.mav.mav.set_position_target_local_ned_send(
                0,
                self.sysid,
                self.compid,
                mavlink.MAV_FRAME_BODY_NED,
                MASK_KECEPATAN,
                0, 0, 0,  # posisi (diabaikan)
                vx, vy, 0,  # kecepatan
                0, 0, 0,  # akselerasi (diabaikan)
                0,  # yaw (diabaikan)
                0,
            )

    def gerak(self, maju, belok=0.0, durasi=5.0):
        """Bergerak selama `durasi` detik, perintah dikirim ulang 5x per detik."""
        print(f"Gerak: maju {maju:+.1f} m/s, belok {belok:+.2f} deg/s, {durasi:g} s")
        self._ulangi(lambda: self.kirim_gerak(maju, belok), durasi)


    def jalan_arah(self, arah, laju, durasi=5.0):
        """Melaju ke arah kompas tertentu dan mempertahankannya."""
        print(f"Arah: {arah:g} derajat, {laju:.1f} m/s, {durasi:g} s")
        self._ulangi(lambda: self.kirim_arah(arah, laju), durasi)

    def _ulangi(self, kirim, durasi):
        """Panggil `kirim` 5x per detik selama `durasi`, sambil memantau kapal."""
        selesai = time.monotonic() + durasi
        cetak = 0.0
        while time.monotonic() < selesai:
            self._pastikan_guided()
            kirim()
            kirim_lagi = time.monotonic() + 0.2
            while (sisa := kirim_lagi - time.monotonic()) > 0:
                hud = self.baca("VFR_HUD", sisa)
                if hud and time.monotonic() >= cetak:
                    print(f"  laju {hud.groundspeed:4.1f} m/s  arah {hud.heading:3d}")
                    cetak = time.monotonic() + 1

    def amankan(self):
        """Hentikan dan disarm kapal, hanya jika program ini masih memegang kendali."""
        self._segarkan()  # status basi bisa membuat program melawan operator
        if not self._armed_oleh_program or not self.armed:
            return
        if self.mode != "GUIDED":
            print(f"Operator memegang kendali (mode {self.mode}), kapal dibiarkan.")
            return
        print("Menghentikan kapal ...")
        try:
            self.set_mode("HOLD")
        except KapalError as e:
            print(f"HOLD gagal ({e}) Tetap mencoba disarm.")
        self.disarm()

# -------------------------------------------------------------------- fungsi bantu

def cek_batas(maju, belok=0.0):
    """Tolak nilai di luar batas aman. Panggil juga sebelum arm."""
    # Ditulis dengan `not (<=)` supaya nilai nan ikut ditolak.
    if not abs(maju) <= config.BATAS_KECEPATAN:
        raise KapalError(f"Laju {maju} melewati batas {config.BATAS_KECEPATAN} m/s.")
    if not abs(belok) <= config.BATAS_BELOK:
        raise KapalError(f"Belok {belok} melewati batas {config.BATAS_BELOK} deg/s.")


def konfirmasi_gerak(alamat):
    """Minta konfirmasi kalau targetnya bukan TCP, karena mungkin kapal asli."""
    if alamat.startswith("tcp:"):
        return
    print("PERINGATAN: thruster kapal asli bisa berputar.")
    if input("Area aman dan RC siap? Ketik YA: ").strip() != "YA":
        raise KapalError("Dibatalkan.")


def jalankan(misi, bergerak=False):
    """Jalankan `misi(kapal)` dan selalu amankan kapal saat selesai."""
    kapal = None
    kode = 0
    try:
        if bergerak:
            konfirmasi_gerak(config.ALAMAT)
        kapal = Kapal(config.ALAMAT, config.BAUD)
        misi(kapal)
    except KeyboardInterrupt:
        print("\nDihentikan dengan Ctrl+C.")
        kode = 130
    except (KapalError, OSError) as e:
        print(f"GAGAL: {e}")
        kode = 1
    finally:
        if kapal:
            try:
                kapal.amankan()
            except (KapalError, OSError) as e:
                print(f"GAGAL MENGAMANKAN KAPAL: {e} Ambil alih lewat RC/MP!")
                kode = 1
            kapal.tutup()
    sys.exit(kode)



INVERTED PENDULUM - ESP32  v4
Kendali gaya MinSis Kel.1B (state feedback 200 Hz) + telemetri ke dashboard web
================================================================================

ISI
  src/main.cpp                  firmware (kendali di core 0 tiap 5 ms)
  lib/oled                      + mode baru CAL-TEGAK
  lib/motor_ctrl, encoder, communication   (tidak berubah)
  web/dashboard_pendulum.html   dashboard (Chrome / Edge). HARUS dipakai bersama firmware ini.

HUKUM KENDALI (sama dengan pend_ctl.h referensi)
  u [%] = Kp*th + Ith + Kd*w + Kxp*(x - x*) + Ix + Kxd*(v - v*)
  duty  = DB + |u|*(100-DB)/100        (kompensasi dead-band motor)
  th > 0 = batang condong ke +x, u > 0 = cart didorong ke +x. SEMUA gain positif.
  Gain bawaan: Kp 12, Ki 0, Kd 1.5, Kxp 0.2, Kxi 0, Kxd 0.2  (mm, derajat, %)

URUTAN PAKAI
  1. Upload firmware. Buka web/dashboard_pendulum.html di Chrome/Edge -> Hubungkan ESP32.
  2. HOME      : cart otomatis ke ujung kiri, ujung kanan, lalu tengah. Jauhkan tangan.
  3. CAL TEGAK : tahan batang tegak & diam, tekan, tunggu 1 detik (cukup SEKALI, tersimpan di flash).
  4. BALANCE   : tegakkan batang dengan tangan (|th| < 10 deg selama 0,3 s) -> RUN otomatis.
     SWING-UP  : batang menggantung diam, cart di tengah -> 1,5 s lalu cart mengayun sendiri.
  STOP (Spasi) = berhenti + reset FAULT.

CEK POLARITAS (sekali, di src/main.cpp)
  - HOME berhenti dengan FAULT "ARAH terbalik"  -> ARAH_MOTOR = -1 (kalau masih, kembalikan & ARAH_ENC = -1)
  - Dorong batang condong ke arah cart bergerak saat duty + ; nilai th di dashboard harus POSITIF.
    Kalau negatif -> ARAH_SUDUT = -1
  - DB (dead-band): duty % saat cart MULAI bergerak (bawaan 15, referensi ukur 17.6)
  - ENC_PPR / RADIUS_MM: cek pakai penggaris.

FAULT
  XLIM  cart melewati batas rel     STALL  motor macet / encoder tidak berubah
  POT   sensor sudut di luar rentang  HOME  rel tidak terdeteksi
  ARAH  polaritas motor/encoder salah CAL   batang goyang saat CAL TEGAK
  SWING batang tidak ikut berayun

TELEMETRI ESP32 -> web (23 byte, 50 Hz)
  [0]=0xFA [1-2]x cm [3-4]sudut (0 gantung) [5-6]setengah rel cm [7-8]x* cm [9-10]th
  [11-12]duty % [13-14]u % [15-16]mV tegak [17-18]count [19]state [20]fault [21]flags [22]XOR 0..21
  Frame web -> ESP32 tetap 15 byte (slot KP_IN..KD_OUT = Kp Ki Kd Kxp Kxi Kxd).
  Mode baru: 0xF9 = CAL TEGAK.

CATATAN
  Konstanta HOME dan SWING-UP diambil dari referensi Kel.1B (diukur di alat mereka). Alatmu bisa beda:
  kalau HOME gagal atau ayunan lemah, sesuaikan HOME_FAST / AY_DMAX / SW_ONSET / SW_SLOPE.

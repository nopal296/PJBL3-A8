# Inverted Pendulum PJBL – Firmware v4 (ESP32)

Firmware kendali **inverted pendulum di atas cart** (motor DC + rel) dengan state feedback 200 Hz, ditambah dashboard web (Web Serial) untuk memantau dan mengatur gain.

- Board: ESP32 `esp32dev` (Arduino framework, PlatformIO)
- Aktuator: motor DC lewat driver BTS7960
- Sensor: encoder inkremental (posisi cart) dan potensiometer (sudut batang)
- Tampilan: OLED SSD1306 128x64 (I2C)
- Dashboard: `web/dashboard_pendulum.html` (Chrome atau Edge)

## Struktur folder

| Path | Isi |
|---|---|
| `src/main.cpp` | Firmware utama: kendali (core 0, 5 ms), HOME, BALANCE, telemetri (core 1) |
| `lib/oled/` | Tampilan OLED dan daftar mode |
| `lib/motor_ctrl/` | Driver PWM motor (BTS7960) |
| `lib/encoder/` | Pembaca encoder quadrature |
| `lib/communication/` | Parser frame serial dari dashboard |
| `web/dashboard_pendulum.html` | Dashboard (satu file, tanpa server) |
| `simulink/` | Model Simulink (plant cart-pole + kontroler yang sama dengan firmware). Jalankan `run_pendulum_sim` |
| `web/dashboard_pendulum_lama.html` | Cadangan dashboard tampilan lama |
| `platformio.ini` | Konfigurasi board dan library |

## Hardware

| Fungsi | Pin ESP32 |
|---|---|
| Motor RPWM / LPWM / EN (BTS7960) | GPIO 25 / 26 / 27 |
| Encoder A / B | GPIO 19 / 18 |
| Potensiometer sudut (ADC) | GPIO 34 |
| OLED SDA / SCL (alamat 0x3C) | GPIO 21 / 22 |

Catu motor 12 V. Gunakan GND bersama antara ESP32 dan driver. Kapasitor 470–2200 µF di catu motor disarankan agar board tidak restart saat motor menarik arus besar.

## Build dan upload

Butuh PlatformIO (VS Code atau CLI).

```
pio run                 # build
pio run -t upload       # upload
```

Pada board "Minimum System" ini auto-reset tidak bekerja, jadi upload memakai tombol manual:

1. Tutup dashboard (klik **Putuskan**), karena hanya satu program yang bisa memakai port serial.
2. Tekan **EN** sekali dan tunggu animasi OLED selesai (±10 detik).
3. Jalankan `pio run -t upload`. Saat muncul `Connecting...`, **tahan BOOT**, tekan **EN** sekali, lalu tetap tahan BOOT sampai muncul `Writing at ...`.
4. Setelah `SUCCESS`, **lepas BOOT dan tekan EN** supaya program berjalan. Jika BOOT masih ditahan, board tetap di mode download dan tidak ada telemetri.

Setelah reboot atau upload, status HOME hilang (encoder bersifat inkremental). BALANCE akan menjalankan HOME otomatis lebih dulu.

## Cara pakai

1. Buka `web/dashboard_pendulum.html` di **Chrome atau Edge**, klik **Hubungkan ESP32**, lalu pilih port.
   Firmware menunggu handshake dari dashboard saat boot (OLED tampil setelah itu).
2. **HOME**: pilih salah satu.
   - **HOME** (otomatis): cart bergerak ke ujung kiri, ujung kanan, lalu tengah. Jauhkan tangan dari rel.
   - **HOME MANUAL**: motor mati. Seret cart dengan tangan ke ujung kiri, ujung kanan, lalu tengah, kemudian tekan **SELESAI HOME**. Tengah rel menjadi titik nol.
3. **CAL TEGAK** (sekali saja, tersimpan di flash): tahan batang tegak dan diam, tekan tombol, tunggu 1 detik.
4. **BALANCE**: tegakkan batang dengan tangan sampai |θ| < 10° selama 0,3 detik, lalu RUN berjalan otomatis. Jika belum HOME, HOME otomatis berjalan dulu. Jika cart jauh dari tengah, cart kembali ke tengah sebelum arming.
5. **STOP / RESET** (tombol atau Spasi): berhenti dan menghapus FAULT.

> **SWING-UP** belum disesuaikan dengan alat ini (potensiometer terpasang terbalik dibanding rig referensi). Jangan dipakai sebelum disetel.

### Mode (kode byte pertama frame)

| Kode | Mode |
|---|---|
| `0xFF` | STOP |
| `0xFE` | NOL POS (posisi sekarang = 0) |
| `0xFD` | HOME otomatis |
| `0xFC` | BALANCE |
| `0xFB` | SWING-UP |
| `0xF9` | CAL TEGAK |
| `0xF8` | HOME MANUAL |
| `0xF7` | SELESAI HOME MANUAL |
| `0xF6` | UJI DUTY (uji motor: duty % = x* dalam cm) |

## Hukum kendali

```
u [%] = Kp·θ + ∫Ki·θ + Kd·ω + Kxp·(x − x*) + ∫Kxi·(x − x*) + Kxd·(v − v*)
duty  = dutyMap(u)         (kompensasi dead-band motor)
```

- θ > 0: batang condong ke +x. u > 0: cart didorong ke +x. Semua gain positif.
- Zona mati posisi ±1 cm (`POS_DEAD_MM`): selisih posisi di bawah itu dianggap nol supaya cart tidak terus mengejar 0.
- Anti-windup integrator `I_MAX = 30 %`, keluaran `U_MAX = 70 %`.
- Gain bawaan: **Kp 6, Ki 0,5, Kd 0,8, Kxp 0,1, Kxi 0, Kxd 0,1**. Dashboard mengirim gain di setiap frame, jadi bisa diubah tanpa upload ulang.

## Parameter kalibrasi (alat ini)

Ada di bagian atas `src/main.cpp`.

| Konstanta | Nilai | Keterangan |
|---|---|---|
| `ARAH_SUDUT` | -1 | Condong ke +x (kanan) terbaca θ negatif, jadi dibalik |
| `ARAH_ENC`, `ARAH_MOTOR` | 1 | Jika HOME gagal dengan FAULT ARAH, ubah salah satu ke -1 |
| `MV_TEGAK_DEF` | 773 mV | Pot saat tegak (diganti CAL TEGAK, disimpan di flash dengan kunci `mvT2`) |
| `DEG_PER_MV` | ≈ 8,9 mV/° | Skala sensor sudut (linear ±20°) |
| `ENC_PPR` | 263 | 4096 count = 440 mm, 0,1075 mm/count |
| `RADIUS_MM` | 18 | Jari-jari pulley |
| `DB` | 40 % | Duty minimum agar cart bergerak kontinu (rel macet, 12 V) |
| `DB_SOFT` | 5 % | u di bawah ini: duty naik linear 0..DB (anti getar) |
| `POS_DEAD_MM` | 10 mm | Zona mati posisi |
| `WIN_DEG` / `FALL_DEG` | 10° / 35° | Jendela mulai balance / batas jatuh |

Rel terukur ±22,5 cm (panjang ±45 cm).

## Protokol serial (115200 baud)

**Handshake:** dashboard mengirim tepat **15 byte `0xFF`**. Firmware (`setup()`) menunggu ini sebelum lanjut. Frame dengan byte mode `0xFF` tetapi byte gain bukan `0xFF` bukan handshake.

**Dashboard → ESP32, 15 byte:** `[mode, Kp, Ki, Kd, Kxp, Kxi, Kxd, x*]`, tiap nilai uint16 big-endian. Gain diskalakan 0..200 ke 16 bit, x* dalam −100..100 cm.

**ESP32 → dashboard, 23 byte (±50 Hz):**

| Byte | Isi |
|---|---|
| 0 | `0xFA` (header) |
| 1–2 | x (cm) |
| 3–4 | sudut (0 = menggantung) |
| 5–6 | setengah panjang rel (cm) |
| 7–8 | x* (cm) |
| 9–10 | θ dari tegak |
| 11–12 | duty (%) |
| 13–14 | u (%) |
| 15–16 | mV tegak |
| 17–18 | counter |
| 19 | state |
| 20 | fault |
| 21 | flags |
| 22 | checksum XOR byte 0..21 |

**State:** 0 IDLE, 1 ARMED, 2 RUN, 3 STOP, 4 FAULT, 5 HOME, 6 SWING, 7 CAL, 8 MHOME (seret cart), 9 DTEST.

**Fault:** 1 XLIM (melewati batas rel), 2 STALL (motor macet / encoder diam), 3 POT (sensor sudut di luar rentang), 4 HOME (rel tidak terdeteksi), 5 POL (polaritas salah), 6 CAL (batang goyang saat kalibrasi), 7 SWING.

**Flags:** bit0 sudah HOME, bit1 pot OK, bit2 encoder hidup, bit3 θ di jendela, bit4 driver aktif.

## Pemecahan masalah

- **Tidak ada data / OLED belum menyala:** firmware menunggu handshake. Hubungkan dari dashboard dan tunggu ±10 detik. Hanya satu program yang boleh memegang port.
- **θ tidak 0 saat tegak:** jalankan **CAL TEGAK** dengan batang diam dan tegak.
- **Cart lari saat BALANCE:** periksa `ARAH_SUDUT`. Tes: miringkan batang ke kanan, θ harus positif.
- **HOME gagal / panjang rel salah:** rel macet bisa terbaca sebagai ujung palsu. Firmware sudah menaikkan duty saat cart diam dan mengulang sampai 2 kali. Jika tetap gagal, bersihkan dan lumasi rel, atau gunakan HOME MANUAL.
- **Board restart sendiri saat motor jalan:** kemungkinan catu drop. Pasang kapasitor di catu motor, pastikan GND bersama, dan pakai kabel USB yang baik.
- **Batang bergetar:** sebagian besar karena gesekan statik rel yang memaksa duty minimum 40 %. Membersihkan rel dan menurunkan `DB` adalah perbaikan terbesar.

## Catatan

- Hasil terbaik yang pernah diukur: BALANCE 60 detik (θ rms ≈ 0,3°, cart ±2–13 cm). Hasil bervariasi 3–60 detik karena rel yang belum dibersihkan.
- `README.txt` adalah catatan lama dan memuat nilai bawaan yang sudah tidak berlaku. Gunakan file ini.

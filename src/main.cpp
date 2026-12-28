// =====================================================================
//  INVERTED PENDULUM - ESP32  (v4: kendali gaya MinSis Kel.1B + telemetri dashboard)
//
//  Hukum kendali (state feedback, satuan % duty):
//    u = Kp*th + Ith + Kd*w + Kxp*(x - xref) + Ix + Kxd*(v - vref)
//    Ith += Ki*Ts*th , Ix += Kxi*Ts*(x - xref)   (anti-windup: beku saat u jenuh)
//    duty = db + |u|*(100-db)/100                 (kompensasi dead-band motor)
//  Konvensi tanda: th > 0 = batang condong ke +x, u > 0 = dorong cart ke +x.
//  SEMUA gain POSITIF. Kalau arah salah, balik ARAH_SUDUT / ARAH_ENC / ARAH_MOTOR, BUKAN tanda gain.
//
//  Core 0 : kendali 200 Hz (sensor -> filter -> pengaman -> state machine -> motor)
//  Core 1 : loop() -> frame website, telemetri, OLED
//
//  Mode dari website (sekali kirim, bertahan sampai frame berikutnya):
//    0xFF STOP        motor mati, reset FAULT
//    0xFE NOL POSISI  posisi sekarang = 0 (hapus hasil HOME)
//    0xFD HOME        otomatis: ujung +x -> ujung -x -> tengah, x = 0 di tengah
//    0xF8 HOME MANUAL seret cart dengan tangan: ujung kiri -> ujung kanan -> tengah (motor mati)
//    0xF7 HOME SELESAI akhiri HOME MANUAL: tengah rel = titik nol
//    0xF6 UJI DUTY    duty % = xref[cm] (1 cm = 1 %), maks 100 %, butuh HOME, stop di 90 % xlim bila mendorong keluar
//    0xF9 CAL TEGAK   tahan batang tegak diam 1 detik -> titik nol sudut (disimpan di flash)
//    0xFC BALANCE     tegakkan batang dengan tangan, kendali mulai otomatis
//    0xFB SWING-UP    batang menggantung diam, cart mengayun sendiri lalu menangkap
//
//  Gain dari website (slot frame lama):
//    KP_IN=Kp [%/deg]  KI_IN=Ki [%/(deg s)]  KD_IN=Kd [% s/deg]
//    KP_OUT=Kxp [%/mm] KI_OUT=Kxi [%/(mm s)] KD_OUT=Kxd [% s/mm]   POS_SET = xref [cm]
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include <string.h>
#include <math.h>

#include <motor_ctrl.h>
#include <oled.h>
#include <communication.h>

// @brief
// 1. Titik tegak (MV_TEGAK_DEF, baris 57). Tegakkan batang lalu tekan CAL TEGAK di dashboard. Nilai hasil kalibrasi tersimpan di flash dan menimpa MV_TEGAK_DEF. Kalau nilai tegak plant baru sangat jauh dari 773 mV, kalibrasi bisa ditolak (FAULT CAL) karena batas CAL_MAX_DEG (200°). Kalau masih tertolak atau nilai lama terbawa, ganti kunci "mvT2" (baris 506 dan 819) menjadi nama baru, misalnya "mvT3".
// 2. Arah (ARAH_SUDUT, baris 49). Miringkan batang ke arah x bertambah. θ di dashboard harus positif. Kalau negatif, balik tanda ARAH_SUDUT.
// 3. Skala (DEG_PER_MV, baris 56). Hanya perlu diubah kalau potensiometernya berbeda. Miringkan batang 10°, catat selisih mV, dan pastikan sekitar 89 mV (untuk 8,9 mV/°). Kalau tidak sama, ganti dua angka 2523 dan 927 di rumus dengan tegangan tegak dan menggantung plant baru.
// 4. Batas valid (POT_MV_LO dan POT_MV_HI, baris 59–60). Sesuaikan dengan rentang keluaran sensor baru, supaya tidak muncul FAULT POT palsu.
// 5. Pin (PIN_POT, baris 47). Hanya jika sensor dipasang di pin ADC lain.

// ===================== PIN =====================
#define PIN_RPWM        25
#define PIN_LPWM        26
#define PIN_EN          27
#define PIN_ENC_A       19
#define PIN_ENC_B       18
#define PIN_POT         34

// ===================== POLARITAS (cek sekali) =====================
#define ARAH_SUDUT      -1.0f    // -1 kalau condong ke arah +x terbaca th NEGATIF (alat ini: terukur, +x = kanan = th negatif)
#define ARAH_ENC        1.0f     // -1 kalau HOME berhenti dengan FAULT ARAH
#define ARAH_MOTOR      1.0f     // -1 kalau HOME berhenti dengan FAULT ARAH (coba ini dulu)

// ===================== SENSOR =====================
#define POT_OS          16       // oversampling ADC per tick
#define DEG_PER_MV      (180.0f / (2523.0f - 927.0f))   // dekat tegak ~8.9 mV/deg
#define MV_TEGAK_DEF    773.0f   // mV saat tegak di alat ini (diukur); diganti CAL TEGAK, disimpan di flash
#define MV_GANTUNG      927.0f   // mV saat menggantung (untuk tabel sudut bawah)
#define POT_MV_LO       80.0f    // di luar rentang ini = pot rusak / kabel lepas
#define POT_MV_HI       3150.0f
#define RADIUS_MM       18.0f    // jari-jari pulley (mm)
#define ENC_PPR         263      // dikalibrasi: 4096 count = 440 mm -> 0.1074 mm/count (X4: 1052 count/putaran)

// ===================== KENDALI =====================
#define PERIOD_MS       5        // 200 Hz
#define F_TH            35.0f    // Hz filter sudut
#define F_W             12.0f    // Hz filter kecepatan sudut
#define F_V             10.0f    // Hz filter kecepatan cart
#define U_MAX           70.0f    // % batas keluaran kendali
#define I_MAX           30.0f    // % batas tiap integrator
#define DB              40.0f    // % dead-band: duty minimum agar cart bergerak KONTINU (diukur: 30% mandek, 40% lancar; 12 V, rel macet)
#define POS_DEAD_MM     10.0f    // zona mati posisi: |x - x*| di bawah ini dianggap nol (cart tidak mengejar tengah)
#define SLEW_RUN        100.0f   // % per tick: batas laju duty saat RUN. 100 = tanpa batas (8 diuji: batang jatuh lebih cepat)
#define DB_SOFT         5.0f     // u di bawah ini: duty naik linear 0..DB (anti getar)
#define WIN_DEG         10.0f    // jendela mulai balance
#define FALL_DEG        35.0f    // lebih dari ini = jatuh -> STOP
#define XRAMP           100.0f   // mm/s laju setpoint posisi
#define MARGIN_REL      20.0f    // mm jarak aman dari ujung rel

// ===================== PENGAMAN =====================
#define ARM_HOLD_MS     300      // batang harus di jendela selama ini sebelum RUN
#define ARM_LOSS_MS     150
#define BRAKE_MS        150      // STOP: rem dinamis lalu lepas
#define STALL_U         40.0f    // |duty| >= ini ...
#define STALL_V         5.0f     // ... dan |v| < ini mm/s ...
#define STALL_MS        800      // ... selama ini -> FAULT STALL
#define FROZEN_U        25.0f    // duty besar tapi encoder TIDAK berubah ...
#define FROZEN_MS       300      // ... selama ini -> FAULT STALL (kabel encoder lepas)
#define ENC_ALIVE_CNT   8        // encoder harus pernah bergeser >= ini count sejak nyala

// ===================== HOME OTOMATIS =====================
#define HOME_WARN_MS    1000     // hitung mundur (motor mati)
#define HOME_FAST       50.0f    // % duty ke ujung rel
#define HOME_CTR        48.0f    // % duty menuju tengah saat masih jauh
#define HOME_SLOW       44.0f    // % duty menuju tengah saat dekat
#define HOME_SLOW_MM    40.0f
#define HOME_DONE_MM    4.0f
#define HOME_GRACE_MS   400
#define HOME_STALL_V    8.0f     // mm/s: lebih pelan dari ini ...
#define HOME_STALL_MS   900      // ... selama ini = menyentuh ujung rel (duty dinaikkan bertahap selama diam)
#define HOME_BOOST      35.0f    // % tambahan duty maks saat cart diam (rel macet)
#define HOME_LEG_MS     12000
#define HOME_PAUSE_MS   150
#define HOME_SPAN_MIN   400.0f   // mm: panjang rel harus di antara ini
#define HOME_SPAN_MAX   1200.0f
#define HOME_POL_MM     20.0f    // duty + tapi x turun lebih dari ini = polaritas salah

// ===================== CAL TEGAK =====================
#define CAL_MS          1000
#define CAL_SD_MAX      15.0f    // mV: batang harus diam
#define CAL_MAX_DEG     200.0f   // tolak kalau beda > ini dari nol lama (longgar: nol lama di flash bisa salah)


// ===================== SWING-UP (dari referensi Kel.1B, ukur ulang) =====================
#define AY_A            7.0f     // m/s^2 batas percepatan pemompa energi======7
#define AY_KE           5.0f     // penguatan pemompa energi===================5
#define AY_EREF         0.7f     // target energi
#define AY_DMAX         100.0f    // % duty maks selama ayun====================100
#define AY_X            180.0f   // mm batas cart selama ayun==================180
#define ROD_L           0.395f   // m panjang batang
#define AY_K            (3.0f / (2.0f * ROD_L))
#define AY_CATCH        12.0f    // deg: tangkap bila |th| < ini ...
#define SW_CATCH_DPS    70.0f    // ... dan |w| < ini ...
#define SW_CATCH_V      200.0f   // ... dan |v| < ini mm/s ...
#define SW_CATCH_X      70.0f    // ... dan |x| < ini mm
#define SW_CATCH_X_CST  120.0f
#define SW_CATCH_TICKS  3
#define SW_KX           30.0f    // tarikan cart ke tengah
#define SW_KV           3.0f
#define SW_TAU          0.15f   // s konstanta waktu motor====================0.15
#define SW_ONSET        36.0f    // % duty mulai gerak=========================36
#define SW_SLOPE        14.0f    // mm/s per % di atas onset===================14
#define SW_NEG_K        1.3f
#define SW_VMIN         6.0f
#define SW_KICK         70.0f    // % gelombang pembuka SARAN =================70
#define SW_HALF_MS      500
#define SW_SEEN_DPS     30.0f
#define SW_SEEN_RANGE   8.0f
#define SW_KNOWN_TICKS  6
#define SW_MV_LO        200.0f
#define SW_MV_HI        3140.0f
#define SW_MAX_MS       40000
#define SW_SPIN_PHI     40.0f
#define SW_SPIN_DPS     150.0f
#define SW_COAST_MS     6000
#define SW_COAST_MIN_MS 800
#define SW_COAST_E_END  -3.0f
#define SW_COAST_E_TCK  8
#define SW_RESP_MS      5000
#define SW_RESP_DEG     15.0f
#define SW_WARN_MS      1500
#define SW_HANG_PHI     150.0f
#define SW_STILL_DPS    15.0f
#define SW_X0_MM        40.0f
#define SW_JUMP_DEG     30.0f

#define TELEM_MS        20
#define TELEM_LEN       23

// ---- turunan
#define TS              (PERIOD_MS * 1e-3f)
#define TCK(ms)         ((int32_t)((ms) / PERIOD_MS))
#define PI_F            3.14159265f

// =====================================================================
//  TIPE
// =====================================================================
enum State : uint8_t { S_IDLE = 0, S_ARMED, S_RUN, S_STOP, S_FAULT, S_HOME, S_SWING, S_CAL, S_MHOME, S_DTEST };
enum Fault : uint8_t { F_NONE = 0, F_XLIM, F_STALL, F_POT, F_HOME, F_POL, F_CAL, F_SWING };
enum HomePh : uint8_t { HP_WARN = 0, HP_POS, HP_P1, HP_NEG, HP_P2, HP_CTR };
enum : uint8_t { FL_HOMED = 1, FL_POT = 2, FL_ENC = 4, FL_WIN = 8, FL_EN = 16 };

typedef struct {
  DashMode mode;
  float kp, ki, kd, kxp, kxi, kxd, xref;   // xref dalam mm
} Perintah_t;

typedef struct {
  DashMode mode;
  uint8_t  st, fault, flags;
  float    mv, disp, th, x, mid, xref, duty, u, mvTegak;
  int32_t  cnt;
} Status_t;

typedef struct {
  uint8_t status;
  uint8_t length;
  uint8_t rxBuff[15];
  uint8_t txBuff[15];
} SerialProtocol_t;

// =====================================================================
//  DATA BERSAMA (core 0 <-> core 1)
// =====================================================================
portMUX_TYPE     mux = portMUX_INITIALIZER_UNLOCKED;
Perintah_t       CMD = {MODE_STOP, 6.0f, 0.5f, 0.8f, 0.1f, 0, 0.1f, 0};
Status_t         ST;
volatile uint8_t FRAME_BARU = 0;

MotorBDC_t       motor;
SerialProtocol_t MySerial = {.length = 15};
Dashboard        dash;
Preferences      prefs;
uint8_t frame_ok[15] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// =====================================================================
//  BANTUAN
// =====================================================================
static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float alphaOf(float fc) { const float tau = 1.0f / (2.0f * PI_F * fc); return TS / (TS + tau); }
float wrap180(float a) { while (a > 180.0f) a -= 360.0f; while (a < -180.0f) a += 360.0f; return a; }

// =====================================================================
//  ===================  KENDALI (HANYA CORE 0)  ======================
// =====================================================================
// ---- parameter & keadaan
float   mvTegak = MV_TEGAK_DEF;
float   mmpc    = 0;                      // mm per count
const float aT = alphaOf(F_TH), aW = alphaOf(F_W), aV = alphaOf(F_V);

DashMode modeNow = MODE_STOP;
State    st = S_IDLE;  Fault fault = F_NONE;
uint32_t tick = 0;

// sensor
float   mv = 0, thMeas = 0, thRaw = 0, thGood = 0, x = 0, phi = 0, phiF = 0;
bool    potBad = false, phiOk = false;
int32_t cnt = 0, count0 = 0, encRef = 0;
bool    encMoved = true, encAlive = false, encRefSet = false;
// filter
float   thF = 0, thPrev = 0, wF = 0, xPrev = 0, vF = 0;
bool    resync = true;
// keluaran
bool    enOn = false, wantEn = false;
float   wantDuty = 0, dutyOut = 0, uCmd = 0;
// kalibrasi rel
bool    homed = false;
float   mid = 0, xlim = 0;
// balance
float   Ith = 0, Ix = 0, xrefCur = 0, vRef = 0, dutyPrev = 0;
int32_t armOk = 0, armBad = 0, brakeTicks = 0;
// pengaman
int32_t potTicks = 0, stallTicks = 0, frozenTicks = 0;
// HOME
HomePh  hp = HP_WARN;
int32_t homeTicks = 0, homeStill = 0, cntPos = 0, cntNeg = 0;
float   homeX0 = 0;
int32_t homeRetry = 0;
bool    pendingHome = false, pendingCal = false, pendingMHome = false, pendingDuty = false;
int32_t mhMin = 0, mhMax = 0;
// CAL TEGAK
int32_t calLeft = 0, calN = 0;
double  calMean = 0, calM2 = 0;
// SWING
bool    swAuto = false, swSeen = false, swPrevOk = false;
int32_t swArm = 0, swTicks = 0, swCatch = 0, swCoast = 0, swCoastLow = 0, swKnown = 0;
float   swW = 0, swPrevMeas = 0, swThMin = 0, swThMax = 0, swDir0 = 1;

// ---------------- motor ----------------
// duty logis (%) > 0 = dorong cart ke +x. PWM ditulis dulu, baru EN dinyalakan.
void drive(bool en, float dutyLogical) {
  if (!en) {
    if (enOn) { Motor_Enable(&motor, 0); enOn = false; }
    Motor_SetPWM(&motor, 0);
    return;
  }
  const float e = clampf(ARAH_MOTOR * dutyLogical, -100.0f, 100.0f);
  const int16_t c = (int16_t)lroundf(fabsf(e) * (float)Motor_MaxPWM(&motor) / 100.0f);
  Motor_SetPWM(&motor, e > 0 ? c : -c);           // duty 0 + EN tinggi = rem dinamis
  if (!enOn) { Motor_Enable(&motor, 1); enOn = true; }
}

// ---------------- sensor ----------------
float readMv() {
  uint32_t acc = 0;
  for (int i = 0; i < POT_OS; i++) acc += analogReadMilliVolts(PIN_POT);
  return (float)acc / POT_OS;
}

// Sudut BAWAH (0 = tegak, -180 = menggantung) untuk swing-up. Pot tidak linear jauh dari tegak:
// tabel dari referensi Kel.1B (tegak, 90 kiri, menggantung), sisi kanan linear.
float downDeg(float m) {
  const float MV[]  = {200.0f, MV_GANTUNG, 1749.0f, mvTegak};
  const float DEG[] = {-268.0f, -180.0f, -90.0f, 0.0f};
  if (m >= mvTegak) return DEG_PER_MV * (m - mvTegak);
  if (m <= MV[0]) return DEG[0];
  for (int i = 1; i < 4; i++)
    if (m <= MV[i]) return DEG[i - 1] + (DEG[i] - DEG[i - 1]) * (m - MV[i - 1]) / (MV[i] - MV[i - 1]);
  return 0.0f;
}

void sense() {
  mv     = readMv();
  potBad = (mv < POT_MV_LO || mv > POT_MV_HI);
  thMeas = ARAH_SUDUT * DEG_PER_MV * (mv - mvTegak);           // 0 = tegak, + = condong ke +x
  if (potBad) thRaw = thGood; else { thRaw = thMeas; thGood = thMeas; }
  phiOk = (mv >= SW_MV_LO && mv <= SW_MV_HI);
  if (phiOk) phi = ARAH_SUDUT * downDeg(mv);

  const int32_t c = encoder_get_count(&motor.Encoder.enc);
  encMoved = (c != cnt); cnt = c;
  if (!encRefSet) { encRef = c; encRefSet = true; }
  else if (!encAlive && abs(c - encRef) >= ENC_ALIVE_CNT) encAlive = true;
  x = ARAH_ENC * (float)(cnt - count0) * mmpc;
}

void filter() {
  if (resync) { thF = thRaw; thPrev = thF; wF = 0; xPrev = x; vF = 0; resync = false; }
  thF += aT * (thRaw - thF);
  const float wRaw = (thF - thPrev) / TS; thPrev = thF;
  wF += aW * (wRaw - wF);
  const float vRaw = (x - xPrev) / TS; xPrev = x;
  vF += aV * (vRaw - vF);
}

// ---------------- hukum kendali (sama dengan pend_ctl.h referensi) ----------------
float ctlStep(const Perintah_t &g, float th, float w, float ex, float v) {
  const float un = g.kp * th + Ith + g.kd * w + g.kxp * ex + Ix + g.kxd * v;
  const float u  = clampf(un, -U_MAX, U_MAX);
  const bool holdTh = (un >  U_MAX && th > 0) || (un < -U_MAX && th < 0);
  const bool holdX  = (un >  U_MAX && ex > 0) || (un < -U_MAX && ex < 0);
  if (!holdTh) Ith = clampf(Ith + g.ki  * TS * th, -I_MAX, I_MAX);
  if (!holdX)  Ix  = clampf(Ix  + g.kxi * TS * ex, -I_MAX, I_MAX);
  return u;
}

float dutyMap(float u) {                           // kompensasi dead-band (halus di u kecil)
  const float a = fabsf(u);
  if (a < 1.5f) return 0.0f;
  const float A0 = DB_SOFT;
  const float d = (a < A0) ? DB * a / A0 : DB + (a - A0) * (100.0f - DB) / (100.0f - A0);
  return u < 0 ? -d : d;
}

float rampToward(float cur, float tgt, float step) {
  if (cur < tgt - step) return cur + step;
  if (cur > tgt + step) return cur - step;
  return tgt;
}

// ---------------- state ----------------
bool inWin()  { return fabsf(thF) <= WIN_DEG; }
bool inLim()  { return !homed || fabsf(x) <= xlim; }
bool hangOk() { return (!phiOk || fabsf(phi) >= SW_HANG_PHI) && fabsf(wF) <= SW_STILL_DPS; }

bool armReady() {
  if (!(encAlive && homed && inLim())) return false;
  if (modeNow == MODE_SWING_UP) return hangOk() && fabsf(x) <= SW_X0_MM;
  return !potBad && inWin();
}

void enter(State s) {
  st = s;
  switch (s) {
    case S_IDLE:  armOk = 0; break;
    case S_ARMED: armBad = 0; swArm = TCK(SW_WARN_MS); break;
    case S_STOP:  brakeTicks = TCK(BRAKE_MS); break;
    case S_RUN:
      Ith = 0; Ix = 0; xrefCur = x; vRef = 0; dutyPrev = 0;
      potTicks = 0; stallTicks = 0; frozenTicks = 0;
      break;
    case S_SWING:
      swTicks = 0; swCatch = 0; swCoast = 0; swCoastLow = 0; swSeen = false; swW = 0; swKnown = 0;
      swPrevOk = false; swPrevMeas = phi; swThMin = 1e9f; swThMax = -1e9f;
      swDir0 = (x > 0) ? -1.0f : 1.0f;            // sentakan pertama ke arah tengah
      potTicks = 0; stallTicks = 0; frozenTicks = 0;
      break;
    default: break;
  }
}

void trip(Fault f, bool brake) {
  if (st == S_FAULT) return;
  wantEn = brake; wantDuty = 0;                     // motor tidak boleh menyala setelah fault
  fault = f; brakeTicks = brake ? TCK(BRAKE_MS) : 0;
  st = S_FAULT;
}

// ---------------- pengaman (RUN / SWING) ----------------
void safety() {
  const bool active = (st == S_RUN || st == S_SWING);
  if (!active) { potTicks = stallTicks = frozenTicks = 0; return; }

  if (st == S_RUN && potBad) { if (++potTicks >= 3) { trip(F_POT, true); return; } }
  else potTicks = 0;

  if (st == S_RUN && homed && fabsf(x) > xlim) { trip(F_XLIM, true); return; }

  if (enOn && fabsf(dutyOut) >= STALL_U && fabsf(vF) < STALL_V) {
    if (++stallTicks >= TCK(STALL_MS)) { trip(F_STALL, false); return; }
  } else stallTicks = 0;

  if (enOn && !encMoved && fabsf(dutyOut) >= fmaxf(FROZEN_U, DB + 10.0f)) {
    if (++frozenTicks >= TCK(FROZEN_MS)) { trip(F_STALL, false); return; }
  } else frozenTicks = 0;
}

// ---------------- HOME otomatis ----------------
void startHome() {
  if (mmpc <= 0) { trip(F_HOME, false); return; }
  homed = false; mid = 0; xlim = 0;
  hp = HP_WARN; homeTicks = TCK(HOME_WARN_MS); homeStill = 0; homeRetry = 0;
  st = S_HOME;
}

// satu lintasan ke ujung rel; true = ujung tercapai
bool homeLeg(float duty, int32_t &cntEnd) {
  wantEn = true;
  { const float b = fminf(HOME_BOOST, (float)homeStill * HOME_BOOST / (float)TCK(HOME_STALL_MS)); wantDuty = duty + (duty > 0 ? b : -b); }
  homeTicks++;
  if (homeTicks > TCK(HOME_LEG_MS)) { trip(F_HOME, false); return false; }
  const float maju = (duty > 0) ? (x - homeX0) : (homeX0 - x);
  if (homeTicks > TCK(HOME_GRACE_MS) && maju < -HOME_POL_MM) { trip(F_POL, false); return false; }
  if (homeTicks > TCK(HOME_GRACE_MS) && fabsf(vF) < HOME_STALL_V) homeStill++; else homeStill = 0;
  if (homeStill >= TCK(HOME_STALL_MS)) { cntEnd = cnt; return true; }
  return false;
}

void homeStep() {
  switch (hp) {
    case HP_WARN:                                   // hitung mundur, motor mati
      if (--homeTicks <= 0) { hp = HP_POS; homeTicks = 0; homeStill = 0; homeX0 = x; }
      break;
    case HP_POS:
      if (homeLeg(+HOME_FAST, cntPos)) { hp = HP_P1; homeTicks = TCK(HOME_PAUSE_MS); }
      break;
    case HP_P1:
      wantEn = true;                                // rem sebentar
      if (--homeTicks <= 0) { hp = HP_NEG; homeTicks = 0; homeStill = 0; homeX0 = x; }
      break;
    case HP_NEG:
      if (homeLeg(-HOME_FAST, cntNeg)) { hp = HP_P2; homeTicks = TCK(HOME_PAUSE_MS); }
      break;
    case HP_P2: {
      wantEn = true;
      if (--homeTicks > 0) break;
      const float span = fabsf((float)(cntPos - cntNeg)) * mmpc;
      if (span < HOME_SPAN_MIN && homeRetry < 2) {   // rel terukur terlalu pendek (cart macet di tengah): ulangi
        homeRetry++; hp = HP_WARN; homeTicks = TCK(300); homeStill = 0; break;
      }
      if (span < HOME_SPAN_MIN || span > HOME_SPAN_MAX) { trip(F_HOME, false); break; }
      count0 = (cntPos + cntNeg) / 2;               // tengah rel = 0
      mid    = span / 2.0f;
      resync = true;
      x = ARAH_ENC * (float)(cnt - count0) * mmpc;
      hp = HP_CTR; homeTicks = 0; homeStill = 0;
    } break;
    case HP_CTR: {
      wantEn = true;
      if (fabsf(x) <= HOME_DONE_MM) {
        homed = true;
        xlim  = fmaxf(mid - MARGIN_REL, mid * 0.5f);
        enter(S_STOP);                             // rem lalu IDLE
        break;
      }
      if (++homeTicks > TCK(HOME_LEG_MS)) { trip(F_HOME, false); break; }
      if (homeTicks > TCK(HOME_GRACE_MS) && fabsf(vF) < HOME_STALL_V) { if (homeStill < TCK(HOME_STALL_MS)) homeStill++; } else homeStill = 0;
      const float d = ((fabsf(x) > HOME_SLOW_MM) ? HOME_CTR : HOME_SLOW) +
                      fminf(HOME_BOOST, (float)homeStill * HOME_BOOST / (float)TCK(HOME_STALL_MS));
      wantDuty = (x > 0) ? -d : d;
    } break;
  }
}

// ---------------- HOME MANUAL (seret dengan tangan, motor mati) ----------------
void startMHome() {
  if (mmpc <= 0) { trip(F_HOME, false); return; }
  homed = false; mid = 0; xlim = 0;
  count0 = cnt; resync = true;
  mhMin = mhMax = cnt;
  st = S_MHOME;
}

float mhSpan() { return fabsf((float)(mhMax - mhMin)) * mmpc; }

void mhomeStep() {                                  // wantEn tetap false: motor lepas
  if (cnt < mhMin) mhMin = cnt;
  if (cnt > mhMax) mhMax = cnt;
}

void finishMHome() {
  const float span = mhSpan();
  if (span < HOME_SPAN_MIN || span > HOME_SPAN_MAX) { trip(F_HOME, false); return; }
  count0 = (mhMin + mhMax) / 2;                     // tengah rel = 0
  mid    = span / 2.0f;
  xlim   = fmaxf(mid - MARGIN_REL, mid * 0.5f);
  homed  = true; resync = true;
  x = ARAH_ENC * (float)(cnt - count0) * mmpc;
  enter(S_IDLE);
}

// ---------------- CAL TEGAK ----------------
void startCal() {
  calLeft = TCK(CAL_MS); calN = 0; calMean = 0; calM2 = 0;
  st = S_CAL;
}

void calStep() {
  calN++;
  const double d = mv - calMean; calMean += d / calN; calM2 += d * (mv - calMean);
  if (--calLeft > 0) return;
  const float sd = calN > 1 ? (float)sqrt(calM2 / (calN - 1)) : 0;
  const float m  = (float)calMean;
  const bool ok  = sd <= CAL_SD_MAX && m > POT_MV_LO && m < POT_MV_HI &&
                   fabsf(DEG_PER_MV * (m - mvTegak)) <= CAL_MAX_DEG;
  if (!ok) { trip(F_CAL, false); return; }
  mvTegak = m;
  prefs.putFloat("mvT2", mvTegak);              // motor mati: aman menulis flash
  resync = true;
  enter(S_IDLE);
}

// ---------------- SWING-UP (pemompa energi, port dari referensi) ----------------
float softX() { return homed ? fminf(AY_X, 0.9f * xlim) : AY_X; }

void swEstimate() {
  if (phiOk) {
    if (swPrevOk) {
      phiF += aT * (phi - phiF);
      const float d = phiF - swPrevMeas;
      if (fabsf(d) < SW_JUMP_DEG) { swW += aW * (d / TS - swW); if (swKnown < 1000000) swKnown++; }
      else { swKnown = 0; swW = 0; }
    } else { phiF = phi; swKnown = 0; swW = 0; }
    swPrevMeas = phiF; swPrevOk = true;
    if (phiF < swThMin) swThMin = phiF;
    if (phiF > swThMax) swThMax = phiF;
  } else { swPrevOk = false; swKnown = 0; swW = 0; }
  if (fabsf(swW) > SW_SEEN_DPS || (swThMax - swThMin) >= SW_SEEN_RANGE) swSeen = true;
}

float swEnergy() {
  const float th = phiF * (PI_F / 180.0f), w = swW * (PI_F / 180.0f);
  return w * w / (2.0f * AY_K) + 9.81f * (cosf(th) - 1.0f);
}

float swLaw() {
  if (!swSeen) return (((swTicks / TCK(SW_HALF_MS)) & 1) ? -swDir0 : swDir0) * SW_KICK;   // sentakan pembuka
  if (!phiOk || swKnown < SW_KNOWN_TICKS) return 0.0f;                                     // buta: lepas
  const float th = phiF * (PI_F / 180.0f), w = swW * (PI_F / 180.0f);
  const float E  = swEnergy();
  const float arah = (w * cosf(th) > 0) ? 1.0f : -1.0f;
  float a = clampf(AY_KE * (E - AY_EREF), -AY_A, AY_A) * arah;
  a -= SW_KX * (x * 0.001f) + SW_KV * (vF * 0.001f);
  a = clampf(a, -1.5f * AY_A, 1.5f * AY_A);
  uCmd = a;
  const float vT = vF + a * SW_TAU * 1000.0f;                // mm/s
  if (fabsf(vT) < SW_VMIN) return 0.0f;
  return vT > 0 ? SW_ONSET + vT / SW_SLOPE : -(SW_ONSET - vT / (SW_SLOPE * SW_NEG_K));
}

void swingStep() {
  wantEn = true;
  swTicks++;
  swEstimate();
  if (fabsf(x) > softX())                                   { enter(S_STOP); return; }
  if (swTicks > TCK(SW_MAX_MS))                             { enter(S_STOP); return; }
  if (swTicks >= TCK(SW_RESP_MS) && (swThMax - swThMin) < SW_RESP_DEG) { trip(F_SWING, true); return; }

  // tangkap -> RUN
  const float xMax = (swCoast > 0) ? SW_CATCH_X_CST : SW_CATCH_X;
  if (phiOk && !potBad && fabsf(phi) < 40.0f && fabsf(thF) < AY_CATCH && fabsf(wF) < SW_CATCH_DPS &&
      fabsf(vF) < SW_CATCH_V && fabsf(x) < xMax) swCatch++; else swCatch = 0;
  if (swCatch >= SW_CATCH_TICKS) { enter(S_RUN); wantDuty = 0; return; }

  // lewat tegak terlalu cepat -> lepas motor beberapa detik
  if (swCoast > 0) {
    swCoast--;
    if (phiOk && swKnown >= SW_KNOWN_TICKS) { if (swEnergy() < SW_COAST_E_END) swCoastLow++; else swCoastLow = 0; }
    if (swCoast <= 0 || (swCoastLow >= SW_COAST_E_TCK && (TCK(SW_COAST_MS) - swCoast) >= TCK(SW_COAST_MIN_MS))) {
      swCoast = 0; swCoastLow = 0;
    }
  } else if (phiOk && swKnown >= SW_KNOWN_TICKS && fabsf(phiF) < SW_SPIN_PHI && fabsf(swW) > SW_SPIN_DPS) {
    swCoast = TCK(SW_COAST_MS); swCoastLow = 0;
  }

  if (swCoast > 0) { wantEn = false; wantDuty = 0; uCmd = 0; }
  else wantDuty = clampf(swLaw(), -AY_DMAX, AY_DMAX);
}

// ---------------- ganti mode dari website ----------------
void onModeChange(DashMode m) {
  modeNow = m;
  if (m == MODE_HOME_OK && st == S_MHOME) { finishMHome(); return; }
  if (st == S_MHOME) enter(S_IDLE);
  if (st == S_RUN || st == S_SWING || st == S_HOME || st == S_DTEST) enter(S_STOP);
  else if (st == S_ARMED || st == S_CAL) enter(S_IDLE);
  pendingHome = false; pendingCal = false; pendingMHome = false; pendingDuty = false; swAuto = false;

  switch (m) {
    case MODE_STOP:
      if (st == S_FAULT) { fault = F_NONE; enter(S_STOP); }   // STOP = reset fault
      break;
    case MODE_CALIB_REST:                                         // posisi sekarang = 0, hasil HOME dihapus
      count0 = cnt; homed = false; mid = 0; xlim = 0; resync = true;
      break;
    case MODE_CALIB_SET:  pendingHome = true; break;
    case MODE_CAL_TEGAK:  pendingCal  = true; break;
    case MODE_HOME_MAN:   pendingMHome = true; break;
    case MODE_HOME_OK:    break;
    case MODE_DUTY:       pendingDuty = true; break;
    case MODE_SWING_UP:   swAuto = true; armOk = 0; break;
    case MODE_BALANCE:    armOk = 0; break;
  }
}

// ---------------- state machine ----------------
void machine(const Perintah_t &c) {
  wantEn = false; wantDuty = 0; uCmd = 0;
  switch (st) {
    case S_IDLE:
      if (pendingHome) { pendingHome = false; startHome(); break; }
      if (pendingCal)  { pendingCal  = false; startCal();  break; }
      if (pendingMHome){ pendingMHome = false; startMHome(); break; }
      if (modeNow == MODE_BALANCE && !homed) { startHome(); break; }   // BALANCE tanpa HOME: HOME otomatis dulu
      if (modeNow == MODE_BALANCE && homed && fabsf(x) > 30.0f && !inWin()) {   // auto-center sebelum arm
        hp = HP_CTR; homeTicks = 0; homeStill = 0; st = S_HOME; break;
      }
      if (pendingDuty) { pendingDuty = false; if (homed) enter(S_DTEST); break; }
      if (modeNow == MODE_BALANCE || (modeNow == MODE_SWING_UP && swAuto)) {
        if (armReady()) {
          if (++armOk >= TCK(ARM_HOLD_MS)) enter(modeNow == MODE_BALANCE ? S_RUN : S_ARMED);
        } else armOk = 0;
      }
      break;

    case S_ARMED:                                  // hanya swing: hitung mundur sebelum mengayun
      if (armReady()) armBad = 0;
      else if (++armBad >= TCK(ARM_LOSS_MS)) { enter(S_IDLE); break; }
      if (--swArm <= 0) { swAuto = false; enter(S_SWING); }
      break;

    case S_RUN: {
      if (fabsf(thF) > FALL_DEG) { enter(S_STOP); wantEn = true; break; }
      float tgt = c.xref;
      if (homed) tgt = clampf(tgt, -0.9f * xlim, 0.9f * xlim);
      const float prev = xrefCur;
      xrefCur = rampToward(xrefCur, tgt, XRAMP * TS);
      vRef    = (xrefCur - prev) / TS;
      float ex = x - xrefCur;                       // zona mati posisi (lembut, tanpa lompatan di tepi)
      ex = (fabsf(ex) <= POS_DEAD_MM) ? 0.0f : ex - copysignf(POS_DEAD_MM, ex);
      uCmd     = ctlStep(c, thF, wF, ex, vF - vRef);
      wantDuty = rampToward(dutyPrev, dutyMap(uCmd), SLEW_RUN);
      dutyPrev = wantDuty;
      wantEn   = true;
    } break;

    case S_STOP:
      if (--brakeTicks > 0) wantEn = true;          // rem dinamis
      else enter(S_IDLE);
      break;

    case S_FAULT:
      if (brakeTicks > 0) { brakeTicks--; wantEn = true; }
      break;

    case S_HOME:  homeStep();  break;
    case S_SWING: swingStep(); break;
    case S_CAL:   calStep();   break;
    case S_MHOME: mhomeStep(); break;
    case S_DTEST:                                   // uji motor: duty % = xref[cm]
      wantEn = true; wantDuty = clampf(c.xref * 0.1f, -100.0f, 100.0f);
      if (fabsf(x) > 0.9f * xlim && wantDuty * x > 0) enter(S_STOP);   // berhenti hanya kalau mendorong KELUAR rel
      break;
  }
}

// ---------------- satu tick ----------------
void ctlTick() {
  Perintah_t c;
  portENTER_CRITICAL(&mux);
  c = CMD;
  portEXIT_CRITICAL(&mux);

  tick++;
  sense();
  filter();
  if (c.mode != modeNow) onModeChange(c.mode);
  safety();
  machine(c);
  drive(wantEn, wantDuty);
  dutyOut = wantEn ? wantDuty : 0.0f;

  // ---- laporan ke core 1 ----
  const float disp = wrap180(180.0f + ((fabsf(thF) < 40.0f || !phiOk) ? thF : phi));   // 0 gantung, ±180 tegak
  const uint8_t fl = (homed ? FL_HOMED : 0) | (!potBad ? FL_POT : 0) | (encAlive ? FL_ENC : 0) |
                     (inWin() ? FL_WIN : 0) | (enOn ? FL_EN : 0);
  portENTER_CRITICAL(&mux);
  ST.mode = modeNow; ST.st = st; ST.fault = fault; ST.flags = fl;
  ST.mv = mv; ST.disp = disp; ST.th = thF; ST.x = x; ST.mid = (st == S_MHOME) ? mhSpan() / 2.0f : mid;
  ST.xref = (st == S_RUN) ? xrefCur : c.xref;
  ST.duty = dutyOut; ST.u = uCmd; ST.mvTegak = mvTegak; ST.cnt = cnt - count0;
  portEXIT_CRITICAL(&mux);
}

void taskKendali(void *arg) {
  TickType_t tLast = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&tLast, pdMS_TO_TICKS(PERIOD_MS));
    ctlTick();
  }
}

// =====================================================================
//  ===================  KOMUNIKASI (CORE 1)  ==========================
// =====================================================================
void rxDataCallback() {
  uint8_t tmp[15];
  while (Serial.available() >= MySerial.length) {
    Serial.readBytes(tmp, MySerial.length);
    portENTER_CRITICAL(&mux);
    memcpy(MySerial.rxBuff, tmp, 15);
    FRAME_BARU = 1;
    portEXIT_CRITICAL(&mux);
  }
}

DashMode kodeKeMode(uint8_t k) {
  switch (k) {
    case 0xFE: return MODE_CALIB_REST;
    case 0xFD: return MODE_CALIB_SET;
    case 0xFC: return MODE_BALANCE;
    case 0xFB: return MODE_SWING_UP;
    case 0xF9: return MODE_CAL_TEGAK;
    case 0xF8: return MODE_HOME_MAN;
    case 0xF6: return MODE_DUTY;
    case 0xF7: return MODE_HOME_OK;
    default:   return MODE_STOP;
  }
}

void PARSE_SERIAL() {
  uint8_t b[15];
  portENTER_CRITICAL(&mux);
  if (!FRAME_BARU) { portEXIT_CRITICAL(&mux); return; }
  memcpy(b, MySerial.rxBuff, 15);
  FRAME_BARU = 0;
  portEXIT_CRITICAL(&mux);

  bool semuaFF = true;
  for (int i = 0; i < 15; i++) if (b[i] != 0xFF) { semuaFF = false; break; }
  if (semuaFF) {                                    // frame handshake: STOP saja, gain tidak diubah
    portENTER_CRITICAL(&mux); CMD.mode = MODE_STOP; portEXIT_CRITICAL(&mux);
    return;
  }

  Perintah_t p;
  p.mode = kodeKeMode(b[0]);
  p.kp   = uint_to_float((uint16_t)(b[1]  << 8 | b[2]),  0, 200, 16);
  p.ki   = uint_to_float((uint16_t)(b[3]  << 8 | b[4]),  0, 200, 16);
  p.kd   = uint_to_float((uint16_t)(b[5]  << 8 | b[6]),  0, 200, 16);
  p.kxp  = uint_to_float((uint16_t)(b[7]  << 8 | b[8]),  0, 200, 16);
  p.kxi  = uint_to_float((uint16_t)(b[9]  << 8 | b[10]), 0, 200, 16);
  p.kxd  = uint_to_float((uint16_t)(b[11] << 8 | b[12]), 0, 200, 16);
  p.xref = uint_to_float((uint16_t)(b[13] << 8 | b[14]), -100, 100, 16) * 10.0f;   // cm -> mm

  portENTER_CRITICAL(&mux);
  CMD = p;
  portEXIT_CRITICAL(&mux);
}

// Telemetri 23 byte:
// [0]=0xFA [1-2]x cm [3-4]sudut (0 gantung, ±180 tegak) [5-6]setengah rel cm [7-8]xref cm
// [9-10]th dari tegak (deg) [11-12]duty % [13-14]u % [15-16]mV tegak [17-18]count encoder
// [19]state [20]fault [21]flags [22]checksum XOR byte 0..21
static inline void put16(uint8_t *f, int i, uint16_t v) { f[i] = v >> 8; f[i + 1] = v & 0xFF; }

void TELEM_SERIAL(const Status_t &s) {
  static uint32_t tLast = 0;
  if (millis() - tLast < TELEM_MS) return;
  tLast = millis();

  uint8_t f[TELEM_LEN];
  f[0] = 0xFA;
  put16(f, 1,  float_to_uint(s.x / 10.0f   , -100, 100, 16));
  put16(f, 3,  float_to_uint(s.disp        , -360, 360, 16));
  put16(f, 5,  float_to_uint(s.mid / 10.0f , -100, 100, 16));
  put16(f, 7,  float_to_uint(s.xref / 10.0f, -100, 100, 16));
  put16(f, 9,  float_to_uint(s.th          , -180, 180, 16));
  put16(f, 11, float_to_uint(s.duty        , -100, 100, 16));
  put16(f, 13, float_to_uint(s.u           , -100, 100, 16));
  put16(f, 15, (uint16_t)clampf(s.mvTegak, 0, 65535));
  put16(f, 17, (uint16_t)(int16_t)clampf((float)s.cnt, -32768, 32767));
  f[19] = s.st; f[20] = s.fault; f[21] = s.flags;
  uint8_t cs = 0;
  for (int i = 0; i < TELEM_LEN - 1; i++) cs ^= f[i];
  f[TELEM_LEN - 1] = cs;
  Serial.write(f, TELEM_LEN);
}

const char *namaState(uint8_t s) {
  static const char *N[] = {"IDLE", "ARMED", "RUN", "STOP", "FAULT", "HOMING...", "SWING...", "TAHAN TEGAK", "SERET CART", "UJI DUTY"};
  return s < 10 ? N[s] : "?";
}

void UPDATE_DASHBOARD(const Status_t &s) {
  dash.mode        = s.mode;
  dash.rawAngle    = (int32_t)s.mv;
  dash.rawPos      = s.cnt;
  dash.calibAdc    = (int32_t)s.mvTegak;         // mV tegak
  dash.angleDeg    = s.disp;
  dash.posMm       = s.x / 10.0f;                // cm
  dash.calibPos    = s.mid / 10.0f;              // cm
  dash.setAngleDeg = s.th;                       // miring dari tegak
  dash.setPosMm    = s.xref / 10.0f;
}

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setRxFIFOFull(MySerial.length);
  Serial.setRxTimeout(0);
  Serial.onReceive(rxDataCallback, false);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);                // satu redaman untuk semua pin (lihat catatan referensi)

  prefs.begin("pendulum", false);
  mvTegak = prefs.getFloat("mvT2", MV_TEGAK_DEF);
  
  if (!OLED_Init()) {
    while (true) {
      Serial.println("OLED tidak ditemukan, cek alamat 0x3C dan kabel");
      delay(1000);
    }
  }
  Wire.setClock(400000);

  // ---- motor + encoder ----
  motor.RPWM.pin     = PIN_RPWM;
  motor.RPWM.channel = 0;
  motor.LPWM.pin     = PIN_LPWM;
  motor.LPWM.channel = 1;
  motor.EN           = PIN_EN;
  motor.pwm_freq     = 20000;
  motor.pwm_res      = 10;
  motor.Encoder.pinA = PIN_ENC_A;
  motor.Encoder.pinB = PIN_ENC_B;
  motor.Encoder.ppr  = ENC_PPR;
  motor.Encoder.gear = 1.0f;
  motor.Encoder.mode = ENC_X4;
  Motor_Init(&motor);
  Motor_SetPWM(&motor, 0);
  Motor_Enable(&motor, 0);                        // driver mati sampai dibutuhkan
  mmpc = 2.0f * PI_F * RADIUS_MM / motor.Encoder.ppr_rasio;

  OLED_introAnimation();
  OLED_transPixel();
  OLED_transGlitch();

  // ---- tunggu website ----
  // buang data lama (diterima saat animasi intro) supaya hanya handshake BARU yang dihitung
  while (Serial.available()) Serial.read();
  portENTER_CRITICAL(&mux);
  memset(MySerial.rxBuff, 0, sizeof(MySerial.rxBuff));
  FRAME_BARU = 0;
  portEXIT_CRITICAL(&mux);
  while (MySerial.status != 1) {
    OLED_waiting("Waiting Serial");
    if (rxValidationData(MySerial.rxBuff, frame_ok)) MySerial.status = 1;
  }
  OLED_connected();
  delay(500);

  // ---- kendali di core 0, prioritas tinggi ----
  xTaskCreatePinnedToCore(taskKendali, "kendali", 8192, NULL, 10, NULL, 0);
}

// =====================================================================
//  LOOP (core 1): komunikasi + tampilan
// =====================================================================
void loop() {
  PARSE_SERIAL();

  Status_t s;
  portENTER_CRITICAL(&mux);
  s = ST;
  portEXIT_CRITICAL(&mux);

  TELEM_SERIAL(s);

  static uint32_t tOled = 0;
  if (s.st == S_HOME || s.st == S_CAL || s.st == S_MHOME) {
    if (millis() - tOled > 200) { tOled = millis(); OLED_waiting(namaState(s.st)); }
  } else {
    UPDATE_DASHBOARD(s);
    OLED_Dashboard(dash, 100);
  }
  delay(5);
}

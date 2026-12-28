#pragma once
/*
 * oled.h — tampilan OLED SSD1306 128x64 (animasi + dashboard 2 kolom)
 */
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ===================== HARDWARE =====================
#define SCREEN_W   128
#define SCREEN_H   64
#define OLED_ADDR  0x3C
#define I2C_SDA    21
#define I2C_SCL    22

// ===================== MODE & STATUS =====================
typedef enum {
  MODE_STOP = 0,
  MODE_CALIB_REST,
  MODE_CALIB_SET,
  MODE_BALANCE,
  MODE_SWING_UP,
  MODE_CAL_TEGAK,
  MODE_HOME_MAN,
  MODE_HOME_OK,
  MODE_DUTY
} DashMode;

typedef enum {
  ST_IDLE = 0,
  ST_RUN,
  ST_WARN,
  ST_ERROR
} DashStatus;

// ===================== DATA DASHBOARD =====================
typedef struct {
  DashMode   mode;
  DashStatus status;
  int32_t    rawAngle;      // tegangan pot (mV)
  int32_t    rawPos;        // raw encoder (count)
  float      angleDeg;      // sudut (0 = menggantung, ±180 = tegak)
  float      posMm;         // posisi cart (mm)
  int32_t    calibAdc;      // mV pot saat menggantung (hasil kalibrasi)
  float      calibPos;      // setengah panjang rel (mm)
  float      setAngleDeg;   // setpoint sudut (theta*)
  float      setPosMm;      // setpoint posisi (x*)
} Dashboard;

extern Adafruit_SSD1306 display;
extern const char *APP_NAME;
extern const char *APP_SUB;

// ===================== FUNGSI =====================
uint8_t OLED_Init           ();
void    OLED_SetText        (Adafruit_SSD1306 *disp , uint8_t textSize);
void    OLED_DisplayText    (Adafruit_SSD1306 *disp , String Text);
void    OLED_ApplyDisplay   (Adafruit_SSD1306 *disp);

void    OLED_introAnimation ();
void    OLED_waiting        (const char *teks);
void    OLED_transPixel     ();
void    OLED_transGlitch    ();
void    OLED_connected      ();

void    OLED_Dashboard      (const Dashboard &v, uint32_t periodMs);

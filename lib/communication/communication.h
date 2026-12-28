#pragma once
/*
 * communication.h — bantuan protokol serial
 *  - rxValidationData : cek frame sama persis dengan frame acuan
 *  - float_to_uint    : float -> integer N bit (untuk dikirim)
 *  - uint_to_float    : integer N bit -> float (untuk diterima)
 */
#include <Arduino.h>

#define COMM_FRAME_LEN 15

bool  rxValidationData (uint8_t *rxBuff, uint8_t *expectedData);
int   float_to_uint    (float x, float x_min, float x_max, int bits);
float uint_to_float    (int x_int, float x_min, float x_max, int bits);

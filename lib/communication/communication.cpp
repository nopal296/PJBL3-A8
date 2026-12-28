#include "communication.h"

// cek SEMUA byte frame (15), sebelumnya cuma 11
bool rxValidationData (uint8_t *rxBuff , uint8_t *expectedData) {
  for (int i = 0; i < COMM_FRAME_LEN; i++) {
    if (rxBuff[i] != expectedData[i]) {
      return false;
    }
  }
  return true;
}

int float_to_uint(float x, float x_min, float x_max, int bits) {
	float span = x_max - x_min;
	float offset = x_min;

	if(x > x_max) x = x_max;
	else if(x < x_min) x = x_min;

	return (int) ((x - offset)*((float)((1<<bits)-1))/span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits) {
	float span = x_max - x_min;
	return ((float)x_int) * span / ((float)((1 << bits) - 1)) + x_min;
}

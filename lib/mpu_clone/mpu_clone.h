// mpu_clone.h
#ifndef MPU_CLONE_H
#define MPU_CLONE_H

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "variables.h"

struct MPU_RawSample {
    int16_t ax, ay, az;
    int16_t temp_raw;
    int16_t gx, gy, gz;
};

bool MPU_Init();
bool MPU_Baca_Raw(MPU_RawSample &out);
void MPU_Reset_Mahony();
void MPU_Update_Mahony(float gx_rad, float gy_rad, float gz_rad,
                       float ax_mps2, float ay_mps2, float az_mps2,
                       float dt, bool pakai_accel);

#endif

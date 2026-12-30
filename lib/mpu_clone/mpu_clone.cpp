// mpu_clone.cpp
#include "mpu_clone.h"
#include <math.h>

namespace {
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
float integralFBx = 0.0f, integralFBy = 0.0f, integralFBz = 0.0f;

bool tulisReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ALAMAT);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
}
} // namespace

bool MPU_Init() {
    // Bangunkan chip (skip WHO_AM_I karena clone)
    if (!tulisReg(MPU_REG_PWR_MGMT_1, 0x00)) return false;
    delay(50);
    tulisReg(MPU_REG_GYRO_CONFIG,  0x00); // ±250 dps
    tulisReg(MPU_REG_ACCEL_CONFIG, 0x00); // ±2g
    MPU_Reset_Mahony();
    return true;
}

bool MPU_Baca_Raw(MPU_RawSample &out) {
    Wire.beginTransmission(MPU_ALAMAT);
    Wire.write(MPU_REG_DATA_START);
    if (Wire.endTransmission(false) != 0) return false;

    const uint8_t len = 14;
    if (Wire.requestFrom(MPU_ALAMAT, len) != len) return false;

    uint8_t b[14];
    for (uint8_t i = 0; i < len; i++) b[i] = Wire.read();

    out.ax       = (int16_t)((b[0]  << 8) | b[1]);
    out.ay       = (int16_t)((b[2]  << 8) | b[3]);
    out.az       = (int16_t)((b[4]  << 8) | b[5]);
    out.temp_raw = (int16_t)((b[6]  << 8) | b[7]);
    out.gx       = (int16_t)((b[8]  << 8) | b[9]);
    out.gy       = (int16_t)((b[10] << 8) | b[11]);
    out.gz       = (int16_t)((b[12] << 8) | b[13]);
    return true;
}

void MPU_Reset_Mahony() {
    q0 = 1.0f; q1 = 0.0f; q2 = 0.0f; q3 = 0.0f;
    integralFBx = integralFBy = integralFBz = 0.0f;
}

void MPU_Update_Mahony(float gx, float gy, float gz,
                       float ax, float ay, float az,
                       float dt, bool pakai_accel) {
    float norm;
    if (pakai_accel) {
        float norm2 = ax * ax + ay * ay + az * az;
        if (norm2 > 1e-6f) {
            norm = 1.0f / sqrtf(norm2);
            ax *= norm; ay *= norm; az *= norm;

            float vx = q1 * q3 - q0 * q2;
            float vy = q0 * q1 + q2 * q3;
            float vz = q0 * q0 - 0.5f + q3 * q3;

            float ex = ay * vz - az * vy;
            float ey = az * vx - ax * vz;
            float ez = ax * vy - ay * vx;

            if (MAHONY_KI > 0.0f) {
                integralFBx += MAHONY_KI * ex * dt;
                integralFBy += MAHONY_KI * ey * dt;
                integralFBz += MAHONY_KI * ez * dt;
                gx += integralFBx;
                gy += integralFBy;
                gz += integralFBz;
            }
            gx += MAHONY_KP * ex;
            gy += MAHONY_KP * ey;
            gz += MAHONY_KP * ez;
        }
    }

    float hx = 0.5f * dt * gx;
    float hy = 0.5f * dt * gy;
    float hz = 0.5f * dt * gz;

    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * hx - qc * hy - q3 * hz);
    q1 += ( qa * hx + qc * hz - q3 * hy);
    q2 += ( qa * hy - qb * hz + q3 * hx);
    q3 += ( qa * hz + qb * hy - qc * hx);

    norm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= norm; q1 *= norm; q2 *= norm; q3 *= norm;

    Quat_BNO = imu::Quaternion(q0, q1, q2, q3);
    Quat_UAV = Quat_BNO * Quat_Mount;
}

// =====================================================================
//  mpu_imu.h  -  MPU6050 / 6500 / 9250 (accel + gyro) dengan fusion sendiri
//  Nama fungsi & satuan output SAMA dengan Adafruit_BNO055:
//    accel m/s2, gyro deg/s, quaternion sensor -> dunia (Z ke atas)
// =====================================================================
#ifndef MPU_IMU_H
#define MPU_IMU_H

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>    // HANYA untuk tipe imu::Vector/Quaternion & konstanta
#include "config.h"

class MPU_IMU {
public:
    explicit MPU_IMU(uint8_t alamat) : alamat_(alamat) {}

    bool begin();                                   // diamkan UAV +- 2 detik
    void setExtCrystalUse(bool) {}                  // tidak diperlukan di MPU
    void setMode(adafruit_bno055_opmode_t) {}       // tidak diperlukan di MPU
    imu::Quaternion getQuat();                      // (0,0,0,0) kalau sensor putus
    imu::Vector<3> getVector(Adafruit_BNO055::adafruit_vector_type_t tipe);
    void getCalibration(uint8_t *sys, uint8_t *gyro, uint8_t *accel, uint8_t *mag);

private:
    bool tulis(uint8_t reg, uint8_t nilai);
    bool baca(uint8_t reg, uint8_t *buf, uint8_t n);
    bool konfigurasi();
    void resetFifo();
    void kalibrasiAwal();
    bool bacaLangsung(imu::Vector<3> &acc, imu::Vector<3> &gyro);
    void ubahSatuan(const uint8_t *a, const uint8_t *g,
                    imu::Vector<3> &acc, imu::Vector<3> &gyro);
    void selaraskan(imu::Vector<3> acc);
    void fusi(const imu::Vector<3> &acc, const imu::Vector<3> &rate, float dt);
    void perbarui();

    uint8_t alamat_;
    uint8_t id_ = 0;
    imu::Quaternion q_;
    imu::Vector<3> acc_, gyro_, bias_;
    float g_ref_ = GRAVITASI;
    float diam_s_ = 0, layak_s_ = 0;
    bool bias_ok_ = false;
    bool ada_data_ = false;
    unsigned long t_cek_ = 0, t_data_ = 0, t_konfig_ = 0;
};

#endif

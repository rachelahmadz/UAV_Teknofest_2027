// =====================================================================
//  mpu_imu.cpp
//  - data 200 Hz lewat FIFO : tidak ada sampel hilang walau loop tersendat
//  - gyro diintegrasi jadi quaternion (aman dari gimbal lock)
//  - accel hanya mengoreksi kalau memang terlihat seperti gravitasi
//    (jatuh bebas / didorong / manuver -> pakai gyro saja)
//  - bias gyro diperbarui otomatis saat UAV diam
// =====================================================================
#include "mpu_imu.h"
#include <Arduino.h>
#include <Wire.h>
#include "config.h"
namespace {
constexpr uint8_t R_SMPLRT_DIV = 0x19, R_CONFIG = 0x1A, R_GYRO_CFG = 0x1B,
                  R_ACCEL_CFG = 0x1C, R_ACCEL_CFG2 = 0x1D, R_FIFO_EN = 0x23,
                  R_ACCEL = 0x3B, R_USER_CTRL = 0x6A, R_PWR1 = 0x6B,
                  R_FIFO_COUNT = 0x72, R_FIFO_DATA = 0x74, R_WHOAMI = 0x75;
constexpr float LSB_PER_G   = 4096.0f;      // range +-8 g
constexpr float LSB_PER_DPS = 16.4f;        // range +-2000 deg/s
constexpr float DT_SAMPEL   = 1.0f / MPU_SAMPLE_HZ;

int16_t gabung(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
}  // namespace

// ---------------------------- I2C ------------------------------------
bool MPU_IMU::tulis(uint8_t reg, uint8_t nilai) {
    Wire.beginTransmission(alamat_);
    Wire.write(reg);
    Wire.write(nilai);
    return Wire.endTransmission() == 0;
}

bool MPU_IMU::baca(uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(alamat_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(alamat_, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

void MPU_IMU::resetFifo() {
    tulis(R_USER_CTRL, 0x00);
    tulis(R_USER_CTRL, 0x04);       // kosongkan
    tulis(R_USER_CTRL, 0x40);       // aktifkan
}

bool MPU_IMU::konfigurasi() {
    t_konfig_ = millis();
    bool ok = tulis(R_PWR1, 0x01)                              // bangun, clock dari gyro
           && tulis(R_CONFIG, 0x03)                            // low-pass +-42 Hz
           && tulis(R_SMPLRT_DIV, 1000 / MPU_SAMPLE_HZ - 1)
           && tulis(R_GYRO_CFG, 0x18)                          // +-2000 deg/s
           && tulis(R_ACCEL_CFG, 0x10)                         // +-8 g
           && tulis(R_FIFO_EN, 0x78);                          // accel + gyro
    if (id_ == 0x70 || id_ == 0x71 || id_ == 0x73) tulis(R_ACCEL_CFG2, 0x03);
    resetFifo();
    return ok;
}

bool MPU_IMU::begin() {
    Wire.setClock(MPU_I2C_HZ);
    if (!baca(R_WHOAMI, &id_, 1)) return false;
    if (id_ != 0x68 && id_ != 0x70 && id_ != 0x71 && id_ != 0x73 && id_ != 0x98) {
        Serial.printf("IMU tidak dikenal, WHO_AM_I=0x%02X\n", id_);
        return false;
    }
    tulis(R_PWR1, 0x80);            // reset chip
    delay(100);
    if (!konfigurasi()) return false;
    delay(100);
    kalibrasiAwal();
    resetFifo();
    return ada_data_;
}

// ------------------------- Pembacaan ---------------------------------
void MPU_IMU::ubahSatuan(const uint8_t *a, const uint8_t *g,
                         imu::Vector<3> &acc, imu::Vector<3> &gyro) {
    const float offset[3] = { MPU_AKSEL_OFFSET_X, MPU_AKSEL_OFFSET_Y, MPU_AKSEL_OFFSET_Z };
    const float skala[3]  = { MPU_AKSEL_SKALA_X,  MPU_AKSEL_SKALA_Y,  MPU_AKSEL_SKALA_Z };
    for (int i = 0; i < 3; i++) {
        acc[i]  = (gabung(a + 2 * i) * GRAVITASI / LSB_PER_G - offset[i]) * skala[i];
        gyro[i] = gabung(g + 2 * i) / LSB_PER_DPS;
    }
}

bool MPU_IMU::bacaLangsung(imu::Vector<3> &acc, imu::Vector<3> &gyro) {
    uint8_t b[14];                  // accel(6) suhu(2) gyro(6)
    if (!baca(R_ACCEL, b, 14)) return false;
    ubahSatuan(b, b + 8, acc, gyro);
    return acc.magnitude() > 0.01 || gyro.magnitude() > 0.01;
}

// Kalibrasi bias gyro + sikap awal (langsung benar, tanpa waktu konvergen)
void MPU_IMU::kalibrasiAwal() {
    for (int coba = 1; coba <= 5; coba++) {
        imu::Vector<3> a, g, total_a, total_g;
        double kuadrat = 0;
        int n = 0;
        for (int i = 0; i < 400; i++) {
            if (bacaLangsung(a, g)) {
                total_a = total_a + a;
                total_g = total_g + g;
                kuadrat += g.dot(g);
                n++;
            }
            delay(1000 / MPU_SAMPLE_HZ);
        }
        if (n < 200) continue;

        imu::Vector<3> rata_a = total_a / n, rata_g = total_g / n;
        double goyang = sqrt(fmax(0.0, kuadrat / n - rata_g.dot(rata_g)));
        acc_ = rata_a;
        ada_data_ = true;
        t_data_ = millis();
        q_ = imu::Quaternion();
        selaraskan(rata_a);

        if (goyang < MPU_KALIB_GOYANG_DPS) {
            bias_ = rata_g;
            g_ref_ = rata_a.magnitude();
            bias_ok_ = true;
            return;
        }
        Serial.println("MPU: UAV goyang, ulang kalibrasi gyro...");
    }
    Serial.println("MPU: PERINGATAN bias gyro belum terkalibrasi (diamkan lalu reset)");
}

// --------------------------- Fusion ----------------------------------
// Samakan "atas" perkiraan dengan "atas" dari accel, tanpa mengubah heading
void MPU_IMU::selaraskan(imu::Vector<3> acc) {
    acc.normalize();
    imu::Vector<3> u = q_.rotateVector(acc);
    double w = 1.0 + u.z();
    imu::Quaternion d = (w < 1e-6) ? imu::Quaternion(0, 1, 0, 0)
                                   : imu::Quaternion(w, u.y(), -u.x(), 0);
    d.normalize();
    q_ = d * q_;
    q_.normalize();
}

void MPU_IMU::fusi(const imu::Vector<3> &acc, const imu::Vector<3> &rate, float dt) {
    float besar = acc.magnitude();
    float selisih = fabsf(besar / g_ref_ - 1.0f);     // 0 = persis 1 g
    float laju = rate.magnitude();                    // deg/s

    // 1. diam cukup lama -> ikuti perubahan bias gyro (suhu dll)
    diam_s_ = (selisih < MPU_DIAM_G && laju < MPU_DIAM_DPS) ? diam_s_ + dt : 0;
    bool diam = diam_s_ > MPU_DIAM_S;
    if (diam) bias_ = bias_ + rate * (dt / MPU_BIAS_TAU);

    // 2. seberapa accel boleh dipercaya (0..1)
    float percaya = constrain(1.0f - selisih / MPU_ACC_TOLERANSI, 0.0f, 1.0f)
                  * constrain(1.0f - laju / MPU_LAJU_MAX, 0.0f, 1.0f);
    layak_s_ = (percaya > 0) ? layak_s_ + dt : 0;
    if (layak_s_ < MPU_ACC_TAHAN_S) percaya = 0;      // tolak yang cuma sesaat

    imu::Vector<3> w = rate * DEG_TO_RAD;
    if (percaya > 0) {
        imu::Vector<3> a = acc / besar;
        imu::Vector<3> v = q_.conjugate().rotateVector(imu::Vector<3>(0, 0, 1));
        w = w + a.cross(v) * ((diam ? MPU_KP_DIAM : MPU_KP) * percaya);
    }

    // 3. integrasi quaternion
    double laju_rad = w.magnitude();
    if (laju_rad < 1e-9) return;
    double setengah = 0.5 * laju_rad * dt;
    double s = sin(setengah) / laju_rad;
    q_ = q_ * imu::Quaternion(cos(setengah), w.x() * s, w.y() * s, w.z() * s);
    q_.normalize();
}

// Kuras FIFO, proses SEMUA sampel; output = rata-ratanya
void MPU_IMU::perbarui() {
    if (micros() - t_cek_ < 4000) return;
    t_cek_ = micros();

    uint8_t b[12];
    uint16_t isi = baca(R_FIFO_COUNT, b, 2) ? (uint16_t)((b[0] << 8) | b[1]) : 0;

    if (isi < 12) {
        // data berhenti (kabel kendor / sensor restart) -> konfigurasi ulang
        if (millis() - t_data_ > 500 && millis() - t_konfig_ > 500) konfigurasi();
        return;
    }

    // tadinya: if (isi >= 1000) {
    if (isi >= ((id_ == 0x70 || id_ == 0x71 || id_ == 0x73) ? 500 : 1000)) {
            resetFifo();
            imu::Vector<3> a, g;
            if (bacaLangsung(a, g)) {
                acc_ = a;
                gyro_ = g - bias_;
                t_data_ = millis();
                if (fabsf(a.magnitude() / g_ref_ - 1.0f) < MPU_DIAM_G && gyro_.magnitude() < 10)
                    selaraskan(a);
            }
            return;
        }

    imu::Vector<3> total_a, total_g;
    int n = 0;
    for (int sisa = isi / 12; sisa > 0; sisa--) {
        if (!baca(R_FIFO_DATA, b, 12)) { resetFifo(); break; }
        imu::Vector<3> a, g;
        ubahSatuan(b, b + 6, a, g);
        g = g - bias_;
        fusi(a, g, DT_SAMPEL);
        total_a = total_a + a;
        total_g = total_g + g;
        n++;
    }
    if (n > 0) {
        acc_ = total_a / n;
        gyro_ = total_g / n;
        t_data_ = millis();
    }
}

// ---------------------- Antarmuka ala BNO ----------------------------
imu::Quaternion MPU_IMU::getQuat() {
    perbarui();
    if (!ada_data_ || millis() - t_data_ > 100) return imu::Quaternion(0, 0, 0, 0);
    return q_;
}

imu::Vector<3> MPU_IMU::getVector(Adafruit_BNO055::adafruit_vector_type_t tipe) {
    perbarui();
    if (ada_data_ && millis() - t_data_ <= 100) {
        if (tipe == Adafruit_BNO055::VECTOR_ACCELEROMETER) return acc_;
        if (tipe == Adafruit_BNO055::VECTOR_GYROSCOPE) return gyro_;
    }
    return imu::Vector<3>();
}

void MPU_IMU::getCalibration(uint8_t *sys, uint8_t *gyro, uint8_t *accel, uint8_t *mag) {
    bool aksel = MPU_AKSEL_OFFSET_X != 0.0f || MPU_AKSEL_OFFSET_Y != 0.0f || MPU_AKSEL_OFFSET_Z != 0.0f;
    *gyro = bias_ok_ ? 3 : 0;
    *accel = aksel ? 3 : 1;
    *sys = bias_ok_ ? 3 : 0;
    *mag = 0;                       // tidak ada magnetometer
}

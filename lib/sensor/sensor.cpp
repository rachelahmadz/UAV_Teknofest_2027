// =====================================================================
//  sensor.cpp  (versi MPU clone + Mahony)
// =====================================================================
#include "sensor.h"
#include "filter.h"
#include "mpu_clone.h"

namespace {
MPU_RawSample s_raw_terakhir = {};
bool s_raw_valid = false;
unsigned long s_last_mahony_us = 0;
} // namespace

// Ubah sudut pasang IMU (define MOUNT_...) jadi quaternion
void set_Mounting(float roll_deg, float pitch_deg, float yaw_deg) {
    float cr = cosf(radians(roll_deg) / 2),  sr = sinf(radians(roll_deg) / 2);
    float cp = cosf(radians(pitch_deg) / 2), sp = sinf(radians(pitch_deg) / 2);
    float cy = cosf(radians(yaw_deg) / 2),   sy = sinf(radians(yaw_deg) / 2);

    imu::Quaternion sensor_di_badan(
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    );
    Quat_Mount = sensor_di_badan.conjugate();   // badan -> sensor
}

// Roll Pitch Yaw UAV, HANYA untuk ditampilkan.
// Dekat pitch +-90 nilai roll & yaw tidak bermakna (gimbal lock),
// karena itu PID pakai quaternion, bukan angka ini.
static void hitung_RPY() {
    imu::Vector<3> hidung = Quat_UAV.rotateVector(imu::Vector<3>(1, 0, 0));
    imu::Vector<3> kiri   = Quat_UAV.rotateVector(imu::Vector<3>(0, 1, 0));
    imu::Vector<3> atas   = Quat_UAV.rotateVector(imu::Vector<3>(0, 0, 1));

    Pitch_UAV = degrees(asin(constrain(hidung.z(), -1.0, 1.0)));   // + = hidung naik
    Roll_UAV  = degrees(atan2(kiri.z(), atas.z()));                // + = sayap kanan turun
    Yaw_UAV   = degrees(atan2(hidung.y(), hidung.x()));
}

void read_Accelerometer() {
    if (BNO_Flag != BNO_READY) {
        s_raw_valid = false;
        return;
    }

    MPU_RawSample raw;
    if (!MPU_Baca_Raw(raw)) {
        s_raw_valid = false;
        if (BNO_Gagal < BNO_GAGAL_MAX) BNO_Gagal++;
        if (BNO_Gagal >= BNO_GAGAL_MAX) BNO_Data_Valid = false;
        return;
    }

    s_raw_terakhir = raw;
    s_raw_valid = true;

    Accel_X = (raw.ax / MPU_ACCEL_SENS) * GRAVITASI;
    Accel_Y = (raw.ay / MPU_ACCEL_SENS) * GRAVITASI;
    Accel_Z = (raw.az / MPU_ACCEL_SENS) * GRAVITASI;
}

void read_BNO() {
    if (BNO_Flag != BNO_READY || !s_raw_valid) {
        BNO_Data_Valid = false;
        Accel_Dinamis = 0.0f;
        return;
    }

    unsigned long now_us = micros();
    float dt = (s_last_mahony_us == 0)
                   ? (TIMER_PERIODE_US * 1e-6f)
                   : constrain((now_us - s_last_mahony_us) * 1e-6f, 0.001f, 0.05f);
    s_last_mahony_us = now_us;

    float gx_deg = (s_raw_terakhir.gx / MPU_GYRO_SENS) - (float)Gyro_Offset.x();
    float gy_deg = (s_raw_terakhir.gy / MPU_GYRO_SENS) - (float)Gyro_Offset.y();
    float gz_deg = (s_raw_terakhir.gz / MPU_GYRO_SENS) - (float)Gyro_Offset.z();

    float accel_mentah[3] = { Accel_X, Accel_Y, Accel_Z };
    float gyro_mentah[3]  = { gx_deg, gy_deg, gz_deg };
    imu::Vector<3> gyro_filter;

    for (int i = 0; i < 3; i++) {
        float g = Moving_Average(&MA_Gyro[i], gyro_mentah[i]);
        gyro_filter[i] = Kalman_1D(&KF_Gyro[i], g, KF_GYRO_Q, KF_GYRO_R);

        float a = Moving_Average(&MA_Accel[i], accel_mentah[i]);
        Accel_Filter[i] = Kalman_1D(&KF_Accel[i], a, KF_ACCEL_Q, KF_ACCEL_R);
    }

    float mag_a = Accel_Filter.magnitude();
    Accel_Dinamis = fabsf(mag_a - Gravitasi_Ref);

    // Pakai koreksi gravitasi Mahony hanya saat dekat 1g (hindari free-fall & boost)
    bool pakai_accel = (Accel_Dinamis < MAHONY_ACCEL_TOL_G) &&
                       (state_sekarang == PRE_LAUNCH || state_sekarang == LANDED);

    MPU_Update_Mahony(
        radians(gyro_filter.x()),
        radians(gyro_filter.y()),
        radians(gyro_filter.z()),
        Accel_Filter.x(),
        Accel_Filter.y(),
        Accel_Filter.z(),
        dt,
        pakai_accel
    );

    imu::Vector<3> rate = Quat_Mount.conjugate().rotateVector(gyro_filter);
    Gyro_Roll  =  rate.x();     // + = sayap kanan turun
    Gyro_Pitch = -rate.y();     // + = hidung naik
    Gyro_Yaw   =  rate.z();

    BNO_Gagal = 0;
    BNO_Data_Valid = true;
    hitung_RPY();
}

void read_BMP() {
    if (BMP_Status != BMP_READY) {
        return;
    }

    float t = bmp.readTemperature();
    float p = bmp.readPressure();

    if (isnan(t) || isnan(p) || t < -40.0f || t > 85.0f || p < 30000.0f || p > 115000.0f) {
        BMP_Status = BMP_ERROR;
        Serial.println("BMP280 READ ERROR / OUT OF RANGE!");
        return;
    }

    BMP_Temperature = t;
    BMP_Pressure = p;
}

// Sensor fusion BMP + IMU
void update_Ketinggian(float dt) {
    if (BMP_Status != BMP_READY) {      // tanpa BMP ketinggian tidak bisa dipercaya
        Ketinggian = 0.0f;
        Kecepatan_Vertikal = 0.0f;
        return;
    }

    // akselerasi vertikal (sumbu dunia) dari IMU
    float az = 0.0f;
    if (BNO_Data_Valid) az = Quat_BNO.rotateVector(Accel_Filter).z() - Gravitasi_Ref;
    EKF_Predict(&EKF, az, dt);

    // koreksi pakai BMP hanya saat sudah ada data baru
    if (millis() - Waktu_BMP >= BMP_PERIODE_MS) {
        Waktu_BMP = millis();
        read_BMP();
        if (BMP_Status == BMP_READY && BMP_Pressure > 30000 && BMP_Pressure < 110000) {
            // makin kencang percepatannya, BMP makin noise -> R dibesarkan
            float R = BMP_Noise_R * (1.0f + EKF_R_GAIN_ACCEL * Accel_Dinamis);
            EKF_Update(&EKF, BMP_Pressure, Tekanan_Ground, R);
        }
    }

    Ketinggian = EKF.h;
    Kecepatan_Vertikal = EKF.v;
}

// Timer
void IRAM_ATTR Sensor_ISR() {
    Sensor_Update = true;
}

void Init_Sensor_Timer() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    // ESP32 core 3.x ke atas : API timer berubah
    SensorTimer = timerBegin(1000000);          // 1 MHz = 1 tick per 1 us
    timerAttachInterrupt(SensorTimer, &Sensor_ISR);
    timerAlarm(SensorTimer, TIMER_PERIODE_US, true, 0);
#else
    SensorTimer = timerBegin(0, 80, true);
    timerAttachInterrupt(
        SensorTimer,
        &Sensor_ISR,
        true
    );
    timerAlarmWrite(
        SensorTimer,
        TIMER_PERIODE_US,
        true
    );
    timerAlarmEnable(SensorTimer);
#endif
}

// =====================================================================
//  config.h  -  DEFINE
//  SEMUA parameter yang boleh ditukar ada di sini.
// =====================================================================
#ifndef CONFIG_H
#define CONFIG_H

// ---------------------- deklarasi pin ----------------------
#define Pin_Servo_Kiri 5
#define Pin_servo_Kanan 19
#define SDA_PIN 21              // default I2C ESP32, samakan dengan wiring
#define SCL_PIN 22
#define Pin_LED_BNO 2           // LED indikator BNO (LED onboard DevKit)

// ---------------------- Serial & LED -----------------------
#define SERIAL_BAUD             115200
#define DASHBOARD_PERIODE_MS    100     // kirim data dashboard tiap 100 ms
#define LED_PERIODE_READY_MS    500     // kedip pelan = BNO READY
#define LED_PERIODE_ERROR_MS    100     // kedip cepat = BNO ERROR

// ---------------------- Sensor -----------------------------
#define BNO_SENSOR_ID           55
#define BNO_ALAMAT              0x28
#define BMP_ALAMAT              0x76
#define TIMER_PERIODE_US        10000   // 10000 us = 100 Hz
#define BNO_GAGAL_MAX           10      // data rusak berturut-turut -> anggap BNO mati

// Setting BMP280 (nilai aslimu).
// CATATAN: FILTER_X16 + STANDBY_MS_125 bikin ketinggian telat beberapa detik.
// Untuk terbang coba FILTER_X4 + STANDBY_MS_1, dan BMP_PERIODE_MS = 45.
#define BMP_SAMPLING_SUHU       Adafruit_BMP280::SAMPLING_X2
#define BMP_SAMPLING_TEKANAN    Adafruit_BMP280::SAMPLING_X16
#define BMP_FILTER              Adafruit_BMP280::FILTER_X16
#define BMP_STANDBY             Adafruit_BMP280::STANDBY_MS_125
#define BMP_PERIODE_MS          170     // jeda antar data BMP, ikut setting di atas

// ---------------- Posisi BNO terhadap UAV ------------------
// Sumbu UAV : X = hidung, Y = sayap KIRI, Z = punggung (atas).
// Isi otomatis: kirim 'm' di Serial Monitor, lalu salin hasilnya ke sini.
#define MOUNT_ROLL_DEG          0.0f
#define MOUNT_PITCH_DEG         0.0f
#define MOUNT_YAW_DEG           0.0f

// ---------------------- Kalibrasi --------------------------
#define KALIBRASI_DURASI_MS     10000
#define KALIBRASI_GERAK_MAX     0.5f    // std dev akselerasi (m/s2), lebih = UAV goyang
#define KALIBRASI_ULANG_MAX     3
#define GRAVITASI               9.80665f

// ---------------- Filter BNO (MA + Kalman) -----------------
#define MA_JUMLAH               5       // 5 sampel = 50 ms window
#define KF_GYRO_Q               4.0f    // Q besar = respon cepat
#define KF_GYRO_R               2.0f    // R besar = lebih halus
#define KF_ACCEL_Q              0.5f
#define KF_ACCEL_R              0.2f

// ---------------- EKF ketinggian (BMP) ---------------------
#define EKF_Q_ACCEL             1.0f    // besar = lebih percaya BMP
#define EKF_R_MIN_PA2           4.0f    // noise minimal BMP (Pa^2)
#define EKF_R_GAIN_ACCEL        1.0f    // besar = BMP makin diabaikan saat akselerasi tinggi

// ---------------- Parameter transisi state -----------------
// "akselerasi dinamis" = selisih |akselerasi| dengan gravitasi.
// Diam = 0, jatuh bebas = 9.8, didorong roket = besar.
#define LAUNCH_ACCEL            5.0f    // m/s2
#define LAUNCH_TAHAN_MS         100

// "key" PID 0 -> PID 1
#define KEY_ACCEL               5.0f    // m/s2
#define KEY_TAHAN_MS            500     // dihitung setelah launch terdeteksi
// !!! 0 = tes (patokan percepatan saja). WAJIB 1 kalau di roket,
// !!! kalau tidak PID 1 aktif saat motor masih mendorong.
#define KEY_HARUS_APOGEE        0

#define APOGEE_MIN_MS           1000    // abaikan apogee sebelum waktu ini
#define APOGEE_TURUN_M          2.0f    // turun sejauh ini dari titik tertinggi
#define APOGEE_TAHAN_MS         200
#define APOGEE_TIMEOUT_MS       15000   // cadangan kalau BMP gagal. Harus > waktu ke apogee

#define LANDED_VZ_MAX           0.5f    // m/s
#define LANDED_ACCEL_MAX        1.0f    // m/s2
#define LANDED_GYRO_MAX         10.0f   // deg/s
#define LANDED_TAHAN_MS         5000

// ---------------------- Sudut target -----------------------
// -90 = hidung ke BAWAH (jatuh vertikal), +90 = hidung ke ATAS (roket naik)
#define PID0_PITCH_DEG          -90.0f
#define PID1_PITCH_DEG          -10.0f  // glide, hidung agak ke bawah

// ------------------------ Gain PID -------------------------
// Satuan output = derajat flap. INI NILAI AWAL, wajib di-tuning.
#define PID0_ROLL_KP            0.50f
#define PID0_ROLL_KI            0.00f
#define PID0_ROLL_KD            0.08f
#define PID0_PITCH_KP           0.80f
#define PID0_PITCH_KI           0.05f
#define PID0_PITCH_KD           0.15f

#define PID1_ROLL_KP            0.40f
#define PID1_ROLL_KI            0.00f
#define PID1_ROLL_KD            0.08f
#define PID1_PITCH_KP           0.60f
#define PID1_PITCH_KI           0.10f
#define PID1_PITCH_KD           0.20f
#define PID_I_MAX               8.0f    // batas integral (derajat flap)

// ----------------------- Servo / flap ----------------------
#define SERVO_KIRI_NETRAL       90
#define SERVO_KANAN_NETRAL      90
#define SERVO_KIRI_ARAH         1       // tukar 1 / -1 kalau flap bergerak terbalik
#define SERVO_KANAN_ARAH        -1
#define FLAP_MAX_DEG            25.0f


#define MPU_ALAMAT              0x68
#define MPU_REG_PWR_MGMT_1      0x6B
#define MPU_REG_GYRO_CONFIG     0x1B
#define MPU_REG_ACCEL_CONFIG    0x1C
#define MPU_REG_DATA_START      0x3B

// ±2g -> 16384 LSB/g, ±250 dps -> 131 LSB/(deg/s)
// (Ganti ke 0x10 / 8192 kalau drop test sering clipping di ±2g)
#define MPU_ACCEL_SENS          16384.0f
#define MPU_GYRO_SENS           131.0f

#define MAHONY_KP               1.0f
#define MAHONY_KI               0.05f
#define MAHONY_ACCEL_TOL_G      1.5f


#define MPU_DIAM_G              0.05f   // syarat "diam"
#define MPU_DIAM_DPS            1.5f
#define MPU_DIAM_S              1.5f
#define MPU_BIAS_TAU            5.0f    // detik
#define MPU_KALIB_GOYANG_DPS    1.5f

// kalibrasi accelerometer 6 posisi
#define MPU_AKSEL_OFFSET_X      0.0f    // m/s2
#define MPU_AKSEL_OFFSET_Y      0.0f
#define MPU_AKSEL_OFFSET_Z      0.0f
#define MPU_AKSEL_SKALA_X       1.0f
#define MPU_AKSEL_SKALA_Y       1.0f

#define MPU_AKSEL_OFFSET_X      0.0f    // m/s2
#define MPU_AKSEL_OFFSET_Y      0.0f
#define MPU_AKSEL_OFFSET_Z      0.0f
#define MPU_AKSEL_SKALA_X       1.0f
#define MPU_AKSEL_SKALA_Y       1.0f
#define MPU_AKSEL_SKALA_Z       1.0f

// ---------------------- MPU_IMU (Mahony) -------------------
#define MPU_SAMPLE_HZ           100
#define MPU_I2C_HZ              100000
#define MPU_ACC_TOLERANSI       1.5f        // m/s^2 selisih dari gravitasi
#define MPU_LAJU_MAX            180.0f      // deg/s batas koreksi accel
#define MPU_ACC_TAHAN_S         0.2f        // detik syarat layak bertahan
#define MPU_KP_DIAM             2.0f        // gain Mahony saat diam
#define MPU_KP                  0.8f        // gain Mahony saat bergerak


#endif

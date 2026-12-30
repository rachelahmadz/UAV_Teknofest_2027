// program buatan andreee

// =====================================================================
//  PETA FILE
//  config.h          -> semua define / parameter (tukar di sini)
//  types.h           -> typedef enum & struct
//  variables.h/.cpp  -> variabel global & object
//  sensor.h/.cpp     -> baca MPU/IMU, BMP, timer, fusion ketinggian
//  filter.h/.cpp     -> moving average, kalman, EKF
//  kalibrasi.h/.cpp  -> kalibrasi 10 detik & sudut pasang IMU
//  flight_state.h/.cpp -> state penerbangan & "key" PID
//  control.h/.cpp    -> PID quaternion & flap
//  dashboard.h/.cpp  -> serial, perintah, LED
// =====================================================================

// Inisialisasi Library
#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_BMP280.h>

#include "config.h"
#include "types.h"
#include "variables.h"
#include "sensor.h"
#include "kalibrasi.h"
#include "flight_state.h"
#include "control.h"
#include "dashboard.h"
#include "flight_log.h"

void setup() {
    // Inisialisasi Peripheral
    Serial.begin(SERIAL_BAUD);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(MPU_I2C_HZ);
    Wire.setTimeOut(100);

    // Inisialisasi Pin & Servo
    pinMode(Pin_LED_BNO, OUTPUT);
    Servo_kiri.attach(Pin_Servo_Kiri);
    Servo_kanan.attach(Pin_servo_Kanan);
    Servo_kiri.write(SERVO_KIRI_NETRAL);
    Servo_kanan.write(SERVO_KANAN_NETRAL);

    set_Mounting(MOUNT_ROLL_DEG, MOUNT_PITCH_DEG, MOUNT_YAW_DEG);

    // Cek BMP280 (0x76)
    if (!bmp.begin(BMP_ALAMAT)) {
        Serial.println("BMP280 ERROR!");
        BMP_Status = BMP_ERROR;
    } else {
        bmp.setSampling(
            Adafruit_BMP280::MODE_NORMAL,
            BMP_SAMPLING_SUHU,
            BMP_SAMPLING_TEKANAN,
            BMP_FILTER,
            BMP_STANDBY
        );
        BMP_Status = BMP_READY;
        Serial.println("BMP280 READY");
    }

    // Cek MPU clone (0x68) via MPU_IMU
    bool mpu_ok = mpu.begin();
    BNO_Flag = mpu_ok ? BNO_READY : BNO_ERROR;
    Serial.printf("MPU_BEGIN=%d BNO_Flag=%d\n", mpu_ok, BNO_Flag);

    delay(1000);            // tunggu sensor stabil
    Kalibrasi_BNO();        // 10 detik
    Init_Sensor_Timer();    // tetap jalan walaupun salah satu sensor error

    // Drop test: mulai langsung ASCENT dengan timestamp valid
    if (state_sekarang == ASCENT) {
        Waktu_Launch = millis();
        Ketinggian_Max = Ketinggian;
        if (BNO_Flag == BNO_READY) {
            set_Heading_Ref();
        }
    }

    init_Flight_Log();
    set_Logging_Aktif(true);
}

void loop() {
    update_LED_BNO();
    baca_Perintah_Serial();
    loop_Web_Log();

    if (Sensor_Update) {                // 100 Hz dari timer
        Sensor_Update = false;

        static unsigned long waktu_lalu = micros();
        unsigned long sekarang = micros();
        float dt = constrain((sekarang - waktu_lalu) * 1e-6f, 0.001f, 0.05f);
        waktu_lalu = sekarang;

        read_Accelerometer();           // 1. data mentah MPU
        read_BNO();                     // 2. filter + Mahony quaternion UAV
        update_Ketinggian(dt);          // 3. EKF BMP + IMU
        update_State();                 // 4. state penerbangan
        update_Key_PID();               // 5. PID 0 atau PID 1
        update_Kontrol(dt);             // 6. gerakkan flap
        update_Flight_Log();            // 7. catat log
    }

    update_Dashboard();
}

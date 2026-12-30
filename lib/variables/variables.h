// =====================================================================
//  variables.h  -  daftar variabel global (isinya di variables.cpp)
// =====================================================================
#ifndef VARIABLES_H
#define VARIABLES_H

// Inisialisasi Library
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <ESP32Servo.h>
#include <Adafruit_BMP280.h>
#include "config.h"
#include "types.h"
#include "mpu_imu.h"

// object
extern Adafruit_BMP280 bmp;
extern Adafruit_BNO055 bno;
extern MPU_IMU mpu;
extern Servo Servo_kiri;
extern Servo Servo_kanan;

// state & flag
extern FlightState state_sekarang;
extern BNO_FlagType BNO_Flag;
extern BMP_Flag BMP_Status;

// Variabel pembacaan
extern float BMP_Temperature;
extern float BMP_Pressure;
// Variabel Accelerometer
extern float Accel_X;
extern float Accel_Y;
extern float Accel_Z;

// hasil olahan BNO
extern bool BNO_Data_Valid;
extern uint8_t BNO_Gagal;
extern imu::Quaternion Quat_BNO;        // sensor -> dunia
extern imu::Quaternion Quat_Mount;      // badan UAV -> sensor
extern imu::Quaternion Quat_UAV;        // badan UAV -> dunia
extern imu::Vector<3> Accel_Filter;     // sumbu sensor
extern float Accel_Dinamis;
extern float Gyro_Roll, Gyro_Pitch, Gyro_Yaw;   // deg/s, sumbu UAV
extern float Roll_UAV, Pitch_UAV, Yaw_UAV;      // derajat, untuk dashboard

// filter
extern MovingAverage_t MA_Gyro[3], MA_Accel[3];
extern Kalman1D_t KF_Gyro[3], KF_Accel[3];
extern EKF_t EKF;

// hasil kalibrasi
extern float Gravitasi_Ref;
extern imu::Vector<3> Gyro_Offset;
extern float Tekanan_Ground;
extern float BMP_Noise_R;

// ketinggian
extern float Ketinggian;
extern float Kecepatan_Vertikal;
extern float Ketinggian_Max;
extern unsigned long Waktu_BMP;

// penerbangan & kontrol
extern bool Key_PID1;
extern unsigned long Waktu_Launch;
extern unsigned long Mulai_Launch, Mulai_Key, Mulai_Apogee, Mulai_Landed;
extern imu::Vector<3> Heading_Ref;
extern bool Heading_Siap;
extern PID_t PID_Roll[2], PID_Pitch[2];
extern float Error_Roll, Error_Pitch;
extern float Flap_Kiri, Flap_Kanan;

// Timer
extern hw_timer_t *SensorTimer;
extern volatile bool Sensor_Update;

#endif

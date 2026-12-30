// =====================================================================
//  variables.cpp  -  VARIABLE
// =====================================================================
#include "variables.h"
#include "mpu_imu.h"
//object
Adafruit_BMP280 bmp;
Adafruit_BNO055 bno = Adafruit_BNO055(BNO_SENSOR_ID, BNO_ALAMAT);
Servo Servo_kiri;
Servo Servo_kanan;

// state & flag
FlightState state_sekarang = ASCENT; // ASCENT karena kita nggk test pake roket tapi langsung di jatuhin vertikal
BNO_FlagType BNO_Flag = BNO_ERROR;
BMP_Flag BMP_Status = BMP_ERROR;

// Variabel pembacaan
float BMP_Temperature = 0.0;
float BMP_Pressure = 0.0;
// Variabel Accelerometer
float Accel_X = 0.0f;
float Accel_Y = 0.0f;
float Accel_Z = 0.0f;

// hasil olahan BNO
bool BNO_Data_Valid = false;
uint8_t BNO_Gagal = 0;
imu::Quaternion Quat_BNO;
imu::Quaternion Quat_Mount;
imu::Quaternion Quat_UAV;
imu::Vector<3> Accel_Filter;
float Accel_Dinamis = 0.0f;
float Gyro_Roll = 0.0f, Gyro_Pitch = 0.0f, Gyro_Yaw = 0.0f;
float Roll_UAV = 0.0f, Pitch_UAV = 0.0f, Yaw_UAV = 0.0f;

// filter
MovingAverage_t MA_Gyro[3] = {}, MA_Accel[3] = {};
Kalman1D_t KF_Gyro[3] = {}, KF_Accel[3] = {};
EKF_t EKF = {};

// hasil kalibrasi
float Gravitasi_Ref = GRAVITASI;
imu::Vector<3> Gyro_Offset;
float Tekanan_Ground = 101325.0f;
float BMP_Noise_R = EKF_R_MIN_PA2;

// ketinggian
float Ketinggian = 0.0f;
float Kecepatan_Vertikal = 0.0f;
float Ketinggian_Max = 0.0f;
unsigned long Waktu_BMP = 0;

// penerbangan & kontrol
bool Key_PID1 = false;
unsigned long Waktu_Launch = 0;
unsigned long Mulai_Launch = 0, Mulai_Key = 0, Mulai_Apogee = 0, Mulai_Landed = 0;
imu::Vector<3> Heading_Ref;
bool Heading_Siap = false;

// urutan isi : { Kp, Ki, Kd, integral }   [0] = PID 0, [1] = PID 1
PID_t PID_Roll[2] = {
    { PID0_ROLL_KP, PID0_ROLL_KI, PID0_ROLL_KD, 0.0f },
    { PID1_ROLL_KP, PID1_ROLL_KI, PID1_ROLL_KD, 0.0f }
};
PID_t PID_Pitch[2] = {
    { PID0_PITCH_KP, PID0_PITCH_KI, PID0_PITCH_KD, 0.0f },
    { PID1_PITCH_KP, PID1_PITCH_KI, PID1_PITCH_KD, 0.0f }
};
float Error_Roll = 0.0f, Error_Pitch = 0.0f;
float Flap_Kiri = 0.0f, Flap_Kanan = 0.0f;

// Timer
hw_timer_t *SensorTimer = NULL;
volatile bool Sensor_Update = false;

MPU_IMU mpu(MPU_ALAMAT);


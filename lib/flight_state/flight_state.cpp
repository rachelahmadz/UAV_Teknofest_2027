// =====================================================================
//  flight_state.cpp
//  PRE_LAUNCH -> ASCENT -> APOGEE -> DESCENT -> LANDED
// =====================================================================
#include "flight_state.h"
#include "control.h"
#include "filter.h"




// true kalau syarat terpenuhi TERUS-MENERUS selama "lama" ms (anti salah deteksi)
static bool tahan(bool syarat, unsigned long &mulai, unsigned long lama) {
    if (!syarat) {
        mulai = 0;
        return false;
    }
    if (mulai == 0) mulai = millis();
    return millis() - mulai >= lama;
}

void update_State() {
    switch (state_sekarang) {
        case PRE_LAUNCH:
            if (tahan(BNO_Data_Valid && Accel_Dinamis > LAUNCH_ACCEL, Mulai_Launch, LAUNCH_TAHAN_MS)) {
                state_sekarang = ASCENT;
                Waktu_Launch = millis();
                Ketinggian_Max = Ketinggian;
                set_Heading_Ref();
            }
            break;

        case ASCENT: {
            Ketinggian_Max = max(Ketinggian_Max, Ketinggian);
            unsigned long lama = millis() - Waktu_Launch;
            bool turun = BMP_Status == BMP_READY
                         && lama > APOGEE_MIN_MS
                         && (Ketinggian_Max - Ketinggian) > APOGEE_TURUN_M
                         && Kecepatan_Vertikal < 0;
            if (tahan(turun, Mulai_Apogee, APOGEE_TAHAN_MS) || lama > APOGEE_TIMEOUT_MS) {
                state_sekarang = APOGEE;
            }
            break;
        }

        case APOGEE:                    // cuma sesaat, langsung turun
            state_sekarang = DESCENT;
            break;

        case DESCENT: {
            float gyro = sqrtf(Gyro_Roll * Gyro_Roll + Gyro_Pitch * Gyro_Pitch + Gyro_Yaw * Gyro_Yaw);
            bool diam = BNO_Data_Valid
                        && fabsf(Kecepatan_Vertikal) < LANDED_VZ_MAX
                        && Accel_Dinamis < LANDED_ACCEL_MAX
                        && gyro < LANDED_GYRO_MAX;
            if (tahan(diam, Mulai_Landed, LANDED_TAHAN_MS)) state_sekarang = LANDED;
            break;
        }

        case LANDED:
            break;
    }
}

// transisi PID 0 -> PID 1. "key" : cukup SEKALI ketemu percepatannya,
// setelah itu terkunci di PID 1 (tidak bisa balik sampai di-reset).
void update_Key_PID() {
    if (Key_PID1) return;

#if KEY_HARUS_APOGEE
    bool boleh = (state_sekarang == APOGEE || state_sekarang == DESCENT);
#else
    bool boleh = (state_sekarang != PRE_LAUNCH && state_sekarang != LANDED);
#endif

    if (tahan(boleh && BNO_Data_Valid && Accel_Dinamis > KEY_ACCEL, Mulai_Key, KEY_TAHAN_MS)) {
        Key_PID1 = true;
    }
}

void reset_Penerbangan() {
 state_sekarang = ASCENT;   // drop test mode; ganti ke PRE_LAUNCH kalau pakai roket
    Key_PID1 = false;
    Mulai_Launch = Mulai_Key = Mulai_Apogee = Mulai_Landed = 0;
    Heading_Siap = false;
    if (BMP_Status == BMP_READY && BMP_Pressure > 30000) Tekanan_Ground = BMP_Pressure;
    EKF_Reset(&EKF);
    Ketinggian = Kecepatan_Vertikal = Ketinggian_Max = 0.0f;
    reset_PID();
}

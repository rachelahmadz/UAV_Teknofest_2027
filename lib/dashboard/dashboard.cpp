// =====================================================================
//  dashboard.cpp
// =====================================================================
#include "dashboard.h"
#include "kalibrasi.h"
#include "flight_state.h"

static const char *nama_State[] = { "PRE_LAUNCH", "ASCENT", "APOGEE", "DESCENT", "LANDED" };

void update_Dashboard() {
    static unsigned long terakhir = 0;
    if (millis() - terakhir < DASHBOARD_PERIODE_MS) return;
    terakhir = millis();

    uint8_t sys = 0, gyro = 0, accel = 0, mag = 0;
    if (BNO_Data_Valid) bno.getCalibration(&sys, &gyro, &accel, &mag);

    Serial.printf("%s PID%d BNO:%d BMP:%d CAL:%d%d%d%d | RPY %.1f %.1f %.1f | Q %.3f %.3f %.3f %.3f",
                  nama_State[state_sekarang], Key_PID1 ? 1 : 0,
                  BNO_Data_Valid, BMP_Status == BMP_READY, sys, gyro, accel, mag,
                  Roll_UAV, Pitch_UAV, Yaw_UAV,
                  Quat_UAV.w(), Quat_UAV.x(), Quat_UAV.y(), Quat_UAV.z());
    Serial.printf(" | P %.1f T %.1f ALT %.2f VZ %.2f | ACC %.2f | ERR %.1f %.1f | FLAP %.1f %.1f\n",
                  BMP_Pressure, BMP_Temperature, Ketinggian, Kecepatan_Vertikal,
                  Accel_Dinamis, Error_Roll, Error_Pitch, Flap_Kiri, Flap_Kanan);
}

// State BNO -> LED toggle
void update_LED_BNO() {
    static unsigned long terakhir = 0;
    static bool nyala = false;
    unsigned long periode = BNO_Data_Valid ? LED_PERIODE_READY_MS : LED_PERIODE_ERROR_MS;
    if (millis() - terakhir >= periode) {
        terakhir = millis();
        nyala = !nyala;
        digitalWrite(Pin_LED_BNO, nyala);
    }
}

// r = reset state | c = kalibrasi ulang | m = kalibrasi sudut pasang BNO
void baca_Perintah_Serial() {
    if (!Serial.available()) return;
    char c = Serial.read();
    bool di_darat = (state_sekarang == PRE_LAUNCH || state_sekarang == LANDED);

    if (c == 'r') {
        reset_Penerbangan();
        Serial.println("RESET");
    } else if (c == 'c' && di_darat) {
        Kalibrasi_BNO();
        reset_Penerbangan();
    } else if (c == 'm' && di_darat) {
        Kalibrasi_Mounting();
        reset_Penerbangan();
    }
}

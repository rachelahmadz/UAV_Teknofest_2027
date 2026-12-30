// =====================================================================
//  control.cpp
//  Target sikap dibuat sebagai quaternion -> aman dari gimbal lock
//  (penting karena PID 0 bekerja tepat di +-90 derajat).
// =====================================================================
#include "control.h"

// Arah horizontal "depan" dihitung dari sumbu sayap,
// jadi tetap terdefinisi walau hidung lurus ke atas / bawah.
static bool arah_Dari_Sayap(imu::Vector<3> &arah) {
    imu::Vector<3> kiri = Quat_UAV.rotateVector(imu::Vector<3>(0, 1, 0));
    imu::Vector<3> h(kiri.y(), -kiri.x(), 0);
    if (h.magnitude() < 0.2) return false;      // sayap hampir tegak
    h.normalize();
    arah = h;
    return true;
}

// Kunci posisi roll saat ini (dipakai PID 0 untuk anti roll)
void set_Heading_Ref() {
    if (BNO_Data_Valid && arah_Dari_Sayap(Heading_Ref)) Heading_Siap = true;
}

void reset_PID() {
    for (int i = 0; i < 2; i++) {
        PID_Roll[i].integral = 0.0f;
        PID_Pitch[i].integral = 0.0f;
    }
}

static void hitung_Error(PID_Mode mode) {
    static imu::Vector<3> arah_glide(1, 0, 0);
    imu::Vector<3> arah;
    float sudut;

    if (mode == PID_0) {
        arah = Heading_Ref;             // roll ditahan di posisi awal
        sudut = radians(PID0_PITCH_DEG);
    } else {
        // glide : sayap rata, arah ikut hidung (yaw tidak dikontrol)
        imu::Vector<3> hidung = Quat_UAV.rotateVector(imu::Vector<3>(1, 0, 0));
        if (fabs(hidung.z()) < 0.7) {
            arah_glide = imu::Vector<3>(hidung.x(), hidung.y(), 0);
            arah_glide.normalize();
        } else {
            arah_Dari_Sayap(arah_glide);
        }
        arah = arah_glide;
        sudut = radians(PID1_PITCH_DEG);
    }

    // sumbu UAV yang diinginkan (dalam koordinat dunia)
    imu::Vector<3> tx(cos(sudut) * arah.x(), cos(sudut) * arah.y(), sin(sudut));
    imu::Vector<3> ty(-arah.y(), arah.x(), 0);
    imu::Vector<3> tz = tx.cross(ty);

    imu::Matrix<3> m;
    for (int i = 0; i < 3; i++) {
        m.cell(i, 0) = tx[i];
        m.cell(i, 1) = ty[i];
        m.cell(i, 2) = tz[i];
    }
    imu::Quaternion target;
    target.fromMatrix(m);

    // error = putaran dari sikap sekarang ke target (sumbu UAV)
    imu::Quaternion e = Quat_UAV.conjugate() * target;
    if (e.w() < 0) e = e * -1.0;        // ambil jalur terpendek
    imu::Vector<3> v(e.x(), e.y(), e.z());
    double n = v.magnitude();
    double skala = (n > 1e-6) ? degrees(2.0 * atan2(n, e.w())) / n : 0.0;

    Error_Roll  =  v.x() * skala;       // + = perlu roll kanan
    Error_Pitch = -v.y() * skala;       // + = perlu hidung naik
}

static float hitung_PID(PID_t *pid, float error, float rate, float dt, bool pakai_I) {
    if (pakai_I) {
        pid->integral = constrain(pid->integral + pid->Ki * error * dt, -PID_I_MAX, PID_I_MAX);
    }
    return pid->Kp * error + pid->integral - pid->Kd * rate;
}

// + = trailing edge flap NAIK
static void tulis_Flap(float kiri, float kanan) {
    Flap_Kiri  = constrain(kiri,  -FLAP_MAX_DEG, FLAP_MAX_DEG);
    Flap_Kanan = constrain(kanan, -FLAP_MAX_DEG, FLAP_MAX_DEG);
    Servo_kiri.write(lroundf(SERVO_KIRI_NETRAL + SERVO_KIRI_ARAH * Flap_Kiri));
    Servo_kanan.write(lroundf(SERVO_KANAN_NETRAL + SERVO_KANAN_ARAH * Flap_Kanan));
}

void update_Kontrol(float dt) {
    static PID_Mode mode_lalu = PID_0;
    PID_Mode mode = Key_PID1 ? PID_1 : PID_0;

    if (!Heading_Siap) set_Heading_Ref();

    // failsafe : BNO mati atau sudah mendarat -> flap netral
    if (!BNO_Data_Valid || !Heading_Siap || state_sekarang == LANDED) {
        reset_PID();
        tulis_Flap(0, 0);
        return;
    }

    if (mode != mode_lalu) {
        reset_PID();
        mode_lalu = mode;
    }

    hitung_Error(mode);

    // di PRE_LAUNCH flap tetap bergerak (buat cek), tapi integral tidak ditumpuk
    bool pakai_I = (state_sekarang != PRE_LAUNCH);
    float roll  = hitung_PID(&PID_Roll[mode],  Error_Roll,  Gyro_Roll,  dt, pakai_I);
    float pitch = hitung_PID(&PID_Pitch[mode], Error_Pitch, Gyro_Pitch, dt, pakai_I);

    // mixer elevon : pitch = searah, roll = berlawanan
    tulis_Flap(pitch - roll, pitch + roll);
}

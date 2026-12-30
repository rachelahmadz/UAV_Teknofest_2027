// =====================================================================
//  filter.cpp
// =====================================================================
#include "filter.h"

float Moving_Average(MovingAverage_t *ma, float nilai) {
    if (ma->isi == MA_JUMLAH) ma->total -= ma->buffer[ma->index];
    else ma->isi++;
    ma->buffer[ma->index] = nilai;
    ma->total += nilai;
    ma->index = (ma->index + 1) % MA_JUMLAH;
    return ma->total / ma->isi;
}

float Kalman_1D(Kalman1D_t *kf, float ukur, float Q, float R) {
    if (!kf->siap) {            // data pertama langsung dipakai
        kf->x = ukur;
        kf->P = R;
        kf->siap = true;
        return ukur;
    }
    kf->P += Q;
    float K = kf->P / (kf->P + R);
    kf->x += K * (ukur - kf->x);
    kf->P *= (1.0f - K);
    return kf->x;
}

// ---------------- Extended Kalman Filter ----------------
// state  : [ketinggian, kecepatan vertikal]
// input  : akselerasi vertikal dari BNO   (sensor fusion)
// ukuran : tekanan udara BMP  (hubungannya ke ketinggian TIDAK linear)

void EKF_Reset(EKF_t *e) {
    e->h = 0.0f;
    e->v = 0.0f;
    e->P00 = 1.0f;
    e->P01 = 0.0f;
    e->P11 = 1.0f;
}

void EKF_Predict(EKF_t *e, float a, float dt) {
    e->h += e->v * dt + 0.5f * a * dt * dt;
    e->v += a * dt;

    float P00 = e->P00 + dt * (2.0f * e->P01 + dt * e->P11) + EKF_Q_ACCEL * dt * dt * dt / 3.0f;
    float P01 = e->P01 + dt * e->P11 + EKF_Q_ACCEL * dt * dt / 2.0f;
    float P11 = e->P11 + EKF_Q_ACCEL * dt;
    e->P00 = P00;
    e->P01 = P01;
    e->P11 = P11;
}

void EKF_Update(EKF_t *e, float tekanan, float tekanan_ground, float R) {
    float dasar = 1.0f - e->h / 44330.0f;
    // model pengukuran h(x) : tekanan yang "seharusnya" di ketinggian ini
    float tekanan_prediksi = tekanan_ground * powf(dasar, 5.255f);
    // Jacobian H = dTekanan/dKetinggian (bagian "Extended" nya)
    float H = -tekanan_ground * 5.255f / 44330.0f * powf(dasar, 4.255f);

    float S = H * e->P00 * H + R;
    float K0 = e->P00 * H / S;
    float K1 = e->P01 * H / S;
    float y = tekanan - tekanan_prediksi;

    e->h += K0 * y;
    e->v += K1 * y;

    float P00 = (1.0f - K0 * H) * e->P00;
    float P01 = (1.0f - K0 * H) * e->P01;
    float P11 = e->P11 - K1 * H * e->P01;
    e->P00 = P00;
    e->P01 = P01;
    e->P11 = P11;
}

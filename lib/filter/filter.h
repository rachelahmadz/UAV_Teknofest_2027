// =====================================================================
//  filter.h  -  Moving Average, Kalman 1D, Extended Kalman Filter
// =====================================================================
#ifndef FILTER_H
#define FILTER_H

#include "types.h"

float Moving_Average(MovingAverage_t *ma, float nilai);
float Kalman_1D(Kalman1D_t *kf, float ukur, float Q, float R);

void EKF_Reset(EKF_t *e);
void EKF_Predict(EKF_t *e, float accel, float dt);
void EKF_Update(EKF_t *e, float tekanan, float tekanan_ground, float R);

#endif

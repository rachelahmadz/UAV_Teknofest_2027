// =====================================================================
//  types.h  -  TYPEDEF (enum & struct)
// =====================================================================
#ifndef TYPES_H
#define TYPES_H

#include <Arduino.h>
#include "config.h"

// State penerbangan dan State Sensor 
typedef enum {
    PRE_LAUNCH,
    ASCENT,
    APOGEE,
    DESCENT,
    LANDED
} FlightState;

// (nama tipe dibedakan dari nama variabel BNO_Flag, kalau sama tidak bisa compile)
typedef enum {
    BNO_ERROR,
    BNO_READY,
} BNO_FlagType;

typedef enum {
    BMP_ERROR,
    BMP_READY
} BMP_Flag;

typedef enum {
    PID_0 = 0,      // tahan vertikal
    PID_1 = 1       // glide
} PID_Mode;

typedef struct {
    float Kp, Ki, Kd;
    float integral;
} PID_t;

typedef struct {
    float buffer[MA_JUMLAH];
    float total;
    uint8_t index;
    uint8_t isi;
} MovingAverage_t;

typedef struct {
    float x;        // nilai hasil filter
    float P;        // ketidakpastian
    bool siap;
} Kalman1D_t;

typedef struct {
    float h;                // ketinggian (m)
    float v;                // kecepatan vertikal (m/s)
    float P00, P01, P11;    // kovarians (simetris)
} EKF_t;

#endif

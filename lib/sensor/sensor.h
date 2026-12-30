// =====================================================================
//  sensor.h  -  baca BNO, BMP, dan timer sensor
// =====================================================================
#ifndef SENSOR_H
#define SENSOR_H

#include "variables.h"

void read_BNO();
void read_BMP();
void read_Accelerometer();
void update_Ketinggian(float dt);
void set_Mounting(float roll_deg, float pitch_deg, float yaw_deg);
void Init_Sensor_Timer();
void IRAM_ATTR Sensor_ISR();

#endif

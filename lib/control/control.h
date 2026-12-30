// =====================================================================
//  control.h  -  PID quaternion dan flap
// =====================================================================
#ifndef CONTROL_H
#define CONTROL_H

#include "variables.h"

void set_Heading_Ref();
void reset_PID();
void update_Kontrol(float dt);

#endif

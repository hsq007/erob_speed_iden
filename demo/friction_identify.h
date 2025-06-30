#ifndef __FRICTION_IDENTIFY_H__
#define __FRICTION_IDENTIFY_H__

#include "yzdn_math.h"

void Friction_Identify_init(void);
void Friction_Identify_step(float dt, float spd_fbk, float current_fbk, float angle_det);
float Fric_compensate_step(float spd_fbk);
float Friction_Identify_get_spd_ref(void);
float Friction_Identify_get_current_max(void);
float Friction_Identify_get_current_min(void);

#endif


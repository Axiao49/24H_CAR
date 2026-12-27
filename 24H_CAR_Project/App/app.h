#ifndef APP_APP_H
#define APP_APP_H

#include "main.h"
#include "pid.h"

void control_speed(speed_pi_t *pi, float target_speed);
void run_speed_task(float target_speed);

#endif

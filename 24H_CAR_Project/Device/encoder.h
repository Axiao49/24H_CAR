#ifndef DEVICE_ENCODER_H
#define DEVICE_ENCODER_H

#include "main.h"

void update_encoder_data(void);
void clear_encoder_data(void);
float get_encoder_speed(int motor);
float get_encoder_distance(int motor);
void test_encoder(void);

#endif

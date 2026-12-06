#pragma once

#ifdef HARDWARE_BRINGUP_TEST

#include <stdint.h>

extern volatile char g_bringup_live[256];
extern volatile char g_bringup_motor_log[512];

void bringup_test_init();
void bringup_test_loop();

#endif

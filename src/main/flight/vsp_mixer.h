/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "flight/vsp_config.h"

typedef struct {
    float surge;
    float sway;
} vspVector_t;

float vspMix(const vspConfig_t *config, float surge, float sway, float yaw, vspVector_t vector[2]);
float vspGetAllocationScale(void);
int16_t vspServoPulse(unsigned channel, float value, bool reversed);
bool vspPilotHasControl(void);
void vspMixServos(void);

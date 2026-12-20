/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include "common/time.h"
#include "config/parameter_group.h"

typedef struct {
    uint16_t maxSpeed;
    uint8_t maxThrottle;
    uint8_t headingFullError;
} vspNavConfig_t;

PG_DECLARE(vspNavConfig_t, vspNavConfig);

bool vspNavigationRequested(void);
const char *vspNavigationStatus(void);
void vspNavigationUpdate(timeUs_t now);

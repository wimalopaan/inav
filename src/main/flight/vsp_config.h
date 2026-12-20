/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "config/parameter_group.h"

#define VSP_MAX_OFFSET_MM 16000
#define VSP_MIN_OFFSET_MM (-VSP_MAX_OFFSET_MM)
#define VSP_MIN_SPACING_MM 2
#define VSP_MAX_SPACING_MM (2 * VSP_MAX_OFFSET_MM)
#define VSP_MAX_ANGLE_DEG 180
#define VSP_MIN_ANGLE_DEG (-VSP_MAX_ANGLE_DEG)
#define VSP_MAX_SERVO_CHANNEL (MAX_SUPPORTED_SERVOS - 1)
#define VSP_MIN_RING_LIMIT 1
#define VSP_MAX_RING_LIMIT 100
#define VSP_MOTOR_COUNT 2

typedef enum {
    VSP_DRIVE_STANDARD,
    VSP_DRIVE_TWIN,
} vspDriveProfile_e;

typedef enum {
    VSP_LAYOUT_TRANSVERSE,
    VSP_LAYOUT_LONGITUDINAL,
} vspLayout_e;

typedef struct {
    int16_t xMm;
    int16_t yMm;
    int16_t angleDeg;
    uint8_t surgeServo;
    uint8_t swayServo;
    uint8_t surgeReversed;
    uint8_t swayReversed;
    uint8_t ringLimit;
} vspUnitConfig_t;

typedef struct {
    uint8_t driveProfile;
    vspUnitConfig_t unit[2];
} vspConfig_t;

PG_DECLARE(vspConfig_t, vspConfig);

bool vspApplyPreset(vspLayout_e layout, unsigned spacingMm);
const char *vspConfigError(void);
void vspInit(void);
const vspConfig_t *vspActiveConfig(void);
bool vspConfigRequiresReboot(void);

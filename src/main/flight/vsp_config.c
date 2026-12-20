/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "platform.h"

#include "common/utils.h"
#include "config/parameter_group_ids.h"
#include "fc/config.h"
#include "flight/mixer_profile.h"
#include "flight/vsp_config.h"

PG_REGISTER_WITH_RESET_TEMPLATE(vspConfig_t, vspConfig, PG_VSP_CONFIG, 0);

PG_RESET_TEMPLATE(vspConfig_t, vspConfig,
    .driveProfile = VSP_DRIVE_STANDARD,
    .unit = {
        { .yMm = -50, .surgeServo = 0, .swayServo = 1, .ringLimit = VSP_MAX_RING_LIMIT },
        { .yMm =  50, .surgeServo = 2, .swayServo = 3, .ringLimit = VSP_MAX_RING_LIMIT },
    },
);

bool vspApplyPreset(vspLayout_e layout, unsigned spacingMm)
{
    if ((layout != VSP_LAYOUT_TRANSVERSE && layout != VSP_LAYOUT_LONGITUDINAL) ||
        spacingMm < VSP_MIN_SPACING_MM || spacingMm > VSP_MAX_SPACING_MM) {
        return false;
    }

    vspUnitConfig_t *unit = vspConfigMutable()->unit;
    const int16_t half = spacingMm / 2;
    const int16_t rest = spacingMm - half;

    unit[0].xMm = layout == VSP_LAYOUT_LONGITUDINAL ? half : 0;
    unit[1].xMm = layout == VSP_LAYOUT_LONGITUDINAL ? -rest : 0;
    unit[0].yMm = layout == VSP_LAYOUT_TRANSVERSE ? -half : 0;
    unit[1].yMm = layout == VSP_LAYOUT_TRANSVERSE ? rest : 0;
    return true;
}

const char *vspConfigError(void)
{
    const vspConfig_t *config = vspConfig();
    const vspUnitConfig_t *unit = config->unit;
    for (unsigned i = 0; i < ARRAYLEN(config->unit); i++) {
        if (unit[i].ringLimit < VSP_MIN_RING_LIMIT || unit[i].ringLimit > VSP_MAX_RING_LIMIT) {
            return "VSP ring limit must be 1 to 100 percent";
        }
    }

    if (config->driveProfile == VSP_DRIVE_STANDARD) {
        return NULL;
    }
    if (config->driveProfile != VSP_DRIVE_TWIN) {
        return "Unknown VSP drive profile";
    }
    if (mixerConfig()->platformType != PLATFORM_BOAT) {
        return "Twin VSP requires platform_type = BOAT";
    }

    if (unit[0].xMm == unit[1].xMm && unit[0].yMm == unit[1].yMm) {
        return "VSP positions must differ";
    }

    uint32_t usedServos = 0;
    for (unsigned i = 0; i < ARRAYLEN(config->unit); i++) {
        const uint8_t channels[] = { unit[i].surgeServo, unit[i].swayServo };
        for (unsigned axis = 0; axis < ARRAYLEN(channels); axis++) {
            const unsigned channel = channels[axis];
            if (channel >= MAX_SUPPORTED_SERVOS) {
                return "VSP servo channel out of range";
            }
            if (usedServos & (1U << channel)) {
                return "VSP servo channels must be distinct";
            }
            usedServos |= 1U << channel;

            const servoParam_t *servo = servoParams(channel);
            if (servo->min < SERVO_OUTPUT_MIN || servo->min >= servo->middle ||
                servo->middle >= servo->max || servo->max > SERVO_OUTPUT_MAX) {
                return "VSP servo requires min < middle < max within pulse limits";
            }
        }
    }

    return NULL;
}

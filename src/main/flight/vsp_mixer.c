/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>

#include "platform.h"

#include "common/axis.h"
#include "common/maths.h"
#include "fc/config.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/failsafe.h"
#include "flight/servos.h"
#include "flight/vsp_mixer.h"
#include "rx/rx.h"

static float allocationScale = 1.0f;

float vspGetAllocationScale(void)
{
    return allocationScale;
}

float vspMix(const vspConfig_t *config, float surge, float sway, float yaw, vspVector_t vector[2])
{
    const vspUnitConfig_t *unit = config->unit;
    const float dx = unit[0].xMm - unit[1].xMm;
    const float dy = unit[0].yMm - unit[1].yMm;
    const float distance = sqrtf(dx * dx + dy * dy);
    vector[0] = vector[1] = (vspVector_t){0};
    if (distance == 0 || unit[0].ringLimit == 0 || unit[1].ringLimit == 0) {
        return 0.0f;
    }

    // Correct the yaw moment of the shared thrust with an equal and opposite force pair.
    const float torqueAtMidpoint = (unit[0].xMm + unit[1].xMm) * sway -
        (unit[0].yMm + unit[1].yMm) * surge;
    const float difference = yaw - torqueAtMidpoint / distance;
    const float correctionX = -dy / distance * difference;
    const float correctionY = dx / distance * difference;
    const vspVector_t body[] = {
        { surge + correctionX, sway + correctionY },
        { surge - correctionX, sway - correctionY },
    };

    float scale = 1.0f;
    for (unsigned i = 0; i < 2; i++) {
        const float magnitude = sqrtf(sq(body[i].surge) + sq(body[i].sway));
        const float limit = unit[i].ringLimit * 0.01f;
        if (magnitude > limit) {
            scale = MIN(scale, limit / magnitude);
        }
    }

    for (unsigned i = 0; i < 2; i++) {
        const float angle = degreesToRadians(unit[i].angleDeg);
        const float cosAngle = cos_approx(angle);
        const float sinAngle = sin_approx(angle);
        vector[i].surge = scale * (cosAngle * body[i].surge + sinAngle * body[i].sway);
        vector[i].sway = scale * (cosAngle * body[i].sway - sinAngle * body[i].surge);
    }
    return scale;
}

int16_t vspServoPulse(unsigned channel, float value, bool reversed)
{
    const servoParam_t *param = servoParams(channel);
    const float deflection = constrainf(reversed ? -value : value, -1.0f, 1.0f);
    const int travel = deflection < 0 ? param->middle - param->min : param->max - param->middle;
    return param->middle + lrintf(deflection * travel);
}

bool vspPilotHasControl(void)
{
    static bool linkLostWhileArmed;
    if (!ARMING_FLAG(ARMED)) {
        linkLostWhileArmed = false;
        return false;
    }
    if (!rxIsReceivingSignal() || !failsafeIsReceivingRxData() || failsafeIsActive() ||
        FLIGHT_MODE(FAILSAFE_MODE) || IS_RC_MODE_ACTIVE(BOXFAILSAFE)) {
        linkLostWhileArmed = true;
    }
#ifdef USE_DEV_TOOLS
    if (systemConfig()->groundTestMode) {
        return false;
    }
#endif
    return !linkLostWhileArmed && !ARMING_FLAG(ARMING_DISABLED_INVALID_SETTING) &&
        !ARMING_FLAG(ARMING_DISABLED_PWM_OUTPUT_ERROR);
}

void vspMixServos(void)
{
    const vspConfig_t *config = vspActiveConfig();
    vspVector_t vector[2] = {0};
    allocationScale = 1.0f;
    if (vspPilotHasControl()) {
        allocationScale = vspMix(config, rcCommand[PITCH] / 500.0f, rcCommand[ROLL] / 500.0f,
            -rcCommand[YAW] / 500.0f, vector);
    }

    for (unsigned i = 0; i < 2; i++) {
        const vspUnitConfig_t *unit = &config->unit[i];
        if (unit->surgeServo < MAX_SUPPORTED_SERVOS) {
            servo[unit->surgeServo] = vspServoPulse(unit->surgeServo, vector[i].surge, unit->surgeReversed);
        }
        if (unit->swayServo < MAX_SUPPORTED_SERVOS) {
            servo[unit->swayServo] = vspServoPulse(unit->swayServo, vector[i].sway, unit->swayReversed);
        }
    }
}

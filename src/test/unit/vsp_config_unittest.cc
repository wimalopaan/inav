/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "config/feature.h"
#include "drivers/pwm_mapping.h"
#include "fc/config.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/mixer_profile.h"
#include "flight/vsp_mixer.h"

systemConfig_t systemConfig_System;
mixerProfile_t mixerProfiles_SystemArray[MAX_MIXER_PROFILE_COUNT];
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];
motorConfig_t motorConfig_System;
servoConfig_t servoConfig_System;
failsafeConfig_t failsafeConfig_System;
armingConfig_t armingConfig_System;
uint32_t armingFlags;
uint32_t flightModeFlags;
int16_t servo[MAX_SUPPORTED_SERVOS];
int16_t rcCommand[4];
extern const vspConfig_t pgResetTemplate_vspConfig;

static bool rxLink;
bool featureConfigured(uint32_t mask) { return mask == FEATURE_PWM_OUTPUT_ENABLE; }
bool rxIsReceivingSignal(void) { return rxLink; }
bool failsafeIsReceivingRxData(void) { return rxLink; }
bool failsafeIsActive(void) { return false; }
bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
}

class VspConfigTest : public testing::Test {
protected:
    void SetUp() override
    {
        *vspConfigMutable() = pgResetTemplate_vspConfig;
        mixerConfigMutable()->platformType = PLATFORM_BOAT;
        motorConfigMutable()->motorPwmProtocol = PWM_TYPE_STANDARD;
        servoConfigMutable()->servo_protocol = SERVO_TYPE_PWM;
        failsafeConfigMutable()->failsafe_procedure = FAILSAFE_PROCEDURE_DROP_IT;
        for (int i = 0; i < 4; i++) {
            *servoParamsMutable(i) = {1000, 2000, 1500, 100};
        }
    }
};

TEST_F(VspConfigTest, PresetsChangeOnlyPositionsAndPreserveOddSpacing)
{
    vspUnitConfig_t *unit = vspConfigMutable()->unit;
    unit[0].angleDeg = 90;
    unit[0].swayServo = 5;
    unit[0].swayReversed = 1;
    unit[0].ringLimit = 70;

    ASSERT_TRUE(vspApplyPreset(VSP_LAYOUT_LONGITUDINAL, 240));
    EXPECT_EQ(120, unit[0].xMm);
    EXPECT_EQ(-120, unit[1].xMm);
    EXPECT_EQ(0, unit[0].yMm);
    EXPECT_EQ(0, unit[1].yMm);

    ASSERT_TRUE(vspApplyPreset(VSP_LAYOUT_TRANSVERSE, 241));
    EXPECT_FALSE(vspApplyPreset(VSP_LAYOUT_LONGITUDINAL, VSP_MAX_SPACING_MM + 1));
    EXPECT_EQ(0, unit[0].xMm);
    EXPECT_EQ(0, unit[1].xMm);
    EXPECT_EQ(-120, unit[0].yMm);
    EXPECT_EQ(121, unit[1].yMm);
    EXPECT_EQ(90, unit[0].angleDeg);
    EXPECT_EQ(5, unit[0].swayServo);
    EXPECT_EQ(1, unit[0].swayReversed);
    EXPECT_EQ(70, unit[0].ringLimit);
}

TEST_F(VspConfigTest, TwinProfileRequiresDistinctPositionsAndCalibratedServoChannels)
{
    vspConfigMutable()->driveProfile = VSP_DRIVE_TWIN;
    ASSERT_EQ(nullptr, vspConfigError());

    vspUnitConfig_t &unit = vspConfigMutable()->unit[1];
    unit.yMm = vspConfig()->unit[0].yMm;
    EXPECT_NE(nullptr, vspConfigError());
    unit.yMm = 50;

    unit.surgeServo = vspConfig()->unit[0].surgeServo;
    EXPECT_NE(nullptr, vspConfigError());
    unit.surgeServo = 2;

    servoParamsMutable(2)->middle = servoParams(2)->min;
    EXPECT_NE(nullptr, vspConfigError());
}

TEST_F(VspConfigTest, OnlyTwinRequiresBoatButEvenInactiveRingLimitsMustBeValid)
{
    mixerConfigMutable()->platformType = PLATFORM_MULTIROTOR;
    EXPECT_EQ(nullptr, vspConfigError());
    vspConfigMutable()->driveProfile = VSP_DRIVE_TWIN;
    EXPECT_NE(nullptr, vspConfigError());

    vspConfigMutable()->driveProfile = VSP_DRIVE_STANDARD;
    vspConfigMutable()->unit[1].ringLimit = 0;
    EXPECT_NE(nullptr, vspConfigError());
}

TEST_F(VspConfigTest, PositiveYawUsesOppositeVectorsOnTheInstalledAxis)
{
    vspVector_t output[2];
    vspMix(vspConfig(), 0, 0, 0.5f, output);
    EXPECT_NEAR(0.5f, output[0].surge, 0.001f);
    EXPECT_NEAR(-0.5f, output[1].surge, 0.001f);
    EXPECT_NEAR(0, output[0].sway, 0.001f);
    EXPECT_NEAR(0, output[1].sway, 0.001f);

    ASSERT_TRUE(vspApplyPreset(VSP_LAYOUT_LONGITUDINAL, 240));
    vspMix(vspConfig(), 0, 0, 0.5f, output);
    EXPECT_NEAR(0, output[0].surge, 0.001f);
    EXPECT_NEAR(0, output[1].surge, 0.001f);
    EXPECT_NEAR(0.5f, output[0].sway, 0.001f);
    EXPECT_NEAR(-0.5f, output[1].sway, 0.001f);
}

TEST_F(VspConfigTest, RotationPreservesCommonRingLimitAndReverseUsesAsymmetricTravel)
{
    vspConfigMutable()->unit[0].angleDeg = 90;
    vspConfigMutable()->unit[0].ringLimit = 50;
    vspVector_t output[2];
    vspMix(vspConfig(), 1, 1, 0, output);
    EXPECT_NEAR(0.25f, sq(output[0].surge) + sq(output[0].sway), 0.001f);
    EXPECT_NEAR(output[0].surge, output[1].sway, 0.001f);
    EXPECT_NEAR(-output[0].sway, output[1].surge, 0.001f);
    *servoParamsMutable(0) = {1000, 2000, 1400, 100};
    EXPECT_EQ(1700, vspServoPulse(0, 0.5f, false));
    EXPECT_EQ(1200, vspServoPulse(0, 0.5f, true));
}

TEST_F(VspConfigTest, LinkLossStopsManualControlUntilDisarmed)
{
    ENABLE_ARMING_FLAG(ARMED);
    rxLink = true;
    EXPECT_TRUE(vspPilotHasControl());
    rxLink = false;
    EXPECT_FALSE(vspPilotHasControl());
    rxLink = true;
    EXPECT_FALSE(vspPilotHasControl());
    DISABLE_ARMING_FLAG(ARMED);
    EXPECT_FALSE(vspPilotHasControl());
    ENABLE_ARMING_FLAG(ARMED);
    EXPECT_TRUE(vspPilotHasControl());
    DISABLE_ARMING_FLAG(ARMED);
}

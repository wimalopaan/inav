/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "fc/config.h"
#include "flight/mixer_profile.h"
#include "flight/vsp_config.h"

systemConfig_t systemConfig_System;
mixerProfile_t mixerProfiles_SystemArray[MAX_MIXER_PROFILE_COUNT];
servoParam_t servoParams_SystemArray[MAX_SUPPORTED_SERVOS];
extern const vspConfig_t pgResetTemplate_vspConfig;
}

class VspConfigTest : public testing::Test {
protected:
    void SetUp() override
    {
        *vspConfigMutable() = pgResetTemplate_vspConfig;
        mixerConfigMutable()->platformType = PLATFORM_BOAT;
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

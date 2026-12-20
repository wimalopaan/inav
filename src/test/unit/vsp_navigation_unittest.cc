/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/axis.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/mixer.h"
#define _Static_assert static_assert
#include "navigation/navigation_private.h"
#undef _Static_assert
#include "navigation/navigation_vsp_control.h"
#include "sensors/sensors.h"

navigationPosControl_t posControl;
navConfig_t navConfig_System;
motorConfig_t motorConfig_System;
uint32_t armingFlags, stateFlags, flightModeFlags;
int16_t rcCommand[4];
int32_t navTargetPosition[3];
uint16_t navDesiredHeading;
extern const vspNavConfig_t pgResetTemplate_vspNavConfig;

static bool boxes[CHECKBOX_ITEM_COUNT];
static bool compassHealthy;
static bool pilotControl;
static bool lowThrottle;
static navWaypoint_t waypoints[2];
static int waypointCount;

bool IS_RC_MODE_ACTIVE(boxId_e box) { return boxes[box]; }
bool sensors(uint32_t mask) { return mask == SENSOR_MAG || mask == SENSOR_GPS; }
bool compassIsReady(void) { return true; }
bool compassIsHealthy(void) { return compassHealthy; }
bool vspPilotHasControl(void) { return pilotControl; }
float vspGetAllocationScale(void) { return 1.0f; }
bool throttleStickIsLow(void) { return lowThrottle; }
uint16_t getMaxThrottle(void) { return 1800; }

int getWaypointCount(void) { return waypointCount; }
bool isWaypointListValid(void) { return waypointCount > 0; }
void getWaypoint(uint8_t index, navWaypoint_t *wp) { *wp = waypoints[index - 1]; }
bool geoConvertGeodeticToLocalOrigin(fpVector3_t *position, const gpsLocation_t *location, geoAltitudeConversionMode_e)
{
    *position = {{float(location->lat), float(location->lon), 0}};
    return true;
}
}

class VspNavigationTest : public testing::Test {
protected:
    timeUs_t now = 0;

    void SetUp() override
    {
        posControl = {};
        posControl.flags.estHeadingStatus = EST_TRUSTED;
        posControl.flags.estPosStatus = EST_TRUSTED;
        posControl.flags.estVelStatus = EST_TRUSTED;
        posControl.actualState.cosYaw = 1;
        posControl.gpsOrigin.valid = true;
        flightModeFlags = 0;
        stateFlags = COMPASS_CALIBRATED | GPS_FIX;
        compassHealthy = pilotControl = true;
        lowThrottle = false;
        for (bool &box : boxes) {
            box = false;
        }
        *vspNavConfigMutable() = pgResetTemplate_vspNavConfig;
        motorConfigMutable()->mincommand = 1000;
        navConfigMutable()->general.waypoint_radius = 100;
        navConfigMutable()->general.waypoint_safe_distance = 100;
        waypointCount = 2;
        waypoints[0] = {};
        waypoints[0].action = NAV_WP_ACTION_WAYPOINT;
        waypoints[0].lat = 200;
        waypoints[1] = waypoints[0];
        waypoints[1].lat = 400;
        step();
    }

    void step(int throttle = 1600, int yaw = 0)
    {
        rcCommand[ROLL] = 42;
        rcCommand[PITCH] = 84;
        rcCommand[YAW] = yaw;
        rcCommand[THROTTLE] = throttle;
        now += 20000;
        vspNavigationUpdate(now);
    }
};

TEST_F(VspNavigationTest, HeadingWrapsAndLetsThePilotTrimHeading)
{
    boxes[BOXNAVCOURSEHOLD] = true;
    posControl.actualState.yaw = 35900;
    step(1200);
    EXPECT_TRUE(FLIGHT_MODE(NAV_COURSE_HOLD_MODE));
    EXPECT_EQ(1200, rcCommand[THROTTLE]);
    posControl.actualState.yaw = 100;
    step();
    EXPECT_GT(rcCommand[YAW], 0);
    EXPECT_LT(rcCommand[YAW], 30);
    EXPECT_EQ(42, rcCommand[ROLL]);
    EXPECT_EQ(1280, rcCommand[THROTTLE]);
    step(1200, -100);
    EXPECT_EQ(-100, rcCommand[YAW]);
    EXPECT_EQ(100, navDesiredHeading);
}

TEST_F(VspNavigationTest, PositionHoldSteersSidewaysAndStopsImmediatelyAtLowThrottle)
{
    boxes[BOXNAVCOURSEHOLD] = boxes[BOXNAVPOSHOLD] = true;
    posControl.actualState.yaw = 9000;
    posControl.actualState.cosYaw = 0;
    posControl.actualState.sinYaw = 1;
    step();
    posControl.actualState.abs.pos.x = -100;
    step();
    EXPECT_TRUE(FLIGHT_MODE(NAV_POSHOLD_MODE));
    EXPECT_TRUE(FLIGHT_MODE(NAV_COURSE_HOLD_MODE));
    EXPECT_EQ(0, rcCommand[PITCH]);
    EXPECT_LT(rcCommand[ROLL], 0);
    lowThrottle = true;
    step();
    EXPECT_EQ(0, rcCommand[ROLL]);
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
}

TEST_F(VspNavigationTest, InvalidCompassLatchesStopUntilSwitchesResetOrManualOverride)
{
    boxes[BOXNAVPOSHOLD] = true;
    step();
    compassHealthy = false;
    step();
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
    EXPECT_FALSE(FLIGHT_MODE(NAV_POSHOLD_MODE));
    compassHealthy = true;
    step();
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
    boxes[BOXMANUAL] = true;
    step();
    EXPECT_EQ(1600, rcCommand[THROTTLE]);
    boxes[BOXMANUAL] = boxes[BOXNAVPOSHOLD] = false;
    step();
    boxes[BOXNAVPOSHOLD] = true;
    step();
    EXPECT_TRUE(FLIGHT_MODE(NAV_POSHOLD_MODE));
}

TEST_F(VspNavigationTest, GpsLossStopsPositionHoldButHeadingHoldDoesNotRequireGps)
{
    boxes[BOXNAVPOSHOLD] = true;
    step();
    EXPECT_TRUE(FLIGHT_MODE(NAV_POSHOLD_MODE));
    DISABLE_STATE(GPS_FIX);
    step();
    EXPECT_FALSE(FLIGHT_MODE(NAV_POSHOLD_MODE));
    EXPECT_EQ(1000, rcCommand[THROTTLE]);

    boxes[BOXNAVPOSHOLD] = false;
    step();
    boxes[BOXNAVCOURSEHOLD] = true;
    step();
    EXPECT_TRUE(FLIGHT_MODE(NAV_COURSE_HOLD_MODE));
    EXPECT_GT(rcCommand[THROTTLE], 1000);
}

TEST_F(VspNavigationTest, MissionRejectsUnsupportedActionsAndStopsAtTheLastWaypoint)
{
    boxes[BOXNAVWP] = true;
    waypoints[1].action = NAV_WP_ACTION_LAND;
    step();
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
    EXPECT_FALSE(FLIGHT_MODE(NAV_WP_MODE));
    waypoints[1].action = NAV_WP_ACTION_WAYPOINT;
    boxes[BOXNAVWP] = false;
    step();
    boxes[BOXNAVWP] = true;
    step();
    EXPECT_TRUE(FLIGHT_MODE(NAV_WP_MODE));
    EXPECT_EQ(200, navTargetPosition[X]);
    posControl.actualState.abs.pos.x = 200;
    posControl.actualState.velXY = 50;
    step();
    EXPECT_EQ(0, posControl.activeWaypointIndex);
    posControl.actualState.velXY = 0;
    step();
    EXPECT_EQ(1, posControl.activeWaypointIndex);
    EXPECT_EQ(400, navTargetPosition[X]);
    posControl.actualState.abs.pos.x = 400;
    step();
    EXPECT_FALSE(FLIGHT_MODE(NAV_WP_MODE));
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
    step();
    EXPECT_EQ(1000, rcCommand[THROTTLE]);
}

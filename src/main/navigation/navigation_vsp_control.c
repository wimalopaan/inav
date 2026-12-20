/*
 * This file is part of INAV.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>

#include "platform.h"

#include "common/axis.h"
#include "common/maths.h"
#include "config/parameter_group_ids.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "fc/settings.h"
#include "flight/mixer.h"
#include "flight/vsp_mixer.h"
#include "navigation/navigation.h"
#include "navigation/navigation_private.h"
#include "navigation/navigation_vsp_control.h"
#include "sensors/compass.h"

PG_REGISTER_WITH_RESET_TEMPLATE(vspNavConfig_t, vspNavConfig, PG_VSP_NAV_CONFIG, 0);

PG_RESET_TEMPLATE(vspNavConfig_t, vspNavConfig,
    .maxSpeed = SETTING_VSP_NAV_MAX_SPEED_DEFAULT,
    .maxThrottle = SETTING_VSP_NAV_MAX_THROTTLE_DEFAULT,
    .headingFullError = SETTING_VSP_NAV_HEADING_FULL_ERROR_DEFAULT,
);

typedef enum {
    VSP_NAV_MANUAL,
    VSP_NAV_HEADING,
    VSP_NAV_POSITION,
    VSP_NAV_WAYPOINT,
} vspNavMode_e;

static struct {
    vspNavMode_e mode;
    bool headingHold;
    bool inhibited;
    const char *stopReason;
    uint8_t waypoint;
    uint8_t waypointCount;
    timeUs_t lastUpdate;
    int32_t heading;
    fpVector3_t target;
    vspVector_t velocityIntegral;
    float headingIntegral;
} vspNav;

bool vspNavigationRequested(void)
{
    return IS_RC_MODE_ACTIVE(BOXNAVCOURSEHOLD) ||
        IS_RC_MODE_ACTIVE(BOXNAVPOSHOLD) || IS_RC_MODE_ACTIVE(BOXNAVWP);
}

static bool headingAvailable(void)
{
#ifdef USE_MAG
    return posControl.flags.estHeadingStatus >= EST_USABLE &&
        sensors(SENSOR_MAG) && STATE(COMPASS_CALIBRATED) && compassIsReady() && compassIsHealthy();
#else
    return false;
#endif
}

static bool positionAvailable(void)
{
    return sensors(SENSOR_GPS) && STATE(GPS_FIX) && posControl.gpsOrigin.valid &&
        posControl.flags.estPosStatus == EST_TRUSTED && posControl.flags.estVelStatus == EST_TRUSTED;
}

static void resetRegulators(void)
{
    vspNav.velocityIntegral = (vspVector_t){0};
    vspNav.headingIntegral = 0;
}

static void updateModeFlags(void)
{
    DISABLE_FLIGHT_MODE(NAV_POSHOLD_MODE | NAV_WP_MODE | NAV_COURSE_HOLD_MODE);
    if (vspNav.mode == VSP_NAV_POSITION) {
        ENABLE_FLIGHT_MODE(NAV_POSHOLD_MODE);
    } else if (vspNav.mode == VSP_NAV_WAYPOINT) {
        ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    }
    if (vspNav.headingHold) {
        ENABLE_FLIGHT_MODE(NAV_COURSE_HOLD_MODE);
    }
}

static void resetNavigation(bool inhibit)
{
    vspNav.mode = VSP_NAV_MANUAL;
    vspNav.headingHold = false;
    vspNav.inhibited = inhibit;
    resetRegulators();
    updateModeFlags();
}

const char *vspNavigationStatus(void)
{
    return vspNav.stopReason;
}

static void stopNavigation(const char *reason)
{
    resetNavigation(true);
    vspNav.stopReason = reason;
    rcCommand[ROLL] = rcCommand[PITCH] = rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = motorConfig()->mincommand;
}

static bool loadWaypoint(uint8_t index, fpVector3_t *position)
{
    navWaypoint_t waypoint;
    getWaypoint(index, &waypoint);
    if (waypoint.action != NAV_WP_ACTION_WAYPOINT ||
        waypoint.lat < -900000000 || waypoint.lat > 900000000 ||
        waypoint.lon < -1800000000 || waypoint.lon > 1800000000) {
        return false;
    }
    if (waypoint.flag == NAV_WP_FLAG_HOME || (waypoint.lat == 0 && waypoint.lon == 0)) {
        if (!STATE(GPS_FIX_HOME)) {
            return false;
        }
        getWaypoint(0, &waypoint);
    }
    const int64_t longitudeDelta = (int64_t)waypoint.lon - posControl.gpsOrigin.lon;
    if (longitudeDelta < -1800000000LL || longitudeDelta > 1800000000LL) {
        return false;
    }
    const gpsLocation_t location = { .lat = waypoint.lat, .lon = waypoint.lon, .alt = posControl.gpsOrigin.alt };
    return geoConvertGeodeticToLocalOrigin(position, &location, GEO_ALT_ABSOLUTE);
}

static bool startMission(void)
{
    const int count = getWaypointCount();
    if (!isWaypointListValid() || count < 1 || count > NAV_MAX_WAYPOINTS) {
        return false;
    }
    // Validate the whole mission before applying thrust, including actions after the first waypoint.
    for (int i = 1; i <= count; i++) {
        fpVector3_t position;
        if (!loadWaypoint(i, &position)) {
            return false;
        }
        if (i == 1) {
            vspNav.target = position;
        }
    }
    const float safeDistance = navConfig()->general.waypoint_safe_distance * 100.0f;
    if (safeDistance > 0 &&
        sq(vspNav.target.x - posControl.actualState.abs.pos.x) +
        sq(vspNav.target.y - posControl.actualState.abs.pos.y) > sq(safeDistance)) {
        return false;
    }
    vspNav.waypoint = 1;
    vspNav.waypointCount = count;
    return true;
}

static void limitVector(vspVector_t *value, float max)
{
    const float lengthSquared = sq(value->surge) + sq(value->sway);
    if (lengthSquared > sq(max)) {
        const float scale = max / sqrtf(lengthSquared);
        value->surge *= scale;
        value->sway *= scale;
    }
}

static void controlPosition(float dt)
{
    const navEstimatedPosVel_t *actual = &posControl.actualState.abs;
    const float maxSpeed = vspNavConfig()->maxSpeed;
    vspVector_t targetVelocity = {
        .surge = (vspNav.target.x - actual->pos.x) * 0.5f,
        .sway = (vspNav.target.y - actual->pos.y) * 0.5f,
    };
    limitVector(&targetVelocity, maxSpeed);

    const vspVector_t error = {
        .surge = (targetVelocity.surge - actual->vel.x) / maxSpeed,
        .sway = (targetVelocity.sway - actual->vel.y) / maxSpeed,
    };
    vspVector_t demand = {
        .surge = error.surge + vspNav.velocityIntegral.surge,
        .sway = error.sway + vspNav.velocityIntegral.sway,
    };
    if (vspGetAllocationScale() >= 0.999f && sq(demand.surge) + sq(demand.sway) < 1.0f) {
        vspNav.velocityIntegral.surge += error.surge * dt * 0.25f;
        vspNav.velocityIntegral.sway += error.sway * dt * 0.25f;
        limitVector(&vspNav.velocityIntegral, 0.35f);
    }
    limitVector(&demand, 1.0f);

    const float cosYaw = posControl.actualState.cosYaw;
    const float sinYaw = posControl.actualState.sinYaw;
    rcCommand[PITCH] = lrintf(500.0f * (demand.surge * cosYaw + demand.sway * sinYaw));
    rcCommand[ROLL] = lrintf(500.0f * (-demand.surge * sinYaw + demand.sway * cosYaw));
    navTargetPosition[X] = lrintf(vspNav.target.x);
    navTargetPosition[Y] = lrintf(vspNav.target.y);
}

static void controlHeading(float dt)
{
    if (ABS(rcCommand[YAW]) > 25) {
        vspNav.heading = posControl.actualState.yaw;
        vspNav.headingIntegral = 0;
    } else {
        const float error = wrap_18000(vspNav.heading - posControl.actualState.yaw) /
            (vspNavConfig()->headingFullError * 100.0f);
        const float demand = error + vspNav.headingIntegral;
        if (vspGetAllocationScale() >= 0.999f && fabsf(demand) < 1.0f) {
            vspNav.headingIntegral = constrainf(vspNav.headingIntegral + error * dt * 0.2f, -0.3f, 0.3f);
        }
        rcCommand[YAW] = -lrintf(500.0f * constrainf(demand, -1.0f, 1.0f));
    }
    navDesiredHeading = wrap_36000(vspNav.heading);
}

void vspNavigationUpdate(timeUs_t now)
{
    const bool requested = vspNavigationRequested();
    const float dt = constrainf(US2S(now - vspNav.lastUpdate), 0.0f, 0.05f);
    vspNav.lastUpdate = now;

    if (!requested || IS_RC_MODE_ACTIVE(BOXMANUAL) || !vspPilotHasControl()) {
        resetNavigation(requested);
        return;
    }

    const bool waypointMode = IS_RC_MODE_ACTIVE(BOXNAVWP);
    const bool positionMode = IS_RC_MODE_ACTIVE(BOXNAVPOSHOLD);
    const bool headingHold = IS_RC_MODE_ACTIVE(BOXNAVCOURSEHOLD);
    const vspNavMode_e mode = waypointMode ? VSP_NAV_WAYPOINT : positionMode ? VSP_NAV_POSITION : VSP_NAV_HEADING;
    if (vspNav.inhibited) {
        stopNavigation(vspNav.stopReason ? vspNav.stopReason : "Reset the VSP navigation switches to engage");
        return;
    }
    if (!headingAvailable()) {
        stopNavigation("VSP navigation stopped: calibrated compass heading unavailable");
        return;
    }
    if ((waypointMode || positionMode) && !positionAvailable()) {
        stopNavigation("VSP navigation stopped: GPS position or velocity unavailable");
        return;
    }
    if (!vspNavConfig()->headingFullError || !vspNavConfig()->maxThrottle || !vspNavConfig()->maxSpeed) {
        stopNavigation("VSP navigation is disabled by a zero vsp_nav setting");
        return;
    }

    if (mode != vspNav.mode) {
        resetRegulators();
        if (waypointMode && !startMission()) {
            stopNavigation("VSP mission rejected: check waypoint actions, positions and first-waypoint distance");
            return;
        }
        vspNav.stopReason = NULL;
        if (positionMode && !waypointMode) {
            vspNav.target = posControl.actualState.abs.pos;
        }
        vspNav.mode = mode;
    }
    if (headingHold && !vspNav.headingHold) {
        vspNav.heading = posControl.actualState.yaw;
        vspNav.headingIntegral = 0;
    }
    vspNav.headingHold = headingHold;
    updateModeFlags();

    if (waypointMode) {
        posControl.activeWaypointIndex = posControl.startWpIndex + vspNav.waypoint - 1;
        const navEstimatedPosVel_t *actual = &posControl.actualState.abs;
        const float radius = navConfig()->general.waypoint_radius;
        const float distanceSquared = sq(vspNav.target.x - actual->pos.x) + sq(vspNav.target.y - actual->pos.y);
        if (distanceSquared <= sq(radius) && posControl.actualState.velXY <= 25.0f) {
            if (vspNav.waypoint >= vspNav.waypointCount) {
                stopNavigation("VSP mission complete");
                return;
            }
            if (!loadWaypoint(++vspNav.waypoint, &vspNav.target)) {
                stopNavigation("VSP mission stopped: next waypoint unavailable");
                return;
            }
            posControl.activeWaypointIndex = posControl.startWpIndex + vspNav.waypoint - 1;
            vspNav.velocityIntegral = (vspVector_t){0};
        }
    }

    const int stopPulse = motorConfig()->mincommand;
    const int autoThrottle = stopPulse + (getMaxThrottle() - stopPulse) * vspNavConfig()->maxThrottle / 100;
    rcCommand[THROTTLE] = MIN(rcCommand[THROTTLE], autoThrottle);
    if (throttleStickIsLow() || rcCommand[THROTTLE] <= stopPulse) {
        resetRegulators();
        rcCommand[THROTTLE] = stopPulse;
        rcCommand[ROLL] = rcCommand[PITCH] = rcCommand[YAW] = 0;
        return;
    }

    if (mode != VSP_NAV_HEADING) {
        controlPosition(dt);
    }
    if (headingHold) {
        controlHeading(dt);
    }
}

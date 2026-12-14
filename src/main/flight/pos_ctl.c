/*
 * Multirotor position mode. PID for accel, dynamic inversion for attitude.
 *
 * Copyright 2023 Till Blaha (Delft University of Technology)
 * Copyright 2024 Robin Ferede (Delft University of Technology)
 *     Improved dynamic inversion code that maps desired accel to attitude.
 *
 * This file is part of Indiflight.
 *
 * Indiflight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Indiflight is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.
 *
 * If not, see <https://www.gnu.org/licenses/>.
 */


#include "pos_ctl.h"

#include "io/local_pos.h"
#include "flight/ahrs.h"
#include "flight/ekf.h"
#include "common/maths.h"
#include "common/filter.h"
#include "fc/runtime_config.h"
#include "fc/rc.h"
#include "pg/pg_ids.h"
#include "config/config.h"
#include "flight/indi.h"
#include "flight/trajectory_tracker.h"
#include "flight/wind_estimator.h"
#include "flight/geofence.h"
#include "flight/pos_att.h"
#include "flight/throw.h"
#include "flight/ext_model.h"
#include "common/utils.h"

#ifdef USE_LOCAL_POSITION

#ifndef USE_INDI
#error "USE_LOCAL_POSITION requires the use of USE_INDI"
#endif

#ifndef USE_EKF
#error "USE_LOCAL_POSITION require the use of USE_EKF"
#endif

PG_REGISTER_ARRAY_WITH_RESET_FN(positionProfile_t, POSITION_PROFILE_COUNT, positionProfiles, PG_POSITION_PROFILE, 11);

void pgResetFn_positionProfiles(positionProfile_t *positionProfiles) {
    for (int i = 0; i < POSITION_PROFILE_COUNT; i++) {
        positionProfile_t *p = &positionProfiles[i];
        p->horz_p = 30;
        p->horz_i = 2;
        p->horz_d = 40;
        p->horz_max_v = 250;
        p->horz_max_a = 500;
        p->horz_max_iterm = 500;
        p->max_tilt = 30;
        p->vert_p = 30;
        p->vert_i = 2;
        p->vert_d = 30;
        p->vert_max_v_up = 100;
        p->vert_max_v_down = 100;
        p->vert_max_a_up = 500;
        p->vert_max_a_down = 500;
        p->vert_max_iterm = 50;
        p->horz_body_i = 0;
        p->horz_body_max_iterm = 100;
        p->integral_frame = POSITION_INTEGRAL_FRAME_BODY;
        p->waypoint_plan = 0;
        p->vel_ramp = 0;
        p->turn_min_v = 0;
        // DF model of the DarkO (was hardcoded in pos_att_df.c): PHI / 0.7 kg, k = 1.413e-6 / 0.7 kg on motors 0 and 1
        for (int j = 0; j < 9; j++) {
            p->df_phi[j] = 0;
        }
        p->df_phi[0] = 4429; // 0.31 / 0.7
        p->df_phi[8] = 664;  // 0.0465 / 0.7, ignored: DF uses no axial force (Czw)
        for (int j = 0; j < POSITION_DF_MAX_ACT; j++) {
            p->df_k[j] = 0;
        }
        p->df_k[0] = 2019;
        p->df_k[1] = 2019;
        p->df_horz_max_v = 250;
        p->df_horz_max_a = 500;
        p->df_vert_max_v_up = 100;
        p->df_vert_max_v_down = 100;
        p->df_vert_max_a_up = 500;
        p->df_vert_max_a_down = 500;
        p->df_horz_p = 30;
        p->df_horz_d = 40;
        p->df_vert_p = 30;
        p->df_vert_d = 30;
        p->yaw_p = 30;
        p->weathervane_p = 0;
        p->weathervane_min_v = 200;
        p->use_spf_attenuation = 1;
        p->stick_takeover = 1;
        p->waypoints_into_wind = 0;
#if defined(INDI_IS_TAILSITTER) || defined(LEARNER_IS_TAILSITTER)
        p->attitude_mapping = POSITION_ATTITUDE_MAPPING_DF;
#else
        p->attitude_mapping = POSITION_ATTITUDE_MAPPING_NDI;
#endif
    }
}

void posCtlInit(void) {
    initPositionRuntime();
    posRuntime.arrest_motion = false;
    posRuntime.arrest_z_motion_only = false;
}

// filtered stick-based velocity (NED)
static biquadFilter_t posVelFilter[3];

// Edit this plan and POSITION_WAYPOINT_COUNT to define an automatic flight.
// The plan is flown in WAYPOINT_MODE (BOXWAYPOINTS, on top of POSITION_MODE).
// position_waypoint_plan selects it (0), positionWaypointsLong (1) or positionWaypointsAero (2) below.
// Locations are relative: the first waypoint is put where the craft is when the plan starts
// (getWaypoint(), waypointOrigin), so only the offsets to the first waypoint matter. The aero plan
// keeps its absolute altitude.
#define POSITION_WAYPOINT_COUNT 16
static const positionWaypoint_t positionWaypoints[POSITION_WAYPOINT_COUNT] = { 
    // { .location = { .V = { .X = 0.f,  .Y =    0.f, .Z = -35.f } }, .tolerance = 5.0f, .heightTolerance = 5.0f, .velocityLimit = 10.f, .heading = DEGREES_TO_RADIANS(161.f) },
    // { .location = { .V = { .X = 0.f,  .Y =  100.f, .Z = -35.f } }, .tolerance = 20.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    // { .location = { .V = { .X = 100.f, .Y =  100.f, .Z = -35.f } }, .tolerance = 20.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    // { .location = { .V = { .X = 100.f, .Y = -100.f, .Z = -35.f } }, .tolerance = 20.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    // { .location = { .V = { .X = 0.f,  .Y = -100.f, .Z = -35.f } }, .tolerance = 20.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    // { .location = { .V = { .X = 0.f,  .Y =    0.f, .Z = -35.f } }, .tolerance = 20.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    // { .location = { .V = { .X = 0.f,  .Y =    0.f, .Z = -35.f } }, .tolerance = 1.0f, .heightTolerance = 20.f, .velocityLimit = 5.f, .heading = -1.f },

    // the long range plan that was here (first waypoint at y = 20 m): positionWaypointsAero below

    { .location = { .V = { .X = +0.0f,  .Y = +0.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 0.33f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 0.33f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 0.67f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 0.67f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.00f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 1.00f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.33f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 1.33f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.67f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 1.67f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 2.00f*0.5f*M_PIf },
    { .location = { .V = { .X = +4.0f,  .Y = +4.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 10.f, .heading = 0.25f*M_PIf + 2.00f*0.5f*M_PIf },
    { .location = { .V = { .X = -4.5f,  .Y = -4.5f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf }

};

// position_waypoint_plan = 1: the plan above with longer legs ((-5, -5) to (+5, +5)) and the fast
// legs limited to 5 m/s ground speed (slow legs 2 m/s as above)
static const positionWaypoint_t positionWaypointsLong[POSITION_WAYPOINT_COUNT] = {
    { .location = { .V = { .X = +0.0f,  .Y = +0.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 0.33f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 0.33f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 0.67f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 0.67f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.00f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 1.00f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.33f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 1.33f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 1.67f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 1.67f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf + 2.00f*0.5f*M_PIf },
    { .location = { .V = { .X = +5.0f,  .Y = +5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 5.f , .heading = 0.25f*M_PIf + 2.00f*0.5f*M_PIf },
    { .location = { .V = { .X = -5.0f,  .Y = -5.0f, .Z = -2.5f } }, .tolerance = 0.5f, .heightTolerance = 1.f, .velocityLimit = 2.f,  .heading = 0.25f*M_PIf }
};

// position_waypoint_plan = 2, and the plan started when the companion's model is applied
// (ext_model_waypoints, see updateExtModelWaypoints()): a long range plan at 35 m altitude.
// Its first waypoint is where the craft is when the plan starts (horizontally), the others keep
// their offset to it; the altitude is absolute (local NED, Z = -35 m), and the plan is never turned
// into the wind. Headings as given.
static const positionWaypoint_t positionWaypointsAero[] = {
    { .location = { .V = { .X =   0.00f, .Y =   0.00f, .Z = -35.f } }, .tolerance = 5.0f, .heightTolerance = 5.0f, .velocityLimit = 4.f,  .heading = DEGREES_TO_RADIANS(161.f) },
    { .location = { .V = { .X = -94.55f, .Y =  32.56f, .Z = -35.f } }, .tolerance = 25.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    { .location = { .V = { .X = -62.00f, .Y = 127.11f, .Z = -35.f } }, .tolerance = 25.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    { .location = { .V = { .X = 127.11f, .Y =  62.00f, .Z = -35.f } }, .tolerance = 25.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    { .location = { .V = { .X =  94.55f, .Y = -32.56f, .Z = -35.f } }, .tolerance = 25.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    { .location = { .V = { .X =   0.00f, .Y =   0.00f, .Z = -35.f } }, .tolerance = 25.f, .heightTolerance = 20.f, .velocityLimit = 25.f, .heading = -1.f },
    { .location = { .V = { .X =   0.00f, .Y =   0.00f, .Z = -35.f } }, .tolerance = 1.0f, .heightTolerance = 20.f, .velocityLimit = 5.f,  .heading = -1.f },
};

typedef struct positionWaypointPlan_s {
    const positionWaypoint_t *waypoints;
    unsigned int count;
    bool absoluteAltitude; // false: altitudes relative to the first waypoint, which is put at the current altitude
    bool intoWind;         // may be turned into the wind (position_waypoints_into_wind)
} positionWaypointPlan_t;

#define POSITION_WAYPOINT_PLAN_AERO 2
static const positionWaypointPlan_t positionWaypointPlans[POSITION_WAYPOINT_PLAN_COUNT] = {
    { .waypoints = positionWaypoints,     .count = ARRAYLEN(positionWaypoints),     .absoluteAltitude = false, .intoWind = true },
    { .waypoints = positionWaypointsLong, .count = ARRAYLEN(positionWaypointsLong), .absoluteAltitude = false, .intoWind = true },
    [POSITION_WAYPOINT_PLAN_AERO] = { .waypoints = positionWaypointsAero, .count = ARRAYLEN(positionWaypointsAero), .absoluteAltitude = true, .intoWind = false },
};
static const positionWaypointPlan_t *positionWaypointPlan = &positionWaypointPlans[0]; // latched when a plan starts


static unsigned int activeWaypointIndex;
static bool waypointRunActive;  // waypoints drive the position setpoint in this loop
static bool waypointResumable;  // false: next engagement of WAYPOINT_MODE starts at the first waypoint
static bool waypointOriginPending; // a new plan was started, origin and turn are latched once flying
static bool waypointAeroPlanPending; // the companion's model was applied: the next plan start is the aero plan

// ext_model_waypoints: when a model from the companion is applied (a new fit id; ext_model_mode =
// APPLY), the aero plan (positionWaypointsAero) is started. Forgotten at disarm.
static void updateExtModelWaypoints(void)
{
#ifdef USE_EXT_MODEL
    static uint16_t appliedIdPrev = 0;
    if (!ARMING_FLAG(ARMED)) {
        appliedIdPrev = 0;
        waypointAeroPlanPending = false;
        return;
    }
    const extModel_t *model = extModelApplied();
    if (model && (model->id != appliedIdPrev)) {
        appliedIdPrev = model->id;
        if (extModelConfig()->waypoints) {
            waypointAeroPlanPending = true;
        }
    }
#endif
}

bool posWaypointAeroPlanPending(void)
{
    return waypointAeroPlanPending;
}

// The plan is flown relative to where the craft is when a new plan starts (not resumed): its first
// waypoint is put at the current position and altitude (waypointOrigin), the others keep their
// offset to it. Latched in the first loop of the plan that is armed and not holding idle before a
// throw, so a plan switched on before arming or the throw starts where the craft is then.
static fp_vector_t waypointOrigin;

// With position_waypoints_into_wind, the plan above is turned about its first
// waypoint so that its upwind bearing (the direction of the legs that should be
// flown as headwind legs) points to where the wind estimate (wind_estimator.c)
// says the wind comes from. Headings turn with it. The turn is latched with the
// origin, when a new plan starts, so it does not change mid-flight. It
// stays 0 if the setting is off or there is no valid wind estimate then.
// The plan above is written for a leg bearing of 45 deg (NE) being the headwind leg.
#define POSITION_WAYPOINTS_UPWIND_BEARING_RAD (0.25f * M_PIf)
static float waypointTurn;    // rad, added to the bearing of every waypoint
static float waypointTurnSin; // sinf(waypointTurn)
static float waypointTurnCos = 1.f; // cosf(waypointTurn)

static void latchWaypointTurn(void)
{
    float turn = 0.f;
#ifdef USE_TRAJECTORY_TRACKER
    const windEstimate_t *wind = getWindEstimate();
    if (posRuntime.waypoints_into_wind && positionWaypointPlan->intoWind
            && (wind->state & (WIND_EST_VALID_POS | WIND_EST_VALID_NEG))) {
        turn = DEGREES_TO_RADIANS(wind->dirDeg) - POSITION_WAYPOINTS_UPWIND_BEARING_RAD;
    }
#endif
    waypointTurn = turn;
    waypointTurnSin = sinf(turn);
    waypointTurnCos = cosf(turn);
}

// plan entry as flown: offset to the first waypoint turned by waypointTurn (about the first
// waypoint), then moved to waypointOrigin. Headings turn with it.
static positionWaypoint_t getWaypoint(unsigned int index)
{
    positionWaypoint_t waypoint = positionWaypointPlan->waypoints[index];
    const fp_vector_t first = positionWaypointPlan->waypoints[0].location;
    const float north = waypoint.location.V.X - first.V.X;
    const float east = waypoint.location.V.Y - first.V.Y;
    waypoint.location.V.X = waypointOrigin.V.X + waypointTurnCos * north - waypointTurnSin * east;
    waypoint.location.V.Y = waypointOrigin.V.Y + waypointTurnSin * north + waypointTurnCos * east;
    if (!positionWaypointPlan->absoluteAltitude) {
        waypoint.location.V.Z = waypointOrigin.V.Z + (waypoint.location.V.Z - first.V.Z);
    }
    if ((waypointTurn != 0.f) && (waypoint.heading >= 0.f)) { // negative: yaw is free
        waypoint.heading = fmodf(waypoint.heading + waypointTurn + 4.f * M_PIf, 2.f * M_PIf);
    }
    return waypoint;
}

static bool isWaypointReached(unsigned int index)
{
    const positionWaypoint_t waypoint = getWaypoint(index);
    const float northError = waypoint.location.V.X - posEstNed.V.X;
    const float eastError = waypoint.location.V.Y - posEstNed.V.Y;
    const float downError = waypoint.location.V.Z - posEstNed.V.Z;
    const float horizontalDistance = sqrtf(northError * northError + eastError * eastError);

    return (horizontalDistance <= waypoint.tolerance) && (fabsf(downError) <= waypoint.heightTolerance);
}

// WAYPOINT_MODE runs on top of POSITION_MODE (it is only enabled by core.c while
// POSITION_MODE is active). Edge handling:
// - rising edge: start at the first waypoint if the plan was never started, was
//   finished, or POSITION_MODE was left in between (origin at the current position and
//   altitude, turned into the wind). Otherwise resume the last waypoint (same origin and turn).
// - falling edge (switch off, POSITION_MODE still on): arrest motion and hold position.
// - plan finished: WAYPOINT_MODE is switched off here and the final waypoint is held.
//   core.c only re-enables it after the switch is cycled.
// - the companion's model was applied (waypointAeroPlanPending, updateExtModelWaypoints()): the aero
//   plan starts as a new plan, at once if WAYPOINT_MODE is on, else at its next rising edge. core.c
//   switches WAYPOINT_MODE back on for it if the waypoint switch is still on (plan finished before).
static void updateWaypointMode(void)
{
    static bool waypointModePrev = false;
    const bool positionMode = FLIGHT_MODE(POSITION_MODE);
#ifdef MOCKUP
    // the SIL has no switches and does not run core.c processRxModes(), which does this there
    if (waypointAeroPlanPending && positionMode) {
        ENABLE_FLIGHT_MODE(WAYPOINT_MODE);
    }
#endif
    const bool waypointMode = positionMode && FLIGHT_MODE(WAYPOINT_MODE)
        && (POSITION_WAYPOINT_COUNT > 0);

    if (!positionMode) {
        waypointResumable = false;
    }

    if (waypointMode && (!waypointModePrev || waypointAeroPlanPending)) {
        const bool startAeroPlan = waypointAeroPlanPending;
        if (startAeroPlan) {
            waypointAeroPlanPending = false;
            waypointResumable = false; // a new plan, not a resume
        }
        if (!waypointResumable) {
            activeWaypointIndex = 0;
            const unsigned int plan = startAeroPlan ? POSITION_WAYPOINT_PLAN_AERO
                : MIN(posRuntime.waypoint_plan, POSITION_WAYPOINT_PLAN_COUNT - 1);
            positionWaypointPlan = &positionWaypointPlans[plan];
            waypointOriginPending = true;
        }
        waypointResumable = true;
    } else if (!waypointMode && waypointModePrev && positionMode && ARMING_FLAG(ARMED)) {
        posArrestMotion();
    }
    waypointModePrev = waypointMode;

    bool idleBeforeThrow = false;
#ifdef USE_THROW_TO_ARM
    idleBeforeThrow = throwHoldsIdle();
#endif
    waypointRunActive = waypointMode && ARMING_FLAG(ARMED) && !idleBeforeThrow;
    if (!waypointRunActive) {
        return;
    }

    if (waypointOriginPending) {
        waypointOriginPending = false;
        waypointOrigin = posEstNed;
        latchWaypointTurn();
    }

    // advance through all waypoints that are already reached
    while ((activeWaypointIndex + 1 < positionWaypointPlan->count) && isWaypointReached(activeWaypointIndex)) {
        activeWaypointIndex++;
    }

    const positionWaypoint_t activeWaypoint = getWaypoint(activeWaypointIndex);
    const float heading = activeWaypoint.heading;
    posSpNed.pos = activeWaypoint.location;
    posSpNed.valid = true;
    posSpNed.trackPsi = heading >= 0.f;
    if (posSpNed.trackPsi) {
        posSpNed.psi = heading;
    }

    if ((activeWaypointIndex + 1 == positionWaypointPlan->count) && isWaypointReached(activeWaypointIndex)) {
        // plan finished: hold the final waypoint in normal position mode
        waypointRunActive = false;
        waypointResumable = false;
        waypointModePrev = false; // not a falling edge, don't arrest motion
        DISABLE_FLIGHT_MODE(WAYPOINT_MODE);
    }
}

static float activeWaypointVelocityLimit(void)
{
    if (waypointRunActive && activeWaypointIndex < positionWaypointPlan->count) {
        return positionWaypointPlan->waypoints[activeWaypointIndex].velocityLimit;
    }

    return 0.f;
}

#ifdef USE_TRAJECTORY_TRACKER
// TRAJECTORY_MODE (BOXTRAJECTORY, on top of POSITION_MODE, edges in core.c): the spin sequence of the
// wind simulations (windSpinTailsitterSim.py, default --spin-period 10): the trajectory tracker's spin
// mode at the current position and heading, TRAJECTORY_SPIN_REVS turns with positive yaw rate, then
// the same back with negative yaw rate (back to the start heading), then position hold.
// - The sequence only starts once the flag has been on for TRAJECTORY_ENGAGE_DELAY_US, armed and not
//   holding idle before a throw. Before that nothing is touched (tracker, setpoint, wind estimator,
//   integrators, logged tt_active), so passing through the switch position does nothing.
// - The flag has to come on while flying: if it is already on at arming (or during the idle hold),
//   the switch has to be cycled.
// - Done, or the switch off (or the waypoint switch on): stop the tracker and hold its origin, at the
//   heading where it stopped. Done also switches the flag off, so the switch has to be cycled.
// - If something else stops the tracker (keyboard 4, dead reckoning, geofence), the sequence ends.
#ifndef TRAJECTORY_ENGAGE_DELAY_US
#define TRAJECTORY_ENGAGE_DELAY_US 500000
#endif
#ifndef TRAJECTORY_SPIN_RATE
#define TRAJECTORY_SPIN_RATE (2.f * M_PIf / 10.f) // rad/s, 10 s per turn: 10 key presses of '3' (TT_SPIN_RATE_STEP / 2 each)
#endif
#ifndef TRAJECTORY_SPIN_REVS
#define TRAJECTORY_SPIN_REVS 2 // turns per direction
#endif

typedef enum {
    TRAJECTORY_RUN_IDLE = 0,
    TRAJECTORY_RUN_PENDING,  // flag on, waiting for TRAJECTORY_ENGAGE_DELAY_US
    TRAJECTORY_RUN_SPIN_POS,
    TRAJECTORY_RUN_SPIN_NEG,
} trajectoryRunState_e;

static trajectoryRunState_e trajectoryRunState = TRAJECTORY_RUN_IDLE;

static bool trajectoryRunActive(void)
{
    return trajectoryRunState >= TRAJECTORY_RUN_SPIN_POS;
}

static void endTrajectoryRun(bool done)
{
    if (isActiveTrajectoryTracker()) {
        stopTrajectoryTracker(); // position hold at the spin origin
    }
    trajectoryRunState = TRAJECTORY_RUN_IDLE;
    if (done) {
        DISABLE_FLIGHT_MODE(TRAJECTORY_MODE); // core.c re-enables it only after the switch is cycled
    }
}

static void updateTrajectoryMode(timeUs_t current)
{
    static bool flagPrev = false;
    static timeUs_t risingUs = 0;
    bool idleBeforeThrow = false;
#ifdef USE_THROW_TO_ARM
    idleBeforeThrow = throwHoldsIdle();
#endif
    const bool flag = FLIGHT_MODE(TRAJECTORY_MODE) && FLIGHT_MODE(POSITION_MODE) && !FLIGHT_MODE(WAYPOINT_MODE);
    const bool flying = ARMING_FLAG(ARMED) && !idleBeforeThrow;

    switch (trajectoryRunState) {
    case TRAJECTORY_RUN_IDLE:
        if (flag && !flagPrev && flying) {
            trajectoryRunState = TRAJECTORY_RUN_PENDING;
            risingUs = current;
        }
        break;
    case TRAJECTORY_RUN_PENDING:
        if (!flag || !flying) {
            trajectoryRunState = TRAJECTORY_RUN_IDLE; // a transient: nothing was changed
        } else if (cmpTimeUs(current, risingUs) >= TRAJECTORY_ENGAGE_DELAY_US) {
            initSpinTrajectoryTracker(); // here, current heading; resets the wind estimator
            setSpeedTrajectoryTracker(+TRAJECTORY_SPIN_RATE);
            trajectoryRunState = TRAJECTORY_RUN_SPIN_POS;
        }
        break;
    case TRAJECTORY_RUN_SPIN_POS:
    case TRAJECTORY_RUN_SPIN_NEG:
        if (!flag || !flying) {
            endTrajectoryRun(false); // switch off: hold
        } else if (!isActiveSpinTrajectoryTracker()) {
            endTrajectoryRun(true);  // stopped elsewhere
        } else if (trajectoryRunState == TRAJECTORY_RUN_SPIN_POS) {
            if (getProgressTrajectoryTracker() >= TRAJECTORY_SPIN_REVS * 2.f * M_PIf) {
                setSpeedTrajectoryTracker(-TRAJECTORY_SPIN_RATE);
                trajectoryRunState = TRAJECTORY_RUN_SPIN_NEG;
            }
        } else if (getProgressTrajectoryTracker() <= 0.f) {
            endTrajectoryRun(true);  // back at the start heading: done
        }
        break;
    }
    flagPrev = flag;
}
#endif

positionRuntime_t posRuntime;
void initPositionRuntime(void) {
    const positionProfile_t* p = positionProfiles(systemConfig()->positionProfileIndex);
    posRuntime.gains_ndi.horz_p = p->horz_p * 0.1f;
    posRuntime.gains_ndi.horz_d = MAX(p->horz_d, 1) * 0.1f;
    posRuntime.gains_ndi.vert_p = p->vert_p * 0.1f;
    posRuntime.gains_ndi.vert_d = MAX(p->vert_d, 1) * 0.1f;
    posRuntime.gains_df.horz_p = p->df_horz_p * 0.1f;
    posRuntime.gains_df.horz_d = MAX(p->df_horz_d, 1) * 0.1f;
    posRuntime.gains_df.vert_p = p->df_vert_p * 0.1f;
    posRuntime.gains_df.vert_d = MAX(p->df_vert_d, 1) * 0.1f;
    posRuntime.horz_i = p->horz_i * 0.1f;
    posRuntime.lim_ndi.horz_max_v = p->horz_max_v * 0.01f;
    posRuntime.lim_ndi.horz_max_a = p->horz_max_a * 0.01f;
    posRuntime.lim_ndi.vert_max_v_up = p->vert_max_v_up * 0.01f;
    posRuntime.lim_ndi.vert_max_v_down = p->vert_max_v_down * 0.01f;
    posRuntime.lim_ndi.vert_max_a_up = p->vert_max_a_up * 0.01f;
    posRuntime.lim_ndi.vert_max_a_down = p->vert_max_a_down * 0.01f;
    posRuntime.lim_df.horz_max_v = p->df_horz_max_v * 0.01f;
    posRuntime.lim_df.horz_max_a = p->df_horz_max_a * 0.01f;
    posRuntime.lim_df.vert_max_v_up = p->df_vert_max_v_up * 0.01f;
    posRuntime.lim_df.vert_max_v_down = p->df_vert_max_v_down * 0.01f;
    posRuntime.lim_df.vert_max_a_up = p->df_vert_max_a_up * 0.01f;
    posRuntime.lim_df.vert_max_a_down = p->df_vert_max_a_down * 0.01f;
    posRuntime.horz_max_iterm = p->horz_max_iterm * 0.01f;
    posRuntime.max_tilt = DEGREES_TO_RADIANS(p->max_tilt);
    posRuntime.vert_i = p->vert_i * 0.1f;
    posRuntime.vert_max_iterm = p->vert_max_iterm * 0.01f;
    posRuntime.horz_body_i = p->horz_body_i * 0.1f;
    posRuntime.horz_body_max_iterm = p->horz_body_max_iterm * 0.01f;
    const position_integral_frame_t frame = (position_integral_frame_t) p->integral_frame;
    if (frame != posRuntime.integral_frame) {
        resetIterms(); // the integrators of the other frame are stale
    }
    posRuntime.integral_frame = frame;
    posRuntime.waypoint_plan = p->waypoint_plan;
    posRuntime.vel_ramp = p->vel_ramp * 0.01f;
    posRuntime.turn_min_v = p->turn_min_v * 0.01f;
    for (int j = 0; j < 9; j++) {
        posRuntime.df_phi[j / 3][j % 3] = p->df_phi[j] * 1e-4f;
    }
    for (int j = 0; j < POSITION_DF_MAX_ACT; j++) {
        posRuntime.df_k[j] = p->df_k[j] * 1e-9f;
    }
    posRuntime.yaw_p = p->yaw_p * 0.1f;
    posRuntime.weathervane_p = p->weathervane_p * 0.1f;
    posRuntime.weathervane_min_v = p->weathervane_min_v * 0.01f;
    posRuntime.use_spf_attenuation = (bool) p->use_spf_attenuation;
    posRuntime.stick_takeover = (bool) p->stick_takeover;
    posRuntime.waypoints_into_wind = (bool) p->waypoints_into_wind;

    posRuntime.attitude_mapping = (position_attitude_mapping_t) p->attitude_mapping;

    // init stick velocity filters (2nd order LPF)
    for (int i = 0; i < 3; i++) {
        biquadFilterInitLPF(&posVelFilter[i], 5.0f, 1000); // TODO: make dynamic
    }

    posAttInit_INDI();
    posAttInit_DF();
}

void changePositionProfile(uint8_t profileIndex)
{
    if (profileIndex < POSITION_PROFILE_COUNT) {
        systemConfigMutable()->positionProfileIndex = profileIndex;
    }

    initPositionRuntime();
}

// --- control variables
// externs
fp_vector_t accSpNedFromPos = { .V.X = 0., .V.Y = 0., .V.Z = 1. };
fp_quaternion_t attSpNedFromPos = { .w = 1., .x = 0., .y = 0., .z = 0. };
fp_vector_t spfSpBodyFromPos = { .V.X = 0., .V.Y = 0., .V.Z = 1. };
fp_vector_t rateSpBodyFromPos = { .V.X = 0., .V.Y = 0., .V.Z = 0. };

// locals
// The integral of the velocity error (m/s * s) is used by position control and the trajectory
// tracker. position_integral_frame selects how:
// BODY (the behaviour before 2026-12): one integrator in the hover attitude frame, tilted with the
//   craft. Gains horz_i (x, y) and vert_i (z), applied after rotating back to NED. With tilt, horizontal
//   error leaks into the z integrator, and it rotates with the craft when it yaws (spin). The
//   trajectory tracker resets it when it stops.
// NED: one integrator in NED (the first below), NED_HEADING: both below. Kept when the tracker stops:
// - velIErrorNed (x, y, z) in the inertial frame: rejects forces that are constant in NED, such as
//   wind and a thrust/weight mismatch. Gains horz_i / vert_i, limits horz_max_iterm / vert_max_iterm.
// - velIErrorHeading (x, y) in the heading frame (yawed with the craft, not tilted): rejects
//   horizontal forces that are fixed to the craft, such as a tailsitter whose zero-tilt hover
//   attitude does not give zero horizontal force. Gain horz_body_i, limit horz_body_max_iterm.
// Without yaw rate both see the same error and share the correction by their gain ratio. When the
// craft yaws (spin), what the heading integrator holds of a NED force rotates away and moves into the
// NED integrator, slower for a smaller horz_body_i. Keep horz_body_i and its limit small.
static fp_vector_t velIErrorNed = {0};
static fp_vector_t velIErrorHeading = {0}; // z unused
static fp_vector_t velIErrorBody = {0}; // position_integral_frame = BODY
static bool accSpXYSaturated = true;
static bool accSpZSaturated = true;

void resetIterms(void) {
    velIErrorNed.V.X = 0.f;
    velIErrorNed.V.Y = 0.f;
    velIErrorNed.V.Z = 0.f;
    velIErrorHeading.V.X = 0.f;
    velIErrorHeading.V.Y = 0.f;
    velIErrorHeading.V.Z = 0.f;
    velIErrorBody.V.X = 0.f;
    velIErrorBody.V.Y = 0.f;
    velIErrorBody.V.Z = 0.f;
}

// heading of the hover frame x axis (rad, NED). The hover frame tilts at most max_tilt, so x is never vertical
static float hoverHeading(void) {
    fp_quaternion_t q;
    getHoverAttitudeQuaternion(&q);
    return atan2_approx(2.f * (q.w * q.z + q.x * q.y), 1.f - 2.f * (q.y * q.y + q.z * q.z));
}

// position_integral_frame = BODY: the integrator as it was before 2026-12
static fp_vector_t posIntegralAccNedBody(const fp_vector_t *velErrorNed, timeUs_t current) {
    fp_quaternion_t quat, iquat;
    getHoverAttitudeQuaternion(&quat);
    iquat = quat;
    iquat.w = -iquat.w;

    fp_vector_t velErrorBody = *velErrorNed;
    rotate_vector_with_quaternion(&velErrorBody, &iquat);

    static timeUs_t lastCall = 0;
    timeDelta_t delta = cmpTimeUs(current, lastCall);
    if ((lastCall > 0) && (delta > 0) && (delta < 50000)) {
        if (!accSpXYSaturated) {
            velIErrorBody.V.X += delta * 1e-6f * velErrorBody.V.X;
            velIErrorBody.V.Y += delta * 1e-6f * velErrorBody.V.Y;
        }
        if (!accSpZSaturated) {
            velIErrorBody.V.Z += delta * 1e-6f * velErrorBody.V.Z;
        }
        VEC3_CONSTRAIN_XY_LENGTH(velIErrorBody, posRuntime.horz_max_iterm);
        velIErrorBody.V.Z = constrainf(velIErrorBody.V.Z, -posRuntime.vert_max_iterm, posRuntime.vert_max_iterm);
    }
    lastCall = current;

    fp_vector_t velIError = velIErrorBody;
    rotate_vector_with_quaternion(&velIError, &quat);
    fp_vector_t acc;
    acc.V.X = velIError.V.X * posRuntime.horz_i;
    acc.V.Y = velIError.V.Y * posRuntime.horz_i;
    acc.V.Z = velIError.V.Z * posRuntime.vert_i;
    return acc;
}

// The mapping in use: position_attitude_mapping, or DF while the companion's model is applied with
// ext_model_switch_df (until disarm; the switch back happens only if the model is held by the learner
// query, catapult or throw idle hold, see extModelApplied()).
position_attitude_mapping_t posActiveAttitudeMapping(void) {
#ifdef USE_EXT_MODEL
    if (extModelConfig()->switch_df && extModelApplied()) {
        return POSITION_ATTITUDE_MAPPING_DF;
    }
#endif
    return posRuntime.attitude_mapping;
}

// Speed and acceleration limits of the mapping in use: DF has its own (a tailsitter in forward flight
// can't brake or turn like a multirotor in hover), NDI and INDI share position_max_*. Follows the
// in-flight switch to DF with the companion's model.
const positionLimits_t *posLimits(void) {
    return (posActiveAttitudeMapping() == POSITION_ATTITUDE_MAPPING_DF) ? &posRuntime.lim_df : &posRuntime.lim_ndi;
}

// P and D gains of the mapping in use, as posLimits()
const positionGains_t *posGains(void) {
    return (posActiveAttitudeMapping() == POSITION_ATTITUDE_MAPPING_DF) ? &posRuntime.gains_df : &posRuntime.gains_ndi;
}

// Integrate the NED velocity error (setpoint - estimate) and return the acceleration setpoint
// of the integrators in NED. Call once per loop; posSetItermSaturation() pauses the integration.
fp_vector_t posIntegralAccNed(const fp_vector_t *velErrorNed, timeUs_t current) {
    if (posActiveAttitudeMapping() == POSITION_ATTITUDE_MAPPING_DF) {
        // DF is incremental (measured minus modelled force): it rejects constant forces itself, so no integral
        resetIterms();
        const fp_vector_t zero = { .V.X = 0.f, .V.Y = 0.f, .V.Z = 0.f };
        return zero;
    }
    if (posRuntime.integral_frame == POSITION_INTEGRAL_FRAME_BODY) {
        return posIntegralAccNedBody(velErrorNed, current);
    }

    const bool useHeading = (posRuntime.integral_frame == POSITION_INTEGRAL_FRAME_NED_HEADING);
    const float psi = useHeading ? hoverHeading() : 0.f;
    const float cPsi = cos_approx(psi);
    const float sPsi = sin_approx(psi);

    static timeUs_t lastCall = 0;
    timeDelta_t delta = cmpTimeUs(current, lastCall);
    if ((lastCall > 0) && (delta > 0) && (delta < 50000)) {
        const float dt = delta * 1e-6f;
        if (!accSpXYSaturated) {
            velIErrorNed.V.X += dt * velErrorNed->V.X;
            velIErrorNed.V.Y += dt * velErrorNed->V.Y;
            if (useHeading) {
                // NED -> heading frame
                velIErrorHeading.V.X += dt * ( cPsi * velErrorNed->V.X + sPsi * velErrorNed->V.Y);
                velIErrorHeading.V.Y += dt * (-sPsi * velErrorNed->V.X + cPsi * velErrorNed->V.Y);
            }
        }
        if (!accSpZSaturated) {
            velIErrorNed.V.Z += dt * velErrorNed->V.Z;
        }

        VEC3_CONSTRAIN_XY_LENGTH(velIErrorNed, posRuntime.horz_max_iterm);
        velIErrorNed.V.Z = constrainf(velIErrorNed.V.Z, -posRuntime.vert_max_iterm, posRuntime.vert_max_iterm);
        VEC3_CONSTRAIN_XY_LENGTH(velIErrorHeading, posRuntime.horz_body_max_iterm);
    }
    lastCall = current;

    // heading frame -> NED
    const float headingI = useHeading ? posRuntime.horz_body_i : 0.f;
    const float accHeadingX = velIErrorHeading.V.X * headingI;
    const float accHeadingY = velIErrorHeading.V.Y * headingI;
    fp_vector_t acc;
    acc.V.X = velIErrorNed.V.X * posRuntime.horz_i + cPsi * accHeadingX - sPsi * accHeadingY;
    acc.V.Y = velIErrorNed.V.Y * posRuntime.horz_i + sPsi * accHeadingX + cPsi * accHeadingY;
    acc.V.Z = velIErrorNed.V.Z * posRuntime.vert_i;
    return acc;
}

// anti-windup: pause integration while the (unconstrained) acceleration setpoint exceeds the limits
void posSetItermSaturation(const fp_vector_t *accSpNed) {
    const positionLimits_t *lim = posLimits();
    accSpXYSaturated = hypotf(accSpNed->V.X, accSpNed->V.Y) > lim->horz_max_a;
    accSpZSaturated = (accSpNed->V.Z < -lim->vert_max_a_up) || (accSpNed->V.Z > lim->vert_max_a_down);
}

void posArrestMotion(void) {
    posRuntime.arrest_motion = true;
    posSpNed.valid = true;
    resetIterms();
}

void posArrestZMotionOnly(void) {
    posRuntime.arrest_motion = true;
    posRuntime.arrest_z_motion_only = true;
    posSpNed.valid = true;
    resetIterms();
}

void updatePosCtl(timeUs_t current) {
    timeDelta_t timeInDeadreckoning = cmpTimeUs(current, posMeasNed.time_us);
    static bool latch_descend = false;
    static bool manual_takeover = false;

    updateExtModelWaypoints();
    updateWaypointMode();
    bool autoMode = FLIGHT_MODE(WAYPOINT_MODE);
#ifdef USE_TRAJECTORY_TRACKER
    updateTrajectoryMode(current);
    autoMode |= trajectoryRunActive();
#endif

    if (manual_takeover && (posSpNed.valid || waypointRunActive)) {
        // no more manual control because new setpoint received
        // reset sticks, so that we can detect new stick movement later
        manual_takeover = false;
        setSticksReference();
    } else if (!manual_takeover && ARMING_FLAG(ARMED) && posRuntime.stick_takeover
            && !autoMode && haveSticksMoved()) {
        // stick takeover is never allowed in waypoint mode or the trajectory sequence
        manual_takeover = true;
        posSpNed.valid = false;
#ifdef USE_TRAJECTORY_TRACKER
        if (isActiveTrajectoryTracker()) {
            stopTrajectoryTracker();
        }
#endif
    }

    static timeUs_t lastHoldSpTimeUs = 0;
    bool spinTracking = false; // trajectory tracker spin mode is in control (wind estimator samples)
#ifdef USE_GEOFENCE
    if (geofenceAction == GEOFENCE_ACTION_HOLD) {
        if ((lastHoldSpTimeUs > 0) && (
                (cmpTimeUs(posSpNed.time_us, lastHoldSpTimeUs) && posSpNed.valid) // new setpoint sent from somewhere
                || (manual_takeover)                                              // or manual takeover
            )) 
        {
            geofenceClearHold();
            lastHoldSpTimeUs = 0;
        }
    }
#else
    UNUSED(lastHoldSpTimeUs);
#endif

    if ( latch_descend
            || (!posSpNed.valid && !manual_takeover) || !isConvergedEkf()
            || (timeInDeadreckoning > DEADRECKONING_TIMEOUT_DESCEND_SLOWLY_US) ) {
        // panic and level craft in slight downwards motion
        accSpNedFromPos.V.X = 0.f;
        accSpNedFromPos.V.Y = 0.f;
        accSpNedFromPos.V.Z = 2.f; // slight downwards motion
        rateSpBodyFromPos.V.X = 0.f;
        rateSpBodyFromPos.V.Y = 0.f;
        rateSpBodyFromPos.V.Z = 0.f;
        posSpNed.trackPsi = false;

        // latch reactivation until new arming cycle or non-position mode.
        // Not while idling in hand before a throw: the throw makes a setpoint
        bool idleBeforeThrow = false;
#ifdef USE_THROW_TO_ARM
        idleBeforeThrow = throwHoldsIdle();
#endif
        latch_descend = ARMING_FLAG(ARMED) && FLIGHT_MODE(POSITION_MODE) && !idleBeforeThrow;
    } else if (timeInDeadreckoning > DEADRECKONING_TIMEOUT_HOLD_POSITION_US
#ifdef USE_GEOFENCE
                || (geofenceAction == GEOFENCE_ACTION_HOLD)
                || (geofenceAction == GEOFENCE_ACTION_DESCEND)
#endif
        ) {
        // more than 2 sec but less than 3.5 seconds --> arrest motion
#ifdef USE_TRAJECTORY_TRACKER
        updateTrajectoryTracker(current);
        if (isActiveTrajectoryTracker() && !isActiveTrajectoryTrackerRecovery()) {
            stopTrajectoryTracker();
        }
        if (isActiveTrajectoryTrackerRecovery()) {
            lastHoldSpTimeUs = current;
        } else 
#endif
        {
            posSpNed.pos = posEstNed; // hold position
            posSpNed.vel.V.X = 0.;
            posSpNed.vel.V.Y = 0.;
            posSpNed.vel.V.Z = 0.;
            posSpNed.valid = true; // simulate new message
            posSpNed.time_us = current - 1; // avoid case that messages are in sync (e.g. simulation)
            lastHoldSpTimeUs = posSpNed.time_us;
            posGetVelSpNedFromPosSp();

#ifdef USE_GEOFENCE
            if (geofenceAction == GEOFENCE_ACTION_DESCEND) {
                posSpNed.vel.V.Z = 1.; // 1 m/s downwards
            }
#endif

            posGetAccSpNed(current);
            rateSpBodyFromPos.V.X = 0; // TODO: implement weathervaning?
            rateSpBodyFromPos.V.Y = 0;
            rateSpBodyFromPos.V.Z = 0;
        }
    } else {
        // not deadreckoning for too long, setpoint valid. lets fly
        if ( (!ARMING_FLAG(ARMED)) || (!FLIGHT_MODE(POSITION_MODE | GPS_RESCUE_MODE)) ) {
            resetIterms();
        }
#ifdef USE_THROW_TO_ARM
        if (throwHoldsIdle()) {
            resetIterms(); // motors idle in hand, nothing to integrate
        }
#endif

#ifdef USE_TRAJECTORY_TRACKER
        // use acc and body rate setpoints from trajectory tracker if it is active
        updateTrajectoryTracker(current);
        spinTracking = isActiveSpinTrajectoryTracker() && !manual_takeover;
        if (!isActiveTrajectoryTracker() || manual_takeover)
#endif
        {
            if (manual_takeover) {
                posGetVelSpNedFromSticks();

                // yaw stuff
                posSpNed.trackPsi = false;
                rateSpBodyFromPos = extrinsicYaw(DEGREES_TO_RADIANS(getSetpointRate(YAW)));
            } else if (posRuntime.arrest_motion) {
                // just command zero velocity until it is reached
                if (posRuntime.arrest_z_motion_only && posSpNed.valid) {
                    posGetVelSpNedFromPosSp();
                    posSpNed.vel.V.Z = 0.f;
                } else {
                    posRuntime.arrest_z_motion_only = false;
                    posSpNed.vel.V.X = 0.f;
                    posSpNed.vel.V.Y = 0.f;
                    posSpNed.vel.V.Z = 0.f;
                }
                posSpNed.trackPsi = false;
                rateSpBodyFromPos.V.X = 0;
                rateSpBodyFromPos.V.Y = 0;
                rateSpBodyFromPos.V.Z = 0;
#define ARREST_MOTION_VEL_THRESHOLD 0.5f
                if (VEC3_LENGTH(velEstNed) < ARREST_MOTION_VEL_THRESHOLD) {
                    posRuntime.arrest_motion = false;
                    if (posRuntime.arrest_z_motion_only) {
                        posSpNed.pos.V.Z = posEstNed.V.Z;
                    } else {
                        posSpNed.pos = posEstNed; // reset position setpoint to current position
                    }
                    posSpNed.valid = true; // simulate new message
                    posSpNed.time_us = current;
                    resetIterms();
                }
            } else {
                // normal position control
                posGetVelSpNedFromPosSp();
                rateSpBodyFromPos.V.X = 0; // TODO: implement weathervaning?
                rateSpBodyFromPos.V.Y = 0;
                rateSpBodyFromPos.V.Z = 0;
            }

            // convert velocity setpoint to acceleration setpoint
            posGetAccSpNed(current);
        }
    }

#ifdef USE_TRAJECTORY_TRACKER
    updateWindEstimator(current, spinTracking && ARMING_FLAG(ARMED), getSpinRateTrajectoryTracker());
#else
    UNUSED(spinTracking);
#endif

    // map acceleration setpoint to attitude and thrust setpoints (position_attitude_mapping, or DF
    // with the companion's model, posActiveAttitudeMapping())
    switch (posActiveAttitudeMapping()) {
        case POSITION_ATTITUDE_MAPPING_INDI:
            posGetAttSpNedAndSpfSpBody_INDI(current);
            break;
        case POSITION_ATTITUDE_MAPPING_DF:
            posGetAttSpNedAndSpfSpBody_DF(current);
            break;
        case POSITION_ATTITUDE_MAPPING_NDI:
        default:
            posGetAttSpNedAndSpfSpBody(current);
            break;
    }
}

static void posTurnKeepSpeed(const fp_vector_t *posError);

void posGetVelSpNedFromPosSp(void) {
    // precalculations
    const positionGains_t *gains = posGains();
    float horzPCasc = gains->horz_p / gains->horz_d; // emulate parallel PD with Casc system
    float vertPCasc = gains->vert_p / gains->vert_d; // emulate parallel PD with Casc system

    // pos error = pos setpoint - pos estimate
    fp_vector_t posError = posSpNed.pos;
    VEC3_SCALAR_MULT_ADD(posError, -1.0f, posEstNed); // posMeasNed.pos

    // vel setpoint = posGains * posError
    posSpNed.vel.V.X = posError.V.X * horzPCasc;
    posSpNed.vel.V.Y = posError.V.Y * horzPCasc;
    posSpNed.vel.V.Z = posError.V.Z * vertPCasc;

    // constrain magnitude here
    const positionLimits_t *lim = posLimits();
    VEC3_CONSTRAIN_XY_LENGTH(posSpNed.vel, lim->horz_max_v);

    posSpNed.vel.V.Z = constrainf(posSpNed.vel.V.Z, -lim->vert_max_v_up, lim->vert_max_v_down);

    // the waypoint limit is a ground speed: it limits only the horizontal setpoint. Scaling the
    // whole vector let a large horizontal error squash the altitude correction (the craft
    // ballooned away on the wing's lift); the vertical setpoint is limited above
    const float waypointVelocityLimit = activeWaypointVelocityLimit();
    if (waypointVelocityLimit > 0.f) {
        VEC3_CONSTRAIN_XY_LENGTH(posSpNed.vel, waypointVelocityLimit);
    }

    posTurnKeepSpeed(&posError);
}

// position_turn_min_speed: turn instead of braking in forward flight.
// The velocity loop treats a new direction of the setpoint like any other velocity error, so a
// waypoint at 90 deg to the flight path asks for as much deceleration along the path as lateral
// acceleration (and both share position_max_horizontal_accel): a winged craft loses its speed in
// the turn. Above turn_min_v ground speed, the horizontal setpoint is rewritten in the course
// frame of the velocity estimate (t along, n to the right):
// - along t: not below the current speed while the setpoint is off course; blended linearly to the
//   commanded value as the course error goes from POS_TURN_ALIGN_DEG to 0. So the craft slows down
//   (to a slower leg, or to a waypoint to hold) only once it points the right way.
//   Exception: if the position setpoint lies inside the circle the craft can turn at this speed, it
//   would be orbited forever (the waypoint tolerance is smaller than the turn radius). The speed kept
//   is then limited to the one whose turn circle (at POS_TURN_ACC_FRACTION * horz_max_a) passes
//   through the setpoint, V^2 = a * d / (2 |sin(course error)|), so the craft slows down as much as
//   needed to make the turn, and no more. That assumes the craft flies the lateral acceleration; if
//   it doesn't (the DF SIL flies about a quarter of it), it still orbits. So once the course has
//   turned more than POS_TURN_ORBIT_DEG towards the same setpoint, the speed is no longer kept
//   (normal velocity control, which brakes) until the position setpoint moves.
// - along n: the lateral part of the setpoint, with the course error clamped to 90 deg (a setpoint
//   behind the craft is a turn, not a stop) and at least the current speed (limited like along by the
//   turn circle), so the turn is flown at the lateral acceleration limit (turn rate =
//   position_max_horizontal_accel / speed).
// The turn direction is latched while the setpoint is more than POS_TURN_LATCH_DEG off course, so
// it doesn't flip near 180 deg. Ground speed, not airspeed: turning downwind at constant ground
// speed still loses airspeed. Not applied to arrest motion, stick control or the trajectory tracker.
#define POS_TURN_ALIGN_DEG 30.f
#define POS_TURN_LATCH_DEG 150.f
#define POS_TURN_HYSTERESIS 1.f // m/s below turn_min_v to leave the turn mode
#define POS_TURN_ACC_FRACTION 0.5f // of horz_max_a, lateral acceleration assumed for the turn circle
#define POS_TURN_ORBIT_DEG 270.f
static void posTurnKeepSpeed(const fp_vector_t *posError)
{
    static bool active = false;
    static float turnDir = 0.f; // +1 right, -1 left, 0 not latched
    static float turned = 0.f;  // rad, course change while active, since the setpoint last moved
    static float coursePrev;
    static bool orbiting = false;
    static float spNorthPrev, spEastPrev;

    if ((fabsf(posSpNed.pos.V.X - spNorthPrev) > 0.01f) || (fabsf(posSpNed.pos.V.Y - spEastPrev) > 0.01f)) {
        spNorthPrev = posSpNed.pos.V.X;
        spEastPrev = posSpNed.pos.V.Y;
        turned = 0.f;
        orbiting = false;
    }

    const float speed = VEC3_XY_LENGTH(velEstNed);
    const float vMin = posRuntime.turn_min_v;
    const bool wasActive = active;
    active = (vMin > 0.f) && ARMING_FLAG(ARMED)
        && (speed > (active ? (vMin - POS_TURN_HYSTERESIS) : vMin));
    const float spSpeed = VEC3_XY_LENGTH(posSpNed.vel);
    if (!active || (spSpeed < 1e-3f)) {
        active = false;
        turnDir = 0.f;
        turned = 0.f;
        return;
    }

    const float course = atan2_approx(velEstNed.V.Y, velEstNed.V.X);
    if (wasActive) {
        float dCourse = course - coursePrev;
        dCourse -= (dCourse > M_PIf) ? 2.f * M_PIf : ((dCourse < -M_PIf) ? -2.f * M_PIf : 0.f);
        turned += dCourse;
    }
    coursePrev = course;
    if (fabsf(turned) > DEGREES_TO_RADIANS(POS_TURN_ORBIT_DEG)) {
        orbiting = true;
    }
    if (orbiting) {
        return;
    }

    // course frame: t along the ground velocity, n = t turned 90 deg right (NED)
    const float tX = velEstNed.V.X / speed;
    const float tY = velEstNed.V.Y / speed;
    const float spAlong = posSpNed.vel.V.X * tX + posSpNed.vel.V.Y * tY;
    const float spRight = -posSpNed.vel.V.X * tY + posSpNed.vel.V.Y * tX;
    const float courseError = atan2_approx(spRight, spAlong); // rad, positive: setpoint to the right

    if ((turnDir == 0.f) || (fabsf(courseError) < DEGREES_TO_RADIANS(POS_TURN_LATCH_DEG))) {
        turnDir = (courseError >= 0.f) ? 1.f : -1.f;
    }
    float error = turnDir * courseError; // in the turn direction, [0, 2 pi)
    if (error < 0.f) {
        error += 2.f * M_PIf;
    }
    const float errorClamped = MIN(error, 0.5f * M_PIf);

    // fastest speed at which the turn circle still reaches the position setpoint
    const float distance = hypotf(posError->V.X, posError->V.Y);
    const float sinError = fabsf(sin_approx(error));
    const float reachSq = POS_TURN_ACC_FRACTION * posLimits()->horz_max_a * distance;
    const float keep = (2.f * sq(speed) * sinError > reachSq) ? sqrtf(reachSq / (2.f * sinError)) : speed;

    const float commanded = MIN(speed, spSpeed);
    const float offCourse = constrainf(error / DEGREES_TO_RADIANS(POS_TURN_ALIGN_DEG), 0.f, 1.f);
    const float along = MAX(spSpeed * cos_approx(errorClamped),
                            commanded + MAX(keep - commanded, 0.f) * offCourse);
    // at most the speed whose turn circle reaches the setpoint, like along: with the current speed the
    // setpoint keeps its magnitude and the craft orbits a waypoint it overshot (a hold waypoint)
    const float right = turnDir * MAX(spSpeed, MIN(speed, keep)) * sin_approx(errorClamped);

    posSpNed.vel.V.X = along * tX - right * tY;
    posSpNed.vel.V.Y = along * tY + right * tX;
}

void posGetVelSpNedFromSticks(void) {
    static fp_vector_t velEstNedFilt = {0};
    static bool useVelocityBearing = false;

#define POSCTL_VEL_BEARING_THRESH_CMS 300

    // get velocity setpoints from sticks in body frame
    const positionLimits_t *lim = posLimits();
    float velSpBodyX = -getRcDeflection(PITCH) * lim->horz_max_v;
    float velSpBodyY = getRcDeflection(ROLL) * lim->horz_max_v;

    // hysteresis: enter velocity-bearing when speed > 3.0 m/s, exit when < 2.5 m/s
    velEstNedFilt.V.X = biquadFilterApply(&posVelFilter[0], velEstNed.V.X);
    velEstNedFilt.V.Y = biquadFilterApply(&posVelFilter[1], velEstNed.V.Y);
    float xy_groundspeed = VEC3_XY_LENGTH(velEstNedFilt);
    if (useVelocityBearing) {
        if (xy_groundspeed < (POSCTL_VEL_BEARING_THRESH_CMS*0.01f - 0.5f)) {
            useVelocityBearing = false;
        }
    } else {
        if (xy_groundspeed > (POSCTL_VEL_BEARING_THRESH_CMS*0.01f)) {
            useVelocityBearing = true;
        }
    }

    // use inferred bearing angle to convert to NED frame
    float cPsi, sPsi;
    if (useVelocityBearing && (xy_groundspeed > 1e-6f)) {
        cPsi = velEstNedFilt.V.X / xy_groundspeed;
        sPsi = velEstNedFilt.V.Y / xy_groundspeed;
    } else {
        float Psi = getYawWithoutSingularity();
        cPsi = cos_approx(Psi);
        sPsi = sin_approx(Psi);
    }

    // convert sticks
    posSpNed.vel.V.X = velSpBodyX * cPsi - velSpBodyY * sPsi;
    posSpNed.vel.V.Y = velSpBodyX * sPsi + velSpBodyY * cPsi;

    // vertical velocity from throttle
    float normThrottle = (rcCommand[THROTTLE] - 1000.f) * 1e-3f; // 0..1
    normThrottle -= 0.5f; // -0.5 .. +0.5
    normThrottle *= 2.f; // -1 .. +1
    posSpNed.vel.V.Z = (normThrottle) > 0 ? (-normThrottle * lim->vert_max_v_up) : (-normThrottle * lim->vert_max_v_down);
}

// position_velocity_ramp: rate limit of the velocity setpoint (posSpNed.vel), so a new waypoint
// or leg does not step the velocity setpoint and with it the acceleration setpoint (horz_d * step).
// Slowing down is not limited: the previous setpoint is first shrunk to the new speed, and only
// the remaining change (speeding up, turning) is limited to vel_ramp. So the ramp never delays
// braking at a waypoint. It starts from the velocity estimate when the loop takes over (after
// the trajectory tracker, the descend mode, or when disarmed).
#define POS_VEL_RAMP_RESTART_US 100000
static void posRampVelSp(timeUs_t current)
{
    static fp_vector_t velSpRamped;
    static timeUs_t lastUs = 0;

    const bool restart = (lastUs == 0) || (cmpTimeUs(current, lastUs) > POS_VEL_RAMP_RESTART_US)
        || !ARMING_FLAG(ARMED);
    const float dt = restart ? 0.f : cmpTimeUs(current, lastUs) * 1e-6f;
    lastUs = current;

    if (posRuntime.vel_ramp <= 0.f) {
        velSpRamped = posSpNed.vel;
        return;
    }
    if (restart) {
        velSpRamped = velEstNed;
    }

    // slowing down is free
    const float speedPrev = VEC3_LENGTH(velSpRamped);
    const float speedNew = VEC3_LENGTH(posSpNed.vel);
    if ((speedNew < speedPrev) && (speedPrev > 1e-6f)) {
        VEC3_SCALAR_MULT(velSpRamped, speedNew / speedPrev);
    }

    // the rest of the change is limited
    fp_vector_t delta = posSpNed.vel;
    VEC3_SCALAR_MULT_ADD(delta, -1.0f, velSpRamped);
    const float deltaLength = VEC3_LENGTH(delta);
    const float maxDelta = posRuntime.vel_ramp * dt;
    if (deltaLength > maxDelta) {
        VEC3_SCALAR_MULT(delta, maxDelta / deltaLength);
    }
    VEC3_SCALAR_MULT_ADD(velSpRamped, 1.0f, delta);

    posSpNed.vel = velSpRamped;
}

void posGetAccSpNed(timeUs_t current) {
    // if (cmpTimeUs(current, 6000000) > 0) {
    //     posSpNed.vel.V.X = 0.f;
    //     posSpNed.vel.V.Y = 10.f;
    //     posSpNed.vel.V.Z = 0.f;
    // }

    posRampVelSp(current);

    // vel error = vel setpoint - vel estimate
    fp_vector_t velError = posSpNed.vel;

    VEC3_SCALAR_MULT_ADD(velError, -1.0f, velEstNed);

    const fp_vector_t accI = posIntegralAccNed(&velError, current);

    const positionGains_t *gains = posGains();
    accSpNedFromPos.V.X = velError.V.X * gains->horz_d  +  accI.V.X;
    accSpNedFromPos.V.Y = velError.V.Y * gains->horz_d  +  accI.V.Y;
    accSpNedFromPos.V.Z = velError.V.Z * gains->vert_d  +  accI.V.Z;

    // limit such that max acceleration likely results in bank angle below 40 deg
    // but log if acceleration saturated, so we can pause error integration
    posSetItermSaturation(&accSpNedFromPos);
    posConstrainAccSp(&accSpNedFromPos);
}

// acceleration setpoint limits of the position profile (position control and trajectory tracker)
void posConstrainAccSp(fp_vector_t *accSpNed) {
    const positionLimits_t *lim = posLimits();
    const float horz = hypotf(accSpNed->V.X, accSpNed->V.Y);
    if (horz > lim->horz_max_a) {
        accSpNed->V.X *= lim->horz_max_a / horz;
        accSpNed->V.Y *= lim->horz_max_a / horz;
    }
    accSpNed->V.Z = constrainf(accSpNed->V.Z, -lim->vert_max_a_up, lim->vert_max_a_down);
}


bool isWeathervane = false;

// TODO
// 1. velocity control..
// 2. weathervaning

#endif // USE_LOCAL_POSITION

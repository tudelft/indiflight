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


#include "common/maths.h"
#include "common/time.h"
#include "config/config.h"

#pragma once

typedef enum {
    POSITION_ATTITUDE_MAPPING_NDI = 0,  // multirotor dynamic inversion (pos_att_ndi.c)
    POSITION_ATTITUDE_MAPPING_INDI,     // incremental, hybrids, untested (pos_att_indi.c)
    POSITION_ATTITUDE_MAPPING_DF,       // differential flatness, Tal (2022), tailsitter model (pos_att_df.c)
} position_attitude_mapping_t;

typedef enum {
    POSITION_INTEGRAL_FRAME_BODY = 0,   // one integrator in the tilted hover frame, as before 2026-12 (pos_ctl.c)
    POSITION_INTEGRAL_FRAME_NED,        // one integrator in NED
    POSITION_INTEGRAL_FRAME_NED_HEADING, // NED integrator plus a horizontal heading-frame one (horz_body_i)
} position_integral_frame_t;

#define POSITION_CONTROL_RATE_HZ 500 // TASK_POS_CTL (tasks.c), also in the MOCKUP (mockup/main.c)
#define POSITION_DF_MAX_ACT 8 // actuators in the DF thrust model (position_df_k)
#define POSITION_WAYPOINT_PLAN_COUNT 3 // position_waypoint_plan

typedef struct positionProfile_s {
    uint8_t horz_p; // m/s/s per m * 10
    uint8_t horz_i; // m/s/s per m/s * s  * 10
    uint8_t horz_d; // m/s/s per m/s * 10
    uint16_t horz_max_v; // cm/s 
    uint16_t horz_max_a; // cm/s/s  FIXME: are box shaped constraints what we want?
    uint8_t max_tilt;   // in automatic flight in deg (0, 180)
    uint8_t vert_p; // m/s/s per m * 10
    uint8_t vert_i; // m/s/s per m/s * s  * 10
    uint8_t vert_d; // m/s/s per m/s * 10
    uint16_t vert_max_v_up; // cm/s 
    uint16_t vert_max_v_down; // cm/s 
    uint16_t vert_max_a_up; // cm/s/s
    uint16_t vert_max_a_down; // cm/s/s
    uint8_t yaw_p; // deg/s per deg * 10
    uint8_t weathervane_p; // deg/s per deg * 10
    uint16_t weathervane_min_v; // cm/s min speed to use weathervaneing
    uint8_t use_spf_attenuation;  // bool: enable correcting thrust setpoint if target attitude has not yet been reached
    uint8_t stick_takeover;       // bool: moving the sticks while armed aborts automatic flight (manual takeover)
    uint8_t attitude_mapping;     // position_attitude_mapping_t: acceleration setpoint to attitude/thrust (pos_att_*.c)
    uint8_t waypoints_into_wind;  // bool: turn the waypoint plan so its headwind legs point into the estimated wind (needs a valid wind estimate)
    // --- inaccessible from CLI / dump files for now (the iterm limits: see position_max_horizontal_iterm and position_max_vertical_iterm)
    uint16_t vert_max_iterm; // cm/s, integral of the velocity error (times s). Also limits the body z integral, see position_max_vertical_iterm
    uint16_t horz_max_iterm; // cm/s, integral of the velocity error (times s), NED integrator
    uint8_t horz_body_i;           // m/s/s per m/s * s * 10: horizontal integrator in the heading frame (craft-fixed forces), see pos_ctl.c
    uint16_t horz_body_max_iterm;  // cm/s, limit of the heading frame integrator
    uint8_t integral_frame;        // position_integral_frame_t
    uint8_t waypoint_plan;         // 0: positionWaypoints, 1: positionWaypointsLong, 2: positionWaypointsAero (pos_ctl.c), latched when a plan starts
    uint16_t vel_ramp;             // cm/s/s, rate limit of the velocity setpoint of the position loop, 0 = off (pos_ctl.c, posRampVelSp)
    uint16_t turn_min_v;           // cm/s, above this ground speed a change of course is flown as a turn at constant speed, 0 = off (pos_ctl.c, posTurnKeepSpeed)
    // DF craft model (pos_att_df.c), per mass, so the absolute mass is not needed:
    int16_t df_phi[9];                     // 1/m * 1e4: aero model, row major 3x3 in the hover frame (spf = -|v| * PHI * v_body)
    uint16_t df_k[POSITION_DF_MAX_ACT];    // (m/s^2)/(rad/s)^2 * 1e9: thrust per omega^2 of each actuator along -z of the hover frame, 0 = not a thrust source. Set by the learner
    // speed and acceleration limits while DF is the active mapping (posActiveAttitudeMapping()); the
    // horz_max_v ... vert_max_a_down above are those of NDI and INDI
    uint16_t df_horz_max_v; // cm/s
    uint16_t df_horz_max_a; // cm/s/s
    uint16_t df_vert_max_v_up; // cm/s
    uint16_t df_vert_max_v_down; // cm/s
    uint16_t df_vert_max_a_up; // cm/s/s
    uint16_t df_vert_max_a_down; // cm/s/s
    // P and D gains while DF is the active mapping (posGains()); horz_p ... vert_d above are those of NDI and
    // INDI. DF has no I term (it is incremental)
    uint8_t df_horz_p; // m/s/s per m * 10
    uint8_t df_horz_d; // m/s/s per m/s * 10
    uint8_t df_vert_p; // m/s/s per m * 10
    uint8_t df_vert_d; // m/s/s per m/s * 10
} positionProfile_t;

typedef struct positionWaypoint_s {
    fp_vector_t location; // local cartesian NED coordinates in m
    float tolerance; // horizontal acceptance radius in m
    float heightTolerance; // vertical acceptance distance in m
    float velocityLimit; // maximum waypoint velocity in m/s
    float heading; // yaw setpoint in rad; if > 0, yaw is tracked (trackPsi), otherwise yaw is free
} positionWaypoint_t;

// speed and acceleration limits of the position loop, one set per mapping (posLimits())
typedef struct positionLimits_s {
    float horz_max_v; // m/s
    float horz_max_a; // m/s/s
    float vert_max_v_up; // m/s
    float vert_max_v_down; // m/s
    float vert_max_a_up; // m/s/s
    float vert_max_a_down; // m/s/s
} positionLimits_t;

// P and D gains of the position loop (and the trajectory tracker), one set per mapping (posGains())
typedef struct positionGains_s {
    float horz_p; // m/s/s per m
    float horz_d; // m/s/s per m/s
    float vert_p; // m/s/s per m
    float vert_d; // m/s/s per m/s
} positionGains_t;

typedef struct positionRuntime_s {
    positionGains_t gains_ndi; // NDI and INDI: position_horizontal_p ... position_vertical_d
    positionGains_t gains_df;  // DF: position_df_horizontal_p ... position_df_vertical_d
    float horz_i; // m/s/s per m/s * s
    positionLimits_t lim_ndi; // NDI and INDI: position_max_horizontal_speed ... position_max_downwards_accel
    positionLimits_t lim_df;  // DF: position_df_max_horizontal_speed ... position_df_max_downwards_accel
    float max_tilt;   // rad
    float horz_max_iterm; // m/s
    float horz_body_i; // m/s/s per m/s * s
    float horz_body_max_iterm; // m/s
    position_integral_frame_t integral_frame;
    uint8_t waypoint_plan;
    float vel_ramp; // m/s/s, 0 = off
    float turn_min_v; // m/s, 0 = off
    float df_phi[3][3]; // 1/m
    float df_k[POSITION_DF_MAX_ACT]; // (m/s^2)/(rad/s)^2
    float vert_i; // m/s/s per m/s * s
    float vert_max_iterm; // m/s
    float yaw_p; // deg/s per deg
    float weathervane_p; // deg/s per deg
    float weathervane_min_v; // m/s min speed to use weathervaneing
    bool use_spf_attenuation;
    bool stick_takeover;
    position_attitude_mapping_t attitude_mapping;
    bool waypoints_into_wind;
    bool arrest_motion; // if true, command zero velocity until it is reached
    bool arrest_z_motion_only; // if true, only command zero velocity in z direction
} positionRuntime_t;

#define POSITION_PROFILE_COUNT 3
PG_DECLARE_ARRAY(positionProfile_t, POSITION_PROFILE_COUNT, positionProfiles);

void posCtlInit(void);

#define DEADRECKONING_TIMEOUT_HOLD_POSITION_US  2000000  // 1 sec
#define DEADRECKONING_TIMEOUT_DESCEND_SLOWLY_US 3500000  // 2.5 sec

extern positionRuntime_t posRuntime;
void initPositionRuntime();
void changePositionProfile(uint8_t profileIndex);

extern fp_vector_t accSpNedFromPos;
extern fp_quaternion_t attSpNedFromPos;
extern fp_vector_t spfSpBodyFromPos;
extern fp_vector_t rateSpBodyFromPos;

void resetIterms();
position_attitude_mapping_t posActiveAttitudeMapping(void);
const positionLimits_t *posLimits(void); // the limits of the active mapping
const positionGains_t *posGains(void);   // the P and D gains of the active mapping
bool posWaypointAeroPlanPending(void); // core.c: switch WAYPOINT_MODE back on for the aero plan
fp_vector_t posIntegralAccNed(const fp_vector_t *velErrorNed, timeUs_t current);
void posSetItermSaturation(const fp_vector_t *accSpNed);
void posConstrainAccSp(fp_vector_t *accSpNed);
void posArrestMotion();
void posArrestZMotionOnly();
void updatePosCtl(timeUs_t current);
void posGetVelSpNedFromPosSp(void);
void posGetVelSpNedFromSticks(void);
void posGetAccSpNed(timeUs_t current);

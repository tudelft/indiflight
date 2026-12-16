/*
 *
 *
 * Copyright 2023, 2024 Robin Ferede (Delft University of Technology)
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

#include "trajectory_tracker.h"

#include <math.h>
#include "common/maths.h"
#include "flight/ahrs.h"
#include "flight/ekf.h"
#include "io/local_pos.h"
#include "flight/indi.h"
#include "pos_ctl.h"
#include "fc/runtime_config.h"
#include "flight/wind_estimator.h"


#ifdef USE_TRAJECTORY_TRACKER

#ifndef USE_LOCAL_POSITION
#error "USE_TRAJECTORY_TRACKER only works in combination with USE_LOCAL_POSITION"
#endif

// state of trajectory tracker:
bool tt_active = false;

// origin
fp_vector_t tt_origin = {0};
float tt_z = -1.5f;

// acceleration and yaw rate setpoints
float tt_acc_sp[3] = {0};

// reference trajectory
float tt_pos_ref[3] = {0};
float tt_vel_ref[3] = {0};
float tt_acc_ref[3] = {0};
float tt_yaw_ref = 0.;
float tt_yaw_rate_ref = 0.;
bool tt_track_heading = false;

// spin mode: hover at origin while yawing at a constant rate (radius 0 spiral)
// tt_speed_factor is then the yaw rate in rad/s, not m/s / tt_R
bool tt_spin_mode = false;
float tt_spin_yaw0 = 0.0f;

// time stuff
float tt_speed_factor = 0.0f;
float tt_progress = 0.0f;
float tt_time = 0.0f;
timeUs_t last = 0;

// gains
// float tt_yaw_gain = 1.0;

// yaw rate change per keypress in spin mode, rad/s: one +-0.5 key step is 2*pi/100 rad/s, so 10 presses give 10 s per turn
#define TT_SPIN_RATE_STEP (2.0f * M_PIf / 50.0f)

// radius of circular trajectory
float tt_R = 1.0f;

// recovery algorithm
bool tt_recovery_active = false;

struct recovery_problem {
    float R;         // radius of circular trajectory for recovery
    float theta0;    // starting angle along the cicle
    float omega0;    // starting angular velocity
    float tf;        // time when recovery should be finished
} tt_recovery_problem;

void initRecoveryMode(void) {
    // check current position to determine the radius of the recovery trajectory
    float x = posEstNed.V.X;
    float y = posEstNed.V.Y;
    tt_recovery_problem.R = sqrtf(x*x + y*y);

    // final time hardcoded
    tt_recovery_problem.tf = 2.0f;

    // make sure radius is less then 4.0
    if (tt_recovery_problem.R > 4.0) {
        tt_recovery_problem.R = 4.0;
    }

    // get starting angle
    tt_recovery_problem.theta0 = atan2f(y, x);

    // get starting angular velocity
    float vx = velEstNed.V.X;
    float vy = velEstNed.V.Y;
    float v_perp = (-y*vx + x*vy)/tt_recovery_problem.R;
    tt_recovery_problem.omega0 = v_perp/tt_recovery_problem.R;

    // set time to zero
    tt_time = 0.0f;

    // set active to true
    tt_active = true;
    tt_recovery_active = true;
}

void getRefsRecoveryTrajectory(float t) {
    // get stuff from recovery problem into floats (for readability)
    float R = tt_recovery_problem.R;
    float theta0 = tt_recovery_problem.theta0;
    float omega0 = tt_recovery_problem.omega0;
    float tf = tt_recovery_problem.tf;

    // safety check
    if (t > tf) {
        t = tf;
    }

    float omega = omega0*(1.0f - t/tf);                 // angular velocity
    float theta = theta0 + omega0*(t - 0.5f*t*t/tf);    // angle along the circle
    theta = wrapPif(theta);

    // position refs
    tt_pos_ref[0] = tt_origin.V.X + R*cosf(theta);
    tt_pos_ref[1] = tt_origin.V.Y + R*sinf(theta);
    tt_pos_ref[2] = tt_origin.V.Z;

    // velocity refs
    tt_vel_ref[0] = -R*sinf(theta)*omega;
    tt_vel_ref[1] = R*cosf(theta)*omega;
    tt_vel_ref[2] = 0.0f;

    // acceleration refs
    tt_acc_ref[0] = -R*cosf(theta)*omega*omega -R*sinf(theta)*(-omega0/tf);
    tt_acc_ref[1] = -R*sinf(theta)*omega*omega +R*cosf(theta)*(-omega0/tf);
    tt_acc_ref[2] = 0.0f;

    // heading (we dont want to track that in recovery though)
    tt_yaw_ref = theta;
    tt_yaw_rate_ref = omega;
    posSpNed.trackPsi = false;
}

bool isActiveTrajectoryTracker(void) {
    return tt_active;
}

bool isActiveTrajectoryTrackerRecovery(void) {
    return tt_recovery_active;
}

bool isActiveSpinTrajectoryTracker(void) {
    return tt_active && tt_spin_mode && !tt_recovery_active;
}

float getSpinRateTrajectoryTracker(void) {
    return tt_spin_mode ? tt_speed_factor : 0.f;
}

float getProgressTrajectoryTracker(void) {
    return tt_progress;
}

void getRefsTrajectoryTracker(float p) {
    // hard coded circular trajectory with radius R
    // x(t)   = R*cos(p(t))
    // y(t)   = R*sin(p(t))
    // z(t)   = -1.5
    // psi(t) = p(t) + pi/2
    // where:
    // dp/dt  = speed_factor (piecewise constant)
    // while (tt_progress >  M_PIf) tt_progress -= (2.0f * M_PIf);  // always wrap input angle to -PI..PI
    // while (tt_progress < -M_PIf) tt_progress += (2.0f * M_PIf);

    if (tt_spin_mode) {
        // hold position, rotate about the vertical axis at tt_speed_factor
        tt_pos_ref[0] = tt_origin.V.X;
        tt_pos_ref[1] = tt_origin.V.Y;
        tt_pos_ref[2] = tt_origin.V.Z;
        for (int i = 0; i < 3; i++) {
            tt_vel_ref[i] = 0.0f;
            tt_acc_ref[i] = 0.0f;
        }
        float psi = tt_spin_yaw0 + p;
        psi = wrapPif(psi);
        tt_yaw_ref = psi;
        tt_yaw_rate_ref = tt_speed_factor;
        posSpNed.trackPsi = true; // spinning only makes sense with heading tracked
        return;
    }

    // position refs
#define MAX_SPIRAL_ANGLE (6.f*2.f*M_PIf)
    if (p > MAX_SPIRAL_ANGLE) {
        // to (0, MAX_SPIRAL_ANGLE] like subtracting it until done, but always ends (Inf gives NaN)
        p = fmodf(p, MAX_SPIRAL_ANGLE);
        if (p <= 0.f) {
            p += MAX_SPIRAL_ANGLE;
        }
    }

    float R;
    if (p > MAX_SPIRAL_ANGLE*0.5f) {
        R = 0.1f*(MAX_SPIRAL_ANGLE - p);
    } else {
        R = 0.1f*p;
    }

    tt_pos_ref[0] = tt_origin.V.X + R*tt_R*cosf(p);
    tt_pos_ref[1] = tt_origin.V.Y + R*tt_R*sinf(p);
    tt_pos_ref[2] = tt_origin.V.Z;

    // velocity refs
    tt_vel_ref[0] = -R*tt_R*tt_speed_factor*sinf(p);
    tt_vel_ref[1] = +R*tt_R*tt_speed_factor*cosf(p);
    tt_vel_ref[2] = 0.0f;

    // acceleration refs
    tt_acc_ref[0] = -R*tt_R*tt_speed_factor*tt_speed_factor*cosf(p);
    tt_acc_ref[1] = -R*tt_R*tt_speed_factor*tt_speed_factor*sinf(p);
    tt_acc_ref[2] = 0.0f;

    // heading
    tt_yaw_ref = p + M_PIf/2.0f;
    tt_yaw_rate_ref = tt_speed_factor;
    // tt_yaw_ref = M_PIf/2.0f;
    // tt_yaw_rate_ref = 0.;
    posSpNed.trackPsi = tt_track_heading; // choice: track heading or neglect it?
}

static void initTrajectoryTrackerCommon(bool here);

void initTrajectoryTracker(bool here) {
    tt_spin_mode = false;
    initTrajectoryTrackerCommon(here);
}

void initSpinTrajectoryTracker(void) {
    // slow rotation about the vertical axis at the current position, starting at the current heading.
    // use incrementSpeedTrajectoryTracker() to set the yaw rate
    tt_spin_mode = true;
    tt_spin_yaw0 = DECIDEGREES_TO_RADIANS(attitude.angles.yaw);
    initTrajectoryTrackerCommon(true);
    windEstimatorReset(); // new spin session, new wind estimate
}

static void initTrajectoryTrackerCommon(bool here) {
    // reset everything
    tt_progress = 0.0f;
    tt_speed_factor = 0.0f;
    tt_yaw_ref = 0.f;
    //tt_active = true; //dont activate yet, just go the starting point with default controller

    if (here) {
        tt_origin.V.X = posEstNed.V.X;
        tt_origin.V.Y = posEstNed.V.Y;
        tt_origin.V.Z = posEstNed.V.Z;
    } else {
        tt_origin.V.X = 0.0f;
        tt_origin.V.Y = 0.0f;
        tt_origin.V.Z = tt_z;
    }

    // setpoint = starting point of trajectory
    getRefsTrajectoryTracker(0.0f);
    posSpNed.pos.V.X = tt_pos_ref[0];
    posSpNed.pos.V.Y = tt_pos_ref[1];
    posSpNed.pos.V.Z = tt_pos_ref[2];
    posSpNed.psi = tt_yaw_ref;
    posSpNed.trackPsi = true;
    posSpNed.valid = true;
    posSpNed.time_us = micros();
}

void setSpeedTrajectoryTracker(float speed) {
    tt_speed_factor = tt_spin_mode ? speed : speed/tt_R;
    tt_active = true;
}

void incrementSpeedTrajectoryTracker(float inc) {
    tt_speed_factor += tt_spin_mode ? inc*TT_SPIN_RATE_STEP : inc/tt_R;
    tt_active = true;
}

void toggleHeadingTracking(void) {
    tt_track_heading ^= true;
}

void stopTrajectoryTracker(void) {
    // set speed factor to zero, get new setpoints, and deactivate
    tt_speed_factor = 0.0f;
    getRefsTrajectoryTracker(tt_progress);
    tt_active = false;
    tt_recovery_active = false;

    // the tracker uses the same integrators as position control. In the NED frames they are kept,
    // with position_integral_frame = BODY they are reset, as before 2026-12
    if (posRuntime.integral_frame == POSITION_INTEGRAL_FRAME_BODY) {
        resetIterms();
    }
}

void updateTrajectoryTracker(timeUs_t current) {
    // only does something when tt_active is true
    if (tt_active && ARMING_FLAG(ARMED)) {
        // Track trajectory and overwrite pos_ctl

        // update tt_progress
        tt_progress += tt_speed_factor*(current - last)*1e-6f;

        // update references
        getRefsTrajectoryTracker(tt_progress);

        // recovery mode
        if (tt_recovery_active) {
            // update time
            tt_time += (current - last)*1e-6f;

            // get references
            getRefsRecoveryTrajectory(tt_time);

            // check if recovery is finished
            if (tt_time >= tt_recovery_problem.tf) {
                tt_recovery_active = false;
                tt_active = false;
            }
        }

        // update setpoints
        // pos error
        float x_error = tt_pos_ref[0] - posEstNed.V.X;
        float y_error = tt_pos_ref[1] - posEstNed.V.Y;
        float z_error = tt_pos_ref[2] - posEstNed.V.Z;

        // vel setpoint
        // gains of the position profile, as in posGetVelSpNedFromPosSp() / posGetAccSpNed()
        // (cascaded P / D emulates the parallel PD); were hardcoded 1.5 and 2.5 for all axes
        const positionGains_t *gains = posGains(); // those of the active mapping (DF has its own)
        const float horzPosGain = gains->horz_p / gains->horz_d;
        const float vertPosGain = gains->vert_p / gains->vert_d;
        float vx_sp = tt_vel_ref[0] + horzPosGain*x_error;
        float vy_sp = tt_vel_ref[1] + horzPosGain*y_error;
        float vz_sp = tt_vel_ref[2] + vertPosGain*z_error;

        // acc setpoint, with the integrators of pos_ctl.c (wind and craft-fixed forces), so that
        // they carry over between position hold, the tracker (spin) and back
        const fp_vector_t velError = { .V.X = vx_sp - velEstNed.V.X, .V.Y = vy_sp - velEstNed.V.Y, .V.Z = vz_sp - velEstNed.V.Z };
        const fp_vector_t accI = posIntegralAccNed(&velError, current);
        tt_acc_sp[0] = tt_acc_ref[0] + gains->horz_d*velError.V.X + accI.V.X;
        tt_acc_sp[1] = tt_acc_ref[1] + gains->horz_d*velError.V.Y + accI.V.Y;
        tt_acc_sp[2] = tt_acc_ref[2] + gains->vert_d*velError.V.Z + accI.V.Z;

        // overwrite accSpNedFromPos and rateSpBodyFromPos (from pos_ctl.c)
        accSpNedFromPos.V.X = tt_acc_sp[0];
        accSpNedFromPos.V.Y = tt_acc_sp[1];
        accSpNedFromPos.V.Z = tt_acc_sp[2];
        posSetItermSaturation(&accSpNedFromPos);
        posConstrainAccSp(&accSpNedFromPos); // the profile's acceleration limits, as in position control

        // overwrite posSpNed (from pos_ctl.c)
        posSpNed.pos.V.X = tt_pos_ref[0];
        posSpNed.pos.V.Y = tt_pos_ref[1];
        posSpNed.pos.V.Z = tt_pos_ref[2];

        // overwrite velSetpointNed (from pos_ctl.c)
        posSpNed.vel.V.X = vx_sp;
        posSpNed.vel.V.Y = vy_sp; //random comment
        posSpNed.vel.V.Z = vz_sp;

        // overwrite yawSetpoint (from pos_ctl.c)
        posSpNed.psi = tt_yaw_ref;

        //posSpNed.valid = true;
        posSpNed.time_us = current;

        // overwrite rateSpBody 
        if (posSpNed.trackPsi) {
            rateSpBodyFromPos = extrinsicYaw(tt_yaw_rate_ref);
        } else {
            rateSpBodyFromPos.V.X = 0;
            rateSpBodyFromPos.V.Y = 0;
            rateSpBodyFromPos.V.Z = 0;
        }
    }

    // update last
    last = current;
}


#endif

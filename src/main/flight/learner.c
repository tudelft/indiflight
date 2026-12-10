/*
 * Learn UAV dynamics from sequence of input commands and synthesize controller
 *
 * Copyright 2024 Till Blaha (Delft University of Technology)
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
#include "common/rls.h"
#include "common/axis.h"
#include "common/filter.h"
#include "common/rng.h"

#ifdef USE_CLI_DEBUG_PRINT
#include "cli/cli_debug_print.h"
#endif

#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "fc/core.h"
#include "pg/pg_ids.h"

#include "sensors/gyro.h"
#include "sensors/acceleration.h"
#include "sensors/boardalignment.h"
#include "flight/ahrs.h"
#include "flight/indi.h"
#include "flight/indi_init.h"
#include "flight/catapult.h"
#include "flight/pos_ctl.h"
#include "flight/throw.h"
#include "ekf_calc.h"   // for dirty override
#include "flight/gain_schedule.h"

#include "f2c.h"
#include "clapack.h"

#include <stdbool.h>
#include <string.h>

#include "learner.h"
#include "flight/learning_prober.h"

learning_query_state_t learningQueryState = LEARNING_QUERY_IDLE;

#ifdef USE_LEARNER
#pragma message "You are compiling with dangerous code!"

#ifndef USE_INDI
#error "must use learner with USE_INDI"
#endif

// defaults that differ between multirotors (modular_drone) and tailsitters (testing_tailsitter_idflights_beun)
#ifdef LEARNER_IS_TAILSITTER
#define LEARNER_DEFAULT(multirotor, tailsitter) (tailsitter)
#else
#define LEARNER_DEFAULT(multirotor, tailsitter) (multirotor)
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(learnerConfig_t, learnerConfig, PG_LEARNER_CONFIG, 12);
PG_RESET_TEMPLATE(learnerConfig_t, learnerConfig, 
    .modeProbing = (uint8_t) (LEARN_PROBING_AFTER_CATAPULT | LEARN_PROBING_AFTER_THROW),
    // in-flight learning (LEARN_DURING_FLIGHT) is available, but off by default for all crafts
    .modeFx    = (uint8_t) (LEARN_DURING_PROBING),
    .modeAct   = (uint8_t) (LEARN_DURING_PROBING),
    .modeHover = (uint8_t) (LEARN_DURING_PROBING),
    .proberControl = LEARNER_CONTROL_FULL,
    .proberControlAfterMs = 1000,
    .initFromProfileFx = false,
    .initFromProfileAct = false,
    .actMask = 0xFFFF, // all motors and servos
    .imuFiltHz = 10,
    .fxFiltHz = 15,
    .motorFiltHz = 40,
    .servoFiltHz = 20,
    .useFortescue = false,
    .zetaRate = 80,
    .zetaAttitude = 80,
    .zetaVelocity = 60,
    .zetaPosition = 80,
    .zetaVelocityVert = 90,
    .zetaPositionVert = 100,
    .rollMisalignment = 0,
    .pitchMisalignment = 0,
    .yawMisalignment = 0,
    .randomizeMisalignment = false,
    .applyIndi = false,
    .applyPosition = false,
    .applyHoverRotation = false,
    .simpleMotorModel = LEARNER_DEFAULT(true, false), // modular_drone: since f5d3392 "simplify motor model"
    .rlsLambda = 1000000,     // lambda = 1 (modular_drone since 5bf60bd). 0: bandwidth equation, see learnerSampleLambda
    .hardcodeMaxRpm = 0,      // 0: learned (was build flag LEARNER_HARDCODE_MAXRPM -> 37000)
    .hardcodeG1Fz = 0,
    .hardcodeLinearForces = false, // 0: learned (was build flag LEARNER_HARDCODE_LINEAR_FORCES -> 0, 0, -438)
    .hardcodeG1Fx = 0,
    .hardcodeG1Fy = 0,
    .fxIncremental = LEARNER_DEFAULT(true, false),
    .nullEnable = LEARNER_DEFAULT(true, false), // only runs with 5 to LEARNING_MAX_ACT motors
    .nullControl = LEARNER_CONTROL_RATE,
    .nullStepMs = 75,
    .nullRampMs = 0,
    .nullGapMs = 25,
    .nullStepAmp = 35,
    .nullRampAmp = 0,
    .nullHardcoded = false,
    .nullSelectMaxElem = false,
    .rpmSlopeEst = LEARNER_RPM_SLOPE_LOG,
);

// extern
learnerRuntime_t learnRun = {0};

float outputFromLearningQuery[MAXU];
static timeUs_t learningQueryEnabledAt = 0;
rls_t actRls[MAXU];
rls_t imuRls;
//rls_parallel_t fxSpfRls;
//rls_parallel_t fxRateDotRls;
rls_t fxRls[6];
fp_quaternion_t hoverAttitude = {.w=1.f, .x=0.f, .y=0.f, .z=0.f}; // applied (learner_apply_hover_rotation)
fp_quaternion_t hoverAttitudeEstimate = {.w=1.f, .x=0.f, .y=0.f, .z=0.f}; // always estimated and logged
learnerTimings_t learnerTimings = {0};

static biquadFilter_t imuRateFilter[3];
static biquadFilter_t imuSpfFilter[3];

static biquadFilter_t actOmegaFilter[MAXU];
static biquadFilter_t actAngleFilter[MAXU];
static biquadFilter_t actDFilter[MAXU];
static biquadFilter_t actSqrtDFilter[MAXU];
static biquadFilter_t fxOmegaFilter[MAXU];
// static biquadFilter_t fxAngleFilter[MAXU];
static biquadFilter_t fxRateFilter[3];
static biquadFilter_t fxSpfFilter[3];

static fp_vector_t hoverThrust;

#define LEARNING_MAX_ACT (RLS_MAX_N >> 1) // divide by 2
#define LEARNER_OMEGADOT_SCALER 1e-5f // for numerical stability
#define LEARNER_OMEGADOTDIFF_SCALER 10.f // for numerical stability
#define LEARNER_NULLSPACE_ABS_THRESH 5.f // fx matrix is in integer format, so 5 seems reasonable
#define LEARNER_NULLSPACE_REL_THRESH 1e-2f // 1% of other axes
#define LEARNER_NUM_POWER_ITERATIONS 3

static fp_vector_t actG1linIMU[LEARNING_MAX_ACT] = {0}; // in IMU frame, in indiConfig units
static fp_vector_t actG1rotIMU[LEARNING_MAX_ACT] = {0};
static fp_vector_t actG2rotIMU[LEARNING_MAX_ACT] = {0};

static indiProfile_t* indiProfileLearned;
#ifdef USE_LOCAL_POSITION
static positionProfile_t* positionProfileLearned;
#else
static positionProfile_t dummy;
static positionProfile_t* positionProfileLearned = &dummy;
#endif

// idle speed subtracted in the simple motor model (learner_simple_motor_model = 1)
#define LEARNER_HARDCODED_IDLE_OMEGA_RAD_PER_S (500.f)
// lower bound on a user-set forgetting factor, below this the covariance blows up within a query
#define LEARNER_RLS_LAMBDA_MIN 0.9f

// motor nonlinearity k written to the profile, the range updateLinearization uses
#define LEARNER_NONLIN_K_MIN 0.03f
#define LEARNER_NONLIN_K_MAX 0.7f

static float learnerIdleOmega(void) {
    return learnerConfig()->simpleMotorModel ? LEARNER_HARDCODED_IDLE_OMEGA_RAD_PER_S : 0.f;
}

// learner_fx_incremental. Tailsitters only support the global model
static bool learnerFxIncremental(void) {
#ifdef LEARNER_IS_TAILSITTER
    return false;
#else
    return learnerConfig()->fxIncremental;
#endif
}

// forgetting factor from the bandwidth equation of modular_drone's rlsInit,
// set by initLearnerRls (depends on query vs. in-flight restart)
static float learnerBandwidthLambda = 1.f;

static float rlsBandwidthLambda(float bandwidthHz) {
    const float sampleFreqHz = 1e6f / ((float) gyro.targetLooptime);
    return powf(1.f - (float) M_LN2f, (2.f * M_PIf * bandwidthHz) / sampleFreqHz);
}

// forgetting factor for one sample of the effectiveness (fx) RLS. modular_drone semantics:
//   learner_rls_lambda > 0:    that value * 1e-6, always
//   learner_rls_lambda == 0:   from the bandwidth equation (about 0.995 during a query)
// except learner_use_fortescue = 1 with learner_rls_lambda == 0 (tailsitter branch):
//   no forgetting while probing, fortescue afterwards
static float learnerSampleLambda(bool probing) {
    const learnerConfig_t *config = learnerConfig();
    if (config->rlsLambda > 0) {
        return constrainf(1e-6f * (float) config->rlsLambda, LEARNER_RLS_LAMBDA_MIN, 1.f);
    }
    if (config->useFortescue) {
        return probing ? 1.f : 0.f; // 0: fortescue (see rlsNewSample)
    }
    return learnerBandwidthLambda;
}

// same for the imu and actuator RLS, which never use fortescue
static float learnerFixedLambda(void) {
    const learnerConfig_t *config = learnerConfig();
    if (config->rlsLambda > 0) {
        return constrainf(1e-6f * (float) config->rlsLambda, LEARNER_RLS_LAMBDA_MIN, 1.f);
    }
    return config->useFortescue ? 1.f : learnerBandwidthLambda;
}

// learning
void initLearnerFilters(void) {
    learnRun.filtersInitialized = false;

    // get number of actuators
    int numActuators = 0;
    for (int i = 0; i < indiRun.actNum; i++) {
        if (learnerConfig()->actMask & (1 << i)
                && (indiRun.actType[i] != INDI_ACT_TYPE_OFF)) {
            numActuators++;
        }
    }

    if (numActuators > LEARNING_MAX_ACT) {
        return;
    }

    learnRun.numActuators = numActuators;

    indiProfileLearned = indiProfilesMutable(INDI_PROFILE_COUNT-1);
#ifdef USE_LOCAL_POSITION
    positionProfileLearned = positionProfilesMutable(POSITION_PROFILE_COUNT-1);
#endif

    learnRun.zeta[LEARNER_LOOP_HORIZONTAL_RATE]     = constrainf(0.01f * learnerConfig()->zetaRate    , 0.5f, 1.0f);
    learnRun.zeta[LEARNER_LOOP_HORIZONTAL_ATTITUDE] = constrainf(0.01f * learnerConfig()->zetaAttitude, 0.5f, 1.0f);
    learnRun.zeta[LEARNER_LOOP_HORIZONTAL_VELOCITY] = constrainf(0.01f * learnerConfig()->zetaVelocity, 0.5f, 1.0f);
    learnRun.zeta[LEARNER_LOOP_HORIZONTAL_POSITION] = constrainf(0.01f * learnerConfig()->zetaPosition, 0.5f, 1.0f);
    learnRun.zeta[LEARNER_LOOP_VERTICAL_VELOCITY]   = constrainf(0.01f * learnerConfig()->zetaVelocityVert, 0.5f, 1.0f);
    learnRun.zeta[LEARNER_LOOP_VERTICAL_POSITION]   = constrainf(0.01f * learnerConfig()->zetaPositionVert, 0.5f, 1.0f);

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        //rlsParallelInit(&fxRls[axis], learnerConfig()->numAct, 1, 1e0f, 0.997f); // forces
        //rlsParallelInit(&fxRls[axis+3], 2*learnerConfig()->numAct, 1, 1e0f, 0.997f); // rotational
        biquadFilterInitLPF(&imuRateFilter[axis], learnerConfig()->imuFiltHz, gyro.targetLooptime);
        biquadFilterInitLPF(&imuSpfFilter[axis], learnerConfig()->imuFiltHz, gyro.targetLooptime);
        biquadFilterInitLPF(&fxRateFilter[axis], learnerConfig()->fxFiltHz, gyro.targetLooptime);
        biquadFilterInitLPF(&fxSpfFilter[axis], learnerConfig()->fxFiltHz, gyro.targetLooptime);
    }

    int m = 0, s = 0;
    for (int act = 0; act < indiRun.actNum; act++) {
        if (!(learnerConfig()->actMask & (1 << act))) {
            continue;
        }

        switch(indiRun.actType[act]) {
            case INDI_ACT_TYPE_MOTOR:
                if (m >= MAX_SUPPORTED_MOTORS) { return; } // abort if too many motors
                biquadFilterInitLPF(&actDFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);
                biquadFilterInitLPF(&actSqrtDFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);

                biquadFilterInitLPF(&fxOmegaFilter[act], learnerConfig()->fxFiltHz, gyro.targetLooptime);
                biquadFilterInitLPF(&actOmegaFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);
                m++;
                break;
            case INDI_ACT_TYPE_SERVO:
                if (s >= MAX_SUPPORTED_SERVOS) { return; } // abort if too many servos
                // not implemented yet
                biquadFilterInitLPF(&actDFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);
                biquadFilterInitLPF(&actSqrtDFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);

                biquadFilterInitLPF(&fxOmegaFilter[act], learnerConfig()->fxFiltHz, gyro.targetLooptime);
                biquadFilterInitLPF(&actOmegaFilter[act], learnerConfig()->motorFiltHz, gyro.targetLooptime);
                s++;
                break;
            case INDI_ACT_TYPE_OFF:
            default:
                break; // skip unsupported actuator types
        }
    }

    // todo: implement servo filters

    learnRun.filtersInitialized = true;
    learnRun.control = LEARNER_CONTROL_OFF;
    learnRun.numMotors = m;
    learnRun.numServos = s;
}

#define LEARNER_INIT_COV_QUERY 1e2f
#define LEARNER_INIT_COV_RESET 1e1f

// not FAST_CODE: runs once per query/takeoff, and with two callers LTO no
// longer inlines it, so it would take 2.3kB of ITCM
// fromProfileInFlight: (re)start in-flight learning from the current profile
// (modular_drone setFxRlsToProfile). Leaves the IMU and servo estimates alone.
static void initLearnerRls(bool fromProfileInFlight) {
    if (!learnRun.filtersInitialized) {
        learnRun.initialized = false;
        return; 
    }

    const indiProfile_t *p = indiProfiles(systemConfig()->indiProfileIndex);
    const learnerConfig_t *config = learnerConfig();
    const bool incremental = learnerFxIncremental();
    const bool initFx  = config->initFromProfileFx  || fromProfileInFlight;
    const bool initAct = config->initFromProfileAct || fromProfileInFlight;

    float actionBandwidthHz;
    float covImu, covSpf, covRot, covAct;
    if (incremental) {
        // modular_drone. Fortescue only estimates the error variance (logged),
        // the forgetting factor comes from learnerSampleLambda
        actionBandwidthHz = 680.f / ((float) gyro.targetLooptime);
        covImu = 1e2f;
        covSpf = covRot = covAct = fromProfileInFlight ? LEARNER_INIT_COV_RESET : LEARNER_INIT_COV_QUERY;
    } else {
        actionBandwidthHz = 0.1f * ( 1. / (2.f * M_PIf * 0.025f) ); // 5 times slower than assumed fastest actuator
        if (!config->useFortescue && (config->rlsLambda == 0)) {
            actionBandwidthHz = 0; // default to RLS with constant forgetting
        }
        covImu = 1e2f;
        covSpf = 1e-4f;
        covRot = 1e-2f;
        covAct = 1e0f;
    }
    const float actBandwidthHz = incremental ? actionBandwidthHz : 0.f;

    // learner_rls_lambda = 0: modular_drone's bandwidth equation. A query used
    // 680 / looptime Hz (lambda ~0.995), an in-flight restart from the profile
    // (setFxRlsToProfile) 0.2 / (2 pi 15ms) Hz
    learnerBandwidthLambda = rlsBandwidthLambda(fromProfileInFlight
            ? 0.2f * ( 1.f / (2.f * M_PIf * 0.015f) )
            : 680.f / ((float) gyro.targetLooptime));

    if (!fromProfileInFlight) {
        rlsInit(&imuRls, 3, 3, covImu, gyro.targetLooptime, actionBandwidthHz);
    }

    // init filters and other rls
    //rlsParallelInit(&fxSpfRls, learnerConfig()->numAct, 3, 1e2f, dT, Tchar); // forces
    //rlsParallelInit(&fxRateDotRls, 2*learnerConfig()->numAct, 3, 1e2f, dT, Tchar); // rotations need twice the parameters

    // Spf
    for (int i = 0; i < 3; i++) {
        rlsInit(&fxRls[i], learnRun.numActuators, 1, covSpf, gyro.targetLooptime, actionBandwidthHz);
    }

    // RateDot
    for (int i = 3; i < 6; i++) {
        rlsInit(&fxRls[i], 1 + 2*learnRun.numActuators, 1, covRot, gyro.targetLooptime, actionBandwidthHz);
    }

    // princ. inertia ratios set to zero: all princ. inertias are the same
    fxRls[3].x[0] = 0.f;
    fxRls[4].x[0] = 0.f;
    fxRls[5].x[0] = 0.f;

    // the effectiveness RLS only hold the selected motors, packed: motor m (the
    // m-th selected motor, not the actuator index) is x[m] of the spf RLS and
    // x[1 + m], x[1 + numMotors + m] of the rotation RLS. Same as the regressors
    // in updateLearner and the read-back in updateLearnedParameters.
    int m = 0;
    for (int act = 0; act < indiRun.actNum; act++) {
        if (!(config->actMask & (1 << act))) {
            continue;
        }

        switch(indiRun.actType[act]) {
            case INDI_ACT_TYPE_MOTOR:
                rlsInit(&actRls[act], 4, 1, covAct, gyro.targetLooptime, actBandwidthHz);

                // inverse of updateLearnedParameters
                float maxOmega = 2.f * M_PIf / 60.f  *  p->actMaxRpm[act];
                float isq = 1.f / sq(maxOmega);

                if (initAct) {
                    if (config->simpleMotorModel) {
                        // omega - idle = a*d  ->  a = maxOmega - idle
                        actRls[act].x[0] = 1e-3f * (maxOmega - learnerIdleOmega());
                        actRls[act].x[1] = 0.f;
                    } else {
                        float k = 0.01f * p->actNonlinearity[act];
                        actRls[act].x[0] = 1e-3f * k * maxOmega;
                        actRls[act].x[1] = 1e-3f * (1.f - k) * maxOmega;
                    }
                    actRls[act].x[2] = 0.;
                    actRls[act].x[3] = 1e-3f * 1e4f * 1e-3f * (p->actTimeConstMs[act]);
                }

                // todo: rotate with hover rotation
                if (initFx) {
                    fxRls[0].x[m] = 10.f * 1e5f * isq * 1e-2f * p->actG1_fx[act];
                    fxRls[1].x[m] = 10.f * 1e5f * isq * 1e-2f * p->actG1_fy[act];
                    fxRls[2].x[m] = 10.f * 1e5f * isq * 1e-2f * p->actG1_fz[act];

                    fxRls[3].x[1 + m] = 1.f  * 1e5f * isq * 1e-1f * p->actG1_roll[act];
                    fxRls[4].x[1 + m] = 1.f  * 1e5f * isq * 1e-1f * p->actG1_pitch[act];
                    fxRls[5].x[1 + m] = 1.f  * 1e5f * isq * 1e-1f * p->actG1_yaw[act];

                    fxRls[3].x[1 + learnRun.numMotors + m] = 1.f  * 1e3f * 1e-5f * p->actG2_roll[act];
                    fxRls[4].x[1 + learnRun.numMotors + m] = 1.f  * 1e3f * 1e-5f * p->actG2_pitch[act];
                    fxRls[5].x[1 + learnRun.numMotors + m] = 1.f  * 1e3f * 1e-5f * p->actG2_yaw[act];
                }
                m++;
                break;
            case INDI_ACT_TYPE_SERVO:
                if (!fromProfileInFlight) { // keep the servo identification from before the launch
                    rlsInit(&actRls[act], 4, 1, 1e0f, gyro.targetLooptime, 0);
                }
                break;
            case INDI_ACT_TYPE_OFF:
            default:
                break; // skip unsupported actuator types
        }
    }

    if (initAct) {
        learnRun.gains[LEARNER_LOOP_HORIZONTAL_RATE] = 0.1f * p->rateGains[0];
        learnRun.gains[LEARNER_LOOP_HORIZONTAL_ATTITUDE] = ((float) p->attGains[0]) / ((float) p->rateGains[0]);
    }

    learnRun.initialized = true;
}

#include "flight/servos.h"

#ifdef STM32H7
FAST_CODE
#endif
static void updateLearningFilters(void) {
    if (!learnRun.initialized) {
        return; // no can do
    }

    const learnerConfig_t *config = learnerConfig();

    static fp_vector_t imuPrevRate = {0};

    // IMU rls filters
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        learnRun.imuRate.A[axis] = biquadFilterApply(&imuRateFilter[axis], indiRun.rateIMU.A[axis]);
        learnRun.imuSpf.A[axis] = biquadFilterApply(&imuSpfFilter[axis], indiRun.spfIMU.A[axis]);

        learnRun.imuRateDot.A[axis] = indiRun.indiFrequency * (learnRun.imuRate.A[axis] - imuPrevRate.A[axis]);
        imuPrevRate.A[axis] = learnRun.imuRate.A[axis];
    }

    // IMU correction
    float wx, wy, wz;
    float rx, ry, rz;
    float dwx, dwy, dwz;
    float ax, ay, az;

    rx = accelerometerConfig()->acc_offset[0] * 1e-3f;
    ry = accelerometerConfig()->acc_offset[1] * 1e-3f;
    rz = accelerometerConfig()->acc_offset[2] * 1e-3f;

    dwx = indiRun.rateDotIMU.A[0];
    dwy = indiRun.rateDotIMU.A[1];
    dwz = indiRun.rateDotIMU.A[2];

    wx = indiRun.rateIMU.A[0];
    wy = indiRun.rateIMU.A[1];
    wz = indiRun.rateIMU.A[2];

    ax = indiRun.spfIMU.A[0];
    ay = indiRun.spfIMU.A[1];
    az = indiRun.spfIMU.A[2];

    float fxSpfCorrected[3];
    fxSpfCorrected[0] = ax - ( rx * (-sq(wy)-sq(wz)) + ry * (wx*wy - dwz)    + rz * (wx*wz + dwy)    );
    fxSpfCorrected[1] = ay - ( rx * (wx*wy + dwz)    + ry * (-sq(wx)-sq(wz)) + rz * (wy*wz - dwx)    );
    fxSpfCorrected[2] = az - ( rx * (wx*wz - dwy)    + ry * (wy*wz + dwx)    + rz * (-sq(wx)-sq(wy)) );

    static fp_vector_t fxPrevRateDot = {0};
    static fp_vector_t fxPrevSpf = {0};
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        learnRun.fxRateDot.A[axis] = biquadFilterApply(&fxRateFilter[axis], indiRun.rateDotIMU.A[axis]);
        learnRun.fxSpf.A[axis] = biquadFilterApply(&fxSpfFilter[axis], fxSpfCorrected[axis]);

        learnRun.fxRateDotDiff.A[axis] = learnRun.fxRateDot.A[axis] - fxPrevRateDot.A[axis];
        fxPrevRateDot.A[axis] = learnRun.fxRateDot.A[axis];
        learnRun.fxSpfDiff.A[axis] = learnRun.fxSpf.A[axis] - fxPrevSpf.A[axis];
        fxPrevSpf.A[axis] = learnRun.fxSpf.A[axis];
    }

    static float fxPrevOmega[MAX_SUPPORTED_MOTORS] = {0};
    static float fxPrevOmegaDot[MAX_SUPPORTED_MOTORS] = {0};
    //static float fxPrevAngle[MAX_SUPPORTED_SERVOS] = {0};
    static float motorPrevOmega[MAX_SUPPORTED_MOTORS] = {0};

    UNUSED(actAngleFilter);

    int s = 0;
    for (int act = 0; act < indiRun.actNum; act++) {
        if (!(config->actMask & (1 << act))) {
            continue; // skip unselected actuators
        }

        switch(indiRun.actType[act]) {
            case INDI_ACT_TYPE_MOTOR:
                learnRun.fxOmega[act] = biquadFilterApply(&fxOmegaFilter[act], indiRun.omega[act]);
                learnRun.fxOmegaDiff[act] = learnRun.fxOmega[act] - fxPrevOmega[act];
                fxPrevOmega[act] = learnRun.fxOmega[act];

                float fxOmegaDot = indiRun.indiFrequency * learnRun.fxOmegaDiff[act];
                learnRun.fxOmegaDot[act] = fxOmegaDot;
                learnRun.fxOmegaDotDiff[act] = fxOmegaDot - fxPrevOmegaDot[act];
                fxPrevOmegaDot[act] = fxOmegaDot;

                learnRun.motorOmega[act] = biquadFilterApply(&actOmegaFilter[act], indiRun.omega[act]);
                learnRun.motorOmegaDot[act] = indiRun.indiFrequency * (learnRun.motorOmega[act] - motorPrevOmega[act]);
                motorPrevOmega[act] = learnRun.motorOmega[act];

                learnRun.motorD[act] = biquadFilterApply(&actDFilter[act], indiRun.d[act]);
                // second order filters could the signal to exceed bounds of the input
                // but we need to ensure [0, 1] for the square root
                float dConstr = constrainf(indiRun.d[act], 0.f, 1.f);
                learnRun.motorSqrtD[act] = biquadFilterApply(&actSqrtDFilter[act], sqrtf(dConstr));

                break;
            case INDI_ACT_TYPE_SERVO: {
                float servo_angle_rad = DEGREES_TO_RADIANS(((float)servo_feedback[s])*0.01f);
                learnRun.fxOmega[act] = biquadFilterApply(&fxOmegaFilter[act], servo_angle_rad);

                learnRun.fxOmegaDiff[act] = learnRun.fxOmega[act] - fxPrevOmega[act];
                learnRun.fxOmegaDot[act] = indiRun.indiFrequency * learnRun.fxOmegaDiff[act];

                float fxOmegaDotDiff = learnRun.fxOmegaDot[act] - fxPrevOmegaDot[act];
                learnRun.fxOmegaDotDot[act] = indiRun.indiFrequency * fxOmegaDotDiff;

                fxPrevOmega[act] = learnRun.fxOmega[act];
                fxPrevOmegaDot[act] = learnRun.fxOmegaDot[act];

                learnRun.motorOmega[act] = biquadFilterApply(&actOmegaFilter[act], servo_angle_rad);
                learnRun.motorOmegaDot[act] = indiRun.indiFrequency * (servo_angle_rad - motorPrevOmega[act]);
                motorPrevOmega[act] = servo_angle_rad;

                learnRun.motorD[act] = biquadFilterApply(&actDFilter[act], indiRun.d[act]);
                s++;

                break;
            } case INDI_ACT_TYPE_OFF:
            default:
                break; // skip unsupported actuator types
        }
    }
}

static float rotNull[LEARNING_MAX_ACT*(LEARNING_MAX_ACT - 3)];
static float rotRange[LEARNING_MAX_ACT*3]; // orthonormal basis of the row space of Br, numAct x 3
static int sizeRotNull = 0;

// Orthonormal basis of the nullspace of the learned rotational effectiveness
// Br (3 x numAct, the learner motors, packed): rotNull, column major,
// numAct x sizeRotNull, sizeRotNull = numAct - 3. The complement (the row
// space of Br, numAct x 3) goes to rotRange. Returns false (and
// sizeRotNull = 0) if Br is not full rank, i.e. not rotationally controllable.
//   Qh, R = QR(Br.T) with column pivoting  -->  Nr = last numAct - 3 columns of Qh
// Potentially more efficient hover solutions could be found with the last
// numAct - rk(Br) columns, but rank deficiency is rejected for now.
static NOINLINE bool calculateRotNullspace(void) {
    // for QR: call sgeqp3 and sorg2r instead of the blocked versions.
    // this avoids code bloat and likely the blocking will not help
    // us anyway for our sizes of matrices
    sizeRotNull = 0;

    const uint8_t numAct = learnRun.numMotors; // actG1*IMU hold the selected motors, packed
    float BrT[LEARNING_MAX_ACT * LEARNING_MAX_ACT] = {0}; // holds the full Q later, column major
    for (int motor = 0; motor < numAct; motor++) {
        // note! BrT is the transpose of Br
        BrT[motor + 0*numAct] = actG1rotIMU[motor].V.X;
        BrT[motor + 1*numAct] = actG1rotIMU[motor].V.Y;
        BrT[motor + 2*numAct] = actG1rotIMU[motor].V.Z;
    }

    integer M = numAct;
    integer N = XYZ_AXIS_COUNT;
    if (M <= N) return false; // no nullspace, or not implemented (would have to adjust sorg2r inputs)

    // A is BrT
    integer LDA = numAct;
    integer JPVT[LEARNING_MAX_ACT] = {0}; // all free columns on entry
    real TAU[XYZ_AXIS_COUNT];
    real WORK[3*LEARNING_MAX_ACT + 1]; // sgeqp3: 3*N+1, sorg2r: M (N = 3 < M)
    integer LWORK = 3*XYZ_AXIS_COUNT + 1;  // see sgeqp3 manual
    integer INFO;
    sgeqp3_(&M, &N, BrT, &LDA, JPVT, TAU, WORK, &LWORK, &INFO);
    if (INFO < 0) return false; // panic

    // since we used sgeqp3_, the columns of the R factor are sorted so
    // that the diagonals are non-increasing. To find if we have rank-
    // deficiency (and this a larger nullspace), we can just find the
    // last non-zero diagonal element of R
    // For our context, we can be a bit stricter. The rank indicates rotational
    // controllability: if full rank, then we can generate moments around all
    // axes. if not full rank, we cannot. So we don't just check for 0, but 
    // for at least 1% of the other (more controllable) axes.
    float avgControllability = fabsf(BrT[0]);
    if (avgControllability < LEARNER_NULLSPACE_ABS_THRESH) return false;
    for (int dim = 1; dim < XYZ_AXIS_COUNT; dim++) {
        float nextDim = fabsf(BrT[dim + dim*numAct]);
        if (nextDim < LEARNER_NULLSPACE_REL_THRESH*avgControllability) return false;
        avgControllability = ( avgControllability * dim + nextDim ) / (dim + 1);
    }

    // Br is now assumed full rank: generate the full Q (M x M) from the
    // K = 3 reflectors, its last M - 3 columns span the nullspace
    integer K = XYZ_AXIS_COUNT;
    sorg2r_(&M, &M, &K, BrT, &LDA, TAU, WORK, &INFO);
    if (INFO < 0) return false;

    const float *Nr = &BrT[K*numAct];
    const int size = numAct - XYZ_AXIS_COUNT;
    for (int i = 0; i < size*numAct; i++) {
        if (Nr[i] != Nr[i])
            return false; // NaN
        rotNull[i] = Nr[i];
    }
    for (int i = 0; i < K*numAct; i++) {
        if (BrT[i] != BrT[i])
            return false; // NaN
        rotRange[i] = BrT[i];
    }
    sizeRotNull = size;

    return true;
}

// NOINLINE: not FAST_CODE, keep it out of updateLearner (ITCM is full)
static NOINLINE bool calculateHoverAttitude(void) {
    // for the unblocked cholesky and cholesky-solve needed for W != I
    // use the dependency-less chol routines from maths.h

    // 1. Get Nullspace of Br = indiRun.G1[3:][:], see calculateRotNullspace
    // 2. form  H = Nr.T W Nr. if W == I, then H == I
    // 3. form  A = Nr.T Bf.T Bf Nr.  Maybe this is faster without sorgr2?
    // 4. find the only eigenvector of  Av = sigma Hv
    //      - probably best with power iteration
    //      - v <-- H-1 A v / sqrt(vT AT HT-1 H-1 A v)
    //      - H-1 A v best done with cholesky solve
    //      -- 1 / sqrt could be fast-inverse-square-root
    // 5. scale v to satisfy  vT A v == GRAVITYf*GRAVITYf
    // 6. find uHover = Nr v and if we need v or -v by ensuring  sum(Nr v) > 0
    // 7. find hover thrust direction as  Bf uHover
    // 8. verify that  Br uHover == 0

    // 1. orthonormal basis of the rotational nullspace (rotNull)
    if (!calculateRotNullspace()) return false;

    const uint8_t numAct = learnRun.numMotors; // actG1*IMU hold the selected motors, packed
    float BfT[LEARNING_MAX_ACT * 3]; // column major, transpose of Bf
    for (int motor = 0; motor < numAct; motor++) {
        BfT[motor + 0*numAct] = actG1linIMU[motor].V.X;
        BfT[motor + 1*numAct] = actG1linIMU[motor].V.Y;
        BfT[motor + 2*numAct] = actG1linIMU[motor].V.Z;
    }
    const float *Nr = rotNull;

    // 2. Generate H. allow only W = I for now.
    //float H[LEARNING_MAX_ACT*LEARNING_MAX_ACT]; // todo could be smaller since we disallow M < N?
    //SGEMMt(sizeRotNull, sizeRotNull, numAct, Nr, Nr, H, 0.f, 1.f);
    // jokes, this is always I, if W = I

    // 3. Generate A
    float BfNr[3*LEARNING_MAX_ACT]; // todo could be smaller since we disallow M < N?
    float A[LEARNING_MAX_ACT*LEARNING_MAX_ACT]; // could also be smaller! will be a waste of stack.. allocate on the RAM?
    SGEMMt(3, sizeRotNull, numAct, BfT, Nr, BfNr, 0.f, 1.f);
    SGEMMt(sizeRotNull, sizeRotNull, 3, BfNr, BfNr, A, 0.f, 1.f);

    // 4. find eigenvector. Remember H == I
    static float v[LEARNING_MAX_ACT] = {-0.5051f,  0.3486f, -0.9154f,  0.5560f}; // can also be smaller since M < N
    //static float v[LEARNING_MAX_ACT] = {0}; // for testing robustness, 0 makes no sense
    float HinvAv[LEARNING_MAX_ACT]; // can be smaller
    float HinvAvNorm2;
    for (int i = LEARNER_NUM_POWER_ITERATIONS; i > 0; i--) {
        SGEMVt(sizeRotNull, sizeRotNull, A, v, HinvAv); // A is symmetric, SGEMVf is faster
        SGEVV(sizeRotNull, HinvAv, HinvAv, HinvAvNorm2); // guaranteed >= 0.f
        if (HinvAvNorm2 < 1e-8f) {
            // we picked a starting vector near orthogonal to the eigenvector
            // we want to find. reset to a pseudorandom vector
            for (int row = 0; row < sizeRotNull; row++)
                v[row] = rngFloat();
            continue;
        }
        SGEVS(sizeRotNull, HinvAv, 1.f / sqrtf(HinvAvNorm2), v); // fast inverse sqrt anyone?
    }

    // 5. find length for v to cancel gravity
    // this seems not strictly necessary if you only want the direction,
    // now that I think about it.. but maybe it's still good to cross check
    // the (linearized) hover thrust.
    float Av[LEARNING_MAX_ACT];
    float vTAv;
    SGEMVt(sizeRotNull, sizeRotNull, A, v, Av);
    SGEVV(sizeRotNull, v, Av, vTAv);
    if (vTAv < 1e-10f) return false; // panic

    float scale = GRAVITYf * 1.f / sqrtf( vTAv ); // fast inverse sqrt?
    SGEVS(sizeRotNull, v, scale, v);

    // 6. find if up or down
    float uHover[LEARNING_MAX_ACT];
    SGEMV(numAct, sizeRotNull, Nr, v, uHover);
    float uHoverSum = 0.f;
    for (int row = 0; row < numAct; row++)
        uHoverSum += uHover[row];

    if (uHoverSum < 0.f) {
        for (int row = 0; row < sizeRotNull; row++)
            v[row] = -v[row];
        for (int row = 0; row < numAct; row++)
            uHover[row] = -uHover[row];
    }

    for (int row = 0; row < numAct; row++) {
        if ((uHover[row] < -2.f) || (uHover[row] > 2.f))
            return false; // very unlikely to hover because actuator limits
    }

    // 7. hover thrust direction
    // Bf * u
    SGEMVt(numAct, 3, BfT, uHover, hoverThrust.A);
    VEC3_NORMALIZE(hoverThrust);

    // 8. verify that Br uHover == 0
    // SKIP

    // 9. compute tilt quaternion
    fp_vector_t up   = { .V.X = 0.f, .V.Y = 0.f, .V.Z = -1.f };
    fp_vector_t orth = { .V.X = 1.f, .V.Y = 0.f, .V.Z = 0.f };
    quaternion_of_two_vectors(&hoverAttitudeEstimate, &up, &hoverThrust, &orth);
    if (learnerConfig()->applyHoverRotation)
        hoverAttitude = hoverAttitudeEstimate;
    //if (hoverAttitude.w != hoverAttitude.w)
    //    __asm("BKPT #1\n");

    return true;
}

// learned INDI parameters were applied in flight, but the INDI filters still
// use the old ones (see the end of updateLearner)
static bool learnerIndiFiltersStale = false;

static NOINLINE void learnerRetuneIndiFilters(void) {
    if (learnerIndiFiltersStale) {
        if (systemConfig()->indiProfileIndex == INDI_PROFILE_COUNT-1) {
            initIndiRuntime(); // keeps the filter states while armed
        }
        learnerIndiFiltersStale = false;
    }
}

static NOINLINE void learnerApplyProfiles(bool learning) { // not FAST_CODE: ITCM is full
    const learnerConfig_t *config = learnerConfig();

    if (learning && config->applyIndi) {
        // not changeIndiProfile: that re-tunes the filters
        systemConfigMutable()->indiProfileIndex = INDI_PROFILE_COUNT-1;
        initIndiRuntimeParameters();
        learnerIndiFiltersStale = true;
    }

    static bool appliedAfterQuery = false;
    if (!appliedAfterQuery && (learningQueryState == LEARNING_QUERY_DONE)) {
        if (config->applyIndi) {
            changeIndiProfile(INDI_PROFILE_COUNT-1); // re-tunes filters, keeps their state while armed
            learnerIndiFiltersStale = false;
        }

#ifdef USE_LOCAL_POSITION
        if (config->applyPosition) {
            changePositionProfile(POSITION_PROFILE_COUNT-1); 
        }
#endif
        appliedAfterQuery = true;
    }

    appliedAfterQuery &= !(learningQueryState == LEARNING_QUERY_IDLE);

    if (!learning) {
        learnerRetuneIndiFilters();
    }
}

static bool isRunningNullExcitation = false;
static bool actRlsFrozen = false; // motor RLS conditioned on tau and c (after the query)

// Motor model learning after the query (a, b and the slope scale alpha) only
// uses samples with the motor command in [D_LOW, D_HIGH]: near idle and full
// command the model (ESC idle, sqrt term, intercept) and the clipping of the
// motor make the samples misleading, e.g. while the motors spool up from idle
// right after the query.
#define MOTOR_AFTER_QUERY_D_LOW     0.15f
#define MOTOR_AFTER_QUERY_D_HIGH    0.9f

// motor RLS after the query (learner_mode_act with LEARN_DURING_FLIGHT): a and
// b (x[0], x[1]) keep learning, tau (x[3]) and the intercept (x[2]) stay as
// probed. Freezing them is conditioning on them: the covariance of a and b
// becomes the Schur complement  P_ab - P_af P_ff^-1 P_fa  (the probe leaves
// a, b and c strongly correlated, so the marginal P_ab would give a and b a
// far too large gain right after the query), and the cross covariance is
// zeroed. Done once when the query is finished; it is idempotent.
static NOINLINE void motorRlsFreezeTauIdle(rls_t *rls) {
    const int n = rls->n; // 4, column major
    float *P = rls->P;
#define RLS_P(row, col) P[(col)*n + (row)]
    const float f00 = RLS_P(2, 2), f01 = RLS_P(2, 3), f11 = RLS_P(3, 3);
    const float det = f00 * f11 - f01 * f01;
    if (det > 1e-12f * MAX(f00 * f11, 1e-30f)) {
        // P_ff^-1 = [f11 -f01; -f01 f00] / det
        const float i00 = f11 / det, i01 = -f01 / det, i11 = f00 / det;
        float S[2][2];
        for (int r = 0; r < 2; r++) {
            for (int c = 0; c < 2; c++) {
                const float pr2 = RLS_P(r, 2), pr3 = RLS_P(r, 3);
                const float p2c = RLS_P(2, c), p3c = RLS_P(3, c);
                S[r][c] = RLS_P(r, c) - (pr2 * (i00 * p2c + i01 * p3c) + pr3 * (i01 * p2c + i11 * p3c));
            }
        }
        for (int r = 0; r < 2; r++) {
            for (int c = 0; c < 2; c++) {
                RLS_P(r, c) = S[r][c];
            }
        }
    }
    for (int r = 0; r < 2; r++) {
        for (int c = 2; c < 4; c++) {
            RLS_P(r, c) = 0.f;
            RLS_P(c, r) = 0.f;
        }
    }
#undef RLS_P
}

// motor RLS sample after the query, see motorRlsFreezeTauIdle: the frozen part
// moves to the output and its regressors are zeroed. With the cross
// covariance zero, this is the exact 2 parameter RLS of a and b, and x[2],
// x[3] do not change. A[0] is the (filtered) command d. NOINLINE:
// updateLearner is FAST_CODE and ITCM is full.
static NOINLINE void motorRlsSampleAB(rls_t *rls, float *A, float y) {
    if ((A[0] < MOTOR_AFTER_QUERY_D_LOW) || (A[0] > MOTOR_AFTER_QUERY_D_HIGH)) {
        return;
    }
    y -= A[2] * rls->x[2] + A[3] * rls->x[3];
    A[2] = 0.f;
    A[3] = 0.f;
    rlsNewSample(rls, A, &y, learnerFixedLambda());
}

// ---- motor slope for the INDI rpm loop (learner_rpm_slope_est)
//
// Model slope from the learned motor model omega = a d + b sqrt(d) + c:
//   s(d) = a + b / (2 sqrt(max(d, 0.1)))
// evaluated by indi.c at the synchronised command rpmCmd_f. Unlike
// omegaMax = a + b, which extrapolates the probe (up to ~50 % command) to
// full command, s(d) is evaluated where the motors were probed and fly.
//
// Estimator: scale alpha on the model slope, from the rpm loop's signals,
// which are in sync (both through z^-Nd, H_tau_d, H_tau_f):
//   HP(rpmOmega_f) = alpha * HP(omegaModel(rpmCmd_f)),  omegaModel(d) = a d + b sqrt(d)
// The high pass removes intercepts (idle, slow voltage changes), so alpha is
// the local gain error of the model. Exponentially weighted least squares
// (an instrumental variable, the rpm setpoint, made no difference in simulation):
//   alpha = (w0 + sum lambda^k x y) / (w0 + sum lambda^k x x)
// It starts at 1 (prior weight w0) when the query is done, forgets only while
// excited (lambda_k = 1 - (1 - lambda) min(1, x^2 / xRef^2)), is limited to
// [0.5, 2] and resets with LEARNER_MODE off. tau and idle stay as probed.
// Uses only rpmCmd_f in [MOTOR_AFTER_QUERY_D_LOW, _HIGH].
#define RPM_SLOPE_HP_HZ         2.f    // high pass on x, y
#define RPM_SLOPE_FORGET_S      1.f    // forgetting time constant while fully excited
#define RPM_SLOPE_X_REF         50.f   // rad/s of HP(omegaModel) at which forgetting is full
#define RPM_SLOPE_PRIOR_S       0.2f   // prior weight, in seconds of full excitation
#define RPM_SLOPE_ALPHA_MIN     0.5f
#define RPM_SLOPE_ALPHA_MAX     2.f

typedef struct rpmSlopeEstimator_s {
    pt1Filter_t lpX, lpY; // high pass = signal - low pass
    float sxx, sxy;
} rpmSlopeEstimator_t;

static rpmSlopeEstimator_t rpmSlopeEstimator[MAXU];
static bool rpmSlopeBootstrapped = false;

// not FAST_CODE: ITCM is full
static NOINLINE void updateRpmSlope(bool airborne) {
    const learnerConfig_t *config = learnerConfig();
    const bool modelValid = airborne && learnRun.initialized && (learningQueryState == LEARNING_QUERY_DONE);
    const bool estimate = modelValid && (config->rpmSlopeEst != LEARNER_RPM_SLOPE_OFF);
    const bool bootstrap = estimate && !rpmSlopeBootstrapped;

    const float f = indiRun.indiFrequency;
    const float lambda0 = 1.f - 1.f / (RPM_SLOPE_FORGET_S * f);
    const float w0 = RPM_SLOPE_PRIOR_S * f * sq(RPM_SLOPE_X_REF);
    const float hpGain = pt1FilterGain(RPM_SLOPE_HP_HZ, indiRun.dT);

    indiRun.rpmSlopeMode = config->rpmSlopeEst;
    for (int act = 0; act < MAXU; act++) {
        const bool motor = (act < indiRun.actNum) && (config->actMask & (1 << act))
            && (indiRun.actType[act] == INDI_ACT_TYPE_MOTOR);
        if (!modelValid || !motor) {
            indiRun.rpmModelA[act] = 0.f;
            indiRun.rpmModelB[act] = 0.f;
            indiRun.rpmSlopeAlpha[act] = 0.f;
            continue;
        }

        const float a = 1e3f * actRls[act].x[0]; // inverse y-scale, see updateLearner
        const float b = 1e3f * actRls[act].x[1];
        indiRun.rpmModelA[act] = a;
        indiRun.rpmModelB[act] = b;

        if (!estimate) {
            indiRun.rpmSlopeAlpha[act] = 0.f;
            continue;
        }

        rpmSlopeEstimator_t *e = &rpmSlopeEstimator[act];
        const float d = MAX(indiRun.rpmCmd_f[act], 0.f);
        const float x = a * d + b * sqrtf(d);
        const float y = indiRun.rpmOmega_f[act];
        if (bootstrap) {
            pt1FilterInit(&e->lpX, hpGain);
            pt1FilterInit(&e->lpY, hpGain);
            e->lpX.state = x;
            e->lpY.state = y;
            e->sxx = w0;
            e->sxy = w0;
            indiRun.rpmSlopeAlpha[act] = 1.f;
        }
        const float hx = x - pt1FilterApply(&e->lpX, x);
        const float hy = y - pt1FilterApply(&e->lpY, y);
        if ((d < MOTOR_AFTER_QUERY_D_LOW) || (d > MOTOR_AFTER_QUERY_D_HIGH)) {
            continue; // high passes keep running
        }

        const float lambda = 1.f - (1.f - lambda0) * MIN(1.f, sq(hx) / sq(RPM_SLOPE_X_REF));
        e->sxx = lambda * e->sxx + hx * hx;
        e->sxy = lambda * e->sxy + hx * hy;
        if (e->sxx > 1e-3f * w0) {
            indiRun.rpmSlopeAlpha[act] = constrainf(e->sxy / e->sxx, RPM_SLOPE_ALPHA_MIN, RPM_SLOPE_ALPHA_MAX);
        }
    }
    rpmSlopeBootstrapped = estimate;
}

#ifdef STM32H7
FAST_CODE
#endif
void updateLearner(timeUs_t current) {
    UNUSED(current);

    const learnerConfig_t *config = learnerConfig();

    bool airborne = ARMING_FLAG(ARMED)
            && FLIGHT_MODE(LEARNER_MODE)
            && !isTouchingGround()
            && (learningQueryState != LEARNING_QUERY_WAITING_FOR_LAUNCH);

    // modular_drone: in-flight learning without in-flight probing (re)starts
    // from the current profile every time we get airborne
    static bool inflightInitDone = false;
    if (!airborne) {
        inflightInitDone = false;
    } else if (!inflightInitDone
            && learnerFxIncremental()
            && (config->modeFx & LEARN_DURING_FLIGHT)
            && !(config->modeProbing & LEARN_PROBING_DURING_FLIGHT)) {
        initLearnerRls(true);
        inflightInitDone = true;
    }

    updateRpmSlope(airborne);

    if (!learnRun.initialized) {
        return; // no can do
    }

    learnerTimings.start = micros();

    // update learning sync filters
    updateLearningFilters();
    learnerTimings.filters = cmpTimeUs(micros(), learnerTimings.start);

    // if we are not armed, we do not learn
    if (!airborne) {
        learnerRetuneIndiFilters(); // in-flight learning ended
        return;
    }

    bool probing = proberRuntime.isGenRunning || isRunningNullExcitation;

    bool learnFx = (config->modeFx & LEARN_DURING_FLIGHT && !proberRuntime.isInitialized)
        || ((config->modeFx & LEARN_DURING_PROBING) && probing);

    // after the query, LEARN_DURING_FLIGHT continues with a and b only: tau and
    // the idle speed (or intercept c) stay as probed (see the motor RLS below).
    // (the prober clears isInitialized when it is done, so the first term
    // below is true after the query as well)
    const bool learnActAfterQuery = (config->modeAct & LEARN_DURING_FLIGHT)
        && (learningQueryState == LEARNING_QUERY_DONE);

    bool learnAct = (config->modeAct & LEARN_DURING_FLIGHT && !proberRuntime.isInitialized)
        || ((config->modeAct & LEARN_DURING_PROBING) && probing)
        || learnActAfterQuery;

    bool learnHover = (config->modeHover & LEARN_DURING_FLIGHT && !proberRuntime.isInitialized)
        || ((config->modeHover & LEARN_DURING_PROBING) && probing);

    // between launch and the start of the excitation (prober_pre_delay_ms):
    // wait 100ms for the motors to spool down, then learn the imu position
    bool imuLearningConditions = (learningQueryState == LEARNING_QUERY_DELAY)
            && (cmpTimeUs(current, learningQueryEnabledAt) > 100000)
            && (cmpTimeUs(current, proberRuntime.genStartTimeUs) < 0);

    if (imuLearningConditions) {
        // accIMU  =  accB  +  rateDot x R  +  rate x (rate x R)
        // assume accB = 0
        fp_vector_def* w = &learnRun.imuRate.V;
        fp_vector_def* dw = &learnRun.imuRateDot.V;
        fp_vector_def* a = &learnRun.imuSpf.V;

        // regressors

        // remember: column major formulation!
        float AT[3*3] = {
            -(w->Y * w->Y + w->Z * w->Z),   w->X * w->Y + dw->Z,           w->X * w->Z - dw->Y,
             w->X * w->Y - dw->Z,          -(w->X * w->X + w->Z * w->Z),   w->Y * w->Z + dw->X,
             w->X * w->Z + dw->Y,           w->Y * w->Z - dw->X,          -(w->X * w->X + w->Y * w->Y)
        };
        float y[3] = { a->X, a->Y, a->Z }; // in the 1 - 10 m/s/s range id say

        for (int i = 0; i < 9; i++) {
            AT[i] *= 1e-2f; // parameters are in the cm range, so make sure they will be around 1 to avoid numerical issues
            // it if true parameter is 30cm is logged at in 0.3*100*1000 = 30000, which is max for logging. 1mm is logged as 0.001*100*1000 = 100
        }

        // perform rls step
        rlsNewSample(&imuRls, AT, y, learnerFixedLambda());
    }
    learnerTimings.imu = cmpTimeUs(micros(), learnerTimings.start);

    if (learnFx) {
        // setup regressors
        float A[RLS_MAX_N] = {0};
        float ySpf[3];
        float yRateDot[3];

        const bool incremental = learnerFxIncremental();

        int m = 1, s = 1; 
//#ifndef LEARNER_IS_TAILSITTER
        for (int act = 0; act < indiRun.actNum; act++) {
            if (!(config->actMask & (1 << act))) {
                continue; // skip unselected actuators
            }

            switch (indiRun.actType[act]) {
                case INDI_ACT_TYPE_MOTOR:
                    if (incremental) {
                        // d(omega^2) = 2 omega d(omega), and d(omegaDot)
                        A[m] = 1e-5f * 2.f * learnRun.fxOmega[act] * learnRun.fxOmegaDiff[act];
                        A[m + learnRun.numMotors] = 1e-3f * learnRun.fxOmegaDotDiff[act];
                    } else {
                        A[m] = 1e-5f * learnRun.fxOmega[act] * learnRun.fxOmega[act];
                        A[m + learnRun.numMotors] = 1e-3f * learnRun.fxOmegaDot[act];
                    }
                    m++;
                    break;
                case INDI_ACT_TYPE_SERVO:
                case INDI_ACT_TYPE_OFF:
                default:
                    UNUSED(s);
                    break;
            }
        }
//#endif

        for (int ax = 0; ax < 3; ax++) {
            // first regressor is rate cross terms for inertia ratios
            // A[0] = -learnRun.imuRate.A[ (ax+1)%3 ] * learnRun.imuRate.A[ (ax+2)%3 ];
            A[0] = 0.f;

// #define LEARNER_IS_TAILSITTER_SYMMETRIC

#ifdef LEARNER_IS_TAILSITTER
            float w20 = learnRun.fxOmega[0] * learnRun.fxOmega[0];
            float w21 = learnRun.fxOmega[1] * learnRun.fxOmega[1];
            float w2d0 = w20 * (learnRun.fxOmega[2]);
            float w2d1 = w21 * (learnRun.fxOmega[3]);
            float wdot0 = learnRun.fxOmegaDot[0];
            float wdot1 = learnRun.fxOmegaDot[1];
            float d0Dot = learnRun.fxOmegaDot[2];
            float d1Dot = learnRun.fxOmegaDot[3];
            float d0DotDot = learnRun.fxOmegaDotDot[2];
            float d1DotDot = learnRun.fxOmegaDotDot[3];
            float u = 0.f;
            float v = 0.f;
            float w = 0.f;
            float p = learnRun.imuRate.A[0];
            float q = learnRun.imuRate.A[1];
            float r = learnRun.imuRate.A[2];
            float eta = sqrtf( (u*u+v*v+w*w) + 1.f * (p*p+q*q+r*r));
#ifdef LEARNER_IS_TAILSITTER_SYMMETRIC
            switch(ax){
                case 0: // roll
                    A[1] = 1e-5f * (w20 - w21); // motor 0 is left, motor 1 is right
                    A[2] = 0.f;
                    A[3] = 0.f;
                    A[4] = 1e-1f * eta * p;
                    break;
                case 1: // pitch
                    A[1] = 1e-5 * (w20 + w21); // motor 0 is left, motor 1 is right
                    A[2] = 1e-5 * (w2d0 + w2d1);
                    A[3] = 0.f;
                    A[4] = 1e-1f * eta * q;
                    break;
                case 2: // yaw
                    A[1] = 1e-5f * (w20 - w21); // motor 0 is left, motor 1 is right
                    A[2] = 1e-5f * (w2d0 - w2d1);
                    A[3] = 1e-3f * (wdot0 - wdot1);
                    A[4] = 1e-1f * eta * r;
                    break;
            }
#else
            switch(ax){
                case 0: // roll
                    A[1] = 1e-5f * (w20); // motor 0 is left
                    A[2] = 1e-5f * (w21);
                    A[3] = 0.f * 1e-5f * (w2d0);
                    A[4] = 0.f * 1e-5f * (w2d1);
                    A[5] = 0.f * 1e-0f * (d0Dot);
                    A[6] = 0.f * 1e-0f * (d1Dot);
                    A[7] = -1e-1f * eta * p;
                    A[8] = 0.f * 1e-2f * (d0DotDot);
                    A[9] = 0.f * 1e-2f * (d1DotDot);
                    break;
                case 1: // pitch
                    A[1] = 1e-5f * (w20); // motor 0 is left
                    A[2] = 1e-5f * (w21);
                    A[3] = 1e-5f * (w2d0);
                    A[4] = 1e-5f * (w2d1);
                    A[5] = 0.f * 1e-0f * (d0Dot);
                    A[6] = 0.f * 1e-0f * (d1Dot);
                    A[7] = -1e-1f * eta * q;
                    A[8] = 0.f * 1e-2f * (d0DotDot);
                    A[9] = 0.f * 1e-2f * (d1DotDot);
                    break;
                case 2: // yaw
                    A[1] = 1e-5f * (w20); // motor 0 is left
                    A[2] = 1e-5f * (w21);
                    A[3] = 1e-5f * (w2d0);
                    A[4] = 1e-5f * (w2d1);
                    A[5] = 0.f * 1e-3f * (wdot0);
                    A[6] = 0.f * 1e-3f * (wdot1);
                    A[7] = -1e-1f * eta * r;
                    break;
            }
#endif // LEARNER_IS_TAILSITTER_SYMMETRIC
#endif

            if (incremental) {
                ySpf[ax] = learnRun.fxSpfDiff.A[ax] * 10.f;
                yRateDot[ax] = learnRun.fxRateDotDiff.A[ax];
            } else {
                ySpf[ax] = learnRun.fxSpf.A[ax] * 10.f; // scaling likely depends on sample time..
                yRateDot[ax] = learnRun.fxRateDot.A[ax]; // scaling seems okay at this sample time/filtering
            }

            float lambda = learnerSampleLambda(probing);
            rlsNewSample(&fxRls[ax], A+1, &ySpf[ax], lambda); // spf (skip inertia term)
            rlsNewSample(&fxRls[ax+3], A, &yRateDot[ax], lambda); // RateDot (include inertia term)
        }

        // parallel alternative: perform rls step
        //rlsParallelNewSample(&fxSpfRls, A, ySpf);
        //rlsParallelNewSample(&fxRateDotRls, A, yRateDot);
    }

    learnerTimings.fx = cmpTimeUs(micros(), learnerTimings.start);

    if (learnAct) {
        float A[4]; // 4 regressors per actuator
        float y;
        // simple:  omega - idle = a*d                 - tau*omegaDot  (sqrt(d) and constant terms disabled)
        // full:    omega        = a*d + b*sqrt(d) + c - tau*omegaDot
        const bool simple = config->simpleMotorModel;
        const float idleOmega = learnerIdleOmega();

        for (int act = 0; act < indiRun.actNum; act++) {
            if (!(config->actMask & (1 << act))) {
                continue; // skip unselected actuators
            }

            switch (indiRun.actType[act]) {
                case INDI_ACT_TYPE_MOTOR:
                    A[0] = learnRun.motorD[act];
                    A[1] = simple ? 0.f : learnRun.motorSqrtD[act];
                    A[2] = simple ? 0.f : 1.f;
                    A[3] = -1e-4f * learnRun.motorOmegaDot[act];
                    y = (learnRun.motorOmega[act] - idleOmega) * 1e-3f; // get into range of 1
                    break;
                case INDI_ACT_TYPE_SERVO:
                    // now done before throw. see updateServoProber()
                    continue;
                    // A[0] = learnRun.motorD[act];
                    // A[1] = 0.f;
                    // A[2] = 0.f;
                    // A[3] = -1e-1f * learnRun.motorOmegaDot[act];
                    // y = 1e1f * learnRun.motorOmega[act]; // already in radians
                    // break;
                case INDI_ACT_TYPE_OFF:
                default:
                    continue;
            }

            if (learnActAfterQuery) {
                if (!actRlsFrozen) {
                    motorRlsFreezeTauIdle(&actRls[act]);
                }
                motorRlsSampleAB(&actRls[act], A, y);
            } else {
                rlsNewSample( &actRls[act], A, &y, learnerFixedLambda() );
            }
            if (simple) {
                actRls[act].x[1] = 0.f;
                actRls[act].x[2] = 0.f;
            }
        }
    }

    actRlsFrozen = learnActAfterQuery;

    learnerTimings.motor = cmpTimeUs(micros(), learnerTimings.start);

    bool gainTuningConditions = learnAct;

    if (gainTuningConditions) {
        // get slowest actuator
        float maxTau = 0.f;
        float maxTauMotors = 0.f;
        for (int act = 0; act < indiRun.actNum; act++) {
            if (!(config->actMask & (1 << act))) {
                continue; // skip unselected actuators
            }

            if (indiRun.actType[act] == INDI_ACT_TYPE_OFF) {
                continue; // skip unsupported actuator types
            }

            if (indiRun.actType[act] == INDI_ACT_TYPE_SERVO) {
                maxTau = MAX(maxTau, (actRls[act].x[3]+actRls[act].x[2]) * 0.1f);
            } else {
                maxTau = MAX(maxTau, (actRls[act].x[3]) * 0.1f);
                maxTauMotors = MAX(maxTauMotors, (actRls[act].x[3]) * 0.1f);
            }

        }

        maxTau = constrainf(maxTau, 0.01f, 0.2f);
        maxTauMotors = constrainf(maxTauMotors, 0.01f, 0.2f);

        if (indiRun.useGainScheduling) {
            // rate and attitude gains come from the schedule (updateLearnedParameters),
            // still set velocity and position gains from the cascade
            float tempGain = 0.25f / (sq(learnRun.zeta[LEARNER_LOOP_HORIZONTAL_RATE]) * maxTau);
            for (int loop = LEARNER_LOOP_HORIZONTAL_ATTITUDE; loop <= LEARNER_LOOP_HORIZONTAL_POSITION; loop++) {
                tempGain = 0.25f * tempGain / sq(learnRun.zeta[loop]);
                if (loop > LEARNER_LOOP_HORIZONTAL_ATTITUDE) {
                    learnRun.gains[loop] = tempGain;
                }
            }
        } else {
            // calculate horizontal gains
            learnRun.gains[LEARNER_LOOP_HORIZONTAL_RATE] = 
                0.25f / (sq(learnRun.zeta[LEARNER_LOOP_HORIZONTAL_RATE]) * maxTau);

            for (int loop = LEARNER_LOOP_HORIZONTAL_ATTITUDE; loop <= LEARNER_LOOP_HORIZONTAL_POSITION; loop++) {
                learnRun.gains[loop] = 0.25f * learnRun.gains[loop-1] / sq(learnRun.zeta[loop]);
            }
        }
        // modular_drone: log the feedforward filter coefficients in place of the pre-feedforward setpoint
        indiRun.attSpNedPreFeedforward.w = indiRun.feedforwardFilterCoefs[0];
        indiRun.attSpNedPreFeedforward.x = indiRun.feedforwardFilterCoefs[1];
        indiRun.attSpNedPreFeedforward.y = indiRun.feedforwardFilterCoefs[2];

        // calculate vertical gains
        learnRun.gains[LEARNER_LOOP_VERTICAL_VELOCITY] =
            0.25f / (sq(learnRun.zeta[LEARNER_LOOP_VERTICAL_VELOCITY]) * maxTauMotors);

        learnRun.gains[LEARNER_LOOP_VERTICAL_POSITION] =
            0.25f * learnRun.gains[LEARNER_LOOP_VERTICAL_VELOCITY] / sq(learnRun.zeta[LEARNER_LOOP_VERTICAL_POSITION]);
    }
    learnerTimings.gains = cmpTimeUs(micros(), learnerTimings.start);

    updateLearnedParameters(indiProfileLearned, positionProfileLearned);
    learnerTimings.updating = cmpTimeUs(micros(), learnerTimings.start);


    static bool hoverAttitudeSuccess = false;
    UNUSED(hoverAttitudeSuccess);
    if (learnHover) {
        hoverAttitudeSuccess = calculateHoverAttitude();
    }

    learnerTimings.hover = cmpTimeUs(micros(), learnerTimings.start);

    // Apply the learned profiles. While learning, the learned INDI profile is
    // made active early (learner_apply_indi_profile) and only its parameters
    // are refreshed every loop. The stateful filters (actuator and rpm models,
    // feedforward, lead-lag) are re-tuned once, when the learning stops: at the
    // end of the query, or when in-flight learning ends. They keep their state
    // then (initIndiRuntime while armed), so control does not see a transient.
    learnerApplyProfiles(learnFx || learnAct || learnHover);

#ifdef USE_CLI_DEBUG_PRINT
    static unsigned int printCounter = 0;
    if (!(++printCounter % 1000))
        cliPrintLinef("Learner Timings (us): filt %d, imu %d, fx %d, mot %d, gain %d, update %d, hover %d", 
                    learnerTimings.filters,
                    learnerTimings.imu,
                    learnerTimings.fx,
                    learnerTimings.motor,
                    learnerTimings.gains,
                    learnerTimings.updating,
                    learnerTimings.hover);
#endif
}

// modular_drone: rate and attitude gains from the gain schedule (indi_use_gain_scheduling),
// as a function of the slowest motor time constant and the least control effectiveness
static void updateScheduledGains(indiProfile_t* indi) {
    const learnerConfig_t* config = learnerConfig();

    // TODO: Put this somewhere more logical
    float kEtaMin = 1.0f;
    float kOmegaMin = 1.0f;

    float kFf = 0.0f;
    float pFf = 0.0f;
    float zFf = 0.0f;

    // get slowest motor
    float maxTau = 0.0f;
    for (int act = 0; act < indiRun.actNum; act++) {
        if ((config->actMask & (1 << act)) && (indiRun.actType[act] == INDI_ACT_TYPE_MOTOR)) {
            maxTau = MAX(maxTau, actRls[act].x[3] * 0.1f);
        }
    }
    maxTau = constrainf(maxTau, 0.01f, 0.2f);

    for (int axis = 0; axis < 3; axis++) {
        // Find minimal control coefficient for each axis
        float minC = INFINITY;
        for (int act = 0; act < indiRun.actNum; act++) {
            if (!(config->actMask & (1 << act)) || (indiRun.actType[act] != INDI_ACT_TYPE_MOTOR)) {
                continue;
            }
            switch (axis) {
                case FD_ROLL: minC = MIN(minC, abs(indi->actG1_roll[act])); break;
                case FD_PITCH: minC = MIN(minC, abs(indi->actG1_pitch[act])); break;
                case FD_YAW: minC = MIN(minC, abs(indi->actG1_yaw[act])); break;
            }
        }

        minC = minC * 0.1f; // Convert C unit
        switch (indiRun.gainSchedulingType) {
            case GAIN_SCHEDULE_1D_INTERP:
                indi->rateGains[axis] = (uint16_t)(10.0f * interpolate1D(kOmega1D.xAxis, kOmega1D.table, kOmega1D.xSize, maxTau));
                indi->attGains[axis] = (uint16_t)(interpolate1D(kEta1D.xAxis, kEta1D.table, kEta1D.xSize, maxTau) * indi->rateGains[axis]);

                if (indiRun.gainScheduleFf) {
                    kFf = interpolate1D(ffK1D.xAxis, ffK1D.table, ffK1D.xSize, maxTau);
                    pFf = interpolate1D(ffPole1D.xAxis, ffPole1D.table, ffPole1D.xSize, maxTau);
                    zFf = pFf / kFf; // Based on 0 dB gain at LF
                    indi->feedforwardFilterCoefs[0] = kFf * 1e6f;
                    indi->feedforwardFilterCoefs[1] = zFf * 1e6f;
                    indi->feedforwardFilterCoefs[2] = pFf * 1e6f;
                    indiRun.feedforwardFilterCoefs[0] = kFf;
                    indiRun.feedforwardFilterCoefs[1] = zFf;
                    indiRun.feedforwardFilterCoefs[2] = pFf;
                }
                break;
            case GAIN_SCHEDULE_2D_INTERP:
                indi->rateGains[axis] = (uint16_t)(10.0f * interpolate2D(kOmega2D.xAxis, kOmega2D.xSize, kOmega2D.yAxis, kOmega2D.ySize,
                                                                        (const float**)kOmega2D.table, maxTau, minC));
                indi->attGains[axis] = (uint16_t)(interpolate2D(kEta2D.xAxis, kEta2D.xSize, kEta2D.yAxis, kEta2D.ySize,
                                                                       (const float**)kEta2D.table, maxTau, minC) * indi->rateGains[axis]);
                if (indiRun.gainScheduleFf) {
                    kFf = interpolate2D(ffK2D.xAxis, ffK2D.xSize, ffK2D.yAxis, ffK2D.ySize,
                                             (const float**)ffK2D.table, maxTau, minC);
                    pFf = -interpolate2D(ffPole2D.xAxis, ffPole2D.xSize, ffPole2D.yAxis, ffPole2D.ySize,
                                             (const float**)ffPole2D.table, maxTau, minC);
                    zFf = 0.f;
                }
                break;
            case GAIN_SCHEDULE_1D_POLY:
                indi->rateGains[axis] = (uint16_t)(10.0f * evalPoly1D(&kOmegaPoly1D, maxTau));
                indi->attGains[axis] = (uint16_t)(evalPoly1D(&kEtaPoly1D, maxTau) * indi->rateGains[axis]);
                if (indiRun.gainScheduleFf) {
                    kFf = evalPoly1D(&ffKPoly1D, maxTau);
                    pFf = -evalPoly1D(&ffPolePoly1D, maxTau); // ffPolePoly is defined as the polynomial through -p
                    zFf = indiRun.useFeedforwardFilter ? zFf : 0.f; // zFf is 0 here
                }
                break;
            case GAIN_SCHEDULE_2D_POLY:
                indi->rateGains[axis] = (uint16_t)(10.0f * evalPoly2D(&kOmegaPoly2D, maxTau, minC));
                indi->attGains[axis] = (uint16_t)(evalPoly2D(&kEtaPoly2D, maxTau, minC) * indi->rateGains[axis]);
                if (indiRun.gainScheduleFf) {
                    kFf = evalPoly2D(&ffKPoly2D, maxTau, minC);
                    pFf = -evalPoly2D(&ffPolePoly2D, maxTau, minC);
                    zFf = 0.f;
                }
                break;
        }
        if (indiRun.gainScheduleFf && (axis == FD_ROLL)) {
            // the feedforward filter itself is re-built from these when the
            // learning stops (initIndiRuntime), not every loop: that reset its state.
            // One coefficient set for roll and pitch (the 2D schedules used to
            // build per-axis filters from the per-axis minC; roll's is kept)
            indi->feedforwardFilterCoefs[0] = kFf * 1e6f;
            indi->feedforwardFilterCoefs[1] = zFf * 1e6f;
            indi->feedforwardFilterCoefs[2] = pFf * 1e6f;
            indiRun.feedforwardFilterCoefs[0] = kFf;
            indiRun.feedforwardFilterCoefs[1] = zFf;
            indiRun.feedforwardFilterCoefs[2] = pFf;
        }

        // Ensure gains are above minimum
        indi->rateGains[axis] = MAX(indi->rateGains[axis], (uint16_t)(10.0f * kOmegaMin));
        indi->attGains[axis] = MAX(indi->attGains[axis], (uint16_t)(kEtaMin * indi->rateGains[axis]));
        learnRun.gains[LEARNER_LOOP_HORIZONTAL_RATE] = indi->rateGains[axis] / 10.0f;
        learnRun.gains[LEARNER_LOOP_HORIZONTAL_ATTITUDE] = (float)indi->attGains[axis] / (float)indi->rateGains[axis];
    }
}

void updateLearnedParameters(indiProfile_t* indi, positionProfile_t* pos) {
    const learnerConfig_t* config = learnerConfig(); // fix this line

    if (indiRun.useGainScheduling) {
        updateScheduledGains(indi);
    } else {
        for (int axis = 0; axis < 3; axis++) {
            indi->rateGains[axis] = (uint16_t)
                constrainf(10.f * learnRun.gains[LEARNER_LOOP_HORIZONTAL_RATE],
                    1.f, (1 << 16) - 1.f);
            // attGains are expected for parallel PD, but we have cascaded, so
            indi->attGains[axis]  = (uint16_t) 
                constrainf(10.f * learnRun.gains[LEARNER_LOOP_HORIZONTAL_ATTITUDE] * learnRun.gains[LEARNER_LOOP_HORIZONTAL_RATE],
                    1.f, (1 << 16) - 1.f);
        }

#ifdef LEARNER_IS_TAILSITTER
        // roll boost (cbe69f73b)
        indi->rateGains[FD_ROLL] = constrainu(indi->rateGains[FD_ROLL] * 2, 1, (1 << 16) - 1);
        indi->attGains[FD_ROLL] = constrainu(indi->attGains[FD_ROLL] * 2, 1, (1 << 16) - 1);
#endif
    }

    // same for position
    pos->horz_p = (uint8_t) 
        constrainf(10.f * learnRun.gains[LEARNER_LOOP_HORIZONTAL_POSITION] * learnRun.gains[LEARNER_LOOP_HORIZONTAL_VELOCITY],
            1.f, 255.f);
    pos->horz_d = (uint8_t)
        constrainf(10.f * learnRun.gains[LEARNER_LOOP_HORIZONTAL_VELOCITY],
            1.f, 255.f);
    pos->horz_i = pos->horz_d / 10; // fudge factor: by lack of better option at this point
    if ((config->zetaVelocityVert == 0) || (config->zetaPositionVert == 0)) {
        // modular_drone: vertical gains same as horizontal
        pos->vert_p = pos->horz_p;
        pos->vert_i = pos->horz_i;
        pos->vert_d = pos->horz_d;
    } else {
        pos->vert_p = (uint8_t)
            constrainf(10.f * learnRun.gains[LEARNER_LOOP_VERTICAL_POSITION] * learnRun.gains[LEARNER_LOOP_VERTICAL_VELOCITY],
                1.f, 255.f);
        pos->vert_d = (uint8_t)
            constrainf(10.f * learnRun.gains[LEARNER_LOOP_VERTICAL_VELOCITY],
                1.f, 255.f);
        pos->vert_i = pos->vert_d / 10; // fudge factor: by lack of better option at this point
    }

    // pos->horz_max_v = 250; // cm/s
    // pos->horz_max_a = 500; // cm/s/s
    // pos->horz_max_iterm = 200; // cm/s
    // pos->max_tilt = 40; // conservative, like the others
    // pos->vert_max_v_up = 100; // cm/s
    // pos->vert_max_v_down = 100; // cm/s
    // pos->vert_max_a_up = 1000; // cm/s/s
    // pos->vert_max_a_down = 500; // cm/s/s
#ifdef LEARNER_IS_TAILSITTER
    pos->vert_max_a_up = 2500; // cm/s/s
    pos->vert_max_a_down = 500; // cm/s/s
#endif
    // pos->vert_max_iterm = 100; // cm/s/s
    // fudge factor 0.5f, maybe try to see what happens with lower zeta_attitude
    pos->yaw_p = (uint8_t) 
        constrainf(10.f * .5f * learnRun.gains[LEARNER_LOOP_HORIZONTAL_ATTITUDE],
            1.f, 255.f); // degs per sec * 10
    // pos->weathervane_p = 0;
    // pos->weathervane_min_v = 200; // cm/s/s
    // pos->use_spf_attenuation = 1;

    // indi->manualUseCoordinatedYaw = 1;
    // indi->manualMaxUpwardsSpf = 20; // conservative

    // indi->attMaxTiltRate = 500; // reduce slightly
    // indi->attMaxYawRate = 300; // reduce

    fp_quaternion_t imu_to_hover;
    fp_quaternionProducts_t imu_to_hoverP;
    fp_rotationMatrix_t imu_to_hoverR;
    imu_to_hover = hoverAttitude; // copy, not pointer
    imu_to_hover.w *= -1.; // inverse
    quaternionProducts_of_quaternion(&imu_to_hoverP, &imu_to_hover);
    rotationMatrix_of_quaternionProducts(&imu_to_hoverR, &imu_to_hoverP);

#if defined(LEARNER_IS_TAILSITTER)
    // Tailsitter specific code (see indi_init)
    indi->tails_use_scheduled = true;
    indi->tails_use_sine = false;
    indi->tails_d0[0] = -2100;
    indi->tails_d0[1] = -912;
    indi->tails_cxw[0]  = 405;
    indi->tails_cxw[1]  = 405;
    indi->tails_cyw[0]  = 0;
    indi->tails_cyw[1]  = 0;
    indi->tails_czw[0]  = -2481;
    indi->tails_czw[1]  = -2481;
    indi->tails_clw[0]  = +2597;
    indi->tails_clw[1]  = -2597;
    indi->tails_cmw[0]  = 0;
    indi->tails_cmw[1]  = 0;
    indi->tails_cnw[0]  = -702;
    indi->tails_cnw[1]  = +702;
    indi->tails_cnwd[0] = -260;
    indi->tails_cnwd[1] = +260;
    indi->tails_cxd[0]  = -125;
    indi->tails_cxd[1]  = -125;
    indi->tails_cmd[0]  = -1300;
    indi->tails_cmd[1]  = -1300;
    indi->tails_cnd[0]  = -1122;
    indi->tails_cnd[1]  = +1122;

    indi->tails_cmdd[0] = 0;
    indi->tails_cmdd[1] = 0;
    indi->tails_cndd[0] = 0;
    indi->tails_cndd[1] = 0;

#if defined(LEARNER_IS_TAILSITTER_SYMMETRIC)
    indi->tails_d0[0] = 0;
    indi->tails_d0[1] = 0;
    indi->tails_clw[0]  = (int16_t) (1e8f * fxRls[0+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_clw[1]  = -indi->tails_clw[0];
    indi->tails_cmw[0]  = (int16_t) (1e8f * fxRls[1+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmw[1]  = indi->tails_cmw[0];
    indi->tails_cnw[0]  = (int16_t) (1e8f * fxRls[2+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnw[1]  = -indi->tails_cnw[0];
    indi->tails_cnwd[0] = (int16_t) (1e5f * fxRls[2+3].x[3] * 1e-3f * 1e0f); // 1e-3 for omegadot scaling, 1e0 for y-scaling
    indi->tails_cnwd[1] = -indi->tails_cnwd[0];
    indi->tails_cmd[0] = (int16_t) (1e8f * fxRls[1+3].x[2] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmd[1] = indi->tails_cmd[0];
    indi->tails_cnd[0] = (int16_t) (1e8f * fxRls[2+3].x[2] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnd[1] = -indi->tails_cnd[0];

    UNUSED(config);
    UNUSED(actG2rotIMU);
#else

    indi->tails_cxw[0] = 0;
    indi->tails_cxw[1] = 0;
    indi->tails_cyw[0] = 0;
    indi->tails_cyw[1] = 0;
    indi->tails_czw[0] = (int16_t) (1e9f * fxRls[2].x[0] * 1e-5f * 1e-1f); // 1e-5 for omega^2 scaling, 1e-1 for y-scaling
    indi->tails_czw[1] = (int16_t) (1e9f * fxRls[2].x[1] * 1e-5f * 1e-1f); // 1e-5 for omega^2 scaling, 1e-1 for y-scaling
    indi->tails_cxd[0] = 0;
    indi->tails_cxd[1] = 0;

    indi->tails_d0[0] = 0;
    indi->tails_d0[1] = 0;

    indi->tails_clw[0]  = (int16_t) (1e8f * fxRls[0+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_clw[1]  = (int16_t) (1e8f * fxRls[0+3].x[2] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling

    indi->tails_cmw[0]  = (int16_t) (1e8f * fxRls[1+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmw[1]  = (int16_t) (1e8f * fxRls[1+3].x[2] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmd[0]  = (int16_t) (1e8f * fxRls[1+3].x[3] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmd[1]  = (int16_t) (1e8f * fxRls[1+3].x[4] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cmdd[0] = (int16_t) 0;
    indi->tails_cmdd[1] = (int16_t) 0;

    indi->tails_cnw[0]  = (int16_t) (1e8f * fxRls[2+3].x[1] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnw[1]  = (int16_t) (1e8f * fxRls[2+3].x[2] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnd[0]  = (int16_t) (1e8f * fxRls[2+3].x[3] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnd[1]  = (int16_t) (1e8f * fxRls[2+3].x[4] * 1e-5f * 1e0f); // 1e-5 for omega^2 scaling, 1e0 for y-scaling
    indi->tails_cnwd[0] = (int16_t) 0;
    indi->tails_cnwd[1] = (int16_t) 0;
    indi->tails_cndd[0] = (int16_t) 0;
    indi->tails_cndd[1] = (int16_t) 0;

    UNUSED(config);
    UNUSED(actG2rotIMU);
#endif // LEARNER_IS_TAILSITTER_SYMMETRIC
#else
    indi->actNum = indiRun.actNum;
    int m = 0;
    for (int act = 0; act < indi->actNum; act++) {
        if (!(config->actMask & (1 << act)) || (indiRun.actType[act] != INDI_ACT_TYPE_MOTOR)) {
            continue; // skip unselected actuators and servos (packed motor index m, see initLearnerRls)
        }

        //              inv y-scale 
        // simple model: idle + a*1.  full model: a*1 + b*sqrt(1) (intercept c not included)
        float maxOmega =   1e3f  *  (actRls[act].x[0] + actRls[act].x[1]) + learnerIdleOmega();
        if (config->hardcodeMaxRpm > 0) {
            // learner_hardcode_max_rpm, replaces build flag LEARNER_HARDCODE_MAXRPM
            maxOmega = 2.f * M_PIf / 60.f  *  (float) config->hardcodeMaxRpm;
        }
        indi->actMaxRpm[act] = MAX(100.f, 60.f * 0.5f / M_PIf  *  maxOmega); // convert to deg/s
        indi->actHoverRpm[act] = indi->actMaxRpm[act] >> 1; // guess, shouldnt matter since we have useRpmDotFeedback = true
        //                                            inv y-scale   a-scale     config-scale
        indi->actTimeConstMs[act] = (uint8_t) constrainf(1e3f      *  1e-4f  *    1000.f     * actRls[act].x[3], 10.f, 200.f);

        // k = a / (a + b) (todo: match the thrust curve shape better). Clamped to
        // the range updateLinearization uses. If a or b is not positive, use the
        // shape of the remaining term: omega ~ d (b <= 0) gives thrust ~ d^2,
        // k = max; omega ~ sqrt(d) (a <= 0) gives thrust ~ d, k = min. If both are
        // not positive (or NaN), or with the simple model (b = 0 by construction),
        // keep the profile's value.
        const float a = actRls[act].x[0];
        const float b = actRls[act].x[1];
        if ((a > 0.f) && (b > 0.f)) {
            indi->actNonlinearity[act] = (uint8_t) lrintf(100.f * constrainf(a / (a + b),
                LEARNER_NONLIN_K_MIN, LEARNER_NONLIN_K_MAX));
        } else if (config->simpleMotorModel) {
            // keep
        } else if (a > 0.f) {
            indi->actNonlinearity[act] = (uint8_t) lrintf(100.f * LEARNER_NONLIN_K_MAX);
        } else if (b > 0.f) {
            indi->actNonlinearity[act] = (uint8_t) lrintf(100.f * LEARNER_NONLIN_K_MIN);
        }

        actG1linIMU[m].V.X = 0.1f     * 1e-5f * sq(maxOmega) *     1e2f     * fxRls[0].x[m];
        actG1linIMU[m].V.Y = 0.1f     * 1e-5f * sq(maxOmega) *     1e2f     * fxRls[1].x[m];
        actG1linIMU[m].V.Z = 0.1f     * 1e-5f * sq(maxOmega) *     1e2f     * fxRls[2].x[m];
        actG1rotIMU[m].V.X = 1.f      * 1e-5f * sq(maxOmega) *     1e1f     * fxRls[3].x[1 + m];
        actG1rotIMU[m].V.Y = 1.f      * 1e-5f * sq(maxOmega) *     1e1f     * fxRls[4].x[1 + m];
        actG1rotIMU[m].V.Z = 1.f      * 1e-5f * sq(maxOmega) *     1e1f     * fxRls[5].x[1 + m];
        actG2rotIMU[m].V.X = 1.f      * 1e-3f                *     1e5f     * fxRls[3].x[1 + learnRun.numMotors + m];
        actG2rotIMU[m].V.Y = 1.f      * 1e-3f                *     1e5f     * fxRls[4].x[1 + learnRun.numMotors + m];
        actG2rotIMU[m].V.Z = 1.f      * 1e-3f                *     1e5f     * fxRls[5].x[1 + learnRun.numMotors + m];

        fp_vector_t actG1linHover, actG1rotHover, actG2rotHover;

        actG1linHover = actG1linIMU[m];
        rotate_vector_with_rotationMatrix(&actG1linHover, &imu_to_hoverR);

        actG1rotHover = actG1rotIMU[m];
        rotate_vector_with_rotationMatrix(&actG1rotHover, &imu_to_hoverR);

        actG2rotHover = actG2rotIMU[m];
        rotate_vector_with_rotationMatrix(&actG2rotHover, &imu_to_hoverR);

        if (config->hardcodeLinearForces) {
            // learner_hardcode_linear_forces, replaces build flag LEARNER_HARDCODE_LINEAR_FORCES
            indi->actG1_fx[act]    = config->hardcodeG1Fx;
            indi->actG1_fy[act]    = config->hardcodeG1Fy;
            indi->actG1_fz[act]    = config->hardcodeG1Fz;
        } else {
            indi->actG1_fx[act]    = actG1linHover.V.X;
            indi->actG1_fy[act]    = actG1linHover.V.Y;
            indi->actG1_fz[act]    = actG1linHover.V.Z;
        }
        indi->actG1_roll[act]  = actG1rotHover.V.X;
        indi->actG1_pitch[act] = actG1rotHover.V.Y;
        indi->actG1_yaw[act]   = actG1rotHover.V.Z;
        indi->actG2_roll[act]  = actG2rotHover.V.X;
        indi->actG2_pitch[act] = actG2rotHover.V.Y;
        indi->actG2_yaw[act]   = actG2rotHover.V.Z;

        indi->wlsWu[act] = 1.;
        indi->u_pref[act] = 0;

        m++;
    }
#endif // LEARNER_IS_TAILSITTER

    // indi->imuSyncLp2Hz = 15; // lord knows
    // indi->wlsWv[0] = 1;
    // indi->wlsWv[1] = 1;
    // indi->wlsWv[2] = 50;
    // indi->wlsWv[3] = 50;
    // indi->wlsWv[4] = 50;
    // indi->wlsWv[5] = 5;

    // keep same:
    // indi->useIncrement = true;
    // indi->useRpmDotFeedback = true;
    // indi->useConstantG2 = false;
    // indi->useRpmFeedback = false;
    // indi->maxRateSp = 1800.f for all
    // indi->useWls = true;
    // indi->wlsMaxIter = 1;
    // indi->wlsAlgo = AS_QR;
    // indi->wlsCondBound = ...;
    // indi->wlsNanLimit = 10;

}

void testLearner(void) {
    rlsTest();
    learnerConfigMutable()->actMask = 0x003F; // all 6 motors

    float G1Tmp[6][6] = {
        {-0.83072608, -0.83072608, -0.83072608, -0.83072608, -0.83072608, -0.83072608},
        {-0.55116244, -0.55116244, -0.55116244, -0.55116244, -0.55116244, -0.55116244},
        {0.07819308,  0.07819308,  0.07819308,  0.07819308,  0.07819308, 0.07819308},
        {1.05405066, -0.07579926, -1.5856529 ,  0.60740149,  1.21480297, 1.82220446},
        {0.03071845, -1.61020823,  0.50788336,  1.07160642,  2.14321284, 3.21481927},
        {-1.37405734,  0.63362759, -0.47724144,  1.21767118,  2.43534237, 3.65301355}
    };
    for (int row = 0; row < 6; row++)
        for (int col = 0; col < 6; col++)
            indiRun.actG1[row][col] = G1Tmp[row][col];

    updateLearner(0);
    updateLearner(0);
    updateLearner(0);
    // expecting thrustVector = -8.14942279, -5.4069035 ,  0.76707411
}

// query
// --- query state machine
//
//   IDLE --(LEARNER_MODE and a probing trigger, see enableConditions)--> WAITING_FOR_LAUNCH
//   WAITING_FOR_LAUNCH --(catapult done / armed after throw / in flight)--> DELAY
//   DELAY/ACTIVE --(prober finished or timed out)--> DONE
//     (with learner_null_enable and 5+ motors, ACTIVE then runs the
//     nullspace excitation, see runNullExcitation)
//   any --(LEARNER_MODE off)--> IDLE
//
// DONE is final: a new query needs LEARNER_MODE to be switched off and on again.
//
// Board misalignment (learner_*_misalignment, learner_randomize_misalignment,
// for testing in simulation) is applied once, after the catapult launch and
// before the query starts, and kept for the rest of the flight, so the learner
// has to resolve it. It is undone when LEARNER_MODE is switched off, or when
// the catapult sequence restarts.

#include "flight/learning_prober.h"

// --- nullspace excitation (multirotors with 5 to LEARNING_MAX_ACT motors)
//
// After the prober, the motors are pulsed along vectors in the nullspace of
// the learned rotational effectiveness Br (3 x n), so the force effectiveness
// is excited without rotating the craft: no rotation rates, so no centripetal
// terms from an imperfectly corrected IMU offset and no gyroscopic (tennis
// racket) effects in the estimation. Each vector gets a step
// (learner_null_step_ms, _step_amplitude), then a linear ramp down (_ramp_ms,
// _ramp_amplitude), then a pause (_gap_ms). The sequence ends after the pause
// of the last vector.
//
// The vectors must be non-negative (the excitation is added on top of the
// controller, and motors cannot push), so they cannot simply be an orthonormal
// basis of the nullspace Nr (dimension d = n - 3). The non-negative part
// C = Nr n R^n+ is a convex cone. If the craft can hover with all motors > 0,
// C is d-dimensional and has at least d edges (vectors with n - 4 zero
// motors). Two implementations of nullspaceExcitationVectors:
//  - default: enumerate the C(n, 4) candidate edges. With the n - 4 zero
//    motors fixed, the other 4 follow from 4 3x3 determinants of Q1 (Q1:
//    orthonormal basis of the row space of Br, same nullspace as Br), keep
//    the non-negative ones (nullEdges).
//  - LEARNER_NULL_EXC_LP: the edges are the vertices of the polytope
//      P = { x : Q1^T x = 0, 1^T x = 1, x >= 0 },
//    the basic feasible solutions of a standard-form LP with 4 equality
//    rows. LPs  max +-q^T x  over P (small dense simplex, nullLp*, 4 x (n + 4)
//    tableau, warm-started) find the edges furthest along directions q in Nr
//    orthogonal to the vectors picked so far, so not all edges are listed.
// The goal is the d edges with the largest Gram determinant, of the edges at
// unit length (learner_null_select_max_elem = 0, angles only: the best
// conditioned set), or scaled to max element 1 (= 1, as they are applied, so
// vectors with more total thrust are preferred). With the enumeration and 6 motors (d = 3, at most
// 6 edges) all triplets are tried, so the selection is exact. Otherwise d
// edges are picked greedily, the first furthest from the uniform thrust
// direction, then each furthest from the span of the previous ones, and then
// improved by swaps (enumeration: the swap that increases the determinant
// most; LP: each vector for the edge furthest from the span of the others).
// Cost for 6 motors: about 1 us; the enumeration is faster than the LP up to
// about 10 motors.
//
// The vectors are computed when the excitation starts (calculateRotNullspace,
// needs learner_act_mask to select the same motors as prober_act_mask). With
// 6 motors and no usable estimate (fx not learned while probing, Br rank
// deficient, no non-negative vector), the hardcoded pairs 1+4, 2+5, 3+6
// (testRotNull) are used, with other motor counts the excitation is skipped.
// learner_null_hardcoded = 1 always uses the pairs (modular_drone2
// behaviour), with other motor counts the excitation is skipped.
// Quadrotors (d = 1, the hover direction only) are not excited.
//
// The pulse of a vector ends early when the gyro leaves a band around the
// rate at its start (like the prober, a growing share of prober_gyro_max).
//
// The controller during the sequence is learner_null_control. RATE (default):
// INDI runs on top of the excitation as rate control to zero rates without
// force control and without increments (plain dynamic inversion, see
// getMotorCommands). Its actuator limits leave room for the excitation, so the
// excitation is never cut.

#define NULL_EXC_MIN_MOTORS 5
#define NULL_EXC_MAX_MOTORS LEARNING_MAX_ACT
#define NULL_EXC_MAX_VECS (NULL_EXC_MAX_MOTORS - 3)
#define NULL_EXC_MIN_DIST 0.1f          // a new unit vector must be this far from the span of the previous ones
#define NULL_EXC_REFINE_SWEEPS 3

#if NULL_EXC_MAX_MOTORS >= 6
#define NULL_EXC_HAVE_FALLBACK
#define NUM_TEST_NULL_VECS 3
// fallback for 6 motors, elements must be >= 0, see runNullExcitation
static const float testRotNull[NUM_TEST_NULL_VECS][6] = {
    { 1.0f,  0.0f,  0.0f,  1.0f,  0.0f,  0.0f }, // motor 1 + motor 4
    { 0.0f,  1.0f,  0.0f,  0.0f,  1.0f,  0.0f }, // motor 2 + motor 5
    { 0.0f,  0.0f,  1.0f,  0.0f,  0.0f,  1.0f }, // motor 3 + motor 6
};
#endif

// vectors of the current sequence, in the order of nullExc.act, max element 1.
// Not static: read by the simulation (support/simulation).
float learnerNullExcVecs[NULL_EXC_MAX_VECS][NULL_EXC_MAX_MOTORS];
int learnerNullExcNumVecs = 0;
bool learnerNullExcVecsLearned = false; // false: fallback testRotNull
// why the fallback was used (or 0: learned). Not static: read by the simulation.
typedef enum {
    NULL_EXC_VECS_LEARNED = 0,
    NULL_EXC_VECS_NO_NULLSPACE,     // the learned Br is not full rank (fx not learned?)
    NULL_EXC_VECS_OTHER_MOTORS,     // learner_act_mask selects other motors than prober_act_mask
    NULL_EXC_VECS_NOT_HOVERABLE,    // no non-negative vector in the learned nullspace
    NULL_EXC_VECS_HARDCODED,        // learner_null_hardcoded: not computed
} nullExcVecsStatus_t;
int learnerNullExcVecsStatus = NULL_EXC_VECS_NO_NULLSPACE;

static struct {
    int n;                  // number of excited motors
    int vec;                // current vector, learnerNullExcNumVecs when finished
    timeUs_t vecStartUs;
    bool pulseAborted;      // gyro limit hit during the current pulse
    float minGyro[XYZ_AXIS_COUNT];
    float maxGyro[XYZ_AXIS_COUNT];
    int act[NULL_EXC_MAX_MOTORS]; // actuator index of the m-th excited motor
} nullExc;

// the uniform thrust direction projected into the nullspace N (n x d), unit
// length: the centre of the cone for a symmetric craft. False if ~0.
static bool nullUniformDirection(int n, const float *N, float *w) {
    const int d = n - 3;
    for (int j = 0; j < n; j++) {
        float s = 0.f;
        for (int c = 0; c < d; c++) {
            float colSum = 0.f;
            for (int i = 0; i < n; i++)
                colSum += N[i + c*n];
            s += N[j + c*n] * colSum;
        }
        w[j] = s;
    }
    float norm2 = 0.f;
    for (int j = 0; j < n; j++)
        norm2 += w[j] * w[j];
    if (norm2 < 1e-6f)
        return false;
    const float inv = 1.f / sqrtf(norm2);
    for (int j = 0; j < n; j++)
        w[j] *= inv;
    return true;
}

// scale the (non-negative, unit) vectors to max element 1
static void nullScaleVectors(int n, float V[][NULL_EXC_MAX_MOTORS], int numVecs) {
    for (int v = 0; v < numVecs; v++) {
        float maxEl = 0.f;
        for (int j = 0; j < n; j++)
            maxEl = MAX(maxEl, V[v][j]);
        for (int j = 0; j < n; j++)
            V[v][j] /= maxEl; // maxEl >= 1/sqrt(n)
    }
}

#ifdef LEARNER_NULL_EXC_LP

// scale of the unit vector x: 1, or with maxElem 1 / max element
static float nullMaxElemScale(const float *x, int n, bool maxElem) {
    if (!maxElem)
        return 1.f;
    float maxX = 0.f;
    for (int j = 0; j < n; j++)
        maxX = MAX(maxX, x[j]);
    return 1.f / MAX(maxX, 1e-3f);
}

// remove the components along the k orthonormal vectors W from v (length n),
// returns the norm of the rest
static float nullOrthogonalize(float *v, float W[][NULL_EXC_MAX_MOTORS], int k, int n) {
    for (int i = 0; i < k; i++) {
        float dot = 0.f;
        for (int j = 0; j < n; j++)
            dot += W[i][j] * v[j];
        for (int j = 0; j < n; j++)
            v[j] -= dot * W[i][j];
    }
    float norm2 = 0.f;
    for (int j = 0; j < n; j++)
        norm2 += v[j] * v[j];
    return sqrtf(norm2);
}

// --- dense simplex for  min c^T x  s.t.  A x = b, x >= 0  with 4 rows
//
// Tableau T = B^-1 [A | I | b]: columns 0..n-1 the motors, n..n+3 the
// artificial variables of phase 1, last column the basic solution.
// Bland's rule (smallest index enters, ties leave by smallest basis index)
// so the degenerate vertices (more than n - 4 zeros, e.g. motor pairs of a
// symmetric hexarotor) cannot cycle.
#define NULL_LP_ROWS 4
#define NULL_LP_MAX_COLS (NULL_EXC_MAX_MOTORS + NULL_LP_ROWS)
#define NULL_LP_TOL 1e-6f
#define NULL_LP_MAX_ITER 50

typedef struct {
    int n;
    int basis[NULL_LP_ROWS];
    float T[NULL_LP_ROWS][NULL_LP_MAX_COLS + 1];
} nullLp_t;

static void nullLpPivot(nullLp_t *lp, int row, int col) {
    const int last = lp->n + NULL_LP_ROWS; // rhs column
    const float inv = 1.f / lp->T[row][col];
    for (int j = 0; j <= last; j++)
        lp->T[row][j] *= inv;
    for (int r = 0; r < NULL_LP_ROWS; r++) {
        if (r == row) continue;
        const float f = lp->T[r][col];
        if (f == 0.f) continue;
        for (int j = 0; j <= last; j++)
            lp->T[r][j] -= f * lp->T[row][j];
    }
    lp->basis[row] = col;
}

// minimise c^T x over the first numCols columns (c has numCols entries),
// starting from the current (feasible) basis. Returns false if not converged.
static bool nullLpSolve(nullLp_t *lp, const float *c, int numCols) {
    const int rhs = lp->n + NULL_LP_ROWS;
    for (int iter = 0; iter < NULL_LP_MAX_ITER; iter++) {
        int enter = -1;
        for (int j = 0; (j < numCols) && (enter < 0); j++) {
            float rc = c[j];
            for (int r = 0; r < NULL_LP_ROWS; r++) {
                const int bj = lp->basis[r];
                rc -= ((bj < numCols) ? c[bj] : 0.f) * lp->T[r][j];
            }
            if (rc < -NULL_LP_TOL)
                enter = j;
        }
        if (enter < 0)
            return true; // optimal

        int leave = -1;
        float bestRatio = 0.f;
        for (int r = 0; r < NULL_LP_ROWS; r++) {
            if (lp->T[r][enter] > NULL_LP_TOL) {
                const float ratio = lp->T[r][rhs] / lp->T[r][enter];
                if ((leave < 0) || (ratio < bestRatio - NULL_LP_TOL)
                        || ((ratio < bestRatio + NULL_LP_TOL) && (lp->basis[r] < lp->basis[leave]))) {
                    leave = r;
                    bestRatio = ratio;
                }
            }
        }
        if (leave < 0)
            return false; // unbounded, impossible with 1^T x = 1
        nullLpPivot(lp, leave, enter);
    }
    return false;
}

// set up P = { x : Q1^T x = 0, 1^T x = 1, x >= 0 } and find a vertex
// (phase 1). Q is n x n column major, the first 3 columns span the row space
// of Br. Returns false if P is empty (the craft cannot hover).
static bool nullLpInit(nullLp_t *lp, int n, const float *Q) {
    lp->n = n;
    const int rhs = n + NULL_LP_ROWS;
    for (int r = 0; r < NULL_LP_ROWS; r++) {
        for (int j = 0; j <= rhs; j++)
            lp->T[r][j] = 0.f;
        for (int j = 0; j < n; j++)
            lp->T[r][j] = (r < 3) ? Q[j + r*n] : 1.f;
        lp->T[r][n + r] = 1.f; // artificial
        lp->T[r][rhs] = (r < 3) ? 0.f : 1.f;
        lp->basis[r] = n + r;
    }

    float c1[NULL_LP_MAX_COLS] = {0};
    for (int r = 0; r < NULL_LP_ROWS; r++)
        c1[n + r] = 1.f; // minimise the sum of the artificials
    if (!nullLpSolve(lp, c1, n + NULL_LP_ROWS))
        return false;
    float infeasibility = 0.f;
    for (int r = 0; r < NULL_LP_ROWS; r++)
        if (lp->basis[r] >= n)
            infeasibility += lp->T[r][rhs];
    if (infeasibility > 1e-4f)
        return false;

    // drive the remaining (zero) artificials out of the basis. If a row has
    // no motor column, it is redundant and its artificial stays at 0.
    for (int r = 0; r < NULL_LP_ROWS; r++) {
        if (lp->basis[r] < n) continue;
        int col = -1;
        float best = 1e-4f;
        for (int j = 0; j < n; j++) {
            if (fabsf(lp->T[r][j]) > best) {
                best = fabsf(lp->T[r][j]);
                col = j;
            }
        }
        if (col >= 0)
            nullLpPivot(lp, r, col);
    }
    return true;
}

static void nullLpVertex(const nullLp_t *lp, float *x) {
    for (int j = 0; j < lp->n; j++)
        x[j] = 0.f;
    for (int r = 0; r < NULL_LP_ROWS; r++)
        if (lp->basis[r] < lp->n)
            x[lp->basis[r]] = MAX(lp->T[r][lp->n + NULL_LP_ROWS], 0.f);
}

// LP version (LEARNER_NULL_EXC_LP). Non-negative excitation vectors from Q
// (n x n, column major, orthonormal:
// the first 3 columns span the row space of Br, the last n - 3 the
// nullspace). Writes up to n - 3 vectors to V, scaled to max element 1, and
// returns how many (0 if the nullspace has no non-negative vector, i.e. the
// craft cannot hover). See the explanation above. Distances are of the unit
// vectors, or with maxElem of the vectors scaled to max element 1 (as they are
// applied); the relative distance must still be NULL_EXC_MIN_DIST.
static NOINLINE int nullspaceExcitationVectors(int n, const float *Q, float V[][NULL_EXC_MAX_MOTORS], bool maxElem) {
    const int d = n - 3;
    const float *N = &Q[3*n];

    nullLp_t lp;
    if ((d < 1) || (d > NULL_EXC_MAX_VECS) || !nullLpInit(&lp, n, Q))
        return 0;

    // W: orthonormal basis of what the next vector must be far from. First
    // the uniform thrust direction projected into Nr (the centre of the
    // cone for a symmetric craft), then the span of the vectors picked so far.
    float W[NULL_EXC_MAX_VECS][NULL_EXC_MAX_MOTORS];
    int k = nullUniformDirection(n, N, W[0]) ? 1 : 0;
    float norm;

    int numVecs = 0;
    while (numVecs < d) {
        // orthonormal directions in Nr, orthogonal to W
        float dirs[NULL_EXC_MAX_VECS][NULL_EXC_MAX_MOTORS];
        int numDirs = 0;
        for (int c = 0; c < d; c++) {
            float *q = dirs[numDirs];
            for (int j = 0; j < n; j++)
                q[j] = N[j + c*n];
            norm = nullOrthogonalize(q, W, k, n);
            if (norm < 1e-3f) continue;
            for (int j = 0; j < n; j++)
                q[j] /= norm;
            norm = nullOrthogonalize(q, dirs, numDirs, n);
            if (norm < 1e-3f) continue;
            for (int j = 0; j < n; j++)
                q[j] /= norm;
            numDirs++;
        }
        if ((numDirs == 0) && (k > 0) && (numVecs == 0)) {
            // d == 1: the nullspace is the uniform direction itself
            for (int j = 0; j < n; j++)
                dirs[0][j] = W[0][j];
            numDirs = 1;
            k = 0;
        }

        float bestDist = 0.f;
        float best[NULL_EXC_MAX_MOTORS];
        bool found = false;
        for (int i = 0; i < 2*numDirs; i++) {
            float c[NULL_EXC_MAX_MOTORS];
            const float sign = (i & 1) ? 1.f : -1.f; // minimise -q^T x, then +q^T x
            for (int j = 0; j < n; j++)
                c[j] = sign * dirs[i >> 1][j];
            if (!nullLpSolve(&lp, c, n))
                continue;
            float x[NULL_EXC_MAX_MOTORS];
            nullLpVertex(&lp, x);
            float x2 = 0.f;
            for (int j = 0; j < n; j++)
                x2 += x[j] * x[j];
            if (x2 < 1e-10f) continue;
            for (int j = 0; j < n; j++)
                x[j] /= sqrtf(x2);
            float rest[NULL_EXC_MAX_MOTORS];
            memcpy(rest, x, sizeof(rest));
            const float dist = nullOrthogonalize(rest, W, k, n);
            const float scaledDist = nullMaxElemScale(x, n, maxElem) * dist;
            if ((dist > NULL_EXC_MIN_DIST) && (scaledDist > bestDist)) {
                bestDist = scaledDist;
                memcpy(best, x, sizeof(best));
                found = true;
            }
        }
        if (!found)
            break; // C has fewer dimensions than Nr

        memcpy(V[numVecs], best, sizeof(best));
        if (numVecs == 0)
            k = 0; // from now on: away from the picked vectors only
        norm = nullOrthogonalize(best, W, k, n);
        for (int j = 0; j < n; j++)
            W[k][j] = best[j] / norm;
        k++;
        numVecs++;
    }

    // refine: with the other d - 1 vectors fixed, the volume is the distance
    // of vector i from their span. Its complement in Nr is one direction q,
    // and the LPs  max +-q^T x  give the vertices furthest from the span
    // (measured with 1^T x = 1 instead of |x| = 1, so the result is checked).
    for (int sweep = 0; (sweep < NULL_EXC_REFINE_SWEEPS) && (numVecs == d) && (d > 1); sweep++) {
        bool improved = false;
        for (int i = 0; i < d; i++) {
            k = 0;
            for (int v = 0; v < d; v++) {
                if (v == i) continue;
                memcpy(W[k], V[v], sizeof(W[k]));
                norm = nullOrthogonalize(W[k], W, k, n);
                for (int j = 0; j < n; j++)
                    W[k][j] /= norm; // > NULL_EXC_MIN_DIST, see above
                k++;
            }
            float q[NULL_EXC_MAX_MOTORS];
            norm = 0.f;
            for (int c = 0; (c < d) && (norm < 0.1f); c++) {
                for (int j = 0; j < n; j++)
                    q[j] = N[j + c*n];
                norm = nullOrthogonalize(q, W, k, n);
            }
            if (norm < 0.1f) continue;

            float rest[NULL_EXC_MAX_MOTORS];
            memcpy(rest, V[i], sizeof(rest));
            float bestDist = nullMaxElemScale(V[i], n, maxElem) * nullOrthogonalize(rest, W, k, n) + 1e-4f;
            for (int sign = -1; sign <= 1; sign += 2) {
                float c[NULL_EXC_MAX_MOTORS];
                for (int j = 0; j < n; j++)
                    c[j] = sign * q[j];
                if (!nullLpSolve(&lp, c, n))
                    continue;
                float x[NULL_EXC_MAX_MOTORS];
                nullLpVertex(&lp, x);
                float x2 = 0.f;
                for (int j = 0; j < n; j++)
                    x2 += x[j] * x[j];
                if (x2 < 1e-10f) continue;
                for (int j = 0; j < n; j++)
                    x[j] /= sqrtf(x2);
                memcpy(rest, x, sizeof(rest));
                const float dist = nullMaxElemScale(x, n, maxElem) * nullOrthogonalize(rest, W, k, n);
                if (dist > bestDist) {
                    bestDist = dist;
                    memcpy(V[i], x, sizeof(x));
                    improved = true;
                }
            }
        }
        if (!improved)
            break;
    }

    nullScaleVectors(n, V, numVecs);
    return numVecs;
}

#else // enumeration of the candidate edges

// Candidate edges: an edge has (at least) n - 4 zero motors. With the zero
// motors fixed, the other 4 (F) must satisfy Q1_F^T x_F = 0 (Q1_F: rows F of
// Q1, 4 x 3; same nullspace as the columns F of Br, since Br^T = Q1 R), so
// x_F is the generalized cross product of the 3 rows of Q1_F^T:
// x_F[k] = (-1)^k det(Q1_F^T without column k), always 3 x 4, for any n.
// An edge if all >= 0 (or all <= 0). The C(n, 3) 3x3 minors of Q1 are
// shared by the C(n, 4) candidates and computed once.
#ifndef NULL_EXC_MAX_POOL
#define NULL_EXC_MAX_POOL 20            // max edges: 6 for 6 motors, 10 for 7, 20 for 8 (upper bound theorem)
#endif
#define NULL_EXC_MAX_MINORS (NULL_EXC_MAX_MOTORS * (NULL_EXC_MAX_MOTORS - 1) * (NULL_EXC_MAX_MOTORS - 2) / 6)
#define NULL_EXC_EDGE_TOL 1e-4f         // tolerance for the sign of the unit edge vectors
#define NULL_EXC_MAX_SWAPS 10           // refinement: max swaps

typedef struct {
    uint8_t F[4];   // the (up to) 4 nonzero motors, ascending
    float x[4];     // their values, unit length
} nullEdge_t;

// index of the 3-subset a < b < c (colex rank)
static int nullMinorIndex(int a, int b, int c) {
    return a + b*(b-1)/2 + c*(c-1)*(c-2)/6;
}

static float nullEdgeDot(const nullEdge_t *e, const nullEdge_t *f) {
    float dot = 0.f;
    for (int i = 0, j = 0; (i < 4) && (j < 4); ) {
        if (e->F[i] == f->F[j]) {
            dot += e->x[i] * f->x[j];
            i++; j++;
        } else if (e->F[i] < f->F[j]) {
            i++;
        } else {
            j++;
        }
    }
    return dot;
}

// all edges of the cone, unit length, deduplicated. Returns how many.
static int nullEdges(int n, const float *Q, nullEdge_t *pool) {
    const float *q0 = &Q[0], *q1 = &Q[n], *q2 = &Q[2*n];
    float minor[NULL_EXC_MAX_MINORS];
    for (int c = 2; c < n; c++)
        for (int b = 1; b < c; b++)
            for (int a = 0; a < b; a++)
                minor[nullMinorIndex(a, b, c)] =
                      q0[a] * (q1[b]*q2[c] - q1[c]*q2[b])
                    - q0[b] * (q1[a]*q2[c] - q1[c]*q2[a])
                    + q0[c] * (q1[a]*q2[b] - q1[b]*q2[a]);

    int numEdges = 0;
    for (int f3 = 3; f3 < n; f3++)
    for (int f2 = 2; f2 < f3; f2++)
    for (int f1 = 1; f1 < f2; f1++)
    for (int f0 = 0; f0 < f1; f0++) {
        float x[4] = {
             minor[nullMinorIndex(f1, f2, f3)],
            -minor[nullMinorIndex(f0, f2, f3)],
             minor[nullMinorIndex(f0, f1, f3)],
            -minor[nullMinorIndex(f0, f1, f2)],
        };
        // sign check first, on the raw values
        float maxAbs = 0.f, sum = 0.f;
        for (int i = 0; i < 4; i++) {
            maxAbs = MAX(maxAbs, fabsf(x[i]));
            sum += x[i];
        }
        if (maxAbs < 1e-6f)
            continue; // Q1_F rank deficient: no unique line, the edge is found by other F
        const float sign = (sum > 0.f) ? 1.f : -1.f;
        bool nonNegative = true;
        for (int i = 0; i < 4; i++)
            if (sign * x[i] < -NULL_EXC_EDGE_TOL * maxAbs)
                nonNegative = false;
        if (!nonNegative)
            continue;

        nullEdge_t e = { .F = { f0, f1, f2, f3 } };
        float norm2 = 0.f;
        for (int i = 0; i < 4; i++) {
            e.x[i] = MAX(sign * x[i], 0.f);
            norm2 += e.x[i] * e.x[i];
        }
        const float inv = 1.f / sqrtf(norm2);
        for (int i = 0; i < 4; i++)
            e.x[i] *= inv;

        // duplicates: only edges with more than n - 4 zeros (a zero among
        // the 4) are found for several F, the others exactly once
        bool degenerate = false;
        for (int i = 0; i < 4; i++)
            degenerate |= (e.x[i] < NULL_EXC_EDGE_TOL);
        bool duplicate = false;
        for (int p = 0; degenerate && (p < numEdges) && !duplicate; p++)
            duplicate = (nullEdgeDot(&e, &pool[p]) > 1.f - NULL_EXC_EDGE_TOL);
        if (duplicate || (numEdges >= NULL_EXC_MAX_POOL))
            continue;
        pool[numEdges++] = e;
    }
    return numEdges;
}

// inverse of the symmetric positive definite d x d matrix A (row major,
// overwritten), Gauss-Jordan without pivoting. False if near singular.
static bool nullInvertSpd(float *A, float *Ainv, int d) {
    for (int i = 0; i < d*d; i++)
        Ainv[i] = 0.f;
    for (int i = 0; i < d; i++)
        Ainv[i*d + i] = 1.f;
    for (int c = 0; c < d; c++) {
        if (A[c*d + c] < 1e-6f)
            return false;
        const float inv = 1.f / A[c*d + c];
        for (int j = 0; j < d; j++) {
            A[c*d + j] *= inv;
            Ainv[c*d + j] *= inv;
        }
        for (int r = 0; r < d; r++) {
            if (r == c) continue;
            const float f = A[r*d + c];
            for (int j = 0; j < d; j++) {
                A[r*d + j] -= f * A[c*d + j];
                Ainv[r*d + j] -= f * Ainv[c*d + j];
            }
        }
    }
    return true;
}

// Enumeration version. Non-negative excitation vectors from Q (n x n, column
// major, orthonormal: the first 3 columns span the row space of Br, the last
// n - 3 the nullspace). Writes up to n - 3 vectors to V, scaled to max element
// 1, and returns how many (0 if the nullspace has no non-negative vector,
// i.e. the craft cannot hover).
//
// All edges are enumerated (pool of P unit edges with 4 nonzeros each, so a
// dot product costs ~8 flops). The Gram matrix is of the edges scaled by s[e]:
// 1 (unit length), or 1 / max element with maxElem (as the vectors are
// applied). Then d are picked greedily, the first furthest from the uniform
// thrust direction, then each furthest from the span of the previous ones:
// pivoted Cholesky of the pool's Gram matrix, one column of dot products per
// pick (P * (8 + 2 k) flops). Then the best swaps: with H = inverse Gram
// matrix of the picked set S, c = H g (g: dot products of edge e with S) and
// r = |e|^2 - g^T c (squared distance of e from span S), replacing pick i by
// e multiplies the Gram determinant by r H_ii + c_i^2. The best (i, e) is
// applied while it improves (P * d^2 flops per swap).
static NOINLINE int nullspaceExcitationVectors(int n, const float *Q, float V[][NULL_EXC_MAX_MOTORS], bool maxElem) {
    const int d = n - 3;
    if ((d < 1) || (d > NULL_EXC_MAX_VECS))
        return 0;

    nullEdge_t pool[NULL_EXC_MAX_POOL];
    const int P = nullEdges(n, Q, pool);
    if (P == 0)
        return 0;

    float s[NULL_EXC_MAX_POOL]; // scale of the unit edges in the Gram matrix
    for (int e = 0; e < P; e++) {
        float maxX = 0.f;
        for (int i = 0; i < 4; i++)
            maxX = MAX(maxX, pool[e].x[i]);
        s[e] = maxElem ? 1.f / maxX : 1.f; // maxX >= 1/2: 4 nonzeros, unit length
    }
#define NULL_GRAM(e, f) (s[e] * s[f] * nullEdgeDot(&pool[e], &pool[f]))

    int S[NULL_EXC_MAX_VECS];
    int numVecs = 0;

    // 6 motors (d = 3): the cone's cross-section is a polygon with at most 6
    // vertices, so all C(P, 3) <= 20 triplets are tried and the largest Gram
    // determinant is exact (the greedy + swaps below misses it for ~1% of
    // crafts). Falls through to the greedy if the cone is (nearly) flat.
    if (d == 3) {
        float bestDet = 0.f;
        for (int a = 0; a < P - 2; a++)
        for (int b = a + 1; b < P - 1; b++) {
            const float gab = NULL_GRAM(a, b);
            for (int c = b + 1; c < P; c++) {
                const float gac = NULL_GRAM(a, c);
                const float gbc = NULL_GRAM(b, c);
                const float gaa = sq(s[a]), gbb = sq(s[b]), gcc = sq(s[c]);
                const float diag = gaa * gbb * gcc;
                const float det = diag + 2.f*gab*gac*gbc - gaa*gbc*gbc - gbb*gac*gac - gcc*gab*gab;
                // at unit length at least the greedy's: r >= MIN_DIST^2 for picks 2 and 3
                if ((det > bestDet) && (det > sq(sq(NULL_EXC_MIN_DIST)) * diag)) {
                    bestDet = det;
                    S[0] = a; S[1] = b; S[2] = c;
                    numVecs = 3;
                }
            }
        }
    }

    if (numVecs == 0) {
        // greedy: pivoted Cholesky. r[e]: squared distance of edge e from the
        // span of the picked ones, L[k][e]: the Cholesky factor
        float r[NULL_EXC_MAX_POOL];
        float L[NULL_EXC_MAX_VECS][NULL_EXC_MAX_POOL];

        int first = 0;
        float w[NULL_EXC_MAX_MOTORS];
        if (nullUniformDirection(n, &Q[3*n], w)) {
            float best = -1.f;
            for (int e = 0; e < P; e++) {
                float dot = 0.f;
                for (int i = 0; i < 4; i++)
                    dot += pool[e].x[i] * w[pool[e].F[i]];
                const float dist2 = sq(s[e]) * (1.f - dot*dot);
                if (dist2 > best) {
                    best = dist2;
                    first = e;
                }
            }
        }
        for (int e = 0; e < P; e++)
            r[e] = sq(s[e]);

        int p = first;
        while (true) {
            const float invSqrt = 1.f / sqrtf(r[p]);
            for (int e = 0; e < P; e++) {
                float l = NULL_GRAM(e, p);
                for (int j = 0; j < numVecs; j++)
                    l -= L[j][e] * L[j][p];
                l *= invSqrt;
                L[numVecs][e] = l;
                r[e] -= l * l;
            }
            S[numVecs++] = p;
            if (numVecs == d)
                break;
            p = -1;
            float best = 0.f;
            for (int e = 0; e < P; e++) {
                // relative distance at least MIN_DIST, then the largest absolute
                if ((r[e] > best) && (r[e] > sq(NULL_EXC_MIN_DIST * s[e]))) {
                    best = r[e];
                    p = e;
                }
            }
            if (p < 0)
                break; // C has fewer dimensions than Nr
        }

        // refinement: best swaps
        for (int swap = 0; (swap < NULL_EXC_MAX_SWAPS) && (numVecs == d) && (d > 1); swap++) {
            float G[NULL_EXC_MAX_VECS * NULL_EXC_MAX_VECS], H[NULL_EXC_MAX_VECS * NULL_EXC_MAX_VECS];
            for (int i = 0; i < d; i++)
                for (int j = 0; j <= i; j++)
                    G[i*d + j] = G[j*d + i] = NULL_GRAM(S[i], S[j]);
            if (!nullInvertSpd(G, H, d))
                break;

            float bestGain = 1.f + 1e-3f;
            int bestI = -1, bestE = -1;
            for (int e = 0; e < P; e++) {
                float g[NULL_EXC_MAX_VECS], c[NULL_EXC_MAX_VECS];
                for (int i = 0; i < d; i++)
                    g[i] = NULL_GRAM(e, S[i]);
                float gc = 0.f;
                for (int i = 0; i < d; i++) {
                    c[i] = 0.f;
                    for (int j = 0; j < d; j++)
                        c[i] += H[i*d + j] * g[j];
                    gc += g[i] * c[i];
                }
                const float re = MAX(sq(s[e]) - gc, 0.f);
                for (int i = 0; i < d; i++) {
                    const float gain = re * H[i*d + i] + c[i] * c[i];
                    if (gain > bestGain) {
                        bestGain = gain;
                        bestI = i;
                        bestE = e;
                    }
                }
            }
            if (bestI < 0)
                break;
            S[bestI] = bestE;
        }
    }
#undef NULL_GRAM

    for (int v = 0; v < numVecs; v++) {
        for (int j = 0; j < n; j++)
            V[v][j] = 0.f;
        for (int i = 0; i < 4; i++)
            V[v][pool[S[v]].F[i]] = pool[S[v]].x[i];
    }
    nullScaleVectors(n, V, numVecs);
    return numVecs;
}

#endif // LEARNER_NULL_EXC_LP

// the motors that reach the actuators (prober_act_mask), in actuator order
static NOINLINE bool initNullExcitationMotors(void) {
    int m = 0;
    for (int act = 0; act < indiRun.actNum; act++) {
        if ((indiRun.actType[act] == INDI_ACT_TYPE_MOTOR) && learnerQueryActuatorSelected(act)) {
            if (m >= NULL_EXC_MAX_MOTORS) {
                return false;
            }
            nullExc.act[m++] = act;
        }
    }
    nullExc.n = m;
    return (m >= NULL_EXC_MIN_MOTORS);
}

// excitation vectors from the learned rotational effectiveness, or the
// hardcoded pairs (6 motors). Call after initNullExcitationMotors. Returns
// false if there is nothing to excite.
static NOINLINE bool initNullExcitationVectors(void) {
    const int n = nullExc.n;
    learnerNullExcNumVecs = 0;
    learnerNullExcVecsLearned = false;
    learnerNullExcVecsStatus = NULL_EXC_VECS_NO_NULLSPACE;

    // rows of rotNull/rotRange are the learner motors (learner_act_mask),
    // packed. They must be the excited motors (prober_act_mask).
    if (learnerConfig()->nullHardcoded) {
        learnerNullExcVecsStatus = NULL_EXC_VECS_HARDCODED;
    } else if ((learnRun.numMotors == n) && calculateRotNullspace() && (sizeRotNull == n - 3)) {
        float Q[NULL_EXC_MAX_MOTORS * NULL_EXC_MAX_MOTORS]; // rows in the order of nullExc.act
        int row = 0;
        bool sameMotors = true;
        for (int act = 0; act < indiRun.actNum; act++) {
            if (!(learnerConfig()->actMask & (1 << act)) || (indiRun.actType[act] != INDI_ACT_TYPE_MOTOR)) {
                continue; // as in updateLearnedParameters
            }
            int m = 0;
            while ((m < n) && (nullExc.act[m] != act))
                m++;
            if ((m == n) || (row >= n)) {
                sameMotors = false;
                break;
            }
            for (int col = 0; col < n; col++)
                Q[m + col*n] = (col < 3) ? rotRange[row + col*n] : rotNull[row + (col - 3)*n];
            row++;
        }
        if (sameMotors && (row == n)) {
            learnerNullExcNumVecs = nullspaceExcitationVectors(n, Q, learnerNullExcVecs, learnerConfig()->nullSelectMaxElem);
            learnerNullExcVecsLearned = (learnerNullExcNumVecs > 0);
            learnerNullExcVecsStatus = learnerNullExcVecsLearned ? NULL_EXC_VECS_LEARNED : NULL_EXC_VECS_NOT_HOVERABLE;
        } else {
            learnerNullExcVecsStatus = NULL_EXC_VECS_OTHER_MOTORS;
        }
    }

#ifdef NULL_EXC_HAVE_FALLBACK
    if ((learnerNullExcNumVecs == 0) && (n == 6)) {
        for (int v = 0; v < NUM_TEST_NULL_VECS; v++)
            for (int m = 0; m < 6; m++)
                learnerNullExcVecs[v][m] = testRotNull[v][m];
        learnerNullExcNumVecs = NUM_TEST_NULL_VECS;
    }
#endif
    return (learnerNullExcNumVecs > 0);
}

static NOINLINE void startNullVec(timeUs_t current, int vec) {
    nullExc.vec = vec;
    nullExc.vecStartUs = current;
    nullExc.pulseAborted = false;
    const float gyroMax = proberConfig()->gyroMax > 0 ? (float)proberConfig()->gyroMax : 1600.f;
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        const float g = gyro.gyroADCf[axis];
        nullExc.minGyro[axis] = g + (-gyroMax - g) / (learnerNullExcNumVecs - vec);
        nullExc.maxGyro[axis] = g + (+gyroMax - g) / (learnerNullExcNumVecs - vec);
    }
}

// returns false if there is nothing to excite. NOINLINE: keeps the query
// state machine (inlined into getSetpoints, FAST_CODE) small, ITCM is full.
static NOINLINE bool startNullExcitation(timeUs_t current) {
    if (!initNullExcitationMotors() || !initNullExcitationVectors())
        return false;
    startNullVec(current, 0);
    return true;
}

// returns true when the sequence is finished. NOINLINE: the query state
// machine is inlined into getSetpoints (FAST_CODE) by LTO, and ITCM is full.
static NOINLINE bool runNullExcitation(timeUs_t current) {
    const learnerConfig_t *c = learnerConfig();
    const timeDelta_t stepUs = c->nullStepMs * 1000;
    const timeDelta_t rampUs = c->nullRampMs * 1000;
    const timeDelta_t gapUs = c->nullGapMs * 1000;

    for (int act = 0; act < MAX_SUPPORTED_MOTORS; act++) {
        outputFromLearningQuery[act] = 0.f;
    }

    timeDelta_t t = cmpTimeUs(current, nullExc.vecStartUs);
    if (t >= stepUs + rampUs + gapUs) {
        if (nullExc.vec + 1 >= learnerNullExcNumVecs) {
            nullExc.vec = learnerNullExcNumVecs;
            return true;
        }
        startNullVec(current, nullExc.vec + 1);
        t = 0;
    }

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        const float g = gyro.gyroADCf[axis];
        if ((g > nullExc.maxGyro[axis]) || (g < nullExc.minGyro[axis])) {
            nullExc.pulseAborted = true;
        }
    }

    float amp = 0.f;
    if (!nullExc.pulseAborted) {
        if (t < stepUs) {
            amp = c->nullStepAmp * 0.01f;
        } else if (t < stepUs + rampUs) {
            amp = c->nullRampAmp * 0.01f * (1.f - (float)(t - stepUs) / (float)rampUs);
        }
    }

    const float *v = learnerNullExcVecs[nullExc.vec];

    // The vectors are torque-free in thrust (u, the unit of the effectiveness,
    // u = (omega / omegaMax)^2), the excitation is a command d, and thrust is
    // not linear in d. The amplitude is the command of the largest element
    // (max element of v is 1): u = outputCurve(amp) * v, d = linearization(u),
    // per motor. For pairs with equal elements this is d = amp * v.
    // Vector elements must be >= 0 (motors start from 0 excitation).
    amp = constrainf(amp, 0.f, 1.f);
    for (int m = 0; m < nullExc.n; m++) {
        actLin_t *lin = &indiRun.lin[nullExc.act[m]];
        const float uMax = indiOutputCurve(lin, amp);
        const float d = (v[m] >= 1.f) ? amp : indiLinearization(lin, uMax * MAX(v[m], 0.f));
        outputFromLearningQuery[nullExc.act[m]] = constrainf(d, 0.f, 1.f);
    }

    return false;
}

bool learnerNullExcitationIsActive(void) {
    return isRunningNullExcitation && learnerQueryIsActive();
}

learner_control_t learnerQueryControl(void) {
    return (learner_control_t) learnRun.control;
}

bool learnerQueryRateControlIsActive(void) {
    return (learnRun.control == LEARNER_CONTROL_RATE) && learnerQueryIsActive();
}

static bool learnerMisaligned = false;

static bool learnerMisalignmentRequested(void) {
    const learnerConfig_t *c = learnerConfig();
    return (c->rollMisalignment != 0) || (c->pitchMisalignment != 0) || (c->yawMisalignment != 0);
}

static void learnerOverrideAttitude(const fp_quaternion_t *newAttitude) {
    overrideAttitudeQuaternion((fp_quaternion_t *) newAttitude); // updates quat, eulers, rotation matrix and quat products
#ifdef USE_EKF
    float *theEkfX = ekf_get_X();
    theEkfX[6] = newAttitude->w;
    theEkfX[7] = newAttitude->x;
    theEkfX[8] = newAttitude->y;
    theEkfX[9] = newAttitude->z; // this probably messes up covariances, who cares
#endif
}

// misalign the board after catapulting with 0 0 0 board alignment. A non-zero
// configured board alignment could not be restored correctly, so then skip.
static void learnerApplyMisalignment(void) {
    if (learnerMisaligned || !learnerMisalignmentRequested()) {
        return;
    }
    if ((boardAlignment()->rollDegrees != 0) || (boardAlignment()->pitchDegrees != 0) || (boardAlignment()->yawDegrees != 0)) {
        return;
    }

    const learnerConfig_t *c = learnerConfig();
    fp_euler_t boardEulers_fp = { 0 };
    if (c->randomizeMisalignment) {
        // Forward Right Down
        boardEulers_fp.angles.roll  = DEGREES_TO_RADIANS(ABS(c->rollMisalignment)) * rngFloat();
        boardEulers_fp.angles.pitch = DEGREES_TO_RADIANS(ABS(c->pitchMisalignment)) * rngFloat();
        boardEulers_fp.angles.yaw   = DEGREES_TO_RADIANS(ABS(c->yawMisalignment)) * rngFloat();
    } else {
        boardEulers_fp.angles.roll  = DEGREES_TO_RADIANS(c->rollMisalignment);
        boardEulers_fp.angles.pitch = DEGREES_TO_RADIANS(c->pitchMisalignment);
        boardEulers_fp.angles.yaw   = DEGREES_TO_RADIANS(c->yawMisalignment);
    }

    i16_euler_t boardEulers_i16;
    i16_euler_of_fp_euler(&boardEulers_i16, &boardEulers_fp);
    boardAlignmentMutable()->rollDegrees  = boardEulers_i16.angles.roll / 10;
    boardAlignmentMutable()->pitchDegrees = boardEulers_i16.angles.pitch / 10;
    boardAlignmentMutable()->yawDegrees   = boardEulers_i16.angles.yaw / 10;
    initBoardAlignment(boardAlignment());

    fp_quaternion_t iboard_q;
    quaternion_of_rotationMatrix(&iboard_q, &boardRotation);
    iboard_q.w = -iboard_q.w;

    fp_quaternion_t attitude; // FRD
    getAttitudeQuaternion(&attitude);
    fp_quaternion_t newAttitude = chain_quaternion(&attitude, &iboard_q);
    learnerOverrideAttitude(&newAttitude);

    learnerMisaligned = true;
}

// undo the misalignment (if any) and the learned hover rotation
static void learnerResetFrames(void) {
    if (learnerMisaligned) {
        // use current board orientation to fix attitude
        fp_quaternion_t board_q;
        quaternion_of_rotationMatrix(&board_q, &boardRotation);

        fp_quaternion_t attitude; // FRD
        getAttitudeQuaternion(&attitude);
        fp_quaternion_t newAttitude = chain_quaternion(&board_q, &attitude);
        learnerOverrideAttitude(&newAttitude);

        // reset board rotation to 0
        boardAlignmentMutable()->rollDegrees  = 0;
        boardAlignmentMutable()->pitchDegrees = 0;
        boardAlignmentMutable()->yawDegrees   = 0;
        initBoardAlignment(boardAlignment());

        learnerMisaligned = false;
    }

    // reset hover rotation
    hoverAttitude.w = 1.;
    hoverAttitude.x = 0.;
    hoverAttitude.y = 0.;
    hoverAttitude.z = 0.;
    hoverAttitudeEstimate = hoverAttitude;
}

void runLearningQueryStateMachine(timeUs_t current) {
    for (int i = 0; i < MAXU; i++) {
        outputFromLearningQuery[i] = 0.f;
    }

    const learnerConfig_t* config = learnerConfig();

    bool idle_before_throw_query_requested =
        FLIGHT_MODE(LEARNER_MODE)
        && (config->modeProbing & LEARN_PROBING_AFTER_THROW)
        && throwConfig()->idleBeforeThrow
        && ARMING_FLAG(ARMED)
        && throwState == THROW_STATE_WAITING_FOR_THROW;

    // must not accidentally drop into inflight query when idle_before_throw is requested
    bool inflight_query_requested =
        !idle_before_throw_query_requested
        && FLIGHT_MODE(LEARNER_MODE)
        && (config->modeProbing & LEARN_PROBING_DURING_FLIGHT)
        && ARMING_FLAG(ARMED)
        && !isTouchingGround();

    bool post_launch_query_requested =
        !idle_before_throw_query_requested
        && !inflight_query_requested
        && FLIGHT_MODE(LEARNER_MODE)
        && (config->modeProbing & (LEARN_PROBING_AFTER_THROW | LEARN_PROBING_AFTER_CATAPULT))
        && !ARMING_FLAG(ARMED);

    bool disableConditions = !FLIGHT_MODE(LEARNER_MODE);

    // LEARNER_MODE switched off: abort or forget the query, undo misalignment
    // and hover rotation. This is the only way back to IDLE.
    static bool wasEnabled = false;
    if (disableConditions) {
        if (wasEnabled) {
            learnerResetFrames();
            resetProber();
        }
        isRunningNullExcitation = false;
        learningQueryState = LEARNING_QUERY_IDLE;
    }
    wasEnabled = !disableConditions;

#ifdef USE_CATAPULT
    // catapult sequence restarted (disarmed and catapult mode cycled)
    if (learnerMisaligned && (catapultState < CATAPULT_DELAY)) {
        learnerResetFrames();
    }
#endif

    bool enableConditions = !disableConditions
        && ( idle_before_throw_query_requested
                || inflight_query_requested
                || post_launch_query_requested
            );

    learnRun.control = LEARNER_CONTROL_OFF;

doMore:
    switch (learningQueryState) {
        case LEARNING_QUERY_IDLE:
            if (enableConditions) {
                if (config->applyHoverRotation) {
                    // reset accelerometer trims
                    accelerometerConfigMutable()->accZero.raw[0] = 0;
                    accelerometerConfigMutable()->accZero.raw[1] = 0;
                    accelerometerConfigMutable()->accZero.raw[2] = 0;
                    accelerometerConfigMutable()->accZero.raw[3] = 1;
                    setAccelerationTrims(&accelerometerConfigMutable()->accZero); // probably not necessary because of the horrific pointer magic
                }

                initLearnerRls(false); // reset all RLS filters to 0 initial state, and reset lowpass filters
                resetProber();
                isRunningNullExcitation = false;
                initServoProber(current);
                learningQueryState = LEARNING_QUERY_WAITING_FOR_LAUNCH; goto doMore;
            }
            break;
        case LEARNING_QUERY_WAITING_FOR_LAUNCH: { // catapult or throw
            bool catapultLaunched = false;
#ifdef USE_CATAPULT
            catapultLaunched = (config->modeProbing & LEARN_PROBING_AFTER_CATAPULT) && (catapultState == CATAPULT_DONE);
#endif
            if (catapultLaunched) {
                learnerApplyMisalignment();
            }

            // cue servo identification
            if (!inflight_query_requested) {
                updateServoProber(current);
                // update output from prober
                for (int act = 0; act < indiRun.actNum; act++) {
                    if ((config->actMask & (1 << act))
                        && (indiRun.actType[act] == INDI_ACT_TYPE_SERVO)) {

                        if (proberRuntime.isGenRunningServo) {
                            outputFromLearningQuery[act] = constrainf(proberRuntime.output[act], -1.f, 1.f);
                        } else {
                            outputFromLearningQuery[act] = 0.f;
                        }
                    }
                }
            }

            // considered launched if succesfully activated inflight_query, or catapult/throw states correct
            bool launched = inflight_query_requested
                || catapultLaunched
                || ((config->modeProbing & LEARN_PROBING_AFTER_THROW) && (throwState == THROW_STATE_ARMED_AFTER_THROW));

            if (launched) {
                learningQueryEnabledAt = current;
                initProber(current);
                learningQueryState = LEARNING_QUERY_DELAY; goto doMore;
            }

            break;
        }
        case LEARNING_QUERY_DELAY: // skip this now
        case LEARNING_QUERY_ACTIVE:
            if (isRunningNullExcitation) {
                // after the prober: nullspace excitation (see runNullExcitation)
                learnRun.control = config->nullControl;
                if (runNullExcitation(current)) {
                    isRunningNullExcitation = false;
                    learningQueryState = LEARNING_QUERY_DONE; goto doMore;
                }
                break;
            }

            // cycles through motors
            updateProber(current);

            if (cmpTimeUs(current, proberRuntime.genStartTimeUs) > 1e3 * config->proberControlAfterMs) {
                learnRun.control = config->proberControl;
            }

            if (proberRuntime.isFinished) {
                // all motors done, or timeout reached. Multirotors with 5 or
                // more motors continue with the nullspace excitation.
                if (config->nullEnable && startNullExcitation(current)) {
                    isRunningNullExcitation = true;
                    goto doMore;
                }
                learningQueryState = LEARNING_QUERY_DONE; goto doMore;
            } else {
                // update output from prober
                for (int act = 0; act < indiRun.actNum; act++) {
                    if (!(config->actMask & (1 << act))) {
                        continue; // skip unselected actuators
                    }

                    float output = proberRuntime.output[act];

                    switch(indiRun.actType[act]) {
                        case INDI_ACT_TYPE_MOTOR:
                            outputFromLearningQuery[act] = constrainf(output, 0.f, 1.f);
                            break;
                        case INDI_ACT_TYPE_SERVO:
                            outputFromLearningQuery[act] = constrainf(output, -1.f, 1.f);
                            break;
                        case INDI_ACT_TYPE_OFF:
                        default:
                            outputFromLearningQuery[act] = 0.f;
                            break;
                    }
                }
            }

            break;
        case LEARNING_QUERY_DONE:
            // final until LEARNER_MODE is switched off (see above)
            break;
    }
}

// true while the query drives the actuators and INDI is bypassed. While the
// catapult launches, the catapult has precedence (the query waits for it).
bool learnerQueryIsActive(void) {
    if (!FLIGHT_MODE(LEARNER_MODE)
            || (learningQueryState < LEARNING_QUERY_WAITING_FOR_LAUNCH)
            || (learningQueryState >= LEARNING_QUERY_DONE)) {
        return false;
    }
#ifdef USE_CATAPULT
    if (FLIGHT_MODE(CATAPULT_MODE) && (catapultState > CATAPULT_IDLE) && (catapultState < CATAPULT_DONE)) {
        return false;
    }
#endif
    return true;
}

bool learnerQueryActuatorSelected(int i) {
    return (i < indiRun.actNum) && (proberConfig()->actMask & (1 << i));
}

#endif

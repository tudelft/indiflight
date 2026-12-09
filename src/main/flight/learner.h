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


#pragma once

#include "common/time.h"
#include "common/rls.h"
#include "config/config.h"

#include "flight/indi.h"
#include "flight/pos_ctl.h"

// controller during a phase of the learner query (learner_prober_control,
// learner_null_control). Order of lookupTableLearnerControl.
typedef enum learner_control_e {
    LEARNER_CONTROL_OFF = 0,    // excitation only, INDI bypassed
    LEARNER_CONTROL_FULL,       // normal INDI, excitation added on top of its commands
    LEARNER_CONTROL_RATE,       // zero-rate control on top of the excitation: non-incremental,
                                // no force control, limits leave room for the excitation
} learner_control_t;

// motor slope d omega_ss / d d used by the INDI rpm loop (learner_rpm_slope_est).
// Order of lookupTableLearnerRpmSlope.
typedef enum learner_rpm_slope_e {
    LEARNER_RPM_SLOPE_OFF = 0,  // no estimator. The model slope is still logged
    LEARNER_RPM_SLOPE_LOG,      // estimator runs and is logged, rpm loop divides by omegaMax
    LEARNER_RPM_SLOPE_ON,       // rpm loop uses the estimated slope
    LEARNER_RPM_SLOPE_MODEL,    // rpm loop uses the model slope a + b / (2 sqrt(d)), estimator only logged
} learner_rpm_slope_t;

// --- config
typedef struct learnerConfig_s {
    uint8_t modeProbing;
    uint8_t modeFx;
    uint8_t modeAct;
    uint8_t modeHover;
    uint8_t proberControl;      // learner_control_t, controller during the prober
    uint16_t proberControlAfterMs; // ms after the prober start before proberControl is used (OFF until then)
    uint8_t initFromProfileFx;
    uint8_t initFromProfileAct;
    uint16_t actMask;
    uint8_t imuFiltHz;
    uint8_t fxFiltHz;
    uint8_t motorFiltHz;
    uint8_t servoFiltHz;
    uint8_t useFortescue;
    uint8_t zetaRate;
    uint8_t zetaAttitude;
    uint8_t zetaVelocity;
    uint8_t zetaPosition;
    uint8_t zetaVelocityVert;
    uint8_t zetaPositionVert;
    int16_t rollMisalignment;
    int16_t pitchMisalignment;
    int16_t yawMisalignment;
    uint8_t randomizeMisalignment;
    uint8_t applyIndi;
    uint8_t applyPosition;
    uint8_t applyHoverRotation;
    // from modular_drone
    uint8_t simpleMotorModel;   // 1: omega - idle = a*d - tau*omegaDot. 0: omega = a*d + b*sqrt(d) + c - tau*omegaDot
    uint32_t rlsLambda;         // RLS forgetting factor * 1e6. 1000000: no forgetting. 0: bandwidth equation (modular_drone), or with useFortescue: 1 while probing, fortescue after
    uint32_t hardcodeMaxRpm;    // 0: learned max rpm. otherwise: use this max rpm for all motors
    int16_t hardcodeG1Fz;       // used if hardcodeLinearForces. same units as indi_act_g1_fz, 0 is a valid value
    uint8_t hardcodeLinearForces; // 0: learned fx, fy, fz. 1: use hardcodeG1Fx, hardcodeG1Fy, hardcodeG1Fz
    int16_t hardcodeG1Fx;       // used if hardcodeLinearForces. same units as indi_act_g1_fx, 0 is a valid value
    int16_t hardcodeG1Fy;       // used if hardcodeLinearForces. same units as indi_act_g1_fy, 0 is a valid value
    uint8_t fxIncremental;      // multirotor only. 1: identify effectiveness from increments (modular_drone), 0: global model (tailsitter branch)
    // nullspace excitation after the prober (5+ motors): up to n - 3 non-negative vectors in the
    // nullspace of the learned rotational effectiveness (see learner.c), fallback for 6
    // motors: opposite pairs 1+4, 2+5, 3+6 (modular_drone2)
    uint8_t nullEnable;         // 1: run it
    uint8_t nullControl;        // learner_control_t, controller during the nullspace excitation
    uint16_t nullStepMs;        // ms, step duration per vector
    uint16_t nullRampMs;        // ms, ramp-down duration per vector
    uint16_t nullGapMs;         // ms, pause after each vector
    uint8_t nullStepAmp;        // %, step amplitude (command of the largest motor of the vector)
    uint8_t nullRampAmp;        // %, ramp start amplitude
    uint8_t nullHardcoded;      // 1: always the pairs 1+4, 2+5, 3+6 (6 motors only), not the learned vectors
    uint8_t nullSelectMaxElem;  // selection of the learned vectors, largest Gram determinant of the vectors
                                // 0: at unit length (angles only), 1: at max element 1 (as applied, also rewards thrust)
    uint8_t rpmSlopeEst;        // learner_rpm_slope_t: motor slope estimator after the query, and its use in the rpm loop
} learnerConfig_t;

PG_DECLARE(learnerConfig_t, learnerConfig);

typedef enum learner_loops_e {
    LEARNER_LOOP_HORIZONTAL_RATE = 0,
    LEARNER_LOOP_HORIZONTAL_ATTITUDE,
    LEARNER_LOOP_HORIZONTAL_VELOCITY,
    LEARNER_LOOP_HORIZONTAL_POSITION,
    LEARNER_LOOP_VERTICAL_VELOCITY,
    LEARNER_LOOP_VERTICAL_POSITION,
    LEARNER_LOOP_COUNT
} learner_loops_t;

typedef enum learning_mode_e {
    LEARNING_OFF                    = 0,
    LEARN_DURING_FLIGHT             = 1 << 0,
    LEARN_DURING_PROBING            = 1 << 1,
} learner_mode_t;

typedef enum learning_probing_mode_e {
    LEARN_PROBING_OFF               = 0,
    LEARN_PROBING_DURING_FLIGHT     = 1 << 0, // allow query during flight
    LEARN_PROBING_AFTER_THROW       = 1 << 1, // after throw
    LEARN_PROBING_AFTER_CATAPULT    = 1 << 2, // after catapult
} laerner_probing_mode_t;

typedef struct learningRuntime_s {
    bool initialized;
    bool filtersInitialized;
    uint8_t control; // learner_control_t of the current query phase, see learnerQueryControl()
    int numActuators; // number of actuators (motors + servos)
    int numMotors; // number of motors
    int numServos; // number of servos
    fp_vector_t imuRate;
    fp_vector_t imuRateDot;
    fp_vector_t imuSpf;
    float fxOmega[MAXU];
    float fxOmegaDiff[MAXU];
    float fxOmegaDot[MAXU];
    float fxOmegaDotDot[MAXU];
    fp_vector_t fxRateDot;
    fp_vector_t fxSpf;
    // increments for learner_fx_incremental
    float fxOmegaDotDiff[MAXU];
    fp_vector_t fxRateDotDiff;
    fp_vector_t fxSpfDiff;
    float motorOmega[MAXU];
    float motorOmegaDot[MAXU];
    float motorD[MAXU];
    float motorSqrtD[MAXU];
    float zeta[LEARNER_LOOP_COUNT];
    float gains[LEARNER_LOOP_COUNT];
} learnerRuntime_t;

extern learnerRuntime_t learnRun;

extern rls_t actRls[MAXU];
extern rls_t imuRls;
//extern rls_parallel_t fxSpfRls;
//extern rls_parallel_t fxRateDotRls;
extern rls_t fxRls[6];
extern fp_quaternion_t hoverAttitude;
extern fp_quaternion_t hoverAttitudeEstimate;


// --- states and functions

// learning stuff
#define LEARNER_TIMINGS_NUM 7
typedef struct learnerTimings_s {
    timeUs_t start;
    timeDelta_t filters;
    timeDelta_t imu;
    timeDelta_t fx;
    timeDelta_t motor;
    timeDelta_t gains;
    timeDelta_t updating;
    timeDelta_t hover;
} learnerTimings_t;

extern learnerTimings_t learnerTimings;

void initLearnerFilters(void);
void testLearner(void);
void updateLearner(timeUs_t current);
void updateLearnedParameters(indiProfile_t* indi, positionProfile_t* pos);

// query stuff
typedef enum query_state_e {
    LEARNING_QUERY_IDLE = -1,
    LEARNING_QUERY_WAITING_FOR_LAUNCH = 0,
    LEARNING_QUERY_DELAY,
    LEARNING_QUERY_ACTIVE,
    LEARNING_QUERY_DONE
} learning_query_state_t;

extern learning_query_state_t learningQueryState;
extern float outputFromLearningQuery[MAX_SUPPORTED_MOTORS];

typedef enum motor_query_state_e {
    MOTOR_QUERY_ZERO = 0,
    MOTOR_QUERY_STEP,
    MOTOR_QUERY_RAMP,
    MOTOR_QUERY_DONE
} motor_query_state_t;

typedef struct motor_state_s {
    timeUs_t startTime;
    float minGyro[3];
    float maxGyro[3];
    motor_query_state_t queryState;
} motor_state_t;

void runLearningQueryStateMachine(timeUs_t current);

// true while the learner query drives the actuators (from waiting for launch until done)
bool learnerQueryIsActive(void);
// true if actuator i is excited by the prober (prober_act_mask)
bool learnerQueryActuatorSelected(int i);
// true while the nullspace excitation runs (part of the query, after the prober)
bool learnerNullExcitationIsActive(void);
// controller during the query: learner_control_t of the current phase
// (only meaningful while learnerQueryIsActive())
learner_control_t learnerQueryControl(void);
// true while INDI should do zero-rate control on top of the excitation
bool learnerQueryRateControlIsActive(void);

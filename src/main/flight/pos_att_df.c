/*
 * Position control: acceleration setpoint to attitude and thrust setpoints by
 * differential flatness with an aerodynamic model, Tal (2022), for
 * tailsitters (position_attitude_mapping = DF). The craft model is in the
 * position profile, per mass: position_df_phi (aero) and position_df_k (thrust
 * per omega^2 of each actuator, set by the learner).
 * With ext_model_mode = APPLY and a model from the companion (flight/ext_model.c),
 * K (and PHI, with ext_model_use_phi) come from that model instead (rotors 0 and 1
 * are actuators 0 and 1), and the aero terms use the airspeed with its wind instead
 * of the ground speed. With ext_model_switch_df, pos_ctl.c switches to this mapping
 * while the model is applied.
 * The axial force PHI[2][2] (Czw, along the rotor axis) is not used, from the profile nor
 * from the companion: it is hardly identifiable in flight (same direction as the thrust loss
 * with axial inflow, which the model doesn't have), and the incremental term carries it.
 * PHI may couple u and v (Cyu, PHI 0,1), which the inversion cannot handle: it works
 * in the lift frame, the body turned about z so that this coupling vanishes
 * (dfLiftFrame()).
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


#include <math.h>
#include <string.h>

#include "flight/pos_ctl.h"
#include "flight/pos_att.h"

#include "io/local_pos.h"
#include "flight/ahrs.h"
#include "flight/ekf.h"
#include "common/maths.h"
#include "common/filter.h"
#include "fc/runtime_config.h"
#include "pg/pg_ids.h"
#include "config/config.h"
#include "flight/indi.h"
#include "flight/ext_model.h"

#ifdef USE_LOCAL_POSITION

static biquadFilter_t dfAccelerationFilter[3];
static biquadFilter_t dfModelSpfFilter[3];
static bool dfFiltersReinit; // posAttInit_DF() zeroed the filters: start them in steady state if armed
// static biquadFilter_t rateSpBodyFilter[3];

void posAttInit_DF(void) {
    for (int i = 0; i < 3; i++) {
        // biquadFilterInit(&dfAccelerationFilter[i], sqrtf(0.5f * 5.0f), 500,
        //     sqrtf(0.5f * 5.0f) / (5.0f - 0.5f), FILTER_BPF, 1.0f);
        // the period of the position control task (it was 1000 us, which made them 1.5 Hz at 500 Hz)
        biquadFilterInitLPF(&dfAccelerationFilter[i], 3.0f, 1000000 / POSITION_CONTROL_RATE_HZ);
        biquadFilterInitLPF(&dfModelSpfFilter[i], 3.0f, 1000000 / POSITION_CONTROL_RATE_HZ);
//         biquadFilterInitLPF(&rateSpBodyFilter[i], 1.5f, 1000);
    }
    dfFiltersReinit = true;
}

static void getSpfInertialPhi(
    fp_vector_t* f_I,
    const float** PHI,
    const fp_vector_t* AX,
    const float* K,
    const float* omega,
    const int n, // actuators: K[i] = 0 for those that are not thrust sources
    const fp_quaternion_t* q,
    const fp_vector_t* v_I
)
{
    // equation: 
    // f_I = R @ (        f_w_B           +          f_T_B          )
    // f_I = R @ ( -V * PHI @ R.T @ v_I   +   ax_B * K.T * omega**2 )

    // term f_w_B
    fp_quaternion_t qinv = *q;
    qinv.w *= -1.f;
    fp_vector_t v_B = *v_I; // R.T @ v_I
    rotate_vector_with_quaternion(&v_B, &qinv);

    fp_vector_t f_w_B = { 0 }; // PHI @ R.T @ v_I
    for (int row=0; row < 3; row++) {
        for (int col=0; col < 3; col++) {
            f_w_B.A[row] += PHI[row][col] * v_B.A[col];
        }
    }

    float V = sqrtf(sq(v_I->V.X) + sq(v_I->V.Y) + sq(v_I->V.Z));
    VEC3_SCALAR_MULT(f_w_B, -V); // -V * PHI @ R.T @ v_I

    // term f_T_B
    fp_vector_t f_T_B = *AX;
    float T = 0;
    for (int i=0; i < n; i++) {
        T += K[i]*sq(omega[i]);
    }
    VEC3_SCALAR_MULT(f_T_B, T);

    // add terms
    *f_I = f_w_B;
    VEC3_SCALAR_MULT_ADD((*f_I), 1.f, f_T_B);

    // rotate into inertial frame
    rotate_vector_with_quaternion(f_I, q);
}

static bool spfDFT(
    fp_quaternion_t *q_r,
    float *T_r,
    const float Psi_r,
    const fp_vector_t* f_I_r,
    const float** PHI,
    const fp_vector_t* AX,
    const fp_vector_t* v_I
)
{
    // Tal (2022)
    // bank angle phi_r
    float sPsi = sin_approx(Psi_r);
    float cPsi = cos_approx(Psi_r);
    float num = f_I_r->V.X * sPsi - f_I_r->V.Y * cPsi;
    float den = f_I_r->V.Z;

    if ((fabsf(num) < 1e-6) && (fabsf(den) < 1e-6)) {
        return false;
    }

    float phi_r = atan2_approx(num, den);

    // check modulo pi
    if (phi_r > 0.5f*M_PIf) {
        phi_r -= M_PIf;
    } else if (phi_r < -0.5f*M_PIf) {
        phi_r += M_PIf;
    }


    // pitch angle
    // theta_cos_terms * cos(theta_r) + theta_sin_terms * sin(theta_r) == 0
    //     theta_cos_terms / theta_sin_terms  +  sin(theta_r) / cos(theta_r) == 0
    //     tan(theta_r) = - theta_cos_terms / theta_sin_terms
    float theta_r, theta_cos_terms, theta_sin_terms;

    fp_euler_t e_phi = { .angles = { .yaw = Psi_r, .roll = phi_r, .pitch = 0.f } };
    fp_quaternion_t q_phi_inv;
    quaternion_of_fp_euler(&q_phi_inv, &e_phi);
    q_phi_inv.w *= -1.f;

    fp_vector_t f_phi_r = *f_I_r;
    rotate_vector_with_quaternion(&f_phi_r, &q_phi_inv);
    fp_vector_t v_phi = *v_I;
    rotate_vector_with_quaternion(&v_phi, &q_phi_inv);

    // With w = Ry(theta)^T v_phi and f' = Ry(theta)^T f_phi_r (both linear in cos, sin theta), the
    // model f' = -V PHI w + AX T requires f' + V PHI w parallel to AX in x-z:
    //     AX.x (f' + V PHI w).z - AX.z (f' + V PHI w).x = 0
    // which stays linear in cos and sin theta with the x-z coupling PHI[0][2], PHI[2][0] (Czu). The x-y
    // and y-z couplings would add a constant term; x-y is 0 in the lift frame, and y-z (PHI[1][2],
    // Czv) only enters with AX.x, which is 0 here, and in T below.
    float V = sqrtf(sq(v_I->V.X) + sq(v_I->V.Y) + sq(v_I->V.Z));
    theta_cos_terms  = - V * PHI[0][0] * AX->V.Z * v_phi.V.X;
    theta_cos_terms +=   V * PHI[2][2] * AX->V.X * v_phi.V.Z;
    theta_cos_terms +=   V * PHI[2][0] * AX->V.X * v_phi.V.X;
    theta_cos_terms += - V * PHI[0][2] * AX->V.Z * v_phi.V.Z;
    theta_cos_terms +=   AX->V.X * f_phi_r.V.Z;
    theta_cos_terms += - AX->V.Z * f_phi_r.V.X;

    theta_sin_terms  =   V * PHI[0][0] * AX->V.Z * v_phi.V.Z;
    theta_sin_terms +=   V * PHI[2][2] * AX->V.X * v_phi.V.X;
    theta_sin_terms += - V * PHI[2][0] * AX->V.X * v_phi.V.Z;
    theta_sin_terms += - V * PHI[0][2] * AX->V.Z * v_phi.V.X;
    theta_sin_terms +=   AX->V.X * f_phi_r.V.X;
    theta_sin_terms +=   AX->V.Z * f_phi_r.V.Z;

    if ((fabsf(theta_cos_terms) < 1e-6) && (fabsf(theta_sin_terms) < 1e-6)) {
        return false;
    }

    theta_r = atan2_approx(-theta_cos_terms, theta_sin_terms);

    fp_euler_t e_Psi_phi_r = {.angles={.yaw=Psi_r, .pitch=0.f, .roll=phi_r}};
    fp_quaternion_t q_Psi_phi_r;
    quaternion_of_fp_euler(&q_Psi_phi_r, &e_Psi_phi_r);

    fp_euler_t e_theta_r = {.angles={.yaw=0.f, .pitch=theta_r, .roll=0.f}};
    fp_quaternion_t q_theta_r;
    quaternion_of_fp_euler(&q_theta_r, &e_theta_r);

    *q_r = chain_quaternion(&q_Psi_phi_r, &q_theta_r);

    float sTheta_r, cTheta_r;
    sTheta_r = sin_approx(theta_r);
    cTheta_r = cos_approx(theta_r);
    *T_r  =   V * PHI[2][2] * v_phi.V.X   * sTheta_r;
    *T_r +=   V * PHI[2][2] * v_phi.V.Z   * cTheta_r;
    *T_r +=   V * PHI[2][0] * (v_phi.V.X * cTheta_r - v_phi.V.Z * sTheta_r);
    *T_r +=   V * PHI[2][1] * v_phi.V.Y;
    *T_r +=                   f_phi_r.V.X * sTheta_r;
    *T_r +=                   f_phi_r.V.Z * cTheta_r;
    *T_r /= AX->V.Z;

    return true;
}

// Lift frame L: the body (hover) frame turned about its z axis by psi, so that the symmetric part of the
// horizontal block PHI[0:2][0:2] becomes diagonal with PHI_L[0][0] >= PHI_L[1][1]: x_L is the direction
// in which the wing makes the most force (lift_direction() of support/LogAnalysis/aeroModelComparison.py,
// |psi| <= 90 deg). v_B = Rz(psi) v_L, PHI_L = Rz(psi)^T PHI_B Rz(psi). spfDFT() assumes PHI[0][1] = 0,
// which this gives. The thrust axis (z) is kept by the turn. Returns psi; 0 (PHI_L = PHI_B) when PHI has
// no x-y coupling and PHI[0][0] >= PHI[1][1], as the profile's position_df_phi so far.
static float dfLiftFrame(float PHIL[3][3], float PHIB[3][3])
{
    const float a = PHIB[0][0];
    const float c = PHIB[1][1];
    const float b = 0.5f * (PHIB[0][1] + PHIB[1][0]);
    const float psi = 0.5f * atan2f(2.f * b, a - c);
    if (psi == 0.f) {
        memcpy(PHIL, PHIB, sizeof(float) * 9);
        return 0.f;
    }
    const float cPsi = cosf(psi);
    const float sPsi = sinf(psi);
    const float R[3][3] = { { cPsi, -sPsi, 0.f }, { sPsi, cPsi, 0.f }, { 0.f, 0.f, 1.f } };
    float T[3][3]; // PHI_B R
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            T[i][j] = PHIB[i][0] * R[0][j] + PHIB[i][1] * R[1][j] + PHIB[i][2] * R[2][j];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            PHIL[i][j] = R[0][i] * T[0][j] + R[1][i] * T[1][j] + R[2][i] * T[2][j];
        }
    }
    return psi;
}

// biquad (transposed direct form 2, DC gain 1) in steady state at input u
static void dfFilterSetSteady(biquadFilter_t *f, float u)
{
    f->x1 = (1.f - f->b0) * u;
    f->x2 = (f->b2 - f->a2) * u;
}

// DF can take over in flight (profile change, or ext_model_switch_df when the companion's model arrives).
// Its filters then start in steady state at the current values, so the incremental term is
// f_I_r = a_I_r - a_I + f_I_model from the first loop, instead of starting from 0 (which commands a
// specific force of about 0, i.e. free fall, and a random attitude). Not while disarmed: then they just run.
#define DF_FILTER_GAP_US 50000

void posGetAttSpNedAndSpfSpBody_DF(timeUs_t current) {
    static timeUs_t lastUs = 0;
    const bool restartFilters = dfFiltersReinit || (lastUs == 0) || (cmpTimeUs(current, lastUs) > DF_FILTER_GAP_US);
    dfFiltersReinit = false;
    lastUs = current;

    // state
    fp_quaternion_t q;
    getHoverAttitudeQuaternion(&q);

    fp_vector_t a_I;
    fp_vector_t gravity_I = { .V.X = 0.f, .V.Y = 0.f, .V.Z = -GRAVITYf };
    a_I = indiRun.spfIMU;
    rotate_vector_with_quaternion(&a_I, &q);
    VEC3_SCALAR_MULT_ADD(a_I, -1.f, gravity_I);

    fp_vector_t v_I = velEstNed;

    // craft parameters, per mass (position_df_phi, position_df_k), PHI in the body (hover) frame
    float PHIB[3][3];
    memcpy(PHIB, posRuntime.df_phi, sizeof(PHIB));
    const fp_vector_t AX = { .V.X = 0.f, .V.Y = 0.f, .V.Z = -1.f }; // thrust axis in the hover frame
    const float* K = posRuntime.df_k; // thrust per omega^2 per mass of each actuator

    // airspeed for the aero terms: the ground speed, unless the companion's model gives the wind
    fp_vector_t v_air_I = v_I;
#ifdef USE_EXT_MODEL
    // the companion's model replaces the profile's while it is applied
    float KExt[POSITION_DF_MAX_ACT] = { 0 };
    const extModel_t *ext = extModelApplied();
    if (ext) {
        // force block of Phi (rows/columns u, v, w) and the thrust constant, per kg as here
        const float invMass = 1.f / ext->p[EXT_MODEL_P_MASS];
        if (extModelConfig()->use_phi) {
            const float cxu = ext->p[EXT_MODEL_P_CXU] * invMass;
            const float czu = ext->p[EXT_MODEL_P_CZU] * invMass;
            const float cyv = ext->p[EXT_MODEL_P_CYV] * invMass;
            const float czw = ext->p[EXT_MODEL_P_CZW] * invMass;
            const float cyu = ext->p[EXT_MODEL_P_CYU] * invMass;
            const float czv = ext->p[EXT_MODEL_P_CZV] * invMass;
            PHIB[0][0] = cxu;  PHIB[0][1] = cyu;  PHIB[0][2] = czu;
            PHIB[1][0] = cyu;  PHIB[1][1] = cyv;  PHIB[1][2] = czv;
            PHIB[2][0] = czu;  PHIB[2][1] = czv;  PHIB[2][2] = czw;
        }
        // thrust along AX = -z: K = -Fz per omega^2 / m; the model's rotors 0, 1 are actuators 0, 1,
        // the other actuators are no thrust sources
        KExt[0] = -ext->p[EXT_MODEL_P_FZ_W2_0] * invMass;
        KExt[1] = -ext->p[EXT_MODEL_P_FZ_W2_1] * invMass;
        K = KExt;
        if (ext->flags & EXT_MODEL_FLAG_WIND) {
            v_air_I.V.X -= ext->p[EXT_MODEL_P_WIND_N];
            v_air_I.V.Y -= ext->p[EXT_MODEL_P_WIND_E];
            v_air_I.V.Z -= ext->p[EXT_MODEL_P_WIND_D];
        }
    }
#endif
    // no axial force (Czw): not identifiable in flight, see the top of this file
    PHIB[2][2] = 0.f;
    const float* omega = indiRun.omega; // just use indiRun.omega
    const int n = MIN(indiRun.actNum, POSITION_DF_MAX_ACT);

    // The model and the inversion work in the lift frame L (dfLiftFrame()): PHI_L, and the attitude of L,
    // q_L = q * q_BL. The attitude setpoint of L from the inversion is turned back to the body:
    // q_r = q_L_r * q_BL^-1. Thrust is along z in both frames.
    float PHIL[3][3];
    const float psiLift = dfLiftFrame(PHIL, PHIB);
    const float *PHIRows[3] = { PHIL[0], PHIL[1], PHIL[2] };
    fp_quaternion_t q_BL = { .w = 1.f, .x = 0.f, .y = 0.f, .z = 0.f };
    fp_quaternion_t q_L = q;
    if (psiLift != 0.f) {
        q_BL.w = cosf(0.5f * psiLift);
        q_BL.z = sinf(0.5f * psiLift);
        q_L = chain_quaternion(&q, &q_BL);
    }

    // step 1: calculate INDI update on specfic force level
    //
    //     f_I_r = (a_I_r - a_I_bpf) + f_I_lpf
    //
    //     where:
    //         a_I_r = accSpNedFromPos; // acceleration setpoint
    //         a_I_bpf: band-pass filtered (lpf _and_ hpf) version of the a_I
    //         f_I_lpf: low-pass filtered version of the current estimated f_I from getSpfInertiaPhi()
    //
    // step 2: calculate required attitude and thrust using the inversion spfDFT()

    // Preserve current yaw unless the position setpoint explicitly tracks yaw. Both are yaws of the lift
    // frame: the current one from q_L (from the body's it would turn the craft by psiLift every loop), and
    // the setpoint as it is: the inversion's yaw sets the plane of x_L and the thrust axis z, so in
    // forward flight it is the flight direction, and the turn about z (= the flight direction there)
    // only rolls the body. In hover the body x then points psiLift away from the heading setpoint.
    fp_euler_t e_current;
    fp_quaternionProducts_t qp_current;
    quaternionProducts_of_quaternion(&qp_current, &q_L);
    fp_euler_of_quaternionProducts_ZXY(&e_current, &qp_current);

    // float Psi_r = posSpNed.trackPsi ? posSpNed.psi : getYawWithoutSingularity();
    float Psi_r = posSpNed.trackPsi ? posSpNed.psi : e_current.angles.yaw;

    fp_vector_t a_I_bpf;
    fp_vector_t f_I_model;
    fp_vector_t f_I_lpf;
    getSpfInertialPhi(&f_I_model, PHIRows, &AX, K, omega, n, &q_L, &v_air_I);
    if (restartFilters && ARMING_FLAG(ARMED)) {
        for (int axis = 0; axis < 3; axis++) {
            dfFilterSetSteady(&dfAccelerationFilter[axis], a_I.A[axis]);
            dfFilterSetSteady(&dfModelSpfFilter[axis], f_I_model.A[axis]);
        }
    }
    for (int axis = 0; axis < 3; axis++) {
        a_I_bpf.A[axis] = biquadFilterApply(&dfAccelerationFilter[axis], a_I.A[axis]);
        f_I_lpf.A[axis] = biquadFilterApply(&dfModelSpfFilter[axis], f_I_model.A[axis]);
    }

    fp_vector_t f_I_r = accSpNedFromPos;
    VEC3_SCALAR_MULT_ADD(f_I_r, -1.f, a_I_bpf);
    VEC3_SCALAR_MULT_ADD(f_I_r, 1.f, f_I_lpf);

    fp_quaternion_t q_L_r;
    float T_r;
    if (spfDFT(&q_L_r, &T_r, Psi_r, &f_I_r, PHIRows, &AX, &v_air_I)) {
        // sanity check, run getSpfInertialPhi again on inversion
        // fp_vector_t f_I_model_r;
        // getSpfInertialPhi(&f_I_model_r, PHIRows, &AX, K, omega, n, &q_L_r, &v_I);
        // UNUSED(f_I_model_r);

        // body attitude setpoint: q_L_r * q_BL^-1
        fp_quaternion_t q_r = q_L_r;
        if (psiLift != 0.f) {
            fp_quaternion_t q_LB = q_BL;
            q_LB.w *= -1.f;
            q_r = chain_quaternion(&q_L_r, &q_LB);
        }
        attSpNedFromPos = q_r;
        fp_quaternion_t qi_r = q_r;
        qi_r.w *= -1.f;
        fp_vector_t a_B_r = accSpNedFromPos;
        a_B_r.V.Z -= GRAVITYf;
        rotate_vector_with_quaternion(&a_B_r, &qi_r);

        spfSpBodyFromPos.V.X = 0.f;
        spfSpBodyFromPos.V.Y = 0.f;
        spfSpBodyFromPos.V.Z = a_B_r.V.Z;
        // spfSpBodyFromPos.V.Z = -T_r;

        // we can calculate body rates to maintain V_B as good as possible using 
        //   omega_B = R_B^I  (v_I x A_I) / (v_I^T v_I)
        fp_quaternion_t qinv = q;
        qinv.w *= -1.f;
        float vel2 = sq(v_I.V.X) + sq(v_I.V.Y) + sq(v_I.V.Z);
        if (vel2 > sq(8.f)) {
            fp_vector_t filteredRateSpBody;
            VEC3_CROSS(filteredRateSpBody, v_I, accSpNedFromPos)
            VEC3_SCALAR_MULT(filteredRateSpBody, (1.f / vel2));
            // for (int axis = 0; axis < 3; axis++) {
            //     filteredRateSpBody.A[axis] = biquadFilterApply(&rateSpBodyFilter[axis], filteredRateSpBody.A[axis]);
            // }
            rateSpBodyFromPos = filteredRateSpBody;
            rotate_vector_with_quaternion(&rateSpBodyFromPos, &qinv);
        }
    } else {
        attSpNedFromPos = q;
        spfSpBodyFromPos.V.X = 0.f;
        spfSpBodyFromPos.V.Y = 0.f;
        float T = 0.f;
        for (int i = 0; i < n; i++) {
            T += K[i] * sq(omega[i]);
        }
        spfSpBodyFromPos.V.Z = AX.V.Z * T;
    }
}

#endif // USE_LOCAL_POSITION

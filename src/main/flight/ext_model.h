/*
 * External craft model, sent by the companion (support/companion/aero_id) on the RX line of the blackbox
 * serial port while it streams the log (blackbox_serial_packets = ON).
 *
 * Wire format (all integers little-endian):
 *
 *   packet  0xA5 | seq u8 | len u16 | payload[len & 0x1FFF] | crc16 u16
 *           len carries EXT_MODEL_PKT_FLAG (0x4000); crc16 is CCITT-FALSE (init 0xFFFF) over seq, len and
 *           payload, as the downlink packets of blackbox_io.c.
 *   payload 'M' | version u8 | layout u16 | fit_id u16 | chunk u8 | nchunks u8 | data
 *           chunk k holds bytes [k * EXT_MODEL_CHUNK_DATA, ...) of the block; every chunk but the last is
 *           full. fit_id != 0 names the fit; a new fit_id starts a new block.
 *   block   nparams u16 | float32[nparams] | flags u16 | crc16 u16 (CCITT-FALSE over the bytes before it)
 *
 * Layout 2 (EXT_MODEL_P_*): the fit of aero_id in force/moment units, with the mass and inertia it used,
 * so the receiver can form specific values. The FC acks through the blackbox fields ext_model_id (fit_id
 * of the model in use or last accepted) and ext_model_status (extModelStatus_e); the companion resends
 * until it sees the ack.
 *
 * Copyright 2026 Till Blaha (Delft University of Technology)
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

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "common/time.h"
#include "pg/pg.h"

#define EXT_MODEL_PKT_SYNC          0xA5
#define EXT_MODEL_PKT_FLAG          0x4000
#define EXT_MODEL_PKT_LEN_MASK      0x1FFF
#define EXT_MODEL_PKT_PAYLOAD_MAX   112     // packet <= 118 bytes, below the 128 byte UART RX buffer
#define EXT_MODEL_MAGIC             'M'
#define EXT_MODEL_VERSION           1
#define EXT_MODEL_LAYOUT            3
#define EXT_MODEL_CHUNK_HEADER      8
#define EXT_MODEL_CHUNK_DATA        (EXT_MODEL_PKT_PAYLOAD_MAX - EXT_MODEL_CHUNK_HEADER)
#define EXT_MODEL_MAX_CHUNKS        4

// layout 3: parameter index in the block (layout 2 was the same without the elevon prop-wash terms
// MY_W2D_*, MZ_W2D_*; layout 1 also without CYU, CZV)
typedef enum {
    EXT_MODEL_P_PHI = 0,        // phi in eta = sqrt(|v|^2 + phi |Omega|^2)
    EXT_MODEL_P_CXU,            // Phi coefficients (aero_fit.PARAM_NAMES order), force/moment units
    EXT_MODEL_P_CZU,
    EXT_MODEL_P_CYV,
    EXT_MODEL_P_CZW,
    EXT_MODEL_P_CMU,
    EXT_MODEL_P_CLV,
    EXT_MODEL_P_CNV,
    EXT_MODEL_P_CMW,
    EXT_MODEL_P_CLP,
    EXT_MODEL_P_CNP,
    EXT_MODEL_P_CMQ,
    EXT_MODEL_P_CNR,
    EXT_MODEL_P_CE_M,           // elevon freestream: My += -eta w Ce_m (dd0 + dd1)
    EXT_MODEL_P_CE_N,           //                    Mz += -eta w Ce_n (dd0 - dd1), dd = d - d0
    EXT_MODEL_P_D0_0,           // elevon zero angles, rad
    EXT_MODEL_P_D0_1,
    EXT_MODEL_P_FX_W2_0,        // body x force per rotor speed squared, N/(rad/s)^2, rotor 0 and 1
    EXT_MODEL_P_FX_W2_1,
    EXT_MODEL_P_FZ_W2_0,        // body z force (thrust, negative) per rotor speed squared
    EXT_MODEL_P_FZ_W2_1,
    EXT_MODEL_P_MASS,           // kg, as used by the fit
    EXT_MODEL_P_IXX,            // kg m^2
    EXT_MODEL_P_IYY,
    EXT_MODEL_P_IZZ,
    EXT_MODEL_P_WIND_N,         // wind NED, m/s, where the air moves to
    EXT_MODEL_P_WIND_E,
    EXT_MODEL_P_WIND_D,
    EXT_MODEL_P_CYU,            // Phi velocity couplings u-v (Phi 0,1) and v-w (Phi 1,2), force units
    EXT_MODEL_P_CZV,
    EXT_MODEL_P_MY_W2D_0,       // elevon prop wash: My += sum_i My_w2d_i w_i^2 d_i, N m/(rad/s)^2/rad, elevon 0 and 1
    EXT_MODEL_P_MY_W2D_1,       //   (with Ce_m, Ce_n: the freestream/prop-wash ratio of indi.c, extModelElevonRatios())
    EXT_MODEL_P_MZ_W2D_0,       //                   Mz += sum_i Mz_w2d_i w_i^2 d_i
    EXT_MODEL_P_MZ_W2D_1,
    EXT_MODEL_N_PARAMS
} extModelParam_e;

#define EXT_MODEL_FLAG_WIND         (1 << 0)    // the wind is valid (estimated or given)
#define EXT_MODEL_FLAG_FINAL        (1 << 1)    // final fit (else an update during the flight)

#define EXT_MODEL_BLOCK_SIZE        (2 + 4 * EXT_MODEL_N_PARAMS + 2 + 2)

typedef enum {
    EXT_MODEL_MODE_OFF = 0,     // the uplink is ignored
    EXT_MODEL_MODE_SHADOW = 1,  // models are validated and acked, but not used
    EXT_MODEL_MODE_APPLY = 2,   // the controllers use the model (pos_att_df.c, pos_ctl.c)
} extModelMode_e;

typedef enum {
    EXT_MODEL_STATUS_NONE = 0,
    EXT_MODEL_STATUS_RECEIVING = 1,     // chunks of a new fit are coming in
    EXT_MODEL_STATUS_VALID = 2,         // accepted, not in use (shadow mode, or held by the state machines)
    EXT_MODEL_STATUS_APPLIED = 3,       // in use
    EXT_MODEL_STATUS_ERR_CRC = 16,      // block CRC wrong
    EXT_MODEL_STATUS_ERR_FORMAT = 17,   // version, layout, chunk numbering or nparams
    EXT_MODEL_STATUS_ERR_RANGE = 18,    // a value is not finite or out of its bounds
} extModelStatus_e;

typedef struct extModelConfig_s {
    uint8_t mode;               // extModelMode_e
    // what an applied model (mode APPLY) does, see pos_ctl.c and pos_att_df.c:
    uint8_t switch_df;          // bool: position control uses the DF mapping, whatever position_attitude_mapping says
    uint8_t waypoints;          // bool: a newly applied model starts the aero waypoint plan (positionWaypointsAero)
    uint8_t use_phi;            // bool: DF takes Phi from the model; 0: from the position profile (position_df_phi)
    uint8_t use_elevon;         // bool: INDI (tailsitter) takes the elevon freestream ratio and the wind from the model;
                                // 0: indi_tails_freestream of the INDI profile and the ground speed
} extModelConfig_t;

PG_DECLARE(extModelConfig_t, extModelConfig);

typedef struct extModel_s {
    float p[EXT_MODEL_N_PARAMS];
    uint16_t flags;
    uint16_t id;
} extModel_t;

typedef struct extModelStats_s {
    uint32_t packets;           // packets with a good CRC and the uplink flag
    uint32_t badPackets;        // CRC errors, bad lengths
    uint32_t blocks;            // blocks accepted
} extModelStats_t;

void extModelInit(void);
void extModelUpdate(timeUs_t currentTimeUs);

// feed received bytes into the parser (extModelUpdate does this with the bytes of the blackbox port)
void extModelRxBytes(const uint8_t *data, size_t len);

// the model in use, or NULL (mode not APPLY, no model, disarmed, or held by the learner, catapult or throw)
const extModel_t *extModelApplied(void);

// elevon freestream effectiveness relative to the prop wash, as indi_tails_freestream ((rad/s)^2 per (m/s)^2):
// ratio[0] pitch (Ce_m / My_w2d), ratio[1] yaw (Ce_n / Mz_w2d). Each one is only written if it is plausible
// (EXT_MODEL_ELEVON_RATIO_MIN..MAX); a Ce or w2d that was not fitted (sent as 0) leaves it alone. Returns a bit
// per ratio written. N.B. aero_id's regressor is -eta w (eta ~ |V|), not V_z^2: use the ratio with that.
#define EXT_MODEL_ELEVON_RATIO_MIN  100.f
#define EXT_MODEL_ELEVON_RATIO_MAX  50000.f
uint8_t extModelElevonRatios(const extModel_t *m, float ratio[2]);

uint16_t extModelId(void);
extModelStatus_e extModelStatus(void);
const extModelStats_t *extModelGetStats(void);

#ifdef MOCKUP
void extModelMockupRx(const uint8_t *data, int len);    // SIL: bytes the companion sent
#endif

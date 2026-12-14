/*
 * External craft model from the companion, see ext_model.h for the wire format.
 *
 * The parser runs in its own low-priority task (TASK_EXT_MODEL), never in the inner loop. A complete,
 * checked block goes into the inactive half of a double buffer, which then becomes the active one;
 * the scheduler is cooperative, so readers never see a half-written model. The model is dropped at
 * disarm. Nothing is written to the parameter groups or the EEPROM.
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

#include <string.h>

#include "platform.h"

#ifdef USE_EXT_MODEL

#include "common/crc.h"
#include "common/utils.h"
#include "fc/runtime_config.h"
#include "pg/pg_ids.h"

#ifndef UNIT_TEST
#include "blackbox/blackbox_io.h"
#endif
#ifdef USE_LEARNER
#include "flight/learner.h"
#endif
#ifdef USE_CATAPULT
#include "flight/catapult.h"
#endif
#ifdef USE_THROW_TO_ARM
#include "flight/throw.h"
#endif

#include "flight/ext_model.h"

#if !defined(USE_BLACKBOX) && !defined(UNIT_TEST)
#error "USE_EXT_MODEL needs USE_BLACKBOX (the uplink comes in on the blackbox serial port)"
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(extModelConfig_t, extModelConfig, PG_EXT_MODEL_CONFIG, 2);

PG_RESET_TEMPLATE(extModelConfig_t, extModelConfig,
    .mode = EXT_MODEL_MODE_OFF,
    .switch_df = 1,
    .waypoints = 1,
    .use_phi = 1,
    .use_elevon = 1,
);

// --- packet parser ---------------------------------------------------------------------------------

typedef enum {
    RX_SYNC = 0,
    RX_SEQ,
    RX_LEN_LO,
    RX_LEN_HI,
    RX_PAYLOAD,
    RX_CRC_LO,
    RX_CRC_HI,
} rxState_e;

static struct {
    rxState_e state;
    uint16_t len;
    uint16_t pos;
    uint16_t crc;
    uint16_t crcRx;
    uint8_t payload[EXT_MODEL_PKT_PAYLOAD_MAX];
} rx;

// block assembly
static struct {
    uint16_t fitId;             // 0: nothing being assembled
    uint8_t nchunks;
    uint8_t have;               // bit k: chunk k received
    uint16_t size;              // bytes, known when the last chunk arrived
    uint8_t data[EXT_MODEL_MAX_CHUNKS * EXT_MODEL_CHUNK_DATA];
} asm_;

static extModel_t models[2];
static int8_t active = -1;      // index into models, -1: none
static uint16_t lastId;         // fit_id of the last accepted (or rejected) block, 0: none
static extModelStatus_e status = EXT_MODEL_STATUS_NONE;
static extModelStatus_e lastError = EXT_MODEL_STATUS_NONE;
static extModelStats_t stats;
static bool wasArmed;

static uint16_t getU16(const uint8_t *p)
{
    return (uint16_t) (p[0] | (p[1] << 8));
}

static float getF32(const uint8_t *p)
{
    uint32_t u = (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16) | ((uint32_t) p[3] << 24);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

// exponent check instead of isfinite(): MOCKUP builds with -ffast-math, which may drop isfinite
static bool isFiniteBits(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return (u & 0x7F800000u) != 0x7F800000u;
}

static bool inRange(float v, float lo, float hi)
{
    return isFiniteBits(v) && v >= lo && v <= hi;
}

static bool modelInBounds(const float *p)
{
    for (int i = 0; i < EXT_MODEL_N_PARAMS; i++) {
        if (!isFiniteBits(p[i])) {
            return false;
        }
    }
    // Phi: damping diagonal >= 0, everything bounded (DarkO: Cxu 0.31, Cnr 2.8e-3). Not Czw: no
    // controller uses it (pos_att_df.c), so its sign must not reject the model
    const int diag[] = { EXT_MODEL_P_CXU, EXT_MODEL_P_CYV, EXT_MODEL_P_CLP, EXT_MODEL_P_CMQ, EXT_MODEL_P_CNR };
    for (unsigned i = 0; i < ARRAYLEN(diag); i++) {
        if (!inRange(p[diag[i]], 0.f, 10.f)) {
            return false;
        }
    }
    for (int i = EXT_MODEL_P_CXU; i <= EXT_MODEL_P_CNR; i++) {
        if (!inRange(p[i], -10.f, 10.f)) {
            return false;
        }
    }
    if (!inRange(p[EXT_MODEL_P_CYU], -10.f, 10.f) || !inRange(p[EXT_MODEL_P_CZV], -10.f, 10.f)) {
        return false;
    }
    return inRange(p[EXT_MODEL_P_PHI], 0.f, 5.f)
        && inRange(p[EXT_MODEL_P_CE_M], -1.f, 1.f) && inRange(p[EXT_MODEL_P_CE_N], -1.f, 1.f)
        && inRange(p[EXT_MODEL_P_D0_0], -1.f, 1.f) && inRange(p[EXT_MODEL_P_D0_1], -1.f, 1.f)
        && inRange(p[EXT_MODEL_P_FX_W2_0], -1e-4f, 1e-4f) && inRange(p[EXT_MODEL_P_FX_W2_1], -1e-4f, 1e-4f)
        && inRange(p[EXT_MODEL_P_FZ_W2_0], -1e-4f, -1e-8f) && inRange(p[EXT_MODEL_P_FZ_W2_1], -1e-4f, -1e-8f)
        && inRange(p[EXT_MODEL_P_MASS], 0.05f, 20.f)
        && inRange(p[EXT_MODEL_P_IXX], 1e-6f, 1.f) && inRange(p[EXT_MODEL_P_IYY], 1e-6f, 1.f)
        && inRange(p[EXT_MODEL_P_IZZ], 1e-6f, 1.f)
        && inRange(p[EXT_MODEL_P_WIND_N], -20.f, 20.f) && inRange(p[EXT_MODEL_P_WIND_E], -20.f, 20.f)
        && inRange(p[EXT_MODEL_P_WIND_D], -20.f, 20.f)
        && inRange(p[EXT_MODEL_P_MY_W2D_0], -1e-4f, 1e-4f) && inRange(p[EXT_MODEL_P_MY_W2D_1], -1e-4f, 1e-4f)
        && inRange(p[EXT_MODEL_P_MZ_W2D_0], -1e-4f, 1e-4f) && inRange(p[EXT_MODEL_P_MZ_W2D_1], -1e-4f, 1e-4f);
}

uint8_t extModelElevonRatios(const extModel_t *m, float ratio[2])
{
    // per elevon: prop wash w2d w^2, freestream Ce (-eta w) ~ Ce V^2 in forward flight; pitch with both elevons
    // the same way (dd0 + dd1), yaw opposite (dd0 - dd1)
    const float w2d[2] = {
        0.5f * (m->p[EXT_MODEL_P_MY_W2D_0] + m->p[EXT_MODEL_P_MY_W2D_1]),
        0.5f * (m->p[EXT_MODEL_P_MZ_W2D_0] - m->p[EXT_MODEL_P_MZ_W2D_1]),
    };
    const float ce[2] = { m->p[EXT_MODEL_P_CE_M], m->p[EXT_MODEL_P_CE_N] };
    uint8_t written = 0;
    for (int i = 0; i < 2; i++) {
        if (w2d[i] == 0.f) {
            continue;
        }
        const float r = ce[i] / w2d[i];
        if (r >= EXT_MODEL_ELEVON_RATIO_MIN && r <= EXT_MODEL_ELEVON_RATIO_MAX) {
            ratio[i] = r;
            written |= (uint8_t) (1u << i);
        }
    }
    return written;
}

static void reject(extModelStatus_e err)
{
    lastError = err;
    lastId = asm_.fitId;
    asm_.fitId = 0;
}

static void blockComplete(void)
{
    const uint8_t *b = asm_.data;
    if (asm_.size != EXT_MODEL_BLOCK_SIZE || getU16(b) != EXT_MODEL_N_PARAMS) {
        reject(EXT_MODEL_STATUS_ERR_FORMAT);
        return;
    }
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < EXT_MODEL_BLOCK_SIZE - 2u; i++) {
        crc = crc16_ccitt(crc, b[i]);
    }
    if (crc != getU16(&b[EXT_MODEL_BLOCK_SIZE - 2])) {
        reject(EXT_MODEL_STATUS_ERR_CRC);
        return;
    }
    const int next = (active == 0) ? 1 : 0;
    extModel_t *m = &models[next];
    for (int i = 0; i < EXT_MODEL_N_PARAMS; i++) {
        m->p[i] = getF32(&b[2 + 4 * i]);
    }
    if (!modelInBounds(m->p)) {
        reject(EXT_MODEL_STATUS_ERR_RANGE);
        return;
    }
    m->flags = getU16(&b[2 + 4 * EXT_MODEL_N_PARAMS]);
    m->id = asm_.fitId;
    active = next;  // the swap: one store, the scheduler is cooperative
    lastId = asm_.fitId;
    lastError = EXT_MODEL_STATUS_NONE;
    asm_.fitId = 0;
    stats.blocks++;
}

static void handlePayload(const uint8_t *pl, uint16_t len)
{
    if (len < EXT_MODEL_CHUNK_HEADER + 1 || pl[0] != EXT_MODEL_MAGIC) {
        return;  // not ours
    }
    const uint16_t fitId = getU16(&pl[4]);
    const uint8_t chunk = pl[6];
    const uint8_t nchunks = pl[7];
    const uint16_t dataLen = len - EXT_MODEL_CHUNK_HEADER;

    if (fitId == 0 || fitId == lastId) {
        return;  // retransmission of a block that was already handled
    }
    if (pl[1] != EXT_MODEL_VERSION || getU16(&pl[2]) != EXT_MODEL_LAYOUT
            || nchunks == 0 || nchunks > EXT_MODEL_MAX_CHUNKS || chunk >= nchunks
            || (chunk + 1 < nchunks && dataLen != EXT_MODEL_CHUNK_DATA)) {
        asm_.fitId = fitId;
        reject(EXT_MODEL_STATUS_ERR_FORMAT);
        return;
    }
    if (fitId != asm_.fitId || nchunks != asm_.nchunks) {  // a new block: forget a half-received one
        asm_.fitId = fitId;
        asm_.nchunks = nchunks;
        asm_.have = 0;
        asm_.size = 0;
        lastError = EXT_MODEL_STATUS_NONE;
    }
    memcpy(&asm_.data[chunk * EXT_MODEL_CHUNK_DATA], &pl[EXT_MODEL_CHUNK_HEADER], dataLen);
    asm_.have |= (uint8_t) (1u << chunk);
    if (chunk + 1 == nchunks) {
        asm_.size = (uint16_t) (chunk * EXT_MODEL_CHUNK_DATA + dataLen);
    }
    if (asm_.have == (uint8_t) ((1u << nchunks) - 1)) {
        blockComplete();
    }
}

void extModelRxBytes(const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        const uint8_t c = data[i];
        switch (rx.state) {
        case RX_SYNC:
            if (c == EXT_MODEL_PKT_SYNC) {
                rx.state = RX_SEQ;
                rx.crc = 0xFFFF;
            }
            break;
        case RX_SEQ:
            rx.crc = crc16_ccitt(rx.crc, c);
            rx.state = RX_LEN_LO;
            break;
        case RX_LEN_LO:
            rx.crc = crc16_ccitt(rx.crc, c);
            rx.len = c;
            rx.state = RX_LEN_HI;
            break;
        case RX_LEN_HI:
            rx.crc = crc16_ccitt(rx.crc, c);
            rx.len |= (uint16_t) (c << 8);
            if (!(rx.len & EXT_MODEL_PKT_FLAG) || (rx.len & EXT_MODEL_PKT_LEN_MASK) > EXT_MODEL_PKT_PAYLOAD_MAX) {
                stats.badPackets++;
                rx.state = RX_SYNC;  // resync at the next 0xA5
                break;
            }
            rx.len &= EXT_MODEL_PKT_LEN_MASK;
            rx.pos = 0;
            rx.state = rx.len ? RX_PAYLOAD : RX_CRC_LO;
            break;
        case RX_PAYLOAD:
            rx.crc = crc16_ccitt(rx.crc, c);
            rx.payload[rx.pos++] = c;
            if (rx.pos >= rx.len) {
                rx.state = RX_CRC_LO;
            }
            break;
        case RX_CRC_LO:
            rx.crcRx = c;
            rx.state = RX_CRC_HI;
            break;
        case RX_CRC_HI:
            rx.crcRx |= (uint16_t) (c << 8);
            rx.state = RX_SYNC;
            if (rx.crcRx == rx.crc) {
                stats.packets++;
                handlePayload(rx.payload, rx.len);
            } else {
                stats.badPackets++;
            }
            break;
        }
    }
}

// --- state ------------------------------------------------------------------------------------------

static bool heldByStateMachines(void)
{
#ifdef USE_LEARNER
    if (learnerQueryIsActive()) {
        return true;
    }
#endif
#ifdef USE_CATAPULT
    if (catapultState > CATAPULT_WAITING_FOR_ARM && catapultState < CATAPULT_DONE) {
        return true;
    }
#endif
#ifdef USE_THROW_TO_ARM
    if (throwHoldsIdle()) {
        return true;
    }
#endif
    return false;
}

static void dropModel(void)
{
    active = -1;
    lastId = 0;
    lastError = EXT_MODEL_STATUS_NONE;
    asm_.fitId = 0;
}

#ifdef MOCKUP
#define MOCKUP_RX_SIZE 1024
static uint8_t mockupRx[MOCKUP_RX_SIZE];
static int mockupRxLen;

void extModelMockupRx(const uint8_t *data, int len)
{
    // like the UART RX buffer: what does not fit is lost
    const int n = MIN(len, MOCKUP_RX_SIZE - mockupRxLen);
    if (n > 0) {
        memcpy(&mockupRx[mockupRxLen], data, n);
        mockupRxLen += n;
    }
}
#endif

void extModelInit(void)
{
    memset(&rx, 0, sizeof(rx));
    memset(&stats, 0, sizeof(stats));
    dropModel();
    status = EXT_MODEL_STATUS_NONE;
    wasArmed = false;
}

void extModelUpdate(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    const bool armed = ARMING_FLAG(ARMED);
    if (wasArmed && !armed) {
        dropModel();  // a model lives for one flight
    }
    wasArmed = armed;

    if (extModelConfig()->mode == EXT_MODEL_MODE_OFF) {
#ifdef MOCKUP
        mockupRxLen = 0;
#endif
        dropModel();
        status = EXT_MODEL_STATUS_NONE;
        return;
    }

#if defined(MOCKUP)
    extModelRxBytes(mockupRx, (size_t) mockupRxLen);
    mockupRxLen = 0;
#elif !defined(UNIT_TEST)
    uint8_t buf[64];
    int n;
    while ((n = blackboxSerialRead(buf, sizeof(buf))) > 0) {
        extModelRxBytes(buf, (size_t) n);
    }
#endif

    if (lastError != EXT_MODEL_STATUS_NONE) {
        status = lastError;
    } else if (asm_.fitId != 0) {
        status = EXT_MODEL_STATUS_RECEIVING;
    } else if (active < 0) {
        status = EXT_MODEL_STATUS_NONE;
    } else if (extModelApplied()) {
        status = EXT_MODEL_STATUS_APPLIED;
    } else {
        status = EXT_MODEL_STATUS_VALID;
    }
}

const extModel_t *extModelApplied(void)
{
    if (active < 0 || extModelConfig()->mode != EXT_MODEL_MODE_APPLY || !ARMING_FLAG(ARMED)
            || heldByStateMachines()) {
        return NULL;
    }
    return &models[active];
}

uint16_t extModelId(void)
{
    return lastId;
}

extModelStatus_e extModelStatus(void)
{
    return status;
}

const extModelStats_t *extModelGetStats(void)
{
    return &stats;
}

#endif // USE_EXT_MODEL

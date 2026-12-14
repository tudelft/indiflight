/*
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

// Uplink parser of flight/ext_model.c: packets, chunks, block checks, double buffer, status.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
    #include "platform.h"
    #include "common/crc.h"
    #include "fc/runtime_config.h"
    #include "pg/pg.h"
    #include "pg/pg_ids.h"
    #include "flight/ext_model.h"

    armingFlag_e armingFlags;
}

#include "gtest/gtest.h"

typedef std::vector<uint8_t> bytes;

static uint16_t crc16(const bytes &b, size_t from, size_t to)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = from; i < to; i++) {
        crc = crc16_ccitt(crc, b[i]);
    }
    return crc;
}

static void putU16(bytes &b, uint16_t v) { b.push_back(v & 0xFF); b.push_back(v >> 8); }

static void putF32(bytes &b, float f)
{
    uint32_t u;
    memcpy(&u, &f, 4);
    for (int i = 0; i < 4; i++) b.push_back((u >> (8 * i)) & 0xFF);
}

// a plausible DarkO model, layout 3
static std::vector<float> goodParams(void)
{
    return { 0.33f, 0.3106f, 0.04148f, 0.03603f, 0.04465f, -1.613e-4f, 1.355e-3f, -3.538e-3f, 1.951e-4f, 8.29e-4f,
             7.494e-4f, 4.093e-4f, 2.79e-3f, 1e-3f, -5e-4f, -0.36f, -0.15f, 2.2e-7f, 2.2e-7f, -1.4e-6f, -1.4e-6f,
             0.564f, 5.73e-3f, 1.35e-3f, 5.43e-3f, 0.f, 3.f, 0.f, -0.012f, 0.003f, 2e-7f, 2e-7f, -1e-7f, 1e-7f };
}

static bytes block(const std::vector<float> &p, uint16_t flags = EXT_MODEL_FLAG_WIND | EXT_MODEL_FLAG_FINAL)
{
    bytes b;
    putU16(b, (uint16_t) p.size());
    for (float f : p) putF32(b, f);
    putU16(b, flags);
    putU16(b, crc16(b, 0, b.size()));
    return b;
}

static bytes packet(uint8_t seq, const bytes &payload, uint16_t flag = EXT_MODEL_PKT_FLAG)
{
    bytes p = { EXT_MODEL_PKT_SYNC, seq };
    putU16(p, (uint16_t) (payload.size() | flag));
    p.insert(p.end(), payload.begin(), payload.end());
    putU16(p, crc16(p, 1, p.size()));
    return p;
}

static std::vector<bytes> packets(const bytes &blk, uint16_t fitId, uint16_t layout = EXT_MODEL_LAYOUT)
{
    std::vector<bytes> out;
    const size_t n = (blk.size() + EXT_MODEL_CHUNK_DATA - 1) / EXT_MODEL_CHUNK_DATA;
    for (size_t k = 0; k < n; k++) {
        bytes pl = { EXT_MODEL_MAGIC, EXT_MODEL_VERSION };
        putU16(pl, layout);
        putU16(pl, fitId);
        pl.push_back((uint8_t) k);
        pl.push_back((uint8_t) n);
        const size_t a = k * EXT_MODEL_CHUNK_DATA, e = std::min(blk.size(), a + EXT_MODEL_CHUNK_DATA);
        pl.insert(pl.end(), blk.begin() + a, blk.begin() + e);
        out.push_back(packet((uint8_t) k, pl));
    }
    return out;
}

static void feed(const bytes &b) { extModelRxBytes(b.data(), b.size()); }

static void feedAll(const std::vector<bytes> &pk) { for (const bytes &p : pk) feed(p); }

static bytes fromHex(const std::string &h)
{
    bytes b;
    for (size_t i = 0; i + 1 < h.size(); i += 2) b.push_back((uint8_t) std::stoi(h.substr(i, 2), nullptr, 16));
    return b;
}

class ExtModelTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        pgResetAll();
        extModelConfigMutable()->mode = EXT_MODEL_MODE_APPLY;
        armingFlags = (armingFlag_e) ARMED;
        extModelInit();
    }
    void update(void) { extModelUpdate(0); }
};

TEST_F(ExtModelTest, AcceptsAndAppliesAModelInTwoChunks)
{
    const auto pk = packets(block(goodParams()), 7);
    ASSERT_EQ(2u, pk.size());
    feed(pk[0]);
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_RECEIVING, extModelStatus());
    EXPECT_EQ(nullptr, extModelApplied());
    feed(pk[1]);
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_APPLIED, extModelStatus());
    EXPECT_EQ(7, extModelId());
    const extModel_t *m = extModelApplied();
    ASSERT_NE(nullptr, m);
    EXPECT_FLOAT_EQ(0.3106f, m->p[EXT_MODEL_P_CXU]);
    EXPECT_FLOAT_EQ(0.04148f, m->p[EXT_MODEL_P_CZU]);
    EXPECT_FLOAT_EQ(3.f, m->p[EXT_MODEL_P_WIND_E]);
    EXPECT_EQ(EXT_MODEL_FLAG_WIND | EXT_MODEL_FLAG_FINAL, m->flags);
    EXPECT_EQ(1u, extModelGetStats()->blocks);
}

TEST_F(ExtModelTest, ShadowModeAcksButDoesNotApply)
{
    extModelConfigMutable()->mode = EXT_MODEL_MODE_SHADOW;
    feedAll(packets(block(goodParams()), 3));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_VALID, extModelStatus());
    EXPECT_EQ(3, extModelId());
    EXPECT_EQ(nullptr, extModelApplied());
}

TEST_F(ExtModelTest, OffModeIgnoresEverything)
{
    extModelConfigMutable()->mode = EXT_MODEL_MODE_OFF;
    feedAll(packets(block(goodParams()), 3));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_NONE, extModelStatus());
    EXPECT_EQ(0, extModelId());
}

TEST_F(ExtModelTest, ChunksInAnyOrderAndGarbageInBetween)
{
    const auto pk = packets(block(goodParams()), 9);
    bytes stream = { 0x00, 0xA5, 0xA5, 0x13, 0xFF };          // junk, including sync bytes
    stream.insert(stream.end(), pk[1].begin(), pk[1].end());
    const bytes junk = { 0xA5, 0x01, 0x05, 0x00, 0x11 };      // a downlink-like packet header without the flag
    stream.insert(stream.end(), junk.begin(), junk.end());
    stream.insert(stream.end(), pk[0].begin(), pk[0].end());
    // byte by byte, as from the UART
    for (uint8_t c : stream) extModelRxBytes(&c, 1);
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_APPLIED, extModelStatus());
    EXPECT_EQ(9, extModelId());
}

TEST_F(ExtModelTest, CorruptedPacketIsDroppedAndTheRetransmissionAccepted)
{
    auto pk = packets(block(goodParams()), 11);
    bytes bad = pk[0];
    bad[40] ^= 0x10;
    feed(bad);
    feed(pk[1]);
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_RECEIVING, extModelStatus());
    EXPECT_GE(extModelGetStats()->badPackets, 1u);
    feedAll(pk);  // the companion resends the whole block
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_APPLIED, extModelStatus());
}

TEST_F(ExtModelTest, BlockCrcErrorIsReported)
{
    bytes blk = block(goodParams());
    blk[10] ^= 0x01;  // packet CRCs are fine (computed after), the block CRC is not
    feedAll(packets(blk, 12));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_CRC, extModelStatus());
    EXPECT_EQ(12, extModelId());
    EXPECT_EQ(nullptr, extModelApplied());
}

TEST_F(ExtModelTest, OutOfRangeAndNanAreRejected)
{
    auto p = goodParams();
    p[EXT_MODEL_P_CXU] = -0.3f;  // negative damping
    feedAll(packets(block(p), 20));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_RANGE, extModelStatus());

    p = goodParams();
    p[EXT_MODEL_P_FZ_W2_0] = NAN;
    feedAll(packets(block(p), 21));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_RANGE, extModelStatus());
    EXPECT_EQ(nullptr, extModelApplied());

    p = goodParams();
    p[EXT_MODEL_P_FZ_W2_0] = +1.4e-6f;  // thrust must be along -z
    feedAll(packets(block(p), 22));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_RANGE, extModelStatus());
}

TEST_F(ExtModelTest, WrongLayoutOrLengthIsAFormatError)
{
    feedAll(packets(block(goodParams()), 30, EXT_MODEL_LAYOUT + 1));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_FORMAT, extModelStatus());

    auto p = goodParams();
    p.pop_back();
    feedAll(packets(block(p), 31));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_FORMAT, extModelStatus());
}

TEST_F(ExtModelTest, RejectedFitKeepsTheModelInUse)
{
    feedAll(packets(block(goodParams()), 40));
    update();
    auto p = goodParams();
    p[EXT_MODEL_P_MASS] = 100.f;
    feedAll(packets(block(p), 41));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_ERR_RANGE, extModelStatus());
    const extModel_t *m = extModelApplied();
    ASSERT_NE(nullptr, m);
    EXPECT_EQ(40, m->id);
}

TEST_F(ExtModelTest, NewFitReplacesAndRetransmissionsAreIgnored)
{
    feedAll(packets(block(goodParams()), 50));
    update();
    auto p = goodParams();
    p[EXT_MODEL_P_CXU] = 0.25f;
    const auto pk51 = packets(block(p), 51);
    feedAll(pk51);
    feedAll(pk51);  // the companion has not seen the ack yet
    update();
    EXPECT_EQ(51, extModelId());
    EXPECT_FLOAT_EQ(0.25f, extModelApplied()->p[EXT_MODEL_P_CXU]);
    EXPECT_EQ(2u, extModelGetStats()->blocks);
}

TEST_F(ExtModelTest, ModelIsDroppedAtDisarm)
{
    feedAll(packets(block(goodParams()), 60));
    update();
    ASSERT_NE(nullptr, extModelApplied());
    armingFlags = (armingFlag_e) 0;
    update();
    EXPECT_EQ(nullptr, extModelApplied());
    EXPECT_EQ(EXT_MODEL_STATUS_NONE, extModelStatus());
    EXPECT_EQ(0, extModelId());
}

TEST_F(ExtModelTest, NotAppliedWhileDisarmed)
{
    armingFlags = (armingFlag_e) 0;
    feedAll(packets(block(goodParams()), 70));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_VALID, extModelStatus());
    EXPECT_EQ(nullptr, extModelApplied());
}

// made by support/companion/aero_id/aero_id/uplink.py (test_uplink.py checks the same bytes): the Python
// encoder and this parser must agree
TEST_F(ExtModelTest, GoldenVectorFromThePythonEncoder)
{
    feed(fromHex("a50070404d010300341200022200c3f5a83ef7069f3eefe6293d3194133debe2363da42229b9419ab13acadd67bbc2934c39"
                 "4051593a6273443a5197d6396fd8363b6f12833a6f1203baec51b8be9a9919be24396c3424396c34a2e7bbb5a2e7bbb54e62"
                 "103fb9c2bb3b7cf2b03a24eeb13b00008a0d"));
    feed(fromHex("a5012e404d0103003412010200000000404000000000a69b44bca69b443b95bf563495bf563495bfd6b395bfd6330300508eac52"));
    update();
    EXPECT_EQ(EXT_MODEL_STATUS_APPLIED, extModelStatus());
    EXPECT_EQ(0x1234, extModelId());
    const extModel_t *m = extModelApplied();
    ASSERT_NE(nullptr, m);
    const auto p = goodParams();
    for (int i = 0; i < EXT_MODEL_N_PARAMS; i++) {
        EXPECT_FLOAT_EQ(p[i], m->p[i]) << "parameter " << i;
    }
}

// INDI's elevon freestream/prop-wash ratios: Ce / mean prop-wash term per axis, implausible ones leave the default
TEST_F(ExtModelTest, ElevonRatios)
{
    extModel_t m = {};
    const auto p = goodParams();
    for (int i = 0; i < EXT_MODEL_N_PARAMS; i++) {
        m.p[i] = p[i];
    }
    float r[2] = { 5491.f, 5491.f };
    EXPECT_EQ(3, extModelElevonRatios(&m, r));
    EXPECT_NEAR(5000.f, r[0], 1e-2f);   // Ce_m 1e-3 / My_w2d 2e-7
    EXPECT_NEAR(5000.f, r[1], 1e-2f);   // Ce_n -5e-4 / ((Mz_w2d_0 - Mz_w2d_1) / 2 = -1e-7)

    m.p[EXT_MODEL_P_CE_M] = 0.f;        // not fitted
    m.p[EXT_MODEL_P_MZ_W2D_0] = 1e-7f;  // yaw prop-wash term of the wrong sign
    m.p[EXT_MODEL_P_MZ_W2D_1] = -1e-7f;
    r[0] = r[1] = 5491.f;
    EXPECT_EQ(0, extModelElevonRatios(&m, r));
    EXPECT_EQ(5491.f, r[0]);
    EXPECT_EQ(5491.f, r[1]);

    m.p[EXT_MODEL_P_MY_W2D_0] = m.p[EXT_MODEL_P_MY_W2D_1] = 0.f;  // division by zero
    m.p[EXT_MODEL_P_CE_M] = 1e-3f;
    m.p[EXT_MODEL_P_MZ_W2D_0] = -1e-7f;
    m.p[EXT_MODEL_P_MZ_W2D_1] = 1e-7f;
    EXPECT_EQ(2, extModelElevonRatios(&m, r));  // yaw only
    EXPECT_EQ(5491.f, r[0]);
    EXPECT_NEAR(5000.f, r[1], 1e-2f);
}

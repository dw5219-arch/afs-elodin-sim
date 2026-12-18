/**
 * roll_test.cpp - In-flight roll-effectiveness test (see roll_test.h).
 */
#include "roll_test.h"

#include <math.h>
#include "config.h"

const char* rollTestStatusName(RollTest::Status s)
{
    switch (s) {
        case RollTest::Status::Waiting: return "WAITING";
        case RollTest::Status::Running: return "RUNNING";
        case RollTest::Status::Done:    return "DONE";
        case RollTest::Status::Aborted: return "ABORTED";
    }
    return "?";
}

float RollTest::finish(Status s)
{
    status_ = s;
    deflection_ = 0.0f;
    return 0.0f;
}

float RollTest::amplitudeFor(float rateDps, float speedMps)
{
    const float v = speedMps > ROLL_TEST_SPEED_FLOOR_MPS ? speedMps : ROLL_TEST_SPEED_FLOOR_MPS;
    const float k = fabsf(ROLL_FIT_RATE_PER_DEG_PER_MPS);
    float amp = k > 0.0f ? rateDps / (k * v) : ROLL_TEST_MAX_DEG;
    if (amp < ROLL_TEST_MIN_DEG) amp = ROLL_TEST_MIN_DEG;
    if (amp > ROLL_TEST_MAX_DEG) amp = ROLL_TEST_MAX_DEG;
    return amp;
}

float RollTest::update(uint64_t tUs, FlightState state, uint64_t stateSinceUs, float vertSpeed, float speedMps,
                       float rollRateDps)
{
    if (status_ == Status::Done || status_ == Status::Aborted) return 0.0f;

    if (state != FlightState::Cruising) {
        // Before coast: keep waiting. After coast (descent, landed): the window is over.
        if (state == FlightState::Descent || state == FlightState::Landed) return finish(Status::Done);
        return 0.0f;
    }

    const uint32_t tMs = (uint32_t)((tUs - stateSinceUs) / 1000);   // since burnout
    // Abort: |roll rate| above the limit continuously for ROLL_TEST_ABORT_HOLD_MS (a single spike doesn't count)
    if (fabsf(rollRateDps) > ROLL_TEST_ABORT_DPS) {
        if (!over_) { over_ = true; overSinceUs_ = tUs; }
        if (tUs - overSinceUs_ >= (uint64_t)ROLL_TEST_ABORT_HOLD_MS * 1000) return finish(Status::Aborted);
    } else {
        over_ = false;
    }
    if (tMs < ROLL_TEST_START_MS) return 0.0f;
    // Bench (manual "state" mode): the board isn't climbing, so the climb-rate stop is skipped and the
    // test runs until ROLL_TEST_MAX_MS
    constexpr bool bench = NAV_SERIAL_STATE_CMD && NAV_SERIAL_STATE_MANUAL;
    if (tMs >= ROLL_TEST_MAX_MS || (!bench && vertSpeed < ROLL_TEST_STOP_VS_MPS)) return finish(Status::Done);

    // Doublet number k, and where we are inside it
    constexpr uint32_t cycleMs = 2 * ROLL_TEST_STEP_MS + ROLL_TEST_REST_MS;
    constexpr uint32_t rateCount = sizeof(ROLL_TEST_RATES_DPS) / sizeof(ROLL_TEST_RATES_DPS[0]);
    const uint32_t k = (tMs - ROLL_TEST_START_MS) / cycleMs;
    const uint32_t inCycle = (tMs - ROLL_TEST_START_MS) % cycleMs;
    if (k != ampDoublet_) {   // new doublet: its amplitude from the speed now, fixed until it ends
        ampDoublet_ = k;
        amp_ = amplitudeFor(ROLL_TEST_RATES_DPS[k % rateCount], speedMps);
    }

    status_ = Status::Running;
    doublet_ = (uint8_t)(k + 1 > 255 ? 255 : k + 1);
    deflection_ = inCycle < ROLL_TEST_STEP_MS ? amp_ : inCycle < 2 * ROLL_TEST_STEP_MS ? -amp_ : 0.0f;
    return deflection_;
}

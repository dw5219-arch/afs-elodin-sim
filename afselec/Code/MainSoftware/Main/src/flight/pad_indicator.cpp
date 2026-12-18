/**
 * pad_indicator.cpp - Ready-on-the-pad signals on the fin tabs (see pad_indicator.h).
 */
#include "pad_indicator.h"

#include "config.h"

bool PadIndicator::play(uint64_t tUs, int cycles, float& deg)
{
    constexpr uint32_t step = SERVO_INDICATE_STEP_MS;
    const uint32_t ms = (uint32_t)((tUs - startUs_) / 1000);
    const uint32_t moving = 2 * step * (uint32_t)cycles;
    if (ms >= moving + SERVO_INDICATE_GAP_MS) return false;
    if (ms >= moving) deg = 0.0f;                                                    // back to center
    else deg = (ms % (2 * step)) < step ? -SERVO_INDICATE_DEG : SERVO_INDICATE_DEG;  // left, right, ...
    return true;
}

bool PadIndicator::update(uint64_t tUs, bool eligible, bool lock, bool padHoldOk, bool recalDone, float& deg)
{
    deg = 0.0f;
    if (stage_ == Stage::Done) return false;
    if (!eligible) {
        // Before alignment: just wait. After it (launched): stop for good.
        if (stage_ != Stage::WaitLock) stage_ = Stage::Done;
        locking_ = false;
        return false;
    }

    switch (stage_) {
        case Stage::WaitLock:
            if (!lock) { locking_ = false; return false; }
            if (!locking_) { locking_ = true; lockSinceUs_ = tUs; }
            if (tUs - lockSinceUs_ < (uint64_t)SERVO_INDICATE_LOCK_MS * 1000) return false;
            stage_ = Stage::LockSignal;
            startUs_ = tUs;
            return play(tUs, 1, deg);

        case Stage::LockSignal:
            if (play(tUs, 1, deg)) return true;
            if (!PAD_HOLD) { stage_ = Stage::Done; return false; }
            stage_ = Stage::WaitPadHold;
            [[fallthrough]];   // pad hold already holding: straight on

        case Stage::WaitPadHold:
            if (!padHoldOk) return false;
            stage_ = Stage::PadHoldSignal;
            startUs_ = tUs;
            return play(tUs, 1, deg);

        case Stage::PadHoldSignal:
            if (play(tUs, 1, deg)) return true;
            stage_ = PAD_RECAL_ENABLE ? Stage::Recalibrating : Stage::Done;
            return false;

        case Stage::Recalibrating:   // the caller runs it; wait for it to report done
            if (!recalDone) return false;
            stage_ = Stage::RecalSignal;
            startUs_ = tUs;
            return play(tUs, 2, deg);

        case Stage::RecalSignal:
            if (play(tUs, 2, deg)) return true;
            stage_ = Stage::Done;
            return false;

        case Stage::Done:
            break;
    }
    return false;
}

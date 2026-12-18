/**
 * pad_indicator.h - Shows on the fin tabs that the flight computer is ready on the pad.
 *
 * Signals, each once per power-up, only while navigating on the LAUNCHPAD:
 *   1. Nav lock: when lock (|pitch| and |yaw| < NAV_LOCK_DEG) has held for SERVO_INDICATE_LOCK_MS:
 *        left (-SERVO_INDICATE_DEG) SERVO_INDICATE_STEP_MS, right (+) STEP_MS, center GAP_MS
 *   2. Pad hold (if PAD_HOLD): after signal 1, it waits as long as it takes for pad hold to be
 *      holding (the caller's padHoldOk), then:
 *        left STEP_MS, right STEP_MS, center GAP_MS
 *      If pad hold is already holding when signal 1 ends, signal 2 follows straight on.
 *   3. Re-calibrated (if PAD_RECAL_ENABLE): after signal 2 the caller re-runs the navigation
 *      calibration (stage Recalibrating); when it reports done:
 *        left, right, left, right (STEP_MS each), center GAP_MS
 * So: one left-right = lock; a second = pad hold holding; a double left-right = re-calibrated.
 * Between and after the signals update() returns false (the caller releases or holds the servos).
 * Everything stops for good if the state leaves LAUNCHPAD (launch).
 *
 * Plain C++ with no Pico SDK dependency (also built into the PC sim).
 */
#pragma once

#include <stdint.h>

class PadIndicator {
public:
    enum class Stage : uint8_t { WaitLock, LockSignal, WaitPadHold, PadHoldSignal, Recalibrating, RecalSignal, Done };

    /**
     * @param tUs       now
     * @param eligible  navigating (aligned) and on the LAUNCHPAD
     * @param lock      nav lock now
     * @param padHoldOk pad hold is on and holding now
     * @param recalDone the pad re-calibration (started when stage() became Recalibrating) has finished
     * @param deg       out: tab angle to command while a signal plays, deg from center
     * @return true while a signal plays (it drives the servos)
     */
    bool update(uint64_t tUs, bool eligible, bool lock, bool padHoldOk, bool recalDone, float& deg);

    Stage stage() const { return stage_; }
    bool done() const { return stage_ == Stage::Done; }
    /** True while one of the signals plays. */
    bool playing() const { return stage_ == Stage::LockSignal || stage_ == Stage::PadHoldSignal || stage_ == Stage::RecalSignal; }

private:
    bool play(uint64_t tUs, int cycles, float& deg);   // (left, right) x cycles, center; false when finished
    Stage stage_ = Stage::WaitLock;
    bool locking_ = false;
    uint64_t lockSinceUs_ = 0, startUs_ = 0;
};

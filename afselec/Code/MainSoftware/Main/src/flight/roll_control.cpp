/**
 * roll_control.cpp - Roll hold on the fin tabs (see roll_control.h).
 */
#include "roll_control.h"

#include <math.h>
#include "config.h"

const char* rollControlStatusName(RollControl::Status s)
{
    switch (s) {
        case RollControl::Status::Waiting: return "WAITING";
        case RollControl::Status::Active:  return "ACTIVE";
        case RollControl::Status::Done:    return "DONE";
        case RollControl::Status::Aborted: return "ABORTED";
    }
    return "?";
}

RollControl::Params RollControl::Params::defaults()
{
    Params p;
    p.ratePerDegPerMps = ROLL_FIT_RATE_PER_DEG_PER_MPS;
    p.trimDeg          = ROLL_FIT_TRIM_DEG;
    p.rollDampBP       = ROLL_FIT_B_P;
    p.kp               = ROLL_CTRL_KP;
    p.ki               = ROLL_CTRL_KI;
    p.rateTauS         = ROLL_CTRL_RATE_TAU_S;
    p.rateGainMax      = ROLL_CTRL_RATE_GAIN_MAX;
    p.iMaxDeg          = ROLL_CTRL_I_MAX_DEG;
    p.rateMaxDps       = ROLL_CTRL_RATE_MAX_DPS;
    p.cmdSlewDps       = ROLL_CTRL_CMD_SLEW_DPS;
    p.cmdAccelDps2     = ROLL_CTRL_CMD_ACCEL_DPS2;
    p.predictMs        = ROLL_CTRL_PREDICT_MS;
    p.defMaxDeg        = ROLL_CTRL_DEF_MAX_DEG;
    p.speedFloorMps    = ROLL_CTRL_SPEED_FLOOR_MPS;
    p.qbarMinPa        = ROLL_CTRL_QBAR_MIN_PA;
    p.startMs          = ROLL_CTRL_START_MS;
    p.inBoost          = ROLL_CTRL_IN_BOOST;
    p.abortDps         = ROLL_CTRL_ABORT_DPS;
    p.abortErrDeg      = ROLL_CTRL_ABORT_ERR_DEG;
    p.abortHoldMs      = ROLL_CTRL_ABORT_HOLD_MS;
    p.periodUs         = 1'000'000u / ROLL_CTRL_HZ;
    p.bench            = NAV_SERIAL_STATE_CMD && NAV_SERIAL_STATE_MANUAL;
    p.benchSpeedMps    = ROLL_CTRL_BENCH_SPEED_MPS;
    p.program          = ROLL_PROGRAM_ENABLE;
    return p;
}

float RollControl::programTarget(uint32_t msSinceLaunch)
{
    constexpr int n = sizeof(ROLL_PROGRAM_T_MS) / sizeof(ROLL_PROGRAM_T_MS[0]);
    static_assert(n == sizeof(ROLL_PROGRAM_DEG) / sizeof(ROLL_PROGRAM_DEG[0]),
                  "ROLL_PROGRAM_T_MS and ROLL_PROGRAM_DEG must have the same length");
    float target = 0.0f;
    for (int i = 0; i < n; i++)
        if (msSinceLaunch >= ROLL_PROGRAM_T_MS[i]) target = ROLL_PROGRAM_DEG[i];
    return target;
}

static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

static float wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

float RollControl::center(Status s)
{
    status_ = s;
    deflection_ = 0.0f;
    rateCmd_ = 0.0f;
    rateGain_ = 0.0f;
    cmdRate_ = 0.0f;
    for (int i = 0; i < kHist; i++) hist_[i] = 0.0f;   // centered tabs: nothing left in the servo path
    rollPred_ = roll_;
    ratePred_ = 0.0f;
    return 0.0f;
}

float RollControl::update(uint64_t tUs, FlightState state, float rollRateDps, float speedMps, float qbarPa)
{
    // Roll angle from the gyro, on every sample (0 = the pad orientation)
    float dt = haveLast_ ? (float)(tUs - lastUs_) * 1e-6f : 0.0f;
    if (dt > 0.1f) dt = 0.1f;   // a stall (bench) shouldn't add a huge step
    lastUs_ = tUs;
    haveLast_ = true;

    if (status_ == Status::Done || status_ == Status::Aborted) return 0.0f;

    if (state == FlightState::Launchpad) {   // can't roll on the rail: the reference is set at launch
        roll_ = cmd_ = 0.0f;
        return center(Status::Waiting);
    }
    if (!launched_) {
        launched_ = true;
        launchUs_ = tUs;
        dt = 0.0f;
    }
    if (isfinite(rollRateDps)) roll_ += rollRateDps * dt;

    if (state == FlightState::Descent || state == FlightState::Landed) return center(Status::Done);

    // Abort: roll rate too high, or (while controlling) the roll error too large, for too long. Either
    // means the loop isn't working (e.g. a wrong-sign roll_params.h spinning the rocket up).
    const bool bad = fabsf(rollRateDps) > p_.abortDps || (wasActive_ && fabsf(wrap180(cmd_ - roll_)) > p_.abortErrDeg);
    if (bad) {
        if (!over_) { over_ = true; overSinceUs_ = tUs; }
        else if (tUs - overSinceUs_ >= (uint64_t)p_.abortHoldMs * 1000) return center(Status::Aborted);
    } else {
        over_ = false;
    }

    const uint32_t msSinceLaunch = (uint32_t)((tUs - launchUs_) / 1000);
    const bool phaseOk = p_.inBoost || state == FlightState::Cruising;
    const bool qbarOk = p_.bench || (isfinite(qbarPa) && qbarPa >= p_.qbarMinPa);
    const bool active = phaseOk && msSinceLaunch >= p_.startMs && qbarOk && p_.ratePerDegPerMps != 0.0f;
    if (!active) {
        wasActive_ = false;
        cmd_ = roll_;   // so the command starts from where the rocket is when control (re)starts
        return center(Status::Waiting);
    }

    if (!wasActive_) {   // (re)start: command from the current angle, integral cleared, update now
        wasActive_ = true;
        cmd_ = roll_;
        cmdRate_ = 0.0f;
        integ_ = 0.0f;
        lastCtrlUs_ = tUs - p_.periodUs;
        rollAtCtrl_ = roll_ - (isfinite(rollRateDps) ? rollRateDps : 0.0f) * p_.periodUs * 1e-6f;
    }
    status_ = Status::Active;
    if (tUs - lastCtrlUs_ < p_.periodUs) return deflection_;   // between control updates: hold the tab
    float dtc = (float)(tUs - lastCtrlUs_) * 1e-6f;
    if (dtc > 2e-6f * p_.periodUs) dtc = 2e-6f * p_.periodUs;
    lastCtrlUs_ = tUs;

    // ---- 1. Roll command: toward the program target (its copy nearest the command: the shortest way).
    // Its speed is limited to CMD_SLEW_DPS and its acceleration to CMD_ACCEL_DPS2: it speeds up, cruises
    // and brakes to stop on the target, a move the tabs can actually fly. Its rate and acceleration are
    // fed forward, so a programmed roll is followed rather than chased.
    const float target = p_.program ? programTarget(msSinceLaunch) : 0.0f;
    const float nearest = target + 360.0f * roundf((cmd_ - target) / 360.0f);
    const float dist = nearest - cmd_;
    const float lastCmdRate = cmdRate_;
    float step;
    if (p_.cmdAccelDps2 > 0.0f) {
        const float a = p_.cmdAccelDps2;
        // fastest rate that can still brake to a stop at the target in steps of dtc, within the slew
        // limit (discrete form of sqrt(2*a*d): the last step before the target is only a*dtc)
        const float adt = a * dtc;
        const float vStop = adt * (sqrtf(0.25f + 2.0f * fabsf(dist) / (adt * dtc)) - 0.5f);
        const float vWant = clampf(copysignf(vStop, dist), p_.cmdSlewDps);
        cmdRate_ += clampf(vWant - cmdRate_, a * dtc);
        step = cmdRate_ * dtc;
        if (fabsf(step) >= fabsf(dist) || (step * dist <= 0.0f && fabsf(dist) < 0.5f * a * dtc * dtc)) {
            step = dist;            // arrives this update (or is already there): stop on the target
            cmdRate_ = 0.0f;
        }
    } else {
        step = clampf(dist, p_.cmdSlewDps * dtc);
        cmdRate_ = step / dtc;
    }
    cmd_ += step;
    const float cmdRate = step / dtc;
    // (limited to the command's own acceleration: stopping on the target in one update isn't a real jerk)
    const float accLim = p_.cmdAccelDps2 > 0.0f ? p_.cmdAccelDps2 : 0.0f;
    const float cmdAccel = clampf((cmdRate_ - lastCmdRate) / dtc, accLim);

    // ---- 2. Measured roll rate: the mean gyro rate since the last update (the integrated angle's change)
    const float rateMeas = (roll_ - rollAtCtrl_) / dtc;
    rollAtCtrl_ = roll_;

    // Speed schedule: kv = steady roll rate per degree of tab now; a = 1/tau, how fast the roll rate
    // follows the tab (roll_params.h). Bench: qbar from the bench speed.
    const float v = p_.bench ? p_.benchSpeedMps : (speedMps > p_.speedFloorMps ? speedMps : p_.speedFloorMps);
    const float kv = p_.ratePerDegPerMps * v;
    const float q = p_.bench ? 0.5f * 1.2f * v * v : qbarPa;
    const bool haveDamping = p_.rollDampBP > 0.0f && isfinite(q) && q > 0.0f;
    const float aRoll = haveDamping ? p_.rollDampBP * q / v : 0.0f;   // 1/s

    // ---- 3. Servo-delay prediction (Smith predictor): the tab commands sent in the last PREDICT_MS are
    // still on their way to the fins. Run them through the fitted roll response to get the roll angle and
    // rate at the moment the command computed now takes effect, and control that instead of the present.
    rollPred_ = roll_;
    ratePred_ = rateMeas;
    int nPred = (p_.predictMs > 0.0f && haveDamping) ? (int)lroundf(p_.predictMs * 1000.0f / (float)p_.periodUs) : 0;
    if (nPred > kHist) nPred = kHist;
    if (nPred > 0) {
        const float decay = expf(-aRoll * dtc);
        for (int j = nPred - 1; j >= 0; j--) {          // oldest command first
            const float tab = hist_[(histHead_ - 1 - j + 2 * kHist) % kHist];
            const float pSteady = kv * (tab - p_.trimDeg);
            const float pNext = pSteady + (ratePred_ - pSteady) * decay;
            rollPred_ += 0.5f * (ratePred_ + pNext) * dtc;
            ratePred_ = pNext;
        }
    }

    // ---- 4. Angle error -> wanted roll rate (with the command's rate and acceleration fed forward)
    const float e = wrap180(cmd_ - rollPred_);
    rateCmd_ = clampf(cmdRate + p_.rateTauS * cmdAccel + p_.kp * e, p_.rateMaxDps);

    // ---- 5. Roll-rate feedback: the roll rate follows the tab with tau = V/(B_P*qbar); the gain
    // G = tau/RATE_TAU_S - 1 speeds that up to RATE_TAU_S.
    rateGain_ = 0.0f;
    if (p_.rateTauS > 0.0f && haveDamping) {
        rateGain_ = 1.0f / (aRoll * p_.rateTauS) - 1.0f;
        if (rateGain_ < 0.0f) rateGain_ = 0.0f;
        if (rateGain_ > p_.rateGainMax) rateGain_ = p_.rateGainMax;
    }

    // ---- 6. Wanted rate -> tab angle (inverse of the fitted roll response). The integral is kept in tab
    // degrees: a fin-cant-like bias needs the same tab angle at every speed.
    const float rateTerm = (rateCmd_ + rateGain_ * (rateCmd_ - ratePred_)) / kv;
    const float dUnclamped = rateTerm + p_.trimDeg + integ_;
    const float dI = p_.ki * e * dtc / kv;
    if (fabsf(dUnclamped) <= p_.defMaxDeg || dI * dUnclamped < 0.0f)   // anti-windup: not further into the limit
        integ_ = clampf(integ_ + dI, p_.iMaxDeg);

    deflection_ = clampf(rateTerm + p_.trimDeg + integ_, p_.defMaxDeg);
    hist_[histHead_] = deflection_;                     // remember it for the next prediction
    histHead_ = (histHead_ + 1) % kHist;
    return deflection_;
}

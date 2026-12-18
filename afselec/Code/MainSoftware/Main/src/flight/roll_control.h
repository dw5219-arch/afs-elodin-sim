/**
 * roll_control.h - Roll hold on the fin tabs: keeps the rocket at roll 0 (its orientation on the
 * pad), optionally following a roll program (e.g. 0 -> 90 -> 0 deg).
 *
 * Roll angle: the bias-corrected roll gyro integrated from launch (0 = how the rocket stood on the
 * pad; it can't turn on the rail). Every update() call integrates it, so call it on every IMU sample.
 * It is computed here, not taken from the EKF: the caller passes (raw gyro - EKF gyro bias) along
 * the rocket axis, and the EKF's own attitude (rocketAngles().roll) is not used.
 *
 * Control law, every 1/ROLL_CTRL_HZ s while active (settings in config.h, "Roll control"):
 *     roll_cmd moves toward the target at <= CMD_SLEW_DPS, speeding up / braking at <= CMD_ACCEL_DPS2
 *     p     = (roll - roll at the last update) / dt          measured roll rate (mean gyro rate)
 *     roll', p' = roll and p predicted PREDICT_MS ahead     (the tab commands still in the servo
 *                 path, run through the fitted roll response: dp/dt = a*(kv*(tab - TRIM) - p),
 *                 a = B_P*qbar/V)
 *     e     = wrap(roll_cmd - roll')                         shortest way, -180..180 deg
 *     p_cmd = d(roll_cmd)/dt + RATE_TAU_S*d2(roll_cmd)/dt2 + KP*e    wanted roll rate, deg/s
 *     kv    = RATE_PER_DEG_PER_MPS * V                       roll rate per degree of tab now
 *     tau   = V / (B_P * qbar)                               how fast the roll rate follows the tab
 *     G     = tau/RATE_TAU_S - 1, within 0..RATE_GAIN_MAX     roll-rate feedback gain
 *     I    += KI*e*dt / kv                                   integral, in tab degrees
 *     tab   = (p_cmd + G*(p_cmd - p'))/kv + TRIM_DEG + I     deg, same on every tab
 * Why: a held tab angle gives a steady roll rate of RATE_PER_DEG_PER_MPS * V per degree
 * (roll_params.h, from the roll test), so p_cmd/kv alone asks for the right rate, and the 1/V
 * factor keeps that right at any speed. But the roll rate only gets there with the time constant
 * tau, which the roll test measured too (B_P): ~0.25 s at burnout, ~1 s near apogee, plus the
 * ~40 ms servo delay. The rate feedback speeds that up to RATE_TAU_S at every speed, so the angle
 * loop (KP) sees the same fast, well-damped roll rate response throughout the flight. The
 * prediction takes the servo delay out of the loop: it controls the roll as it will be when this
 * command reaches the fins, from the commands already on their way. The command shaping asks only
 * for moves the tabs can fly (smooth speed-up and braking), and feeds the command's rate and
 * acceleration forward, so programmed moves are followed rather than chased. The integral (in tab
 * degrees, like the trim, so it stays right as the speed changes) removes what the trim misses
 * (fin cant, the motor's spin).
 *
 * Active: from ROLL_CTRL_START_MS after launch (or from burnout if !ROLL_CTRL_IN_BOOST) while the
 * dynamic pressure is at least ROLL_CTRL_QBAR_MIN_PA; tabs centered otherwise. Done (centered for
 * good) at apogee; aborted (centered for good) if |roll rate| stays above ROLL_CTRL_ABORT_DPS or the
 * roll error above ROLL_CTRL_ABORT_ERR_DEG for ROLL_CTRL_ABORT_HOLD_MS.
 *
 * Plain C++ with no Pico SDK dependency (also built into the PC sim and the MATLAB 6DOF check).
 */
#pragma once

#include <stdint.h>
#include "flight_state.h"

class RollControl {
public:
    enum class Status : uint8_t {
        Waiting = 0,   // not controlling now (pad, before the start, low qbar): tabs centered
        Active  = 1,
        Done    = 2,   // apogee reached: tabs centered for the rest of the flight
        Aborted = 3,   // roll rate limit hit: tabs centered for the rest of the flight
    };

    /** Everything tunable; defaults() takes them from config.h and roll_params.h. */
    struct Params {
        float ratePerDegPerMps;   // steady roll rate per deg of tab per m/s (signed: sets the direction)
        float trimDeg;            // tab angle that cancels the built-in roll
        float rollDampBP;         // roll damping B_P (roll_params.h), m^2/kg: tau = V/(B_P*qbar); 0 = no rate feedback
        float kp, ki;             // 1/s, 1/s^2
        float rateTauS;           // roll-rate response wanted from the rate feedback, s (0 = no rate feedback)
        float rateGainMax;        // limit of the rate feedback gain G
        float iMaxDeg;            // limit of the integral term, deg of tab
        float rateMaxDps;         // limit of the wanted roll rate, deg/s
        float cmdSlewDps;         // roll command slew limit, deg/s
        float cmdAccelDps2;       // roll command acceleration limit, deg/s^2 (0 = jump to the slew rate)
        float predictMs;          // servo delay to predict across, ms (0 = no prediction)
        float defMaxDeg;          // tab angle limit, deg
        float speedFloorMps;      // lowest speed used in the 1/V schedule
        float qbarMinPa;          // below this the tabs are centered
        uint32_t startMs;         // after launch
        bool inBoost;             // false: only after burnout
        float abortDps;           // |roll rate| limit ...
        float abortErrDeg;        // ... or |roll error| limit while controlling ...
        uint32_t abortHoldMs;     // ... held this long: tabs centered for good
        uint32_t periodUs;        // control update period
        bool bench;               // bench mode: speed = benchSpeedMps, qbar check skipped
        float benchSpeedMps;
        bool program;             // follow the roll program (else hold 0)
        static Params defaults();
    };

    RollControl() : p_(Params::defaults()) {}
    explicit RollControl(const Params& p) : p_(p) {}

    /**
     * @param tUs         now
     * @param state       current flight state
     * @param rollRateDps roll rate about the rocket's nose axis, deg/s (bias-corrected)
     * @param speedMps    EKF speed, m/s
     * @param qbarPa      dynamic pressure, Pa (NaN = unknown: treated as too low)
     * @return tab deflection to command, deg from the servo's center (0 = centered)
     */
    float update(uint64_t tUs, FlightState state, float rollRateDps, float speedMps, float qbarPa);

    Status status() const { return status_; }
    float deflection() const { return deflection_; }
    float rollDeg() const { return roll_; }          // integrated roll angle since launch, deg (not wrapped)
    float rollCmdDeg() const { return cmd_; }        // current (slewed) roll command, deg
    float rateCmdDps() const { return rateCmd_; }    // wanted roll rate, deg/s
    float rateGain() const { return rateGain_; }      // roll-rate feedback gain G now
    float rollPredDeg() const { return rollPred_; }   // roll angle predicted one servo delay ahead, deg
    const Params& params() const { return p_; }

    /** Roll program table (ROLL_PROGRAM_T_MS / _DEG) at a time after launch, deg (used if params().program). */
    static float programTarget(uint32_t msSinceLaunch);

private:
    float center(Status s);

    Params p_;
    Status status_ = Status::Waiting;
    bool launched_ = false, haveLast_ = false, wasActive_ = false;
    uint64_t launchUs_ = 0, lastUs_ = 0, lastCtrlUs_ = 0, overSinceUs_ = 0;
    bool over_ = false;
    float roll_ = 0.0f, cmd_ = 0.0f, integ_ = 0.0f, rateCmd_ = 0.0f, deflection_ = 0.0f;
    float rollAtCtrl_ = 0.0f, rateGain_ = 0.0f;   // roll angle at the last control update; feedback gain
    float cmdRate_ = 0.0f;                         // the roll command's own rate, deg/s
    float rollPred_ = 0.0f, ratePred_ = 0.0f;      // predicted roll angle / rate one servo delay ahead
    static constexpr int kHist = 16;               // tab commands remembered for the prediction (160 ms)
    float hist_[kHist] = {};                       // recent tab commands (deg), hist_[histHead_-1] = newest
    int histHead_ = 0;
};

const char* rollControlStatusName(RollControl::Status s);

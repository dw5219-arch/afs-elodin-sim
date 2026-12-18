/**
 * afs_fw_mex.cpp - The flight computer's own flight-state, roll-test and roll-control code, callable
 * from MATLAB, so the 6DOF sim (afs_sim_roll_flight.m) flies the real firmware logic.
 *
 * Built by afs_build_fw_mex.m from Code/MainSoftware/Main/src (flight_state.cpp, roll_test.cpp,
 * roll_control.cpp) with the firmware's config.h and roll_params.h.
 *
 *   afs_fw_mex('reset')            new flight; roll control params from config.h / roll_params.h
 *   afs_fw_mex('reset', p)         same, with fields of struct p overriding RollControl::Params
 *   d = afs_fw_mex('defaults')     RollControl::Params::defaults() and servo constants, as a struct
 *   y = afs_fw_mex('step', mode, u)
 *       mode: 0 = tabs centered, 1 = roll test, 2 = roll control   (as ROLL_TEST_ENABLE / ROLL_CTRL_ENABLE)
 *       u   = [tUs accelG axialG gyroDps altM vertSpeed speedMps qbarPa rollRateDps]
 *       y   = [tabDeg flightState rollTestStatus doublet ctrlStatus rollDeg rollCmdDeg rateCmdDps
 *              testAmpDeg stateSinceUs]
 * One 'step' = one IMU sample through the nav loop's order: flight.update(), then the tab logic.
 */
#include "mex.h"
#include <string.h>
#include <math.h>

#include "config.h"
#include "flight_state.h"
#include "roll_test.h"
#include "roll_control.h"

static FlightStateMachine* s_flight = nullptr;
static RollTest* s_test = nullptr;
static RollControl* s_ctrl = nullptr;

static void cleanup()
{
    delete s_flight; delete s_test; delete s_ctrl;
    s_flight = nullptr; s_test = nullptr; s_ctrl = nullptr;
}

// Params fields, by name (float, uint32 or bool, all set from a MATLAB double)
#define PARAM_FIELDS(X) \
    X(ratePerDegPerMps, float) X(trimDeg, float) X(rollDampBP, float) X(kp, float) X(ki, float)     X(rateTauS, float) X(rateGainMax, float) X(iMaxDeg, float) \
    X(rateMaxDps, float) X(cmdSlewDps, float) X(cmdAccelDps2, float) X(predictMs, float) X(defMaxDeg, float) X(speedFloorMps, float) \
    X(qbarMinPa, float) X(startMs, uint32_t) X(inBoost, bool) X(abortDps, float) X(abortErrDeg, float) \
    X(abortHoldMs, uint32_t) \
    X(periodUs, uint32_t) X(bench, bool) X(benchSpeedMps, float) X(program, bool)

static void reset(const mxArray* over)
{
    cleanup();
    RollControl::Params p = RollControl::Params::defaults();
    if (over) {
        if (!mxIsStruct(over)) mexErrMsgTxt("afs_fw_mex('reset', p): p must be a struct");
        const int n = mxGetNumberOfFields(over);
        for (int i = 0; i < n; i++) {
            const char* name = mxGetFieldNameByNumber(over, i);
            const mxArray* f = mxGetFieldByNumber(over, 0, i);
            if (!f || mxGetNumberOfElements(f) != 1) mexErrMsgIdAndTxt("afs:fw", "param %s must be a scalar", name);
            const double v = mxGetScalar(f);
            bool known = false;
#define SET(field, type) if (!strcmp(name, #field)) { p.field = (type)v; known = true; }
            PARAM_FIELDS(SET)
#undef SET
            if (!known) mexErrMsgIdAndTxt("afs:fw", "unknown RollControl param '%s'", name);
        }
    }
    s_flight = new FlightStateMachine();
    s_test = new RollTest();
    s_ctrl = new RollControl(p);
}

static mxArray* defaults()
{
    const RollControl::Params p = RollControl::Params::defaults();
#define NAME(field, type) #field,
    const char* names[] = {PARAM_FIELDS(NAME) "servoUsPerDeg", "servoCenterUs", "servoMinUs", "servoMaxUs",
                           "servoPwmHz", "rollFitMeasured", "rollTestMinDeg", "rollTestMaxDeg"};
#undef NAME
    const int n = sizeof(names) / sizeof(names[0]);
    mxArray* s = mxCreateStructMatrix(1, 1, n, names);
    int i = 0;
#define PUT(field, type) mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar((double)p.field));
    PARAM_FIELDS(PUT)
#undef PUT
    const int tab = ROLL_TEST_SERVOS[0];
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(SERVO_US_PER_DEG));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(SERVO_CENTER_US[tab]));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(servoMinUs(tab)));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(servoMaxUs(tab)));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(SERVO_PWM_HZ));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(ROLL_FIT_MEASURED ? 1.0 : 0.0));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(ROLL_TEST_MIN_DEG));
    mxSetFieldByNumber(s, 0, i++, mxCreateDoubleScalar(ROLL_TEST_MAX_DEG));
    return s;
}

void mexFunction(int nlhs, mxArray* plhs[], int nrhs, const mxArray* prhs[])
{
    mexAtExit(cleanup);
    if (nrhs < 1 || !mxIsChar(prhs[0])) mexErrMsgTxt("usage: afs_fw_mex('reset'|'defaults'|'step', ...)");
    char cmd[16];
    mxGetString(prhs[0], cmd, sizeof cmd);

    if (!strcmp(cmd, "reset")) { reset(nrhs > 1 ? prhs[1] : nullptr); return; }
    if (!strcmp(cmd, "defaults")) { plhs[0] = defaults(); return; }
    if (strcmp(cmd, "step")) mexErrMsgIdAndTxt("afs:fw", "unknown command '%s'", cmd);

    if (!s_flight) reset(nullptr);
    if (nrhs < 3 || mxGetNumberOfElements(prhs[2]) != 9) mexErrMsgTxt("afs_fw_mex('step', mode, u): u needs 9 elements");
    const int mode = (int)mxGetScalar(prhs[1]);
    const double* u = mxGetPr(prhs[2]);
    const uint64_t tUs = (uint64_t)u[0];

    FlightInputs in;
    in.accelG = (float)u[1]; in.axialG = (float)u[2]; in.gyroDps = (float)u[3];
    in.altM = (float)u[4]; in.vertSpeed = (float)u[5];
    const float speed = (float)u[6], qbar = (float)u[7], rate = (float)u[8];

    s_flight->update(tUs, in);
    float tab = 0.0f;
    if (mode == 1) tab = s_test->update(tUs, s_flight->state(), s_flight->stateSinceUs(), in.vertSpeed, speed, rate);
    if (mode == 2) tab = s_ctrl->update(tUs, s_flight->state(), rate, speed, qbar);

    plhs[0] = mxCreateDoubleMatrix(1, 10, mxREAL);
    double* y = mxGetPr(plhs[0]);
    y[0] = tab;
    y[1] = (double)s_flight->state();
    y[2] = (double)s_test->status();
    y[3] = (double)s_test->doublet();
    y[4] = (double)s_ctrl->status();
    y[5] = s_ctrl->rollDeg();
    y[6] = s_ctrl->rollCmdDeg();
    y[7] = s_ctrl->rateCmdDps();
    y[8] = s_test->amplitude();
    y[9] = (double)s_flight->stateSinceUs();
}

/**
 * roll_params.h - The rocket's measured roll response, used by the roll test and the roll controller.
 *
 * WRITTEN BY the CSV Viewer's roll / fin-tab fit (Tools > Roll / tab fit; same method as
 * AFS_Matlab/FinTabSim/afs_fit_roll_test.m). Rebuild the firmware after updating it.
 *
 * Model (all four tabs at the same angle tab_deg; roll rate p in deg/s about the nose axis):
 *     roll_accel = B_DELTA*qbar*tab_deg - B_P*(qbar/V)*p + B_0*qbar        [deg/s^2]
 * so at a held tab angle the roll rate settles at
 *     p = RATE_PER_DEG_PER_MPS * V * (tab_deg - TRIM_DEG)
 */
#pragma once

// true: fitted from a flight log (the tab direction is known from the sign of B_DELTA)
constexpr bool        ROLL_FIT_MEASURED = true;
constexpr const char* ROLL_FIT_SOURCE   = "AFS Flight 2(Dec 5th).csv, fitted 2026-12-06 22:45";

constexpr float ROLL_FIT_B_DELTA  = 0.205976f;   // (deg/s^2) per (deg of tab * Pa)
constexpr float ROLL_FIT_B_P      = 0.0788939f;   // m^2/kg, roll damping: (1/s) per (Pa / (m/s))
constexpr float ROLL_FIT_B_0      = 0.00128188f;   // (deg/s^2) per Pa, built-in roll (fin cant)

// Derived (what the controller and the roll test use)
constexpr float ROLL_FIT_RATE_PER_DEG_PER_MPS = 2.6108f;   // = B_DELTA/B_P: steady roll rate, (deg/s) per deg of tab per m/s
constexpr float ROLL_FIT_TRIM_DEG             = -0.00622343f;   // = -B_0/B_DELTA: tab angle that cancels the built-in roll

// Fit quality (informational)
constexpr float ROLL_FIT_SERVO_DELAY_MS = 42.0f;   // best-fit delay from commanded to effective tab angle (+ 0 ms lag)
constexpr float ROLL_FIT_R2             = 0.980049f;   // share of the roll rate the model explains
constexpr int   ROLL_FIT_DOUBLETS       = 5;      // doublets used
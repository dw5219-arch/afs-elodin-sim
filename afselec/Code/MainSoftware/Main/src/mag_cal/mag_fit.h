/**
 * mag_fit.h - Least-squares magnetometer calibration fit (hard iron + per-axis soft iron).
 *
 * Uses every sample collected while the rocket was turned, not just the per-axis extremes, so it
 * stays accurate when some orientations were only partly covered (the min/max method doesn't).
 *
 *   Ellipsoid (axis-aligned):  a x^2 + b y^2 + c z^2 + d x + e y + f z = 1
 *       -> center (hard iron) and a radius per axis (soft-iron scale). Needs every axis to have
 *          pointed close to both ways along the field.
 *   Sphere:                    x^2 + y^2 + z^2 + D x + E y + F z + G = 0
 *       -> center and one radius (scale 1). More robust with less coverage; used when the
 *          ellipsoid isn't trustworthy.
 *
 * Quality, reported and checked:
 *   coverage  share of 26 directions (cube faces, edges, corners) the corrected field came within
 *             30 deg of, and per axis how close it came to +-axis
 *   spread    1-sigma and max deviation of the corrected field strength, % of its mean (a perfect
 *             calibration gives a constant strength in every orientation)
 *
 * Outliers (a magnet, steel or current near the sensor for part of the run) are rejected and the
 * fit repeated; more than maxRejectPct of them fails the calibration.
 *
 * Plain C++ with no Pico SDK dependency (tested on the PC).
 */
#pragma once

#include <stdint.h>

struct MagFitLimits {
    float minAxisCos = 0.90f;      // ellipsoid: every +-axis reached within acos(0.90) = 26 deg
    float minCoveragePct = 50.0f;  // sphere: at least this share of the 26 directions
    float maxSpreadPct = 5.0f;     // corrected strength 1-sigma, % of mean
    float minScale = 0.75f, maxScale = 1.33f;   // ellipsoid soft-iron scales allowed
    float minStrength = 0.15f, maxStrength = 1.0f;   // gauss: Earth-like field
    float rejectSigma = 3.0f;      // outliers: corrected strength beyond this x the robust spread (MAD) ...
    float rejectMinPct = 6.0f;     // ... but never closer than this % of the strength
    float maxRejectPct = 30.0f;    // fail if more than this % of the samples are outliers
};

struct MagFitResult {
    bool ok = false;
    bool ellipsoid = false;        // true: per-axis scales; false: sphere (scales 1)
    const char* why = "";          // reason when !ok
    float hard[3] = {0, 0, 0};     // gauss
    float soft[3] = {1, 1, 1};
    float strength = 0;            // mean corrected field strength, gauss
    float coveragePct = 0;         // of the 26 directions
    float axisCos[6] = {0, 0, 0, 0, 0, 0};   // closest approach to +x -x +y -y +z -z (cosine)
    float spreadPct = 0, maxDevPct = 0;   // over the samples kept
    int   n = 0;                   // samples kept (after outlier rejection)
    int   total = 0;               // samples given
    bool  fitted = false;          // hard/soft/strength/spread are valid (even if !ok)
};

/**
 * pts: n samples (gauss, sensor axes, bridge offset already removed). Fits, rejects outliers
 * (samples whose corrected strength is far off: a passing disturbance) and refits. The kept
 * samples are moved to the front of pts (the array is reordered).
 */
MagFitResult magFit(float (*pts)[3], int n, const MagFitLimits& lim = MagFitLimits());

/** One fit without outlier rejection; leaves pts untouched (for live feedback while collecting). */
MagFitResult magFitPreview(const float (*pts)[3], int n, const MagFitLimits& lim = MagFitLimits());

/** Coverage only (for live feedback while collecting): % of the 26 directions around `center`. */
float magCoverage(const float (*pts)[3], int n, const float center[3]);

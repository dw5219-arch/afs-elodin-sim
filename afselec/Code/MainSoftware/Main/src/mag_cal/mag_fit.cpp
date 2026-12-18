/**
 * mag_fit.cpp - Least-squares magnetometer calibration fit (see mag_fit.h).
 */
#include "mag_fit.h"

#include <math.h>
#include <algorithm>
#include <vector>

/** Solves A x = b (n x n, row-major, n <= 6) by Gaussian elimination with partial pivoting. */
static bool solve(double* A, double* b, double* x, int n)
{
    for (int c = 0; c < n; c++) {
        int p = c;
        for (int r = c + 1; r < n; r++)
            if (fabs(A[r * n + c]) > fabs(A[p * n + c])) p = r;
        if (fabs(A[p * n + c]) < 1e-15) return false;
        if (p != c) {
            for (int k = 0; k < n; k++) { double t = A[c * n + k]; A[c * n + k] = A[p * n + k]; A[p * n + k] = t; }
            double t = b[c]; b[c] = b[p]; b[p] = t;
        }
        for (int r = c + 1; r < n; r++) {
            const double f = A[r * n + c] / A[c * n + c];
            for (int k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
            b[r] -= f * b[c];
        }
    }
    for (int r = n - 1; r >= 0; r--) {
        double s = b[r];
        for (int k = r + 1; k < n; k++) s -= A[r * n + k] * x[k];
        x[r] = s / A[r * n + r];
    }
    return true;
}

/** Least squares: rows phi (m values each), target t: accumulates and solves the normal equations. */
template <int M, typename RowFn>
static bool leastSquares(int n, RowFn row, double* sol)
{
    double A[M * M] = {}, b[M] = {};
    for (int i = 0; i < n; i++) {
        double phi[M], t;
        row(i, phi, t);
        for (int r = 0; r < M; r++) {
            b[r] += phi[r] * t;
            for (int c = 0; c < M; c++) A[r * M + c] += phi[r] * phi[c];
        }
    }
    return solve(A, b, sol, M);
}

// The 26 test directions: every (i, j, k) in {-1, 0, 1}^3 except 0, normalized
static void directions(float d[26][3])
{
    int n = 0;
    for (int i = -1; i <= 1; i++)
        for (int j = -1; j <= 1; j++)
            for (int k = -1; k <= 1; k++) {
                if (!i && !j && !k) continue;
                const float s = 1.0f / sqrtf((float)(i * i + j * j + k * k));
                d[n][0] = i * s; d[n][1] = j * s; d[n][2] = k * s;
                n++;
            }
}

/** Coverage of corrected unit directions u = normalize((p - center) * scale). */
static float coverage(const float (*pts)[3], int n, const float center[3], const float scale[3], float axisCos[6])
{
    float dirs[26][3];
    directions(dirs);
    float best[26];
    for (int k = 0; k < 26; k++) best[k] = -1.0f;
    float ax[6] = {-1, -1, -1, -1, -1, -1};
    for (int i = 0; i < n; i++) {
        float u[3];
        for (int a = 0; a < 3; a++) u[a] = (pts[i][a] - center[a]) * scale[a];
        const float len = sqrtf(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
        if (len <= 0.0f) continue;
        for (int a = 0; a < 3; a++) u[a] /= len;
        for (int k = 0; k < 26; k++) {
            const float c = u[0] * dirs[k][0] + u[1] * dirs[k][1] + u[2] * dirs[k][2];
            if (c > best[k]) best[k] = c;
        }
        for (int a = 0; a < 3; a++) {
            if (u[a] > ax[2 * a]) ax[2 * a] = u[a];
            if (-u[a] > ax[2 * a + 1]) ax[2 * a + 1] = -u[a];
        }
    }
    int reached = 0;
    for (int k = 0; k < 26; k++) if (best[k] >= 0.866f) reached++;   // within 30 deg
    if (axisCos) for (int a = 0; a < 6; a++) axisCos[a] = ax[a];
    return 100.0f * reached / 26.0f;
}

float magCoverage(const float (*pts)[3], int n, const float center[3])
{
    const float one[3] = {1, 1, 1};
    return coverage(pts, n, center, one, nullptr);
}

/** Mean corrected strength and its spread (1-sigma and max deviation, % of the mean). */
static void spread(const float (*pts)[3], int n, const float hard[3], const float soft[3], float& mean, float& sdPct,
                   float& maxPct)
{
    double s = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        double r2 = 0;
        for (int a = 0; a < 3; a++) { const double v = (pts[i][a] - hard[a]) * soft[a]; r2 += v * v; }
        const double r = sqrt(r2);
        s += r; s2 += r * r;
    }
    mean = (float)(s / n);
    const double var = s2 / n - (s / n) * (s / n);
    sdPct = (float)(100.0 * sqrt(var > 0 ? var : 0) / (s / n));
    double mx = 0;
    for (int i = 0; i < n; i++) {
        double r2 = 0;
        for (int a = 0; a < 3; a++) { const double v = (pts[i][a] - hard[a]) * soft[a]; r2 += v * v; }
        const double d = fabs(sqrt(r2) - s / n);
        if (d > mx) mx = d;
    }
    maxPct = (float)(100.0 * mx / (s / n));
}

/** One fit of all n points (no outlier rejection). */
static MagFitResult fitOnce(const float (*pts)[3], int n, const MagFitLimits& lim)
{
    MagFitResult res;
    res.n = n;
    res.total = n;
    if (n < 50) { res.why = "too few samples"; return res; }

    // ---- Sphere fit: x^2+y^2+z^2 + D x + E y + F z + G = 0 ----
    double q[4];
    const bool sphereOk = leastSquares<4>(n, [&](int i, double* phi, double& t) {
        const double x = pts[i][0], y = pts[i][1], z = pts[i][2];
        phi[0] = x; phi[1] = y; phi[2] = z; phi[3] = 1.0;
        t = -(x * x + y * y + z * z);
    }, q);
    float sphC[3] = {0, 0, 0}, sphR = 0;
    if (sphereOk) {
        for (int a = 0; a < 3; a++) sphC[a] = (float)(-q[a] / 2.0);
        const double r2 = (double)sphC[0] * sphC[0] + (double)sphC[1] * sphC[1] + (double)sphC[2] * sphC[2] - q[3];
        sphR = r2 > 0 ? (float)sqrt(r2) : 0.0f;
    }

    // ---- Ellipsoid fit (axis-aligned): a x^2 + b y^2 + c z^2 + d x + e y + f z = 1 ----
    double p[6];
    bool ellOk = leastSquares<6>(n, [&](int i, double* phi, double& t) {
        const double x = pts[i][0], y = pts[i][1], z = pts[i][2];
        phi[0] = x * x; phi[1] = y * y; phi[2] = z * z; phi[3] = x; phi[4] = y; phi[5] = z;
        t = 1.0;
    }, p);
    float ellC[3] = {0, 0, 0}, ellS[3] = {1, 1, 1};
    // a, b, c must share a sign. They are all negative when the zero-field point lies outside the
    // ellipsoid (hard iron larger than Earth's field, common next to servo magnets): the same
    // ellipsoid, written with the opposite sign. Center and radii come out the same either way.
    if (ellOk) ellOk = (p[0] > 0 && p[1] > 0 && p[2] > 0) || (p[0] < 0 && p[1] < 0 && p[2] < 0);
    double g = 1.0;
    if (ellOk) {
        for (int a = 0; a < 3; a++) {
            ellC[a] = (float)(-p[3 + a] / (2.0 * p[a]));
            g += p[3 + a] * p[3 + a] / (4.0 * p[a]);
        }
        for (int a = 0; a < 3; a++) if (!(g / p[a] > 0)) ellOk = false;   // radius^2 > 0
    }
    if (ellOk) {
        double r[3], rm = 0;
        for (int a = 0; a < 3; a++) { r[a] = sqrt(g / p[a]); rm += r[a] / 3.0; }
        for (int a = 0; a < 3; a++) ellS[a] = (float)(rm / r[a]);
        for (int a = 0; a < 3; a++)
            if (!(ellS[a] >= lim.minScale && ellS[a] <= lim.maxScale) || !isfinite(ellS[a])) ellOk = false;
    }

    // ---- Choose: the ellipsoid only if every axis was covered both ways ----
    const float one[3] = {1, 1, 1};
    float axisCos[6];
    if (ellOk) {
        coverage(pts, n, ellC, ellS, axisCos);
        for (int a = 0; a < 6; a++) if (axisCos[a] < lim.minAxisCos) ellOk = false;
    }
    if (ellOk) {
        res.ellipsoid = true;
        for (int a = 0; a < 3; a++) { res.hard[a] = ellC[a]; res.soft[a] = ellS[a]; }
    } else if (sphereOk && sphR > 0) {
        res.ellipsoid = false;
        for (int a = 0; a < 3; a++) { res.hard[a] = sphC[a]; res.soft[a] = 1.0f; }
    } else {
        res.why = "fit failed (not enough turning?)";
        return res;
    }

    res.coveragePct = coverage(pts, n, res.hard, res.ellipsoid ? res.soft : one, res.axisCos);
    spread(pts, n, res.hard, res.soft, res.strength, res.spreadPct, res.maxDevPct);
    res.fitted = true;

    if (res.coveragePct < lim.minCoveragePct) { res.why = "not enough turning (coverage too low)"; return res; }
    if (!(res.strength >= lim.minStrength && res.strength <= lim.maxStrength)) { res.why = "field strength not Earth-like"; return res; }
    if (res.spreadPct > lim.maxSpreadPct) { res.why = "corrected strength varies too much (disturbed field?)"; return res; }
    res.ok = true;
    return res;
}

MagFitResult magFitPreview(const float (*pts)[3], int n, const MagFitLimits& lim)
{
    return fitOnce(pts, n, lim);
}

MagFitResult magFit(float (*pts)[3], int n, const MagFitLimits& lim)
{
    const int total = n;
    MagFitResult r = fitOnce(pts, n, lim);
    // Outlier rejection: a nearby magnet, steel or current for part of the run gives samples whose
    // corrected strength is far off. Drop those (beyond rejectSigma x the spread, never closer than
    // rejectMinPct, so a mild unmodeled distortion isn't cut) and refit, a few times.
    std::vector<float> dev(n);
    for (int iter = 0; iter < 8 && r.fitted; iter++) {
        // Robust spread: median absolute deviation of the corrected strength (outliers barely move
        // it, unlike the standard deviation), x1.4826 = sigma for normal noise
        for (int i = 0; i < n; i++) {
            double r2 = 0;
            for (int a = 0; a < 3; a++) { const double v = (pts[i][a] - r.hard[a]) * r.soft[a]; r2 += v * v; }
            dev[i] = fabsf((float)sqrt(r2) - r.strength);
        }
        std::nth_element(dev.begin(), dev.begin() + n / 2, dev.begin() + n);
        const float sigma = 1.4826f * dev[n / 2];
        const float thr = fmaxf(lim.rejectSigma * sigma, lim.rejectMinPct * 0.01f * r.strength);
        int kept = 0;
        for (int i = 0; i < n; i++) {
            double r2 = 0;
            for (int a = 0; a < 3; a++) { const double v = (pts[i][a] - r.hard[a]) * r.soft[a]; r2 += v * v; }
            if (fabs(sqrt(r2) - r.strength) <= thr) {
                for (int a = 0; a < 3; a++) pts[kept][a] = pts[i][a];
                kept++;
            }
        }
        if (kept == n) break;   // nothing left to reject
        if (kept < total * (1.0f - lim.maxRejectPct * 0.01f)) {
            r.ok = false;
            r.why = "field disturbed too often (too many outliers)";
            r.n = kept;
            r.total = total;
            return r;
        }
        n = kept;
        r = fitOnce(pts, n, lim);
    }
    r.total = total;
    return r;
}

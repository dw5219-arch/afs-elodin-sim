function R = afs_fit_roll_test(csvFile, opts)
%AFS_FIT_ROLL_TEST Fit the rocket's roll response from a roll-test flight and write roll_params.h.
%   R = AFS_FIT_ROLL_TEST(csvFile) reads a flight computer log (flights/nav_NNN.csv) flown with
%   ROLL_TEST_ENABLE, fits
%
%       roll_accel = bDelta*qbar*tab - bP*(qbar/V)*p + b0*qbar          (deg/s^2, deg, deg/s, Pa, m/s)
%
%   to the roll-test rows, prints the result, plots the checks, and writes the firmware's
%   roll_params.h (Code/MainSoftware/Main/roll_params.h). Rebuild the firmware and the roll
%   controller uses the new values.
%
%   R = AFS_FIT_ROLL_TEST(csvFile, opts) with any of these fields:
%     header     path of roll_params.h to write ('' = don't write). Default: the firmware's.
%     plot       true (default): figure with the fit checks
%     truth      struct with bDelta, bP, b0 (e.g. S.truth from afs_sim_roll_flight): printed alongside
%     delaysMs   servo delays tried (default 0:2:80)
%     lagsMs     servo first-order lags tried (default [0 10 20 30 40])
%
%   How it fits (all on the roll_test == 1 rows, resampled to 300 Hz):
%   1. Equation error: roll_accel from a Savitzky-Golay derivative of roll_rate_dps (33 ms), the
%      tab command delayed and lagged (best of delaysMs x lagsMs), linear least squares.
%   2. Output error (final values): starting from 1, the three constants that make a simulation of
%      the roll rate best match the measured roll rate. No differentiation, so gyro noise doesn't
%      bias it.
%   3. Checks: per-doublet tab effectiveness vs qbar (should be a straight line through 0), and the
%      steady roll rate in each tab step / (V * tab) (should equal bDelta/bP).
%
%   R.ratePerDegPerMps = bDelta/bP is what the controller uses: the steady roll rate per degree of
%   tab per m/s. R.sim has the sim values this implies (afs_roll_fit_to_sim); afs_params reads
%   them from roll_params.h automatically.
if nargin < 2, opts = struct(); end
here = fileparts(mfilename('fullpath'));
o = struct('header', fullfile(here, '..', '..', 'Code', 'MainSoftware', 'Main', 'roll_params.h'), ...
    'plot', true, 'truth', [], 'delaysMs', 0:2:80, 'lagsMs', [0 10 20 30 40], 'fs', 300, 'sgMs', 33, ...
    'minQbar', 50);
f = fieldnames(opts);
for k = 1:numel(f)
    if ~isfield(o, f{k}), error('unknown option ''%s''', f{k}); end
    o.(f{k}) = opts.(f{k});
end

%% Read and select the roll-test rows
T = readtable(csvFile, 'VariableNamingRule', 'preserve');
need = {'t_us', 'roll_rate_dps', 'speed_mps', 'qbar_pa', 'tab_deg', 'roll_test', 'doublet'};
miss = need(~ismember(need, T.Properties.VariableNames));
if ~isempty(miss), error('%s has no column(s): %s', csvFile, strjoin(miss, ', ')); end
t = double(T.t_us)*1e-6;
ok = [true; diff(t) > 0];
T = T(ok, :); t = t(ok);
use = T.roll_test == 1 & isfinite(T.roll_rate_dps) & isfinite(T.speed_mps) & isfinite(T.qbar_pa) & ...
      isfinite(T.tab_deg) & T.qbar_pa > o.minQbar & T.speed_mps > 5;
if nnz(use) < 50
    error('Only %d usable roll-test rows (roll_test == 1, qbar > %g Pa). Was ROLL_TEST_ENABLE on, and did the test run?', ...
        nnz(use), o.minQbar);
end

%% Resample each contiguous stretch to a uniform grid; derivative and matching smoothing
m  = max(1, round(o.sgMs*1e-3*o.fs/2));
c  = (-m:m)/sum((-m:m).^2)*o.fs;          % SG (quadratic) first-derivative coefficients
idx = find(use);
brk = [0; find(diff(t(idx)) > 0.05); numel(idx)];
G = struct('t', {}, 'p', {}, 'V', {}, 'q', {}, 'tab', {}, 'dbl', {}, 'alpha', {}, 'valid', {});
for s = 1:numel(brk) - 1
    k = idx(brk(s) + 1:brk(s + 1));
    if numel(k) < 4*m, continue; end
    tg = (t(k(1)):1/o.fs:t(k(end))).';
    g.t   = tg;
    g.p   = interp1(t(k), T.roll_rate_dps(k), tg);
    g.V   = interp1(t(k), T.speed_mps(k), tg);
    g.q   = interp1(t(k), T.qbar_pa(k), tg);
    g.tab = interp1(t(k), T.tab_deg(k), tg, 'previous');
    g.dbl = interp1(t(k), double(T.doublet(k)), tg, 'previous');
    g.alpha = conv(g.p, fliplr(c), 'same');
    g.valid = false(size(tg)); g.valid(m + 1:end - m) = true;
    G(end + 1) = g; %#ok<AGROW>
end
if isempty(G), error('Roll-test rows are too short to fit'); end
sm = @(x) movmean(x, 2*m + 1);

%% 1. Equation error, scanning the servo delay and lag
best = struct('rss', inf);
for d = o.delaysMs
    for lag = o.lagsMs
        [X, y] = regressors(G, d, lag, sm);
        b = X\y;
        rss = sum((y - X*b).^2);
        if rss < best.rss
            best = struct('rss', rss, 'b', b, 'delayMs', d, 'lagMs', lag, 'r2', 1 - rss/sum((y - mean(y)).^2));
        end
    end
end
bEE = best.b;

%% 2. Output error (final): simulate the roll rate, match the measured one
dEff = arrayfun(@(g) tab_eff(g, best.delayMs, best.lagMs), G, 'UniformOutput', false);
scale = abs(bEE) + [1e-3; 1e-3; 1e-3];
cost = @(z) oe_cost(G, dEff, z.*scale);
z = fminsearch(cost, bEE./scale, optimset('Display', 'off', 'MaxFunEvals', 3000, 'MaxIter', 3000, 'TolX', 1e-7, 'TolFun', 1e-9));
b = z.*scale;
[~, pSim] = oe_cost(G, dEff, b);
pAll = vertcat(G.p); pSimAll = vertcat(pSim{:});
r2oe = 1 - sum((pAll - pSimAll).^2)/sum((pAll - mean(pAll)).^2);

R.bDelta = b(1); R.bP = b(2); R.b0 = b(3);
R.ratePerDegPerMps = b(1)/b(2);
R.trimDeg = -b(3)/b(1);
R.delayMs = best.delayMs; R.lagMs = best.lagMs;
R.r2Accel = best.r2;          % equation error: share of roll acceleration explained
R.r2Rate = r2oe;              % output error: share of roll rate explained
R.equationError = struct('bDelta', bEE(1), 'bP', bEE(2), 'b0', bEE(3));
R.rollTimeConstantS = @(V, qbar) V./(b(2)*qbar);

%% 3. Checks: per doublet, and steady rate per step
D = zeros(0, 6);
for gi = 1:numel(G)
    g = G(gi); de = sm(dEff{gi}); ps = sm(g.p);
    for k = unique(g.dbl(g.valid)).'
        r = g.valid & g.dbl == k;
        if nnz(r) < 0.5*o.fs || numel(unique(g.tab(r))) < 2, continue; end
        Xd = [de(r), ps(r), ones(nnz(r), 1)];
        L = Xd\g.alpha(r);
        D(end + 1, :) = [k, L(1), mean(g.q(r)), mean(g.V(r)), L(2), max(abs(g.tab(r)))]; %#ok<AGROW>
    end
end
R.doublets = array2table(D, 'VariableNames', {'doublet', 'L_delta', 'qbar_pa', 'speed_mps', 'L_p', 'amp_deg'});
Kss = zeros(0, 2);
for gi = 1:numel(G)
    g = G(gi);
    e = [1; find(diff(g.tab) ~= 0) + 1; numel(g.tab) + 1];
    for s = 1:numel(e) - 1
        r = e(s):e(s + 1) - 1;
        if g.tab(r(1)) == 0 || numel(r) < 0.15*o.fs, continue; end
        tau = mean(g.V(r))/(R.bP*mean(g.q(r)));           % roll time constant during this step
        if numel(r)/o.fs < 3*tau + (R.delayMs + R.lagMs)*1e-3, continue; end   % never got near steady
        tail = r(round(0.6*numel(r)):end);
        Kss(end + 1, :) = [mean(g.V(tail)), mean(g.p(tail))/(mean(g.V(tail))*(g.tab(r(1)) - R.trimDeg))]; %#ok<AGROW>
    end
end
R.steadyRate = array2table(Kss, 'VariableNames', {'speed_mps', 'rate_per_deg_per_mps'});
R.nDoublets = height(R.doublets);

%% Back to the sim's physical parameters (afs_params reads them from roll_params.h)
P = afs_params([], '');                    % vehicle only, without the current roll_params.h
R.meanSpeed = mean(vertcat(G.V));
R.sim = afs_roll_fit_to_sim(P, R);
R.sim.finCantSumDeg = rad2deg(sum(R.sim.finCantRad));

%% Report
fprintf('\nRoll-test fit: %s\n', csvFile);
fprintf('  %d roll-test rows, %d doublets, speed %.0f..%.0f m/s, qbar %.0f..%.0f Pa\n', nnz(use), R.nDoublets, ...
    min(vertcat(G.V)), max(vertcat(G.V)), min(vertcat(G.q)), max(vertcat(G.q)));
fprintf('  servo: delay %d ms, lag %d ms (best fit)\n', R.delayMs, R.lagMs);
fprintf('  %-24s %12s %12s', '', 'fit', 'eq. error');
hasTruth = ~isempty(o.truth);
if hasTruth, fprintf(' %12s %8s', 'truth', 'error'); end
fprintf('\n');
row('bDelta (deg/s2/deg/Pa)', R.bDelta, bEE(1), 'bDelta');
row('bP (m^2/kg)', R.bP, bEE(2), 'bP');
row('b0 (deg/s2/Pa)', R.b0, bEE(3), 'b0');
row('rate/deg/(m/s)', R.ratePerDegPerMps, bEE(1)/bEE(2), 'ratePerDegPerMps');
row('trim (deg)', R.trimDeg, -bEE(3)/bEE(1), 'trimDeg');
fprintf('  model explains %.1f%% of the roll rate, %.1f%% of the roll acceleration\n', 100*R.r2Rate, 100*R.r2Accel);
if ~isempty(Kss)
    fprintf('  steady-rate check: rate/deg/(m/s) = %.3f (median of %d steps) vs %.3f from the fit\n', ...
        median(Kss(:, 2)), size(Kss, 1), R.ratePerDegPerMps);
end
fprintf('  => a held tab of 1 deg rolls the rocket at %.0f deg/s at 80 m/s, %.0f deg/s at 30 m/s\n', ...
    abs(R.ratePerDegPerMps)*80, abs(R.ratePerDegPerMps)*30);
dirs = {'negative', 'positive'};
fprintf('  => positive tab_deg gives %s roll_rate_dps\n', dirs{(R.bDelta > 0) + 1});
fprintf(['  sim (afs_params reads roll_params.h): tauTab %.3f, roll damping %.2f x strip theory, ' ...
    'fin cant sum %.4f deg, tab sign %+d (Ixx %.3g kg m^2 assumed)\n'], ...
    R.sim.tauTab, R.sim.rollDampScale, R.sim.finCantSumDeg, R.sim.tabSign, R.sim.Ixx);
if R.r2Rate < 0.8 || R.nDoublets < 2
    warning('afs_fit_roll_test:weak', 'Weak fit (%.0f%% of the roll rate explained, %d doublets). Check the plots before flying the controller.', ...
        100*R.r2Rate, R.nDoublets);
end

if ~isempty(o.header)
    write_header(o.header, R, csvFile);
end
if o.plot
    plot_fit(R, G, pSim, dEff);
end

    function row(name, v, vEE, tf)
        fprintf('  %-24s %12.4g %12.4g', name, v, vEE);
        if hasTruth && isfield(o.truth, tf)
            tv = o.truth.(tf);
            if abs(tv) > 1e-9, fprintf(' %12.4g %7.1f%%', tv, 100*(v - tv)/abs(tv));
            else, fprintf(' %12.4g %8s', tv, ''); end
        end
        fprintf('\n');
    end
end

%% ======================================================================
function de = tab_eff(g, delayMs, lagMs)
% Effective tab angle: command delayed, then a first-order lag
d = interp1(g.t, g.tab, g.t - delayMs*1e-3, 'previous', g.tab(1));
if lagMs > 0
    a = exp(-(g.t(2) - g.t(1))/(lagMs*1e-3));
    d = filter(1 - a, [1 -a], d, a*d(1));
end
de = d;
end

function [X, y] = regressors(G, delayMs, lagMs, sm)
X = []; y = [];
for gi = 1:numel(G)
    g = G(gi);
    de = sm(tab_eff(g, delayMs, lagMs));
    ps = sm(g.p);
    v = g.valid;
    X = [X; g.q(v).*de(v), -(g.q(v)./g.V(v)).*ps(v), g.q(v)]; %#ok<AGROW>
    y = [y; g.alpha(v)]; %#ok<AGROW>
end
end

function [J, pSim] = oe_cost(G, dEff, b)
% Simulate p' = bD*q*d - bP*(q/V)*p + b0*q exactly over each sample (q, V, d held), from the measured p
J = 0; pSim = cell(size(G));
for gi = 1:numel(G)
    g = G(gi); d = dEff{gi};
    dt = g.t(2) - g.t(1);
    a = b(2)*g.q./g.V;
    u = b(1)*g.q.*d + b(3)*g.q;
    e = exp(-a*dt);
    pp = zeros(size(g.p)); pp(1) = g.p(1);
    for k = 1:numel(pp) - 1
        if a(k) > 1e-9
            pp(k + 1) = pp(k)*e(k) + (1 - e(k))*u(k)/a(k);
        else
            pp(k + 1) = pp(k) + u(k)*dt;
        end
    end
    pSim{gi} = pp;
    J = J + sum((pp - g.p).^2);
end
if b(2) <= 0, J = J*1e6 + 1e12; end   % damping must be positive
end

function write_header(path, R, src)
[~, name, ext] = fileparts(src);
fid = fopen(path, 'w');
if fid < 0, error('Cannot write %s', path); end
c = onCleanup(@() fclose(fid));
p = @(varargin) fprintf(fid, varargin{:});
p('/**\n');
p(' * roll_params.h - The rocket''s measured roll response, used by the roll test and the roll controller.\n');
p(' *\n');
p(' * WRITTEN BY AFS_Matlab/FinTabSim/afs_fit_roll_test.m. To update it after a roll-test flight:\n');
p(' *     afs_fit_roll_test(''path/to/nav_NNN.csv'')      (in MATLAB, from AFS_Matlab/FinTabSim)\n');
p(' * then rebuild the firmware. Edit by hand only if you know why.\n');
p(' *\n');
p(' * Model (all four tabs at the same angle tab_deg; roll rate p in deg/s about the nose axis):\n');
p(' *     roll_accel = B_DELTA*qbar*tab_deg - B_P*(qbar/V)*p + B_0*qbar        [deg/s^2]\n');
p(' * so at a held tab angle the roll rate settles at\n');
p(' *     p = RATE_PER_DEG_PER_MPS * V * (tab_deg - TRIM_DEG)\n');
p(' */\n');
p('#pragma once\n\n');
p('// true: fitted from a flight log (the tab direction is known from the sign of B_DELTA)\n');
p('constexpr bool        ROLL_FIT_MEASURED = true;\n');
p('constexpr const char* ROLL_FIT_SOURCE   = "%s%s, fitted %s";\n\n', name, ext, char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
p('constexpr float ROLL_FIT_B_DELTA  = %s;   // (deg/s^2) per (deg of tab * Pa)\n', cfloat(R.bDelta));
p('constexpr float ROLL_FIT_B_P      = %s;   // m^2/kg, roll damping: (1/s) per (Pa / (m/s))\n', cfloat(R.bP));
p('constexpr float ROLL_FIT_B_0      = %s;   // (deg/s^2) per Pa, built-in roll (fin cant)\n\n', cfloat(R.b0));
p('// Derived (what the controller and the roll test use)\n');
p('constexpr float ROLL_FIT_RATE_PER_DEG_PER_MPS = %s;   // = B_DELTA/B_P: steady roll rate, (deg/s) per deg of tab per m/s\n', cfloat(R.ratePerDegPerMps));
p('constexpr float ROLL_FIT_TRIM_DEG             = %s;   // = -B_0/B_DELTA: tab angle that cancels the built-in roll\n\n', cfloat(R.trimDeg));
p('// Fit quality (informational)\n');
p('constexpr float ROLL_FIT_SERVO_DELAY_MS = %s;   // best-fit delay from commanded to effective tab angle (+ %d ms lag)\n', cfloat(R.delayMs), R.lagMs);
p('constexpr float ROLL_FIT_R2             = %s;   // share of the roll rate the model explains\n', cfloat(R.r2Rate));
p('constexpr int   ROLL_FIT_DOUBLETS       = %d;      // doublets used\n', R.nDoublets);
fprintf('  wrote %s\n', path);
end

function s = cfloat(x)
% A valid C++ float literal: always has a '.' or an exponent before the f ("22" -> "22.0f")
s = sprintf('%.6g', x);
if ~any(s == '.' | s == 'e' | s == 'E'), s = [s '.0']; end
s = [s 'f'];
end

function plot_fit(R, G, pSim, dEff)
figure('Name', 'Roll-test fit', 'Color', 'w');
tl = tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Roll fit: %.3g deg/s per deg per m/s, trim %.2f deg, delay %d ms, R^2 %.2f', ...
    R.ratePerDegPerMps, R.trimDeg, R.delayMs, R.r2Rate));

nexttile; hold on; grid on;
for gi = 1:numel(G)
    plot(G(gi).t, G(gi).p, 'Color', [0.6 0.6 0.6]);
    plot(G(gi).t, pSim{gi}, 'b', 'LineWidth', 1);
end
ylabel('roll rate (deg/s)'); yyaxis right;
for gi = 1:numel(G), stairs(G(gi).t, G(gi).tab, 'r'); end
ylabel('tab command (deg)'); xlabel('t (s)');
legend({'measured', 'model'}, 'Location', 'best'); title('Roll rate: measured vs fitted model');

nexttile; hold on; grid on;
for gi = 1:numel(G)
    g = G(gi); v = g.valid;
    model = R.bDelta*g.q.*movmean(dEff{gi}, 11) - R.bP*(g.q./g.V).*movmean(g.p, 11) + R.b0*g.q;
    plot(g.t(v), g.alpha(v), 'Color', [0.6 0.6 0.6]); plot(g.t(v), model(v), 'b');
end
ylabel('roll accel (deg/s^2)'); xlabel('t (s)'); title('Roll acceleration');

nexttile; hold on; grid on;
D = R.doublets;
if ~isempty(D)
    scatter(D.qbar_pa, D.L_delta, 40, 'filled');
    qq = linspace(0, max(D.qbar_pa)*1.1, 10);
    plot(qq, R.bDelta*qq, 'b');
end
xlabel('qbar (Pa)'); ylabel('L_\delta ((deg/s^2)/deg)'); title('Tab effectiveness per doublet (line through 0 expected)');

nexttile; hold on; grid on;
K = R.steadyRate;
if ~isempty(K), scatter(K.speed_mps, K.rate_per_deg_per_mps, 30, 'filled'); end
yline(R.ratePerDegPerMps, 'b');
xlabel('speed (m/s)'); ylabel('rate / (deg tab \cdot m/s)'); title('Steady roll rate per tab step (flat line expected)');
end

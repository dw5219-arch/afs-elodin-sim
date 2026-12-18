function C = afs_compare_flight(csvFile, opts)
%AFS_COMPARE_FLIGHT Fly the Simulink model with a real flight's tab commands and compare with its log.
%   C = AFS_COMPARE_FLIGHT() uses Flight 2's navsim replay ('Flight Data/Flight 2/AFS Flight 2(Dec 5th)_sim.csv').
%   C = AFS_COMPARE_FLIGHT(csvFile) uses another nav log.
%
%   AFS_FinTabSim runs with afs_params() (calibrated to Flight 2, roll response from roll_params.h)
%   and, instead of its control law, the tab commands logged in tab_deg (the roll test's doublets),
%   time-aligned with the calibration's launch detection time. It then compares speed, barometric
%   altitude and the roll rate with the log, prints the errors and plots them.
%
%   opts.plot (true), opts.cal: a flight calibration struct to use instead of afs_params' default.
if nargin < 1 || isempty(csvFile)
    here = fileparts(mfilename('fullpath'));
    csvFile = fullfile(here, '..', '..', 'Flight Data', 'Flight 2', 'AFS Flight 2(Dec 5th)_sim.csv');
end
if nargin < 2, opts = struct(); end
doPlot = ~isfield(opts, 'plot') || opts.plot;

if isfield(opts, 'cal'), P = afs_params([], [], opts.cal); else, P = afs_params(); end
tL0 = 0;
if isfield(P, 'cal') && isfield(P.cal, 'tLaunch'), tL0 = P.cal.tLaunch; end

% ---- Log, time since launch detection ----
T = readtable(csvFile, 'VariableNamingRule', 'preserve');
t = double(T.t_us)*1e-6;
ok = [true; diff(t) > 0]; T = T(ok, :); t = t(ok);
iL = find(T.flight_state >= 1, 1);
tL = t(iL);
iA = find(T.flight_state >= 3, 1);
w = t >= tL - 0.2 & t <= t(iA) + 0.5;
Lg.t   = t(w) - tL;
Lg.v   = T.speed_mps(w);
Lg.h   = T.baro_alt_m(w);
Lg.p   = T.roll_rate_dps(w);
Lg.tab = T.tab_deg(w);
Lg.test = T.roll_test(w) == 1;
Lg.tab(~isfinite(Lg.tab)) = 0;

% ---- Simulink, tabs replayed ----
P.ctrl.replay.enable = 1;
P.ctrl.replay.t      = (Lg.t + tL0).';
P.ctrl.replay.tabRad = deg2rad(Lg.tab).';
P.sim.tStop = max(Lg.t) + tL0 + 0.5;
mdl = 'AFS_FinTabSim';
here = fileparts(mfilename('fullpath'));
if ~isfile(fullfile(here, [mdl '.slx'])), build_AFS_FinTabSim(); end
load_system(fullfile(here, [mdl '.slx']));
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P);
out = sim(in);
S = afs_unpack(out, 'Simulink (tabs replayed)');
S.tLog = S.t - tL0;                        % sim time -> time since launch detection
S.v = vecnorm(S.x(:, 4:6), 2, 2);
S.pDps = rad2deg(S.rollRate);
S.tabDeg = rad2deg(S.delta(:, 1));

% ---- Errors ----
vi = interp1(S.tLog, S.v, Lg.t);  hi = interp1(S.tLog, S.alt, Lg.t);  pi_ = interp1(S.tLog, S.pDps, Lg.t);
inFlight = Lg.t >= 0 & isfinite(vi);
rt = Lg.test & isfinite(pi_);
C.rmsSpeed = sqrt(mean((vi(inFlight) - Lg.v(inFlight)).^2));
C.rmsAlt = sqrt(mean((hi(inFlight) - Lg.h(inFlight)).^2));
C.apogeeLog = max(movmean(Lg.h, 5)); C.apogeeSim = max(S.alt);
C.rmsRoll = sqrt(mean((pi_(rt) - Lg.p(rt)).^2));
C.r2Roll = 1 - sum((pi_(rt) - Lg.p(rt)).^2)/sum((Lg.p(rt) - mean(Lg.p(rt))).^2);
C.peakRollLog = max(abs(Lg.p(rt))); C.peakRollSim = max(abs(pi_(rt)));
C.log = Lg; C.sim = S;

[~, nm, ext] = fileparts(csvFile);
fprintf('\nSimulink vs %s%s (tabs replayed from the log)\n', nm, ext);
fprintf('  speed RMS error %.1f m/s, baro altitude RMS error %.1f m, apogee %.0f m (log %.0f m)\n', ...
    C.rmsSpeed, C.rmsAlt, C.apogeeSim, C.apogeeLog);
fprintf('  roll test: roll rate RMS error %.1f deg/s, sim explains %.0f%% of the logged roll rate, peak %.0f vs %.0f deg/s\n', ...
    C.rmsRoll, 100*C.r2Roll, C.peakRollSim, C.peakRollLog);

if doPlot
    figure('Name', 'Simulink vs flight log', 'Color', 'w', 'Position', [100 80 1100 760]);
    tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('AFS\\_FinTabSim vs %s (tab commands replayed)', strrep([nm ext], '_', '\_')));
    lg = [0.55 0.55 0.55];
    ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
    plot(ax, Lg.t, Lg.v, 'Color', lg, 'LineWidth', 1.5); plot(ax, S.tLog, S.v, 'b');
    ylabel(ax, 'speed (m/s)'); legend(ax, {'flight log', 'Simulink'}, 'Location', 'northeast');
    ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
    plot(ax, Lg.t, Lg.h, 'Color', lg, 'LineWidth', 1.5); plot(ax, S.tLog, S.alt, 'b');
    ylabel(ax, 'altitude (m)');
    ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
    plot(ax, Lg.t, Lg.p, 'Color', lg, 'LineWidth', 1.5); plot(ax, S.tLog, S.pDps, 'b');
    ylabel(ax, 'roll rate (deg/s)');
    ax = nexttile; hold(ax, 'on'); grid(ax, 'on');
    stairs(ax, Lg.t, Lg.tab, 'Color', lg, 'LineWidth', 1.5); plot(ax, S.tLog, S.tabDeg, 'b');
    ylabel(ax, 'tab (deg)'); xlabel(ax, 'time after launch detection (s)');
    legend(ax, {'commanded (log)', 'actual (Simulink servo)'}, 'Location', 'northeast');
    linkaxes(findobj(gcf, 'Type', 'axes'), 'x'); xlim(ax, [-0.2 max(Lg.t)]);
end
end

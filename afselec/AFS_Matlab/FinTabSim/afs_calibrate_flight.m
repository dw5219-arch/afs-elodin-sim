function cal = afs_calibrate_flight(csvFile, opts)
%AFS_CALIBRATE_FLIGHT Fit the sim's motor and drag to a real flight log.
%   cal = AFS_CALIBRATE_FLIGHT(csvFile) reads a flight computer nav log (nav_NNN.csv, or a navsim
%   replay of one) and fits, on top of the OpenRocket vehicle (afs_params without a calibration):
%     thrustScale  thrust amplitude factor        timeScale  burn duration factor
%     dragScale    drag coefficient factor        tLaunch    the log's launch detection time after ignition
%   to the logged speed (speed_mps, launch to apogee) and barometric altitude (baro_alt_m). It also
%   reads the launch conditions from the pad rows: the pad pressure (-> ISA pressure altitude hSite),
%   the air temperature (baro_temp_c in the first second after power-up, before the board warms
%   itself; -> dT) and the rail lean (tilt_deg / tilt_az_deg). With a measured roll_params.h it also
%   finds the roll torque during the burn (rollTorqueNm) from the roll rate logged while the tabs
%   were centered: M/Ixx = dp/dt + (B_P*qbar/V)*p. It prints the struct to paste into
%   afs_params.m, and plots the fit.
%
%   cal = AFS_CALIBRATE_FLIGHT(csvFile, opts) with any of these fields:
%     plot      true (default)
%     airTempC  air temperature, deg C (default: from the log, as above)
%
%   The point-mass model flies along the rail direction (the real flight stayed within a few degrees
%   of vertical until near apogee), with afs_params' mass history, thrust, drag tables and atmosphere.
if nargin < 2, opts = struct(); end
doPlot = ~isfield(opts, 'plot') || opts.plot;

L = read_log(csvFile);
P0 = afs_params([], [], []);              % OpenRocket vehicle, no flight calibration
base = struct('hSite', L.hSite, 'dT', L.dT, 'railAngleDeg', L.railAngleDeg, 'railAzimDeg', L.railAzimDeg);
if isfield(opts, 'airTempC')
    base.dT = opts.airTempC + 273.15 - isa_temp(L.hSite);
end

% Fit in log space for the scales; tLaunch as is
z0 = [log(0.75) log(0.75) 0 0.08];         % ~a 229 N s H255 on OpenRocket's 316 N s curve
cost = @(z) fit_cost(P0, base, z, L);
z = fminsearch(cost, z0, optimset('Display', 'off', 'TolX', 1e-5, 'TolFun', 1e-6, 'MaxFunEvals', 2000));
cal = base;
cal.thrustScale = exp(z(1));
cal.timeScale   = exp(z(2));
cal.dragScale   = exp(z(3));
cal.tLaunch     = z(4);
[~, M] = fit_cost(P0, base, z, L);

P = afs_apply_flight_cal(P0, cal);
impulse = trapz(P.prop.tTable, P.prop.TTable);
[cal.rollTorqueNm, burnRollDps] = burn_roll_torque(P0, L, P.prop.tBurn - cal.tLaunch);
[~, src, ext] = fileparts(csvFile);
cal.source = [src ext];
cal.rmsSpeed = M.rmsV; cal.rmsAlt = M.rmsH;

fprintf('\nFlight calibration: %s\n', csvFile);
fprintf('  log: peak speed %.1f m/s at +%.2f s, apogee %.1f m at +%.2f s (after launch detection)\n', ...
    L.vPeak, L.tvPeak, L.hApo, L.thApo);
fprintf('  sim: peak speed %.1f m/s at +%.2f s, apogee %.1f m at +%.2f s\n', M.vPeak, M.tvPeak, M.hApo, M.thApo);
fprintf('  fit: speed RMS error %.2f m/s, altitude RMS error %.2f m\n', M.rmsV, M.rmsH);
fprintf('  motor: impulse %.0f N s, burn %.2f s, peak thrust %.0f N (OpenRocket: %.0f N s, %.2f s)\n', ...
    impulse, P.prop.tBurn, max(P.prop.TTable), trapz(P0.prop.tTable, P0.prop.TTable), P0.prop.tBurn);
fprintf('  pad: %.2f mbar -> hSite %.0f m, air %.1f C (ISA %+.1f K), rail %.1f deg toward %.0f deg\n', ...
    L.padMbar, cal.hSite, cal.dT + isa_temp(cal.hSite) - 273.15, cal.dT, cal.railAngleDeg, cal.railAzimDeg);
if isfinite(cal.rollTorqueNm)
    fprintf('  roll during the burn (tabs centered): torque %.2g N m, %.0f deg/s mean roll rate\n', ...
        cal.rollTorqueNm, burnRollDps);
end
fprintf(['\n  For afs_params.m:\n' ...
    '  cal = struct(''thrustScale'', %.4f, ''timeScale'', %.4f, ''dragScale'', %.4f, ...\n' ...
    '               ''hSite'', %.1f, ''dT'', %.2f, ''railAngleDeg'', %.2f, ''railAzimDeg'', %.1f, ''tLaunch'', %.3f, ...\n' ...
    '               ''rollTorqueNm'', %.4g);\n'], ...
    cal.thrustScale, cal.timeScale, cal.dragScale, cal.hSite, cal.dT, cal.railAngleDeg, cal.railAzimDeg, cal.tLaunch, ...
    cal.rollTorqueNm);

if doPlot
    figure('Name', 'Flight calibration', 'Color', 'w');
    tl = tiledlayout(2, 1, 'TileSpacing', 'compact');
    title(tl, sprintf('Calibration to %s', cal.source), 'Interpreter', 'none');
    nexttile; hold on; grid on;
    plot(L.t, L.v, 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5); plot(M.t - cal.tLaunch, M.v, 'b');
    ylabel('speed (m/s)'); legend({'log', 'sim'}, 'Location', 'best');
    nexttile; hold on; grid on;
    plot(L.t, L.h, 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5); plot(M.t - cal.tLaunch, M.h, 'b');
    ylabel('altitude (m)'); xlabel('time after launch detection (s)');
end
end

%% ======================================================================
function [M, pMean] = burn_roll_torque(P0, L, tBurnLog)
% Roll torque during the burn with the tabs centered, from the logged roll rate and the measured
% roll damping (roll_params.h): M/Ixx = dp/dt + (B_P*qbar/V)*p, averaged from rail exit to burnout.
M = NaN; pMean = NaN;
if ~P0.roll.measured || isempty(L.p), return; end
w = L.t > 0.25 & L.t < tBurnLog & L.v > 10 & L.q > 50 & abs(L.tab) < 1e-6;
if nnz(w) < 10, return; end
p = deg2rad(movmean(L.p, 9));
dp = gradient(p, L.t);
a = P0.roll.bP*L.q./L.v;                        % 1/s
Ixx = mean([P0.mass.IxxFull P0.mass.IxxEmpty]);
M = Ixx*mean(dp(w) + a(w).*p(w));
pMean = mean(L.p(w));
end

function L = read_log(csvFile)
T = readtable(csvFile, 'VariableNamingRule', 'preserve');
t = double(T.t_us)*1e-6;
ok = [true; diff(t) > 0];
T = T(ok, :); t = t(ok);
iL = find(T.flight_state >= 1, 1);
if isempty(iL), error('No launch (flight_state >= 1) in %s', csvFile); end
tL = t(iL);
iA = find(T.flight_state >= 3, 1);              % DESCENT: apogee detected
tA = t(iA) - tL;
w = t >= tL & t <= tL + tA + 0.3;
L.t = t(w) - tL;
L.v = T.speed_mps(w);
L.h = T.baro_alt_m(w);
L.p = T.roll_rate_dps(w);
L.q = T.qbar_pa(w);
L.tab = T.tab_deg(w); L.tab(~isfinite(L.tab)) = 0;
L.vPeak = max(L.v); L.tvPeak = L.t(find(L.v == L.vPeak, 1));
[L.hApo, i] = max(movmean(L.h, 5)); L.thApo = L.t(i);
pad = t > tL - 30 & t < tL - 2;
L.padMbar = median(T.pressure_mbar(pad), 'omitnan');
L.hSite = 44330.8*(1 - (L.padMbar/1013.25)^0.190263);
boot = t < t(1) + 1.5 & isfinite(T.baro_temp_c);   % first readings after power-up: near the air temperature
L.airC = median(T.baro_temp_c(boot));
L.dT = L.airC + 273.15 - isa_temp(L.hSite);
L.railAngleDeg = median(T.tilt_deg(pad), 'omitnan');
L.railAzimDeg = median(T.tilt_az_deg(pad), 'omitnan');
end

function T = isa_temp(h)
T = 288.15 - 0.0065*h;
end

function [J, M] = fit_cost(P0, base, z, L)
cal = base;
cal.thrustScale = exp(z(1)); cal.timeScale = exp(z(2)); cal.dragScale = exp(z(3)); cal.tLaunch = z(4);
P = afs_apply_flight_cal(P0, cal);
[ts, vs, hs] = fly(P, max(L.t) + z(4) + 0.5);
vi = interp1(ts - cal.tLaunch, vs, L.t, 'linear', NaN);
hi = interp1(ts - cal.tLaunch, hs, L.t, 'linear', NaN);
ev = vi - L.v; eh = hi - L.h;
ev(isnan(ev)) = 50; eh(isnan(eh)) = 50;
J = mean(ev.^2) + 0.25*mean(eh.^2);               % altitude is noisier (baro): lower weight
if abs(z(4) - 0.1) > 0.4, J = J + 1e4*(abs(z(4) - 0.1) - 0.4)^2; end   % launch detection 0..0.5 s
M.t = ts; M.v = vs; M.h = hs;
M.rmsV = sqrt(mean(ev.^2)); M.rmsH = sqrt(mean(eh.^2));
[M.vPeak, i] = max(vs); M.tvPeak = ts(i) - cal.tLaunch;
[M.hApo, i] = max(hs); M.thApo = ts(i) - cal.tLaunch;
end

function [ts, vs, hs] = fly(P, tEnd)
% Point mass along the rail direction: thrust, drag, gravity (no motion until thrust > weight)
dt = 2e-3;
n = ceil(tEnd/dt) + 1;
ts = (0:n - 1)'*dt; vs = zeros(n, 1); hs = zeros(n, 1);
s = P.rail.dir(3);                                 % sin of the flight path angle
v = 0; d = 0;
for k = 2:n
    t = ts(k - 1);
    [m, ~, ~, T] = afs_mass_props(P, t);
    [rho, a, ~, ~, g] = afs_atmosphere(P, d*s);
    mc = min(abs(v)/a, P.aero.machTable(end));
    if T > 0
        CA = interp1(P.aero.machTable, P.aero.CAonTable, mc);
    else
        CA = interp1(P.aero.machTable, P.aero.CAoffTable, mc);
    end
    acc = T/m - g*s - 0.5*rho*v*abs(v)*P.geo.Sref*CA/m;
    if d <= 0 && v <= 0 && acc < 0, acc = 0; end   % on the pad
    v = v + acc*dt; d = d + v*dt;
    vs(k) = v; hs(k) = d*s;
end
vs = abs(vs);                                      % speed (the log's speed_mps is a magnitude)
end

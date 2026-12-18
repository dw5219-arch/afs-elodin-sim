function S = afs_sim_roll_flight(mode, opts)
%AFS_SIM_ROLL_FLIGHT 6DOF flight that runs the flight computer's own roll-test / roll-control code.
%   S = AFS_SIM_ROLL_FLIGHT(mode) flies the rocket from afs_params() with fixed-step RK4 on the same
%   aero and equations of motion as the Simulink model (afs_aero, afs_eom). The fin tabs are driven
%   by the firmware itself (afs_fw_mex: flight_state.cpp, roll_test.cpp, roll_control.cpp with the
%   firmware's config.h and roll_params.h), through a model of the real servo path.
%     mode: 'none'    tabs centered (passive)
%           'test'    roll test (as ROLL_TEST_ENABLE)
%           'control' roll control (as ROLL_CTRL_ENABLE)
%
%   S = AFS_SIM_ROLL_FLIGHT(mode, opts) with any of these fields:
%     truth        struct: the "real" rocket, if it differs from afs_params():
%                    tauTab      tab effectiveness (afs_params: from roll_params.h)
%                    Ixx         roll inertia, kg m^2 (afs_params: 1.45e-3 .. 1.55e-3)
%                    tabSign     +1 / -1: which way a positive servo angle moves the tabs
%                    finCantDeg  1x4 fin misalignment, deg (afs_params: from roll_params.h)
%                    rollDampScale  fin roll damping / strip theory (afs_params: from roll_params.h)
%                    servoDelayMs   total servo delay, command to tab, ms (afs_params: from roll_params.h)
%                    motorSpinDps  extra roll torque during the burn, as a steady spin rate at
%                                  burnout speed, deg/s (0 = none)
%     ctrl         struct: RollControl::Params overrides (e.g. ratePerDegPerMps, trimDeg, kp, ki, program)
%     burnoutSpeed m/s: scale the thrust curve so the burnout speed matches this ([] = default:
%                  afs_params' thrust as is, which is already calibrated to Flight 2)
%     csv          path: also write the flight as a nav_NNN.csv-style log ('' = no file)
%     gyroNoiseDps 1-sigma noise of each 1 kHz roll-rate sample (default 0.3)
%     gyroBiasDps  residual roll-gyro bias (default 0.2)
%     servoDeadbandUs  servo ignores pulse changes this small (default 2)
%     gusts        true (default): wind gusts as in the Simulink model
%     seed         random seed (default 1)
%     verbose      true (default): print a summary
%
%   The servo path: 1 us pulse steps latched once per 50 Hz frame, deadband, then a pure delay and a
%   first-order lag + slew, so frame + delay + lag = the servo delay in roll_params.h.
%
%   S has time histories (t, tabCmdDeg, tabDeg [actual], rollRateDps, rollDeg [true], ...),
%   S.truth (the true roll-response constants, for comparing with afs_fit_roll_test) and a summary.
if nargin < 1, mode = 'test'; end
if nargin < 2, opts = struct(); end
o = defaults(opts);
modeNum = find(strcmpi(mode, {'none', 'test', 'control'})) - 1;
if isempty(modeNum), error('mode must be ''none'', ''test'' or ''control'''); end

afs_build_fw_mex();
P  = afs_params();
P  = apply_truth(P, o.truth);
fw = afs_fw_mex('defaults');
if ~isempty(o.burnoutSpeed)
    P.prop.TTable = P.prop.TTable*thrust_scale(P, o.burnoutSpeed);
end
tabSign = field_or(o.truth, 'tabSign', 1);
spinM   = spin_moment(P, field_or(o.truth, 'motorSpinDps', 0));

rng(o.seed);
dt = o.dt; g0 = P.env.g0;
afs_fw_mex('reset', o.ctrl);

% State and servo
x = P.x0; t = -o.tPad;
delta = zeros(P.geo.nFins, 1);
pulseTarget = fw.servoCenterUs; servoDeg = 0; nextFrame = t;
% Pure delay after the frame latch: the frame itself already adds half a frame on average
nDelay = round(max(P.servo.delay - 0.5/fw.servoPwmHz, 0)/o.dt);
delayBuf = zeros(nDelay + 1, 1); iBuf = 1;
gust = zeros(3, 1);
rollTrue = 0;

% Log at o.logHz with averaged roll rate (like the board)
nMax = ceil((o.tMax + o.tPad)/dt) + 1;
L = struct('t', nan(nMax, 1), 'tabCmdDeg', 0, 'tabDeg', 0, 'pulseUs', 0, 'rollRateDps', 0, 'rollRateMeas', 0, ...
    'rollDeg', 0, 'speed', 0, 'qbar', 0, 'mach', 0, 'alt', 0, 'vs', 0, 'state', 0, 'testStatus', 0, ...
    'doublet', 0, 'ctrlStatus', 0, 'fwRollDeg', 0, 'fwRollCmdDeg', 0, 'rateCmdDps', 0, 'testAmpDeg', 0);
fn = fieldnames(L);
for k = 2:numel(fn), L.(fn{k}) = nan(nMax, 1); end
n = 0;
apogeeAt = inf;

while t < o.tMax
    % ---- Sensors (what the nav task would see) ----
    wind = P.env.windENU + gust;
    if t < 0
        accelG = 1; axialG = 1; w = zeros(3, 1); alt = 0; vs = 0; V = 0; qbar = 0; mach = 0;
    else
        [F_B, M_B, aux] = afs_aero(P, x, delta, wind, t); %#ok<ASGLU>
        sf = F_B/aux(7);                      % specific force, body
        if norm(x(1:3)) < 0.01 && aux(6) < aux(7)*g0, sf = [g0; 0; 0]; end   % still on the pad
        accelG = norm(sf)/g0; axialG = sf(1)/g0;
        w = x(11:13); alt = x(3); vs = x(6); V = norm(x(4:6)); mach = aux(3);
        rho = afs_atmosphere(P, alt);
        qbar = 0.5*rho*V^2;                   % as the board computes it: ground speed, ISA density
    end
    rateTrue = rad2deg(w(1));
    rateMeas = rateTrue + o.gyroBiasDps + o.gyroNoiseDps*randn;

    tUs = round((t + o.tPad)*1e6) + 1e6;
    y = afs_fw_mex('step', modeNum, [tUs accelG axialG rad2deg(norm(w)) alt vs V qbar rateMeas]);
    tabCmd = y(1);

    % ---- Servo path: 1 us pulse steps, latched once per PWM frame, deadband, lag + slew ----
    if t >= nextFrame
        nextFrame = nextFrame + 1/fw.servoPwmHz;
        pulse = min(max(round(fw.servoCenterUs + tabCmd*fw.servoUsPerDeg), fw.servoMinUs), fw.servoMaxUs);
        if abs(pulse - pulseTarget) > o.servoDeadbandUs || (pulse == fw.servoCenterUs && pulseTarget ~= pulse)
            pulseTarget = pulse;
        end
    end
    delayBuf(iBuf) = (pulseTarget - fw.servoCenterUs)/fw.servoUsPerDeg;
    iBuf = mod(iBuf, nDelay + 1) + 1;
    targetDeg = delayBuf(iBuf);               % the value latched nDelay steps ago
    rateLim = rad2deg(P.servo.rateMax);
    servoDeg = servoDeg + max(min((targetDeg - servoDeg)/P.servo.tau, rateLim), -rateLim)*dt;
    delta(:) = tabSign*deg2rad(servoDeg);

    % ---- Log ----
    n = n + 1;
    L.t(n) = t; L.tabCmdDeg(n) = tabCmd; L.tabDeg(n) = servoDeg; L.pulseUs(n) = pulseTarget;
    L.rollRateDps(n) = rateTrue; L.rollRateMeas(n) = rateMeas; L.rollDeg(n) = rollTrue;
    L.speed(n) = V; L.qbar(n) = qbar; L.mach(n) = mach; L.alt(n) = alt; L.vs(n) = vs;
    L.state(n) = y(2); L.testStatus(n) = y(3); L.doublet(n) = y(4); L.ctrlStatus(n) = y(5);
    L.fwRollDeg(n) = y(6); L.fwRollCmdDeg(n) = y(7); L.rateCmdDps(n) = y(8); L.testAmpDeg(n) = y(9);

    % ---- Propagate ----
    if t >= 0
        f = @(tt, xx) deriv(P, xx, delta, wind, tt, spinM);
        k1 = f(t, x); k2 = f(t + dt/2, x + dt/2*k1); k3 = f(t + dt/2, x + dt/2*k2); k4 = f(t + dt, x + dt*k3);
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
        x(7:10) = x(7:10)/norm(x(7:10));
        rollTrue = rollTrue + rateTrue*dt;
    end
    if o.gusts && t >= 0
        gust = gust - gust/P.env.gustTau*dt + sqrt(P.env.gustPower*dt)/P.env.gustTau*randn(3, 1);
    end
    t = t + dt;

    if y(2) >= 3 && isinf(apogeeAt), apogeeAt = t; end
    if t > apogeeAt + o.tAfterApogee || (t > 1 && x(3) < 0), break; end
end
for k = 1:numel(fn), L.(fn{k}) = L.(fn{k})(1:n); end

S = L;
S.mode = mode;
S.opts = o;
S.P = P;
S.truth = truth_constants(P, tabSign);
S.rollFitMeasured = fw.rollFitMeasured;
fly = S.t > 0 & S.state >= 1 & S.state <= 2;
S.summary.burnoutSpeed = max(S.speed);
S.summary.apogee = max(S.alt);
S.summary.maxRollRateDps = max(abs(S.rollRateDps(fly)));
if any(S.ctrlStatus == 1)
    on = S.ctrlStatus == 1;
    S.summary.rollRmsDeg = sqrt(mean(wrap180(S.rollDeg(on) - S.fwRollCmdDeg(on)).^2));
end
if o.verbose
    fprintf('%s flight: burnout %.1f m/s, apogee %.0f m, max |roll rate| %.0f deg/s', mode, ...
        S.summary.burnoutSpeed, S.summary.apogee, S.summary.maxRollRateDps);
    if isfield(S.summary, 'rollRmsDeg'), fprintf(', roll error RMS %.1f deg while active', S.summary.rollRmsDeg); end
    fprintf('\n');
end
if ~isempty(o.csv), write_nav_csv(S, o.csv, o.logHz); end
end

%% ======================================================================
function o = defaults(opts)
o = struct('truth', struct(), 'ctrl', struct(), 'burnoutSpeed', [], 'csv', '', 'dt', 1e-3, ...
    'gyroNoiseDps', 0.3, 'gyroBiasDps', 0.2, 'servoDeadbandUs', 2, 'gusts', true, 'seed', 1, ...
    'verbose', true, 'logHz', 300, 'tPad', 0.5, 'tAfterApogee', 0.5, 'tMax', 20);
f = fieldnames(opts);
for k = 1:numel(f)
    if ~isfield(o, f{k}), error('unknown option ''%s''', f{k}); end
    o.(f{k}) = opts.(f{k});
end
end

function v = field_or(s, name, default)
v = default;
if isfield(s, name), v = s.(name); end
end

function P = apply_truth(P, T)
if isfield(T, 'tauTab')
    P.aero.tauTab = T.tauTab;
    P.aero.CNdTab = T.tauTab*P.aero.CNaFin;
end
if isfield(T, 'Ixx')
    P.mass.IxxFull = T.Ixx; P.mass.IxxEmpty = T.Ixx;
end
if isfield(T, 'finCantDeg')
    P.aero.finCant = deg2rad(T.finCantDeg(:).');
end
if isfield(T, 'rollDampScale')
    P.aero.rollDampScale = T.rollDampScale;
end
if isfield(T, 'servoDelayMs')
    P.servo.delay = max(T.servoDelayMs*1e-3 - P.servo.tau, 0);
end
end

function xdot = deriv(P, x, delta, wind, t, spinM)
[F_B, M_B] = afs_aero(P, x, delta, wind, t);
[~, ~, ~, T] = afs_mass_props(P, t);
if T > 0, M_B(1) = M_B(1) + spinM; end
xdot = afs_eom(P, x, F_B, M_B, t);
end

function M = spin_moment(P, spinDps)
% Roll torque that alone would spin the rocket at spinDps at burnout-like speed (V ~ 80 m/s, sea level)
if spinDps == 0, M = 0; return; end
V = 80; rho = 1.2; qbar = 0.5*rho*V^2;
damp = P.aero.rollDampScale*P.geo.nFins*qbar*P.geo.Sref*P.aero.CNaFin*P.geo.rFin^2/V;   % N m per rad/s
M = damp*deg2rad(spinDps);
end

function s = thrust_scale(P, vTarget)
% Thrust scale giving vTarget at burnout, from a vertical point-mass model (good enough to set it)
    function v = vb(scale)
        v = 0; h = 0; dt1 = 2e-3;
        for tt = 0:dt1:P.prop.tBurn
            [m, ~, ~, T] = afs_mass_props(P, tt);
            [rho, a] = afs_atmosphere(P, h);
            mc = min(v/a, P.aero.machTable(end));
            CA = interp1(P.aero.machTable, P.aero.CAonTable, mc);
            acc = scale*T/m - P.env.g0 - 0.5*rho*v^2*P.geo.Sref*CA/m;
            if h <= 0 && acc < 0, acc = 0; end
            v = v + acc*dt1; h = h + v*dt1;
        end
    end
s = fzero(@(k) vb(k) - vTarget, [0.3 2]);
end

function T = truth_constants(P, tabSign)
% The true roll-response constants in afs_fit_roll_test's units, at coast conditions (empty Ixx)
n = P.geo.nFins; S = P.geo.Sref; r = P.geo.rFin; I = P.mass.IxxEmpty;
kc = 1/sqrt(1 - 0.15^2);                          % compressibility factor at a typical coast Mach
T.bDelta = tabSign*n*S*r*P.aero.CNdTab*kc/I;      % (deg/s^2) per (deg*Pa)  (= rad/rad)
T.bP     = P.aero.rollDampScale*n*S*r^2*P.aero.CNaFin*kc/I;   % m^2/kg
T.b0     = rad2deg(S*r*P.aero.CNaFin*kc*sum(P.aero.finCant)/I);   % (deg/s^2)/Pa
T.ratePerDegPerMps = T.bDelta/T.bP;
T.trimDeg = -T.b0/T.bDelta;
T.tauTab = P.aero.tauTab; T.Ixx = I; T.tabSign = tabSign; T.rollDampScale = P.aero.rollDampScale;
end

function a = wrap180(a)
a = mod(a + 180, 360) - 180;
end

function write_nav_csv(S, path, logHz)
% Board-style rows at logHz in flight (rates averaged over the row), plus truth columns at the end
step = round(1/(logHz*S.opts.dt));
idx = step:step:numel(S.t);
rr = movmean(S.rollRateMeas, [step - 1 0]);       % average of the samples since the previous row
tUs = round((S.t(idx) + S.opts.tPad)*1e6) + 1e6;
T = table(tUs, S.state(idx), S.mach(idx), rr(idx), rr(idx), S.speed(idx), S.qbar(idx), ...
    S.tabCmdDeg(idx), S.pulseUs(idx), S.testStatus(idx), S.doublet(idx), S.ctrlStatus(idx), ...
    S.fwRollDeg(idx), S.fwRollCmdDeg(idx), S.alt(idx), -S.vs(idx), ...
    S.tabDeg(idx), S.rollRateDps(idx), S.rollDeg(idx), ...
    'VariableNames', {'t_us', 'flight_state', 'mach', 'q_dps', 'roll_rate_dps', 'speed_mps', 'qbar_pa', ...
    'tab_deg', 'tab_us', 'roll_test', 'doublet', 'roll_ctrl', 'roll_angle_deg', 'roll_cmd_deg', 'alt_m', ...
    'vd_mps', 'true_tab_deg', 'true_roll_rate_dps', 'true_roll_deg'});
writetable(T, path);
fprintf('Wrote %d rows to %s\n', height(T), path);
end

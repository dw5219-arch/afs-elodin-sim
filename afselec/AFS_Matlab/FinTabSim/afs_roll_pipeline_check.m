function out = afs_roll_pipeline_check(truth, opts)
%AFS_ROLL_PIPELINE_CHECK Roll test -> fit -> roll control, end to end on the 6DOF sim.
%   AFS_ROLL_PIPELINE_CHECK() flies the whole procedure on a simulated rocket whose roll response
%   is deliberately different from the prior in roll_params.h (weaker tabs, more inertia, servo
%   reversed, fin cant, motor spin), all with the firmware's own code (afs_fw_mex):
%     1. a roll-test flight (as ROLL_TEST_ENABLE), logged like the board's nav_NNN.csv
%     2. afs_fit_roll_test on that log (roll_params.h is NOT touched: the result goes to a temp file)
%     3. roll-control flights (as ROLL_CTRL_ENABLE) with the fitted values and config.h's gains:
%        hold 0, and the roll program 0 -> 90 -> 0
%   and prints/plots how well the fit and the controller did.
%
%   AFS_ROLL_PIPELINE_CHECK(truth) uses another "real" rocket (fields as in afs_sim_roll_flight;
%   struct() = the afs_params() rocket). AFS_ROLL_PIPELINE_CHECK(truth, opts): opts.plot (true).
if nargin < 1 || isempty(truth)
    % Relative to the measured rocket in afs_params (roll_params.h): tabs 40% weaker, 45% more
    % inertia, servo reversed, fin cant and motor spin added. The measured fin roll damping is weak,
    % so the cant is small: 0.02 deg in total needs ~0.3 deg of tab trim and alone spins the rocket
    % at ~40 deg/s at burnout (0.4 deg would spin it past the roll test's abort rate).
    P0 = afs_params();
    truth = struct('tauTab', 0.6*P0.aero.tauTab, 'Ixx', 2.2e-3, 'tabSign', -1, ...
                   'finCantDeg', [0.008 -0.004 0.01 0.006], 'motorSpinDps', 50);
end
if nargin < 2, opts = struct(); end
doPlot = ~isfield(opts, 'plot') || opts.plot;
csv = [tempname '_rolltest.csv'];
hdr = [tempname '_roll_params.h'];

fprintf('=== 1. Roll-test flight ===\n');
St = afs_sim_roll_flight('test', struct('truth', truth, 'csv', csv));
fprintf('=== 2. Fit ===\n');
R = afs_fit_roll_test(csv, struct('header', hdr, 'plot', doPlot, 'truth', St.truth));
fit = struct('ratePerDegPerMps', R.ratePerDegPerMps, 'trimDeg', R.trimDeg, 'rollDampBP', R.bP);

fprintf('=== 3. Roll control with the fitted values (gains from config.h) ===\n');
Sh = afs_sim_roll_flight('control', struct('truth', truth, 'ctrl', fit));
fit.program = 1;
Sp = afs_sim_roll_flight('control', struct('truth', truth, 'ctrl', fit));
Sn = afs_sim_roll_flight('none', struct('truth', truth, 'verbose', false));
report('hold 0', Sh); report('program', Sp);
on = Sn.state >= 1 & Sn.state <= 2;
fprintf('  passive (tabs locked): roll %.0f deg by apogee, max %.0f deg/s\n', Sn.rollDeg(find(on, 1, 'last')), ...
    max(abs(Sn.rollRateDps(on))));

if doPlot
    figure('Name', 'Roll control (6DOF, firmware code)', 'Color', 'w');
    tl = tiledlayout(3, 1, 'TileSpacing', 'compact');
    title(tl, 'Roll control with the fitted roll response');
    nexttile; hold on; grid on;
    plot(Sn.t, Sn.rollDeg, 'Color', [0.6 0.6 0.6]); plot(Sh.t, Sh.rollDeg, 'b'); plot(Sp.t, Sp.rollDeg, 'r');
    plot(Sp.t, Sp.fwRollCmdDeg, 'k--');
    ylim([-60 150]); ylabel('roll (deg)'); legend({'tabs locked', 'hold 0', 'program', 'program command'}, 'Location', 'best');
    nexttile; hold on; grid on;
    plot(Sh.t, Sh.tabCmdDeg, 'b'); plot(Sp.t, Sp.tabCmdDeg, 'r'); ylabel('tab command (deg)');
    nexttile; hold on; grid on;
    plot(Sh.t, Sh.speed, 'k'); ylabel('speed (m/s)'); xlabel('t (s)');
end
out = struct('test', St, 'fit', R, 'hold', Sh, 'program', Sp, 'passive', Sn);
end

function report(name, S)
on = S.ctrlStatus == 1;
if ~any(on)
    fprintf('  %-8s: never active (end status %d)\n', name, S.ctrlStatus(end)); return;
end
late = on & S.t > S.t(find(on, 1)) + 0.6;
err = mod(S.rollDeg - S.fwRollCmdDeg + 180, 360) - 180;
names = {'waiting', 'active', 'done', 'ABORTED'};
fprintf('  %-8s: active %.2f-%.2f s, roll error RMS %.1f deg (max %.1f) after the first 0.6 s, max |tab| %.2f deg, end: %s\n', ...
    name, S.t(find(on, 1)), S.t(find(on, 1, 'last')), rms(err(late)), max(abs(err(late))), max(abs(S.tabCmdDeg)), ...
    names{S.ctrlStatus(end) + 1});
end

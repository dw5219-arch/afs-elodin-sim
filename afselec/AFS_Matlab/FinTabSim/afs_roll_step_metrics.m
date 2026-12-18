function M = afs_roll_step_metrics(S)
%AFS_ROLL_STEP_METRICS Score a roll-control flight from afs_sim_roll_flight against the real target.
%   M = AFS_ROLL_STEP_METRICS(S) uses the firmware's roll program (config.h ROLL_PROGRAM_T_MS /
%   _DEG, times after launch detection) as the target, not the controller's own shaped command:
%     M.overshootDeg  worst overshoot past a step's new target
%     M.settleS       worst time from a step until the roll stays within 5 deg of the target
%     M.holdRmsDeg    roll error RMS while holding (from 0.6 s after control starts, outside the
%                     1.5 s after each step)
%     M.maxErrDeg     largest |roll - target| outside those step windows
%     M.maxTabDeg     largest tab command
%     M.aborted       true if the controller aborted
C = afs_read_fw_config({'ROLL_PROGRAM_T_MS', 'ROLL_PROGRAM_DEG'});
on = S.ctrlStatus == 1;
M.aborted = S.ctrlStatus(end) == 3;
M.maxTabDeg = max(abs(S.tabCmdDeg));
tL = S.t(find(S.state >= 1, 1));
tl = S.t - tL;
prog = isfield(S.opts.ctrl, 'program') && S.opts.ctrl.program;
target = zeros(size(tl));
if prog
    for k = 1:numel(C.ROLL_PROGRAM_T_MS)
        target(tl >= C.ROLL_PROGRAM_T_MS(k)/1000) = C.ROLL_PROGRAM_DEG(k);
    end
end
err = S.rollDeg - target;
inStep = false(size(tl));
M.overshootDeg = 0; M.settleS = 0;
if prog
    for k = 2:numel(C.ROLL_PROGRAM_T_MS)
        ts = C.ROLL_PROGRAM_T_MS(k)/1000;
        tEnd = ts + 1.5;
        if k < numel(C.ROLL_PROGRAM_T_MS), tEnd = min(tEnd, C.ROLL_PROGRAM_T_MS(k + 1)/1000); end
        w = tl >= ts & tl < tEnd;
        inStep = inStep | (tl >= ts & tl < ts + 1.5);
        dir = sign(C.ROLL_PROGRAM_DEG(k) - C.ROLL_PROGRAM_DEG(k - 1));
        M.overshootDeg = max(M.overshootDeg, max([0; dir*err(w)]));
        out = find(w & abs(err) > 5, 1, 'last');
        if isempty(out), st = 0; else, st = tl(out) - ts; end
        M.settleS = max(M.settleS, st);
    end
end
hold = on & tl > tl(find(on, 1)) + 0.6 & ~inStep;
M.holdRmsDeg = sqrt(mean(err(hold).^2));
M.maxErrDeg = max(abs(err(hold)));
end

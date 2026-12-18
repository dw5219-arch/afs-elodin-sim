function [deltaCmd, ctrlOut] = afs_controller(P, t, gyro, q, qbar, V, phiCmd)
%AFS_CONTROLLER Discrete fin-tab flight controller (runs at P.sens.Ts).
%   Roll, P.ctrl.roll.law = 1: the flight computer's roll law (roll_control.cpp), same
%               equations and the gains in config.h (P.ctrl.fw):
%                 cmd: speed <= CMD_SLEW_DPS, acceleration <= CMD_ACCEL_DPS2
%                 roll', p' predicted PREDICT_MS ahead from the commands still in the servo path
%                 p_cmd = d(cmd)/dt + RATE_TAU_S*d2(cmd)/dt2 + KP*(cmd - roll')
%                 kv    = RATE_PER_DEG_PER_MPS * V           (roll_params.h)
%                 G     = V/(B_P*qbar)/RATE_TAU_S - 1        roll-rate feedback, 0..RATE_GAIN_MAX
%                 tab   = (p_cmd + G*(p_cmd - p'))/kv + TRIM + I
%   Roll, law 0: PID on roll angle in angular-acceleration units, through the
%               tab effectiveness matrix (for a roll_params.h with no measurement).
%   Roll angle is integrated from the gyro in both, as the flight computer does it.
%   Pitch/yaw : off unless P.ctrl.py.enable (default off: the flight computer only
%               controls roll). PID holding the body axis on P.ctrl.targetDir. Desired angular
%               accelerations become moments through the nominal inertia, are
%               divided by the (floored) dynamic pressure (gain scheduling) and
%               mapped onto the four tabs with the pseudo-inverse of the tab
%               effectiveness matrix. Roll gets the tab travel first; pitch/yaw
%               is scaled into what is left.
%   Replay (P.ctrl.replay.enable): output the logged tab commands instead.
%
%   ctrlOut = [phiEst; ePitch; eYaw; Mcmd(3); enabled]
persistent phi iRoll iPy cmdFw iFw cmdRateFw histFw headFw
if isempty(phi)
    phi = 0; iRoll = 0; iPy = zeros(2, 1); cmdFw = 0; iFw = 0;
    cmdRateFw = 0; histFw = zeros(16, 1); headFw = 0;
end
Ts = P.sens.Ts;
n  = P.geo.nFins;

% Roll-angle estimate from the roll-rate gyro
phi = phi + gyro(1)*Ts;

% Pointing error: small-angle rotation (body y, z) taking body x onto the target
C   = afs_quat2dcm(q/norm(q));
dB  = C.'*P.ctrl.targetDir;
eB  = cross([1; 0; 0], dB);
ePy = eB(2:3);

deltaCmd = zeros(n, 1);
Mcmd = zeros(3, 1);

if P.ctrl.replay.enable > 0
    tabNow = 0;                                % held: the last logged command at or before t
    for k = 1:numel(P.ctrl.replay.t)
        if P.ctrl.replay.t(k) > t, break; end
        tabNow = P.ctrl.replay.tabRad(k);
    end
    deltaCmd = tabNow*ones(n, 1);
    ctrlOut = [phi; ePy; Mcmd; 1];
    return;
end

fwLaw = P.ctrl.roll.law > 0;
if fwLaw
    enabled = P.ctrl.enable > 0 && t >= P.ctrl.tEnable && qbar >= P.ctrl.fw.qbarMinPa;
else
    enabled = P.ctrl.enable > 0 && t >= P.ctrl.tEnable && qbar >= P.ctrl.qbarMin;
end
if enabled
    if P.ctrl.py.enable > 0
        iPy = min(max(iPy + ePy*Ts, -P.ctrl.py.iMax), P.ctrl.py.iMax);
    end
    qs = max(qbar, P.ctrl.qbarFloor);
    if fwLaw
        % ---- Flight computer roll law (deg, deg/s), as roll_control.cpp ----
        fw = P.ctrl.fw;
        % 1. Command: speed <= cmdSlewDps, speeding up / braking <= cmdAccelDps2
        target = rad2deg(phiCmd);
        dist = target - cmdFw;
        lastRate = cmdRateFw;
        if fw.cmdAccelDps2 > 0
            acc = fw.cmdAccelDps2;
            adt = acc*Ts;            % discrete braking curve, as roll_control.cpp
            vWant = min(max(sign(dist)*adt*(sqrt(0.25 + 2*abs(dist)/(adt*Ts)) - 0.5), -fw.cmdSlewDps), fw.cmdSlewDps);
            cmdRateFw = cmdRateFw + min(max(vWant - cmdRateFw, -acc*Ts), acc*Ts);
            step = cmdRateFw*Ts;
            if abs(step) >= abs(dist) || (step*dist <= 0 && abs(dist) < 0.5*acc*Ts^2)
                step = dist; cmdRateFw = 0;
            end
        else
            step = min(max(dist, -fw.cmdSlewDps*Ts), fw.cmdSlewDps*Ts);
            cmdRateFw = step/Ts;
        end
        cmdFw = cmdFw + step;
        cmdAccel = min(max((cmdRateFw - lastRate)/Ts, -fw.cmdAccelDps2), fw.cmdAccelDps2);
        % 2. Measured rate; speed schedule
        pMeas = rad2deg(gyro(1));
        v = max(V, fw.speedFloorMps);
        kv = P.roll.ratePerDegPerMps*v;
        haveDamp = P.roll.bP > 0 && qbar > 0;
        aRoll = 0;
        if haveDamp, aRoll = P.roll.bP*qbar/v; end
        % 3. Prediction across the servo delay: the commands still in the servo path
        rollPred = rad2deg(phi); ratePred = pMeas;
        nPred = 0;
        if fw.predictMs > 0 && haveDamp, nPred = min(round(fw.predictMs*1e-3/Ts), 16); end
        decay = exp(-aRoll*Ts);
        for j = nPred - 1:-1:0                       % oldest first
            tabH = histFw(mod(headFw - 1 - j, 16) + 1);
            pSteady = kv*(tabH - P.roll.trimDeg);
            pNext = pSteady + (ratePred - pSteady)*decay;
            rollPred = rollPred + 0.5*(ratePred + pNext)*Ts;
            ratePred = pNext;
        end
        % 4. Error -> wanted rate; 5. rate feedback
        e = cmdFw - rollPred;
        rateCmd = min(max(step/Ts + fw.rateTauS*cmdAccel + fw.kp*e, -fw.rateMaxDps), fw.rateMaxDps);
        G = 0;
        if fw.rateTauS > 0 && haveDamp
            G = min(max(1/(aRoll*fw.rateTauS) - 1, 0), fw.rateGainMax);
        end
        rateTerm = (rateCmd + G*(rateCmd - ratePred))/kv;
        dUnclamped = rateTerm + P.roll.trimDeg + iFw;
        dI = fw.ki*e*Ts/kv;
        if abs(dUnclamped) <= fw.defMaxDeg || dI*dUnclamped < 0      % anti-windup
            iFw = min(max(iFw + dI, -fw.iMaxDeg), fw.iMaxDeg);
        end
        tabDeg = min(max(rateTerm + P.roll.trimDeg + iFw, -fw.defMaxDeg), fw.defMaxDeg);
        histFw(headFw + 1) = tabDeg;                 % remembered for the next prediction
        headFw = mod(headFw + 1, 16);
        dRoll = deg2rad(tabDeg)*ones(n, 1);
        Mcmd(1) = P.ctrl.B0(1, :)*dRoll*qs;                        % for the log only
    else
        % ---- Roll PID through the effectiveness matrix ----
        eRoll = phiCmd - phi;
        iRoll = min(max(iRoll + eRoll*Ts, -P.ctrl.roll.iMax), P.ctrl.roll.iMax);
        Mcmd(1) = P.ctrl.Inom(1, 1)*(P.ctrl.roll.Kp*eRoll + P.ctrl.roll.Ki*iRoll - P.ctrl.roll.Kd*gyro(1));
        dRoll = P.ctrl.Binv(:, 1)*Mcmd(1)/qs;
        dRoll = min(max(dRoll, -P.ctrl.defMax), P.ctrl.defMax);
    end

    % ---- Pitch/yaw (P.ctrl.py.enable) in the tab travel roll leaves free ----
    deltaCmd = dRoll;
    if P.ctrl.py.enable > 0
        accPy = P.ctrl.py.Kp*ePy + P.ctrl.py.Ki*iPy - P.ctrl.py.Kd*gyro(2:3);
        Mcmd(2:3) = P.ctrl.Inom(2:3, 2:3)*accPy;
        dPy   = P.ctrl.Binv(:, 2:3)*Mcmd(2:3)/qs;
        room  = P.ctrl.defMax - max(abs(dRoll));
        peak  = max(abs(dPy));
        if peak > room
            dPy = dPy*(max(room, 0)/peak);
        end
        deltaCmd = dRoll + dPy;
    end
else
    iRoll = 0; iPy = zeros(2, 1); iFw = 0;
    cmdFw = rad2deg(phi);          % as the firmware: the command starts from where the rocket is
    cmdRateFw = 0; histFw = zeros(16, 1);   % tabs centered: nothing left in the servo path
end
ctrlOut = [phi; ePy; Mcmd; double(enabled)];
end

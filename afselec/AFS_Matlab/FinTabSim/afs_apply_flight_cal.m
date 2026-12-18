function P = afs_apply_flight_cal(P, cal)
%AFS_APPLY_FLIGHT_CAL Adjust the OpenRocket-based vehicle in P to a real flight.
%   P = AFS_APPLY_FLIGHT_CAL(P, cal) with any of these fields (see afs_calibrate_flight):
%     thrustScale   thrust amplitude factor on OpenRocket's thrust curve
%     timeScale     time factor on the thrust curve and the mass history (burn duration)
%     dragScale     factor on the axial-force (drag) coefficients
%     hSite         m, pad pressure altitude (ISA)
%     dT            K, air temperature offset from ISA at the pad
%     railAngleDeg  rail lean from vertical, deg
%     railAzimDeg   direction the rail leans toward, deg (0 = North, 90 = East)
%     tLaunch       s, the log's launch detection time after ignition (for comparing with a log)
%     rollTorqueNm  N m, roll torque about the nose axis while the motor burns (motor swirl, asymmetry)
num = cal;                                  % P goes into MATLAB Function blocks: numbers only
if isfield(num, 'source'), num = rmfield(num, 'source'); end
P.cal = num;
if isfield(cal, 'timeScale')
    P.prop.tTable = P.prop.tTable*cal.timeScale;
    P.mass.tTable = P.mass.tTable*cal.timeScale;
    P.prop.tBurn  = P.prop.tBurn*cal.timeScale;
end
if isfield(cal, 'thrustScale')
    P.prop.TTable = P.prop.TTable*cal.thrustScale;
end
if isfield(cal, 'dragScale')
    P.aero.CAonTable  = P.aero.CAonTable*cal.dragScale;
    P.aero.CAoffTable = P.aero.CAoffTable*cal.dragScale;
end
if isfield(cal, 'rollTorqueNm') && isfinite(cal.rollTorqueNm), P.prop.rollTorque = cal.rollTorqueNm; end
if isfield(cal, 'hSite'), P.env.hSite = cal.hSite; end
if isfield(cal, 'dT'),    P.env.dT = cal.dT; end
if isfield(cal, 'railAngleDeg')
    P.rail.elev = pi/2 - deg2rad(cal.railAngleDeg);
end
if isfield(cal, 'railAzimDeg')
    P.rail.azim = deg2rad(cal.railAzimDeg);
end
P.rail.dir = [cos(P.rail.elev)*sin(P.rail.azim);
              cos(P.rail.elev)*cos(P.rail.azim);
              sin(P.rail.elev)];
P.x0(7:10) = afs_quat_from_x_axis(P.rail.dir);
end

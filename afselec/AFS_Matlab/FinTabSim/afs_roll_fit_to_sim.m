function S = afs_roll_fit_to_sim(P, fit)
%AFS_ROLL_FIT_TO_SIM Turn a measured roll response into the sim's physical parameters.
%   S = AFS_ROLL_FIT_TO_SIM(P, fit) with fit.bDelta, fit.bP, fit.b0 (roll_params.h units) and the
%   vehicle in P returns the values that make afs_aero reproduce that roll response exactly:
%     S.CNdTab         tab normal-force slope per tab (1/rad), S.tauTab = CNdTab/CNaFin
%     S.rollDampScale  measured fin roll damping / the strip-theory damping in afs_aero
%     S.finCantRad     1xN fin cant (equal on every fin) giving the measured built-in roll
%     S.tabSign        sign(bDelta): +1 if a positive tab rolls the rocket positive
%
%   The roll test measures the response per unit roll inertia: bDelta, bP and b0 all scale with
%   1/Ixx. Ixx itself is not observable from roll data, so it is taken from P (parts estimate) and
%   the fin roll damping is scaled to match bP. Holding the damping at strip theory instead would
%   need an Ixx several times what the airframe can physically have.
%
%   Mapping (n fins, Sref S, fin CP radius r, kc at the roll test's typical Mach):
%     bDelta = n*S*r*CNdTab*kc/Ixx                    (deg/s^2)/(deg*Pa) = (rad/s^2)/(rad*Pa)
%     bP     = rollDampScale*n*S*r^2*CNaFin*kc/Ixx    m^2/kg
%     b0     = rad2deg(S*r*CNaFin*kc*sum(cant)/Ixx)   (deg/s^2)/Pa
n  = P.geo.nFins;
Sr = P.geo.Sref;
r  = P.geo.rFin;
Ixx = mean([P.mass.IxxFull P.mass.IxxEmpty]);
kc = fit_kc(fit);
S.Ixx = Ixx;
S.kc = kc;
S.tabSign = sign(fit.bDelta);
S.CNdTab = abs(fit.bDelta)*Ixx/(n*Sr*r*kc);
S.tauTab = S.CNdTab/P.aero.CNaFin;
S.rollDampScale = fit.bP*Ixx/(n*Sr*r^2*P.aero.CNaFin*kc);
cantSum = deg2rad(fit.b0)*Ixx/(Sr*r*P.aero.CNaFin*kc);
S.finCantRad = repmat(cantSum/n, 1, n);
end

function kc = fit_kc(fit)
% Compressibility factor at the roll test's mean speed (default 40 m/s, the Dec 5 flight's middle)
V = 40;
if isfield(fit, 'meanSpeed') && ~isempty(fit.meanSpeed), V = fit.meanSpeed; end
M = min(V/340, 0.9);
kc = 1/sqrt(1 - M^2);
end

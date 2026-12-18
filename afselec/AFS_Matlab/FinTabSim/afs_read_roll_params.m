function RP = afs_read_roll_params(hdrFile)
%AFS_READ_ROLL_PARAMS Read the firmware's roll_params.h (the measured roll response).
%   RP = AFS_READ_ROLL_PARAMS() reads Code/MainSoftware/Main/roll_params.h.
%   RP = AFS_READ_ROLL_PARAMS(hdrFile) reads another copy.
%
%   RP.measured          ROLL_FIT_MEASURED (false: the values are a prior, not a fit)
%   RP.source            ROLL_FIT_SOURCE
%   RP.bDelta, bP, b0    roll_accel = bDelta*qbar*tab - bP*(qbar/V)*p + b0*qbar   (deg, deg/s, Pa, m/s)
%   RP.ratePerDegPerMps  bDelta/bP
%   RP.trimDeg           -b0/bDelta
%   RP.servoDelayMs      best-fit delay from commanded to effective tab angle
%   RP.r2, RP.doublets   fit quality
if nargin < 1
    here = fileparts(mfilename('fullpath'));
    hdrFile = fullfile(here, '..', '..', 'Code', 'MainSoftware', 'Main', 'roll_params.h');
end
if ~isfile(hdrFile)
    error('afs_read_roll_params:missing', 'No roll_params.h at %s.', hdrFile);
end
txt = fileread(hdrFile);
RP.file     = hdrFile;
RP.measured = strcmp(get(txt, 'ROLL_FIT_MEASURED', 'bool'), 'true');
RP.source   = get(txt, 'ROLL_FIT_SOURCE', 'string');
RP.bDelta   = num(txt, 'ROLL_FIT_B_DELTA');
RP.bP       = num(txt, 'ROLL_FIT_B_P');
RP.b0       = num(txt, 'ROLL_FIT_B_0');
RP.ratePerDegPerMps = num(txt, 'ROLL_FIT_RATE_PER_DEG_PER_MPS');
RP.trimDeg  = num(txt, 'ROLL_FIT_TRIM_DEG');
RP.servoDelayMs = num(txt, 'ROLL_FIT_SERVO_DELAY_MS', 0);
RP.r2       = num(txt, 'ROLL_FIT_R2', NaN);
RP.doublets = num(txt, 'ROLL_FIT_DOUBLETS', 0);
if any(isnan([RP.bDelta RP.bP RP.b0]))
    error('afs_read_roll_params:parse', 'Could not read ROLL_FIT_B_DELTA / B_P / B_0 from %s.', hdrFile);
end
if isnan(RP.ratePerDegPerMps), RP.ratePerDegPerMps = RP.bDelta/RP.bP; end
if isnan(RP.trimDeg), RP.trimDeg = -RP.b0/RP.bDelta; end
end

function s = get(txt, name, kind)
% Right-hand side of "constexpr <type> NAME = <value>;"
switch kind
    case 'string', pat = [name '\s*=\s*"([^"]*)"'];
    otherwise,     pat = [name '\s*=\s*([^;]+);'];
end
m = regexp(txt, pat, 'tokens', 'once');
if isempty(m), s = ''; else, s = strtrim(m{1}); end
end

function v = num(txt, name, default)
if nargin < 3, default = NaN; end
s = get(txt, name, 'number');
s = regexprep(s, '[fF]$', '');          % C++ float suffix
v = str2double(s);
if isnan(v), v = default; end
end

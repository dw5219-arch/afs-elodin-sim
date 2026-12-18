function afs_build_fw_mex(force)
%AFS_BUILD_FW_MEX Compile the flight computer's roll code into afs_fw_mex for the 6DOF sim.
%   AFS_BUILD_FW_MEX() rebuilds afs_fw_mex only if a source file (the gateway, the firmware's
%   flight_state / roll_test / roll_control, config.h or roll_params.h) is newer than the MEX.
%   AFS_BUILD_FW_MEX(true) always rebuilds.
%
%   Uses the firmware's own config.h and roll_params.h, so the sim flies exactly the settings that
%   would be flashed. Needs a C++ compiler for MEX (mex -setup C++).
if nargin < 1, force = false; end
here = fileparts(mfilename('fullpath'));
fw   = fullfile(here, '..', '..', 'Code', 'MainSoftware', 'Main');
src  = fullfile(fw, 'src');
gw   = fullfile(here, 'firmware', 'afs_fw_mex.cpp');
cpp  = {fullfile(src, 'flight_state.cpp'), fullfile(src, 'roll_test.cpp'), fullfile(src, 'roll_control.cpp')};
deps = [{gw}, cpp, {fullfile(src, 'flight_state.h'), fullfile(src, 'roll_test.h'), fullfile(src, 'roll_control.h'), ...
        fullfile(fw, 'config.h'), fullfile(fw, 'roll_params.h')}];

out = fullfile(here, ['afs_fw_mex.' mexext]);
if ~force && isfile(out)
    tOut = dir(out).datenum;
    newest = max(cellfun(@(f) dir(f).datenum, deps));
    if newest <= tOut, return; end
end
if ~isfolder(fw)
    error('afs_build_fw_mex:noFirmware', 'Firmware not found at %s', fw);
end
clear afs_fw_mex
fprintf('Building afs_fw_mex from the firmware sources ...\n');
% The sim flies flight settings: a copy of config.h with the bench-only switches forced off
% (NAV_SERIAL_STATE_CMD + _MANUAL put roll control on a fixed 40 m/s with no qbar check, and
% skip the roll test's climb-rate stop). Its folder comes first on the include path; roll_params.h
% and everything else still come from the firmware.
cfgDir = fullfile(tempdir, 'afs_fw_mex_config');
if ~isfolder(cfgDir), mkdir(cfgDir); end
cfg = fileread(fullfile(fw, 'config.h'));
bench = ~isempty(regexp(cfg, 'constexpr\s+bool\s+NAV_SERIAL_STATE_(CMD|MANUAL)\s*=\s*true', 'once'));
cfg = regexprep(cfg, '(constexpr\s+bool\s+NAV_SERIAL_STATE_(?:CMD|MANUAL)\s*=\s*)true', '$1false');
fid = fopen(fullfile(cfgDir, 'config.h'), 'w');
fwrite(fid, cfg);
fclose(fid);
if bench
    fprintf('  (config.h has bench mode on, NAV_SERIAL_STATE_CMD/_MANUAL: the sim builds with it off)\n');
end
mex('-silent', '-outdir', here, ...
    ['-I' cfgDir], ['-I' fw], ['-I' src], ['-I' fullfile(fw, 'sim', 'stubs')], ...   % stubs: FreeRTOS.h for config.h
    '-D_USE_MATH_DEFINES', '-D_CRT_SECURE_NO_WARNINGS', ...
    gw, cpp{:});
end

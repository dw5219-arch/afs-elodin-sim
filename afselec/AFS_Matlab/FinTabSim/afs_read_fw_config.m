function C = afs_read_fw_config(names, cfgFile)
%AFS_READ_FW_CONFIG Read numeric constexpr settings from the firmware's config.h.
%   C = AFS_READ_FW_CONFIG(names) reads each setting in the cell array names (e.g.
%   {'ROLL_CTRL_KP', 'ROLL_CTRL_KI'}) from Code/MainSoftware/Main/config.h and returns a struct
%   with those field names. Scalars become numbers, "{a, b, c}" arrays become row vectors and
%   true/false become 1/0. A setting defined as another constant (e.g. = ROLL_FIT_SERVO_DELAY_MS)
%   is looked up in config.h and in roll_params.h next to it.
%   C = AFS_READ_FW_CONFIG(names, cfgFile) reads another copy.
if nargin < 2
    here = fileparts(mfilename('fullpath'));
    cfgFile = fullfile(here, '..', '..', 'Code', 'MainSoftware', 'Main', 'config.h');
end
txt = strip_comments(fileread(cfgFile));
rp = fullfile(fileparts(cfgFile), 'roll_params.h');
if isfile(rp), txt = [txt newline strip_comments(fileread(rp))]; end
C = struct();
for k = 1:numel(names)
    C.(names{k}) = lookup(txt, names{k}, 0);
end
end

function v = lookup(txt, name, depth)
if depth > 5, error('afs_read_fw_config:loop', 'Too many indirections for %s', name); end
m = regexp(txt, ['\<' name '(\[\])?\s*=\s*([^;]+);'], 'tokens', 'once');
if isempty(m)
    error('afs_read_fw_config:missing', '%s not found in config.h or roll_params.h', name);
end
s = strtrim(m{2});
if ~isempty(regexp(s, '^[A-Za-z_]\w*$', 'once')) && ~any(strcmp(s, {'true', 'false'}))
    v = lookup(txt, s, depth + 1);              % defined as another constant
else
    v = parse_value(s, name);
end
end

function txt = strip_comments(txt)
txt = regexprep(txt, '//[^\n]*', '');
end

function v = parse_value(s, name)
s = strrep(s, '''', '');                              % C++14 digit separators: 1'000'000
if strcmp(s, 'true'), v = 1; return; end
if strcmp(s, 'false'), v = 0; return; end
s = regexprep(s, '\((?:float|double|uint32_t|int)\)', '');
if s(1) == '{'
    parts = strsplit(s(2:end - 1), ',');
    v = cellfun(@(p) eval_num(p, name), parts);
else
    v = eval_num(s, name);
end
end

function v = eval_num(s, name)
s = regexprep(strtrim(s), '(?<=[\d.])[fFuU]+\>', '');   % 10.0f, 2000u
if isempty(regexp(s, '^[\d\.\s\+\-\*/\(\)eE]+$', 'once'))
    error('afs_read_fw_config:value', '%s = %s is not a plain number', name, s);
end
v = str2num(s); %#ok<ST2NM>  (arithmetic like 800.0 / 90.0; checked above to be numbers only)
end

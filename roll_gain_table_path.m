function f = roll_gain_table_path()
%ROLL_GAIN_TABLE_PATH  Location of roll_gain_table.mat from the gain-schedule repository.
%
%   f = roll_gain_table_path()
%
%   The gains are designed in Canard_Control_Algorithm (roll_rl_flightdata.m)
%   and only read here. Default: that repository checked out next to this
%   one. Set the environment variable ROLL_GAIN_TABLE to use another file,
%   e.g. setenv('ROLL_GAIN_TABLE', 'D:\GT\YJSP\Gain Schedule\roll_gain_table.mat').

f = getenv('ROLL_GAIN_TABLE');
if isempty(f)
    here = fileparts(mfilename('fullpath'));
    f = fullfile(fileparts(here), 'Canard_Control_Algorithm', 'roll_gain_table.mat');
end
if ~isfile(f)
    error('roll_gain_table_path:missing', ['roll_gain_table.mat not found at\n  %s\n' ...
          'Check out Canard_Control_Algorithm next to this folder or set ROLL_GAIN_TABLE.'], f);
end
end

function r = wwRoot()
%WWROOT Repository root folder (the folder that holds run_all.m).
r = fileparts(fileparts(mfilename('fullpath')));
end

% Compatibility entry point for the stable ESP32 code-generation workflow.
%
% Author: Mahad Faisal* (2026)
setup_hil
run(fullfile(fileparts(mfilename('fullpath')), 'generate_esp32_plant.m'))

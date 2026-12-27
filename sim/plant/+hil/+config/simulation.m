function cfg = simulation(name)
%SIMULATION Load a named simulation configuration.
%
% Author: Mahad Faisal* (2026)
cfg = hil.load_configuration('simulation', name);
end

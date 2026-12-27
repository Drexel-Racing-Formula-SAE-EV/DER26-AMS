function cfg = cell(name)
%CELL Load a named cell configuration.
%
% Author: Mahad Faisal* (2026)
cfg = hil.load_configuration('cell', name);
end

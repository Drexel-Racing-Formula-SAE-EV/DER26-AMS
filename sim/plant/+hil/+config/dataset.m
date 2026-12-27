function cfg = dataset(name)
%DATASET Load a named dataset configuration.
%
% Author: Mahad Faisal* (2026)
cfg = hil.load_configuration('dataset', name);
end

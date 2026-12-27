function cfg = acceptance(name)
%ACCEPTANCE Load named temperature-aware validation acceptance limits.
%
% Author: Mahad Faisal* (2026)
cfg = hil.load_configuration('acceptance', name);
end

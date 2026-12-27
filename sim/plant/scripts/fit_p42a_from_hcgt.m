% Fit all P42A electrical branches (R0, R1C1, R2C2) together from the HCGT data.
%
% Author: Mahad Faisal* (2026)
setup_hil
cell_configuration = hil.config.cell('p42a');
dataset_configuration = hil.config.dataset('p42a_published_hcgt');
[plant_parameters, parameter_build_report] = hil.build_parameters( ...
    cell_configuration, 'DatasetConfiguration', dataset_configuration, ...
    'ForceRefit', true, 'Save', true);
disp(parameter_build_report)

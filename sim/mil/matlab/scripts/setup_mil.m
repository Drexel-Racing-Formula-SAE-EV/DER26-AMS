function paths = setup_mil()
%SETUP_MIL Add the DER26 MiL and reusable battery-plant packages to MATLAB.
%
% Author: Mahad Faisal* (2026)
script_dir = fileparts(mfilename('fullpath'));
matlab_root = fileparts(script_dir);
mil_root = fileparts(matlab_root);
repo_root = fileparts(fileparts(mil_root));

addpath(matlab_root);
addpath(fullfile(matlab_root, 'configs', 'scenarios'));
addpath(fullfile(repo_root, 'sim', 'plant'));
addpath(fullfile(repo_root, 'sim', 'plant', 'profiles'));
addpath(fullfile(repo_root, 'sim', 'plant', 'adapters'));

paths = mil.project_paths();
fprintf('DER26 MiL ready: %s\n', paths.mil_root);
end

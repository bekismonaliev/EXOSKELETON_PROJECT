function run_exoskeleton
% RUN_EXOSKELETON Launch the modular lower-limb exoskeleton model.
% MATLAB R2026b; base MATLAB graphics/UI only.
projectRoot = fileparts(mfilename('fullpath'));
addpath(projectRoot);
exo.launch();
end

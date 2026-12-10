function app = run_exo_platform()
%RUN_EXO_PLATFORM  M4 arayüzünü başlatır (07_GUI/Exo_Platform_App.m; Simscape Multibody, SIL). 10.12.2026.
setup_project();
addpath(fullfile(fileparts(mfilename('fullpath')),'07_GUI'));
app = Exo_Platform_App();
end

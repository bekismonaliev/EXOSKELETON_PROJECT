
function cfg = setup_project()
% ================================================================
% EXOSKELETON PROJECT
% Project Configuration and Initialization
% MATLAB R2026b
%
% Virtual bilateral lower-limb exoskeleton simulation
% ================================================================

clc;

%% 1. PROJECT ROOT

root = fileparts(mfilename('fullpath'));

if isempty(root)
    error('EXO:ProjectRoot', ...
        'Proje ana klasoru belirlenemedi.');
end

%% 2. PROJECT FOLDERS

folders = {
    '01_Human_Model'
    '02_Exoskeleton_Model'
    '03_Control_Algorithms'
    '04_Energy_Optimization'
    '05_Simulation'
    '06_Results'
    '07_GUI'
};

for k = 1:numel(folders)

    folderPath = fullfile(root, folders{k});

    if ~isfolder(folderPath)
        mkdir(folderPath);
    end

    addpath(genpath(folderPath));

end

%% 3. SIMULATION PARAMETERS

cfg = struct();

cfg.Root = root;

cfg.SampleTime = 0.01;       % seconds
cfg.Duration = 4.0;          % seconds
cfg.Gravity = 9.81;          % m/s^2

cfg.Solver = 'ode45';

cfg.Motion = 'Yürüme';

cfg.Controller = 'PID';

cfg.Assist = 0.60;

%% 4. JOINT DEFINITIONS

cfg.JointNames = {
    'Hip_R'
    'Knee_R'
    'Ankle_R'
    'Hip_L'
    'Knee_L'
    'Ankle_L'
};

% Maximum actuator torque (Nm)

% Karar 10.12.2026 (kullanıcı): bilek 45 -> 70 -> 80 N·m = yürüme biyolojik PF tepesinin %60'ı (docs/Exo_Design_Requirements.md; varsayımsal).
cfg.TorqueLimits = [
    120
    100
    80
    120
    100
    80
];

% Joint angular limits (degrees)
% Karar 10.12.2026: dış iskelet tasarım gereksinimi, 5 hareketin gerektirdiği aralıktan türetildi
% (docs/Exo_Design_Requirements.md). Eski değer: kalça -35..65, diz 0..130, bilek -35..35.

cfg.AngleLimitsDeg = [
    -30 130
      0 140
    -35  35
    -30 130
      0 140
    -35  35
];

%% 5. MOTOR MODEL PARAMETERS

% IMPORTANT:
% These are illustrative simulation parameters.
% They are not measured values from a real motor.
% Karar 10.12.2026: VARSAYIMSAL 48 V, ~8000 rpm fırçasız motor (Ke*w = 0.06*838 rad/s ~ 50 V).
% Eski değerler: Kt = Ke = 0.25, R = 0.35 (dişli N=100 ile gerilim ~%26 aşıyordu).

motor = struct();

motor.Kt = 0.06;        % Nm/A - Torque constant
motor.R = 0.2;          % Ohm - Winding resistance
motor.Ke = 0.06;        % V/(rad/s) - Back EMF constant
motor.Label = 'Varsayımsal 48 V ~8000 rpm fırçasız motor, N=100, eta_g=0.9';

motor.eta = 0.82;       % Motor efficiency
motor.etaReg = 0.35;    % Regenerative energy recovery factor

motor.Vmax = 48;        % V - Maximum voltage
motor.Imax = 35;        % A - Maximum current

% Dişli (10.12.2026, VARSAYIMSAL): eklem torku = GearRatio*GearEff*motor torku
motor.GearRatio = 100;  % - dişli oranı N
motor.GearEff = 0.9;    % - dişli verimi eta_g

cfg.Motor = motor;

%% 6. CONTROLLER PARAMETERS

cfg.PID = struct( ...
    'Kp', 35, ...
    'Ki', 2, ...
    'Kd', 5, ...
    'IntegralLimit', 2);

cfg.Impedance = struct( ...
    'Stiffness', 25, ...
    'Damping', 3);

cfg.MPC = struct( ...
    'Qpos', 80, ...
    'Qvel', 8, ...
    'R', 0.08, ...
    'Horizon', 12);

%% 7. OPTIMIZATION PARAMETERS

cfg.Optimization = struct();

cfg.Optimization.PopulationSize = 20;
cfg.Optimization.MaxIterations = 30;

cfg.Optimization.PSO = struct( ...
    'PopulationSize', 20, ...
    'MaxIterations', 30, ...
    'InertiaWeight', 0.7, ...
    'CognitiveWeight', 1.5, ...
    'SocialWeight', 1.5);

cfg.Optimization.GA = struct( ...
    'PopulationSize', 20, ...
    'MaxGenerations', 30, ...
    'MutationRate', 0.1);

%% 8. NUMERICAL SAFETY PARAMETERS

cfg.Safety = struct();

cfg.Safety.MaxAngleDeg = 150;
cfg.Safety.MaxAngularVelocity = 15;  % rad/s
cfg.Safety.MaxTorque = max(cfg.TorqueLimits);

cfg.Safety.CheckNaN = true;
cfg.Safety.CheckInf = true;

%% 9. OUTPUT SETTINGS

cfg.ResultsFolder = fullfile(root, '06_Results');

cfg.ProfileFolder = fullfile(root, '01_Human_Model');

cfg.SaveResults = true;

cfg.SaveCSV = true;

cfg.SaveMAT = true;

%% 10. CONFIGURATION VALIDATION

assert(cfg.SampleTime > 0, ...
    'Ornekleme zamani pozitif olmalidir.');

assert(cfg.Duration > 0, ...
    'Simulasyon suresi pozitif olmalidir.');

assert(cfg.Assist >= 0 && cfg.Assist <= 1, ...
    'Yardim orani 0 ile 1 arasinda olmalidir.');

assert(numel(cfg.JointNames) == 6, ...
    'Tam olarak 6 eklem tanimlanmalidir.');

assert(numel(cfg.TorqueLimits) == 6, ...
    '6 tork limiti tanimlanmalidir.');

assert(size(cfg.AngleLimitsDeg,1) == 6, ...
    '6 eklem icin aci limitleri tanimlanmalidir.');

assert(all(cfg.TorqueLimits > 0), ...
    'Tork limitleri pozitif olmalidir.');

assert(motor.Kt > 0 && motor.R > 0, ...
    'Motor sabitleri pozitif olmalidir.');

assert(motor.eta > 0 && motor.eta <= 1, ...
    'Motor verimi 0 ile 1 arasinda olmalidir.');

assert(motor.etaReg >= 0 && motor.etaReg <= 1, ...
    'Rejeneratif enerji katsayisi 0 ile 1 arasinda olmalidir.');

assert(motor.Vmax > 0 && motor.Imax > 0, ...
    'Motor gerilim ve akim limitleri pozitif olmalidir.');

%% 11. SAVE CONFIGURATION

configFile = fullfile(root, 'project_config.mat');

save(configFile, 'cfg');

%% 12. DISPLAY INFORMATION

fprintf('\n');
fprintf('============================================\n');
fprintf(' EXOSKELETON PROJECT INITIALIZATION\n');
fprintf('============================================\n');

fprintf('Project root : %s\n', root);

fprintf('MATLAB       : %s\n', version);

fprintf('Sample time  : %.4f s\n', cfg.SampleTime);

fprintf('Duration     : %.2f s\n', cfg.Duration);

fprintf('Gravity      : %.2f m/s^2\n', cfg.Gravity);

fprintf('Controller   : %s\n', cfg.Controller);

fprintf('Motion       : %s\n', cfg.Motion);

fprintf('Assist       : %.0f %%\n', cfg.Assist*100);

fprintf('Motor eta    : %.2f\n', motor.eta);

fprintf('Motor etaReg : %.2f\n', motor.etaReg);

fprintf('============================================\n');

fprintf('Configuration saved successfully.\n');

fprintf('============================================\n\n');

end
